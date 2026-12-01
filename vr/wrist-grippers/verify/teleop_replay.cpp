#include "wrist_adapter.hpp"

#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>

int Wrist485Receive(FXTerminalType, unsigned, FXChnType *, unsigned char *, unsigned *);

namespace {
using namespace std::chrono_literals;
using Bool = std_msgs::msg::Bool;
using Float = std_msgs::msg::Float32;
using State = std_msgs::msg::Int16MultiArray;
using Status = std_msgs::msg::Int32MultiArray;
using wrist::Clock;
using wrist::require;

volatile std::sig_atomic_t interrupted = 0;
void cancel(int) { interrupted = 1; }

void check_session() {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    require(!interrupted && poll(&input, 1, 0) == 0, "test operator or SSH session interrupted");
}

void check_services() {
    require(std::system(
        "for u in apex-robot apex-tool apex-teleop gento-unified-control-8760; do "
        "test \"$(systemctl show -p ActiveState --value \"$u\")\" = inactive || exit 1; done"
    ) == 0, "another service is taking control");
}

class Lock {
    int fd;
public:
    explicit Lock(const char *path)
        : fd(open(path, O_WRONLY | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0660)) {
        if (fd >= 0 && flock(fd, LOCK_EX | LOCK_NB) == 0) return;
        if (fd >= 0) close(fd);
        throw std::runtime_error("controller or gripper lock unavailable");
    }
    ~Lock() { close(fd); }
    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;
};

void check_arms() {
    require(FX_L1_System_GetLinkState() == 1, "controller feedback is stale");
    const auto *rt = FX_L1_Fbk_GetRT();
    require(rt != nullptr, "controller returned no feedback");
    for (const auto &arm : rt->m_ARMS) {
        const auto state = arm.m_ARM_State;
        require(state.m_CurState == 0 && state.m_CmdState == 0 && state.m_ERRCode == 0,
                "both real arms must stay in idle");
        for (float velocity : arm.m_ARM_OUT.m_ARM_FBK_Joint_Vel) {
            require(std::isfinite(velocity) && std::abs(velocity) < 1.0f, "real arm moved during wrist replay");
        }
    }
}

long long epoch_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

struct Event {
    int milliseconds;
    std::string topic;
    float value;
};

std::pair<int, std::vector<Event>> load(const char *filename) {
    std::ifstream file(filename);
    int duration = 0;
    require(static_cast<bool>(file >> duration) && duration > 1000 && duration <= 420000,
            "invalid replay duration");
    std::vector<Event> events;
    for (Event item; file >> item.milliseconds >> item.topic >> item.value;) {
        const bool trigger = item.topic == "gripL" || item.topic == "gripR";
        const bool gate = item.topic == "enableL" || item.topic == "enableR" || item.topic == "online";
        require(item.milliseconds >= 0 && item.milliseconds < duration &&
                    (events.empty() || item.milliseconds >= events.back().milliseconds) &&
                    ((trigger && std::isfinite(item.value) && item.value >= 0 && item.value <= 1) ||
                     (gate && (item.value == 0 || item.value == 1))),
                "invalid or unordered replay event");
        events.push_back(item);
    }
    require(file.eof() && !events.empty(), "unable to parse replay inputs");
    return {duration, events};
}

class Replay {
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Node::SharedPtr owner, source;
    rclcpp::Publisher<Bool>::SharedPtr heartbeat;
    rclcpp::Publisher<State>::SharedPtr arm_permissive;
    std::array<rclcpp::Publisher<Bool>::SharedPtr, 2> enables;
    std::array<rclcpp::Publisher<Float>::SharedPtr, 2> triggers;
    std::array<rclcpp::Subscription<Status>::SharedPtr, 2> subscribers;
    std::array<std::vector<int32_t>, 2> feedback;
    std::array<bool, 2> enabled{};
    std::array<float, 2> value{};
    bool online = false;

public:
    std::atomic_bool permitted{false};

    explicit Replay(const std::string &ns)
        : owner(rclcpp::Node::make_shared("apex_ctag_wrist", ns)),
          source(rclcpp::Node::make_shared("trace_input", ns)) {
        executor.add_node(owner);
        executor.add_node(source);
        heartbeat = source->create_publisher<Bool>("info/vr_connected", 1);
        arm_permissive = source->create_publisher<State>("info/robot_state", 1);
        for (int side = 0; side < 2; ++side) {
            const std::string suffix = side == 0 ? "L" : "R";
            enables[side] = source->create_publisher<Bool>("control/enable" + suffix, 1);
            triggers[side] = source->create_publisher<Float>("control/gripperValue" + suffix, 1);
            subscribers[side] = source->create_subscription<Status>("info/wrist485_" + suffix, 10,
                [this, side](const Status::ConstSharedPtr sample) {
                    require(sample->data.size() == 5, "bad wrist telemetry");
                    if (feedback[side] == sample->data) return;
                    feedback[side] = sample->data;
                    std::cout << "FEEDBACK " << epoch_ms() << ' ' << (side == 0 ? 'L' : 'R');
                    for (auto number : sample->data) std::cout << ' ' << number;
                    std::cout << std::endl;
                });
        }
    }

    rclcpp::Node &node() { return *owner; }

    bool open() const {
        return std::all_of(feedback.begin(), feedback.end(), [](const auto &sample) {
            return sample.size() == 5 && std::abs(sample[0]) <= 20 && sample[1] == 0
                && (sample[2] & 4) && sample[3] == 0 && sample[4] == 0;
        });
    }

    void apply(const Event &event) {
        if (event.topic == "online") online = event.value == 1;
        else {
            const int side = event.topic.back() == 'L' ? 0 : 1;
            if (event.topic.rfind("enable", 0) == 0) enabled[side] = event.value == 1;
            else value[side] = event.value;
        }
        std::cout << "INPUT " << epoch_ms() << ' ' << event.topic << ' ' << event.value << std::endl;
    }

    void tick() {
        Bool flag;
        flag.data = online && permitted;
        heartbeat->publish(flag);
        // This permissive exists only in the private graph. The real arms are monitored in IDLE.
        State state;
        state.data = permitted ? std::vector<int16_t>{2, 2, 1, 2, 0, 0}
                               : std::vector<int16_t>{0, 0, 0, 0, 0, 0};
        arm_permissive->publish(state);
        for (int side = 0; side < 2; ++side) {
            flag.data = enabled[side] && permitted;
            enables[side]->publish(flag);
            Float trigger;
            trigger.data = value[side];
            triggers[side]->publish(trigger);
        }
        executor.spin_some(2ms);
    }

    void disable() {
        permitted = false;
        tick();
    }

    void result() const {
        for (int side = 0; side < 2; ++side) {
            std::cout << "FINAL " << (side == 0 ? 'L' : 'R');
            for (auto number : feedback[side]) std::cout << ' ' << number;
            std::cout << std::endl;
        }
    }
};

void play(const std::vector<Event> &events, int duration, Replay &replay) {
    const auto prep_end = Clock::now() + 20s;
    while (!replay.open() && Clock::now() < prep_end) {
        check_session();
        check_arms();
        replay.tick();
        std::this_thread::sleep_for(20ms);
    }
    require(replay.open(), "both grippers must be open, stationary and healthy before replay");
    check_services();
    check_arms();
    replay.permitted = true;
    const auto start = Clock::now();
    std::cout << "WINDOW_START " << epoch_ms() << std::endl;
    std::size_t next = 0;
    auto next_heartbeat = start;
    auto next_arm_check = start;
    auto next_service_check = start + 2s;
    while (Clock::now() - start < std::chrono::milliseconds(duration)) {
        check_session();
        const auto now = Clock::now();
        if (now >= next_arm_check) {
            check_arms();
            next_arm_check = now + 100ms;
        }
        if (now >= next_service_check) {
            check_services();
            next_service_check = now + 2s;
        }
        while (next < events.size() &&
               now - start >= std::chrono::milliseconds(events[next].milliseconds)) {
            replay.apply(events[next++]);
            replay.tick();
        }
        if (now >= next_heartbeat) {
            replay.tick();
            next_heartbeat = now + 20ms;
        }
        std::this_thread::sleep_for(2ms);
    }
    std::cout << "WINDOW_END " << epoch_ms() << ' ' << next << std::endl;
    require(next == events.size(), "input timeline did not finish");
    replay.result();
}
}

int main(int argc, char **argv) {
    try {
        const char *usage = "usage: teleop_replay --released-wrists timeline.tsv (moves both grippers)";
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << usage << std::endl;
            return 0;
        }
        require(argc == 3 && std::string(argv[1]) == "--released-wrists", usage);
        const auto domain = std::getenv("ROS_DOMAIN_ID");
        const auto local = std::getenv("ROS_LOCALHOST_ONLY");
        require(domain && std::string(domain) == "177" && local && std::string(local) == "1",
                "private replay domain is required");
        const auto [duration, events] = load(argv[2]);
        for (auto signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, cancel);
        Lock controller("/tmp/gento_sdk_6_6_7_190.lock");
        Lock wrists("/tmp/luna-gripper-sdk.lock");
        check_services();
        require(std::system("ports=$(ss -Huln) || exit 1; "
            "if printf '%s\\n' \"$ports\" | grep -Eq ':372[0-4][[:space:]]'; then exit 1; fi") == 0,
            "controller UDP ports are in use");
        check_session();
        const int delay = FX_L1_System_Link(6, 6, 7, 190, 0);
        require(delay >= 0, "could not link controller");
        struct Release { ~Release() { FX_L1_System_Unlink(); } } release;
        check_arms();
        std::cout << "LINK_MS " << delay << std::endl;
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        {
            Replay replay("/luna_replay_" + std::to_string(getpid()));
            wrist::Adapter adapter(replay.node(), true, wrist::TerminalApi{&Wrist485Receive},
                                   [&] { return replay.permitted.load() && !interrupted; });
            try {
                play(events, duration, replay);
            } catch (...) {
                replay.disable();
                throw;
            }
            replay.disable();
        }
        rclcpp::shutdown();
        std::cout << "REPLAY_COMPLETE" << std::endl;
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "REPLAY_ERROR " << error.what() << std::endl;
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}
