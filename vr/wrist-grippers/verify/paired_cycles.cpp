#include "motion_pulse.hpp"
#include "wrist_adapter.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <iostream>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>

namespace {
using namespace wrist;
using namespace std::chrono_literals;

volatile std::sig_atomic_t interrupted = 0;

void request_stop(int) {
    interrupted = 1;
}

void check_session() {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    require(!interrupted && poll(&input, 1, 0) == 0, "operator or SSH session interrupted");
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

template<class Task>
void on_both(Task task) {
    auto left = std::async(std::launch::async, [&] { task(0); });
    auto right = std::async(std::launch::async, [&] { task(1); });
    left.get();
    right.get();
}

bool at_target(const Feedback &feedback, int target) {
    return feedback.stationary() && feedback.fault == 0 && feedback.alarm == 0 &&
        (target == 0 ? std::abs(feedback.position) <= 20
                     : feedback.position >= 8900 && feedback.position <= 9000);
}

long long epoch_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

void report(const char *event, int side, const Feedback &feedback) {
    std::cout << event << ' ' << side << ' ' << feedback.position << ' '
              << feedback.speed << ' ' << feedback.status << ' '
              << feedback.fault << ' ' << feedback.alarm << std::endl;
}

void operate(std::array<SharedTerminal, 2> &buses,
             std::array<Motor<SharedTerminal>, 2> &motors, int round, int target) {
    std::array<MotionPulse, 2> pulses;
    std::array<Feedback, 2> endpoint{};
    std::array<bool, 2> pending{}, acknowledged{};
    std::atomic_bool cancelled{false};
    const auto check = [&] {
        check_session();
        require(!cancelled, "the other wrist stopped the paired operation");
    };
    const auto run = [&](auto operation) {
        on_both([&](int side) {
            try {
                operation(side);
            } catch (...) {
                cancelled = true;
                throw;
            }
        });
    };
    std::cout << "PHASE " << round << ' ' << target << ' ' << epoch_ns() << std::endl;
    run([&](int side) {
        buses[side].retry_idle_reads = true;
        pulses[side].begin(target, motors[side].prepare(target, 60, 60, true, check));
        buses[side].retry_idle_reads = false;
        buses[side].before_start = check;
    });

    try {
        // Both targets have been read back before dispatching either start.
        run([&](int side) {
            check();
            pending[side] = true;
            acknowledged[side] = pulses[side].start(motors[side]);
        });
        run([&](int side) {
            auto &pulse = pulses[side];
            auto &motor = motors[side];
            for (;;) {
                check();
                pulse.check_time();
                uint16_t status{};
                std::optional<Feedback> sample;
                try {
                    sample = motor.observe(status);
                } catch (const RegisterTransportError &) {
                    // Require a fresh, healthy sample before retrying a start.
                }
                if (!sample) {
                    pulse.unknown();
                    continue;
                }
                auto result = pulse.observe(*sample, Clock::now());
                if (result == MotionResult::reached) {
                    require(at_target(*sample, target), "paired endpoint was not verified");
                    endpoint[side] = *sample;
                    pending[side] = false;
                    break;
                }
                require(result != MotionResult::moved_and_stopped, "gripper stopped before its endpoint");
                if (result == MotionResult::retry) {
                    check();
                    pulse.retry_if_still_idle(motor, 60, 60);
                }
            }
        });
    } catch (...) {
        for (int side = 0; side < 2; ++side) {
            if (!pending[side]) continue;
            try {
                motors[side].command(true);
            } catch (const std::exception &e) {
                std::cerr << "STOP ACK " << side << ' ' << e.what() << std::endl;
            }
        }
        for (int side = 0; side < 2; ++side) {
            if (!pending[side]) continue;
            const auto limit = Clock::now() + 3s;
            bool stationary = false;
            do {
                try {
                    auto feedback = motors[side].feedback();
                    if (feedback.stationary()) {
                        report("STOPPED", side, feedback);
                        stationary = true;
                        break;
                    }
                } catch (const std::exception &) {
                    // Retry only the stationary readback.
                }
            } while (Clock::now() < limit);
            if (!stationary) std::cerr << "STOP UNCONFIRMED " << side << std::endl;
        }
        throw;
    }

    for (int side = 0; side < 2; ++side) {
        std::cout << "START " << round << ' ' << target << ' ' << side << ' '
                  << acknowledged[side] << ' ' << pulses[side].pulses << std::endl;
        report("REACHED", side, endpoint[side]);
    }
    std::cout << "DONE " << round << ' ' << target << ' ' << epoch_ns() << std::endl;
}
}

int main(int argc, char **argv) {
    try {
        const char *usage = "usage: paired_cycles --released-wrists (moves both grippers)";
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << usage << std::endl;
            return 0;
        }
        require(argc == 2 && std::string(argv[1]) == "--released-wrists", usage);
        Lock controller("/tmp/gento_sdk_6_6_7_190.lock");
        Lock grippers("/tmp/luna-gripper-sdk.lock");
        require(std::system(
            "for unit in apex-robot apex-teleop apex-tool gento-unified-control-8760; do "
            "test \"$(systemctl show \"$unit\" -p ActiveState --value)\" = inactive || exit 1; done; "
            "ports=$(ss -Huln) || exit 1; "
            "if printf '%s\\n' \"$ports\" | grep -Eq ':372[0-4][[:space:]]'; then exit 1; fi") == 0,
            "controller already has an owner");
        for (auto signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, request_stop);
        check_session();
        const int delay = FX_L1_System_Link(6, 6, 7, 190, 0);
        require(delay >= 0, "could not link controller");
        struct Disconnect { ~Disconnect() { FX_L1_System_Unlink(); } } disconnect;
        std::cout << "LINK_MS " << delay << std::endl;
        std::mutex sdk_mutex;
        std::array<SharedTerminal, 2> buses;
        for (auto &bus : buses) {
            bus.sdk_mutex = &sdk_mutex;
            bus.retry_idle_reads = true;
            bus.retry_live_reads = true;
        }
        std::array<Motor<SharedTerminal>, 2> motors{{{buses[0], 0}, {buses[1], 1}}};
        std::array<Feedback, 2> initial{};
        on_both([&](int side) {
            motors[side].inspect();
            initial[side] = motors[side].feedback();
            require(at_target(initial[side], 0), "both grippers must start fully open");
        });
        for (int side = 0; side < 2; ++side) report("INITIAL", side, initial[side]);
        for (int round = 1; round <= 5; ++round) {
            for (int target : {9000, 0}) operate(buses, motors, round, target);
        }
        for (int side = 0; side < 2; ++side) {
            buses[side].retry_idle_reads = true;
            const auto final = motors[side].feedback();
            report("FINAL", side, final);
            require(at_target(final, 0), "final open position not verified");
        }
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
