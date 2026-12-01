#include "wrist_adapter.hpp"
#include "fake_drive.hpp"
#include <cstdlib>
#include <iostream>
#include <unistd.h>

using namespace wrist;

namespace {
// Only this executable defines the three vendor functions. It never links
// libGentoSDK and cannot acquire a controller connection.
std::mutex sim_mutex;
std::array<FakeDrive,2> drives;
std::array<Bytes,2> replies;
std::array<unsigned,2> staged_readbacks{};
// Simulate a complete status reply that arrives while spacing the next request.
std::optional<Clock::time_point> late_status_due;
std::array<bool,2> empty_next_status{};
bool corrupt_next_mode_read = false;
unsigned mode_replies_corrupted = 0;
unsigned drop_mode_reads = 0;
unsigned drop_motion_status = 0;
unsigned drop_stopped_status_reads = 0;
bool drop_right_stage_ack = false;
bool truncate_left_stage_ack = false;
bool discard_left_stage_write = false;
unsigned left_stage_writes = 0;
unsigned left_model_reads = 0;
bool lose_left_start_ack = false, lose_left_stop_ack = false;
bool drop_next_left_open_ack = false;
bool discard_next_left_open = false;
std::array<unsigned,2> start_requests{};
std::array<unsigned,2> stop_requests{};
bool discard_next_left_stop=false;
unsigned right_stage_ack_drops = 0, right_stage_writes = 0;
bool drop_position = false;
std::array<unsigned,2> missing_positions{};
bool trace_left_stop=false, trace_left_checks=false;
unsigned bad_recovery_modes=0;
Clock::time_point left_stop_time{};
std::vector<Clock::time_point> left_checks;

size_t arm_index(FXTerminalType arm) {
    if (arm == FX_TERMINAL_ARM0) return 0;
    if (arm == FX_TERMINAL_ARM1) return 1;
    throw std::logic_error("unexpected terminal ID");
}

FakeDrive snapshot(size_t arm) {
    std::lock_guard<std::mutex> lock(sim_mutex);
    return drives.at(arm);
}
}

int FX_L1_Terminal_ClearData(FXTerminalType arm) {
    std::lock_guard<std::mutex> lock(sim_mutex);
    auto i = arm_index(arm);
    replies[i].clear();
    if (i==0 && late_status_due && Clock::now()>=*late_status_due)
        late_status_due.reset();
    return 0;
}

int FX_L1_Terminal_SetData(FXTerminalType arm, FXChnType channel, unsigned,
                           unsigned char data[64], unsigned len, unsigned *elapsed) {
    std::lock_guard<std::mutex> lock(sim_mutex);
    assert(channel == FX_CHN_485A && len <= 64);
    *elapsed = 0;
    auto i = arm_index(arm);
    const auto old_params=drives[i].params;
    const auto old_drive=drives[i];
    if (data[1]==6 && data[5]==1) ++start_requests[i];
    if (data[1]==6 && data[5]==3) ++stop_requests[i];
    replies[i] = drives[i].exchange(Bytes(data, data + len));
    if (i==0 && data[1]==6 && data[5]==3 && discard_next_left_stop) {
        drives[i]=old_drive;discard_next_left_stop=false;
    }
    if (i==0 && data[1]==6 && data[5]==1 && drives[i].params.at(1)==0 && drop_next_left_open_ack) {
        replies[i].clear();
        drop_next_left_open_ack=false;
        if (discard_next_left_open) {
            drives[i]=old_drive;
            discard_next_left_open=false;
        }
    }
    if (i==0 && data[1]==6 && data[5]==3 && trace_left_stop) {
        left_stop_time=Clock::now();
        left_checks.clear();
        trace_left_stop=false;
        trace_left_checks=true;
    }
    if (i==0 && trace_left_stop && drives[i].moving && data[1]==3 && data[2]==4 && data[3]==1) {
        replies[i]=with_crc({1,3,6,0,0,0,1,0,0});
    }
    if (i==0 && data[1]==3 && data[2]==1 && data[3]==0 && trace_left_checks) {
        left_checks.push_back(Clock::now());
        if (bad_recovery_modes) {
            --bad_recovery_modes;
            replies[i]=with_crc({1,3,4,0,0,0,0});
        }
    }
    if (drop_position && data[1]==3 && data[2]==4 && data[3]==0x18) {
        replies[i].clear();
        ++missing_positions[i];
    }
    if (i==0 && data[1]==6 && data[2]==1 && data[3]==8) {
        auto &lose_ack = data[5]==1 ? lose_left_start_ack : lose_left_stop_ack;
        if (lose_ack) {
            replies[i].clear();
            lose_ack=false;
        }
    }
    if (i==0 && data[1]==3 && data[2]==0x0b && data[3]==0 && ++left_model_reads==1) {
        require(replies[i].size()==37,"unexpected model response size");
        replies[i].resize(35);
    }
    if (i==0 && data[1]==16) {
        ++left_stage_writes;
        if (truncate_left_stage_ack) {
            replies[i]={0x06,0xe0,0x37};
            truncate_left_stage_ack=false;
            if (discard_left_stage_write) {
                drives[i].params=old_params;
                discard_left_stage_write=false;
            }
        }
    }
    if (i==1 && data[1]==16) {
        ++right_stage_writes;
        if (drop_right_stage_ack) {
            replies[i].clear();
            drop_right_stage_ack=false;
            ++right_stage_ack_drops;
        }
    }
    if (i==0 && data[1]==3 && data[2]==1 && data[3]==0 && drop_mode_reads) {
        --drop_mode_reads;
        replies[i].clear();
    }
    if (i==1 && data[1]==3 && data[2]==4 && data[3]==1) {
        if (drives[i].moving && drop_motion_status) {
            replies[i]=with_crc({1,3,6,0,0,0,1,0,0});
            --drop_motion_status;
        } else if (!drives[i].moving && drives[i].stops && drop_stopped_status_reads) {
            replies[i].clear();
            --drop_stopped_status_reads;
        }
    }
    if (i==0 && corrupt_next_mode_read && data[1]==3 && data[2]==1 && data[3]==0) {
        replies[i].back()^=1;
        corrupt_next_mode_read=false;
        ++mode_replies_corrupted;
    }
    if (empty_next_status[i] && data[1]==3 && data[2]==4 && data[3]==1) {
        replies[i].clear();
        empty_next_status[i]=false;
    }
    if (data[1]==3 && data[2]==1 && data[3]==2) ++staged_readbacks[i];
    return 0;
}

int FX_L1_Terminal_GetData(FXTerminalType arm, unsigned, FXChnType *channel,
                           unsigned char data[64], unsigned *elapsed) {
    std::lock_guard<std::mutex> lock(sim_mutex);
    if (arm==FX_TERMINAL_ARM0 && late_status_due && Clock::now()>=*late_status_due) {
        const auto previous=with_crc({1,3,6,0,21,0,0,0,0});
        std::copy(previous.begin(),previous.end(),data);
        late_status_due.reset();
        *channel=FX_CHN_485A;
        *elapsed=0;
        return static_cast<int>(previous.size());
    }
    auto &reply = replies[arm_index(arm)];
    if (reply.empty()) return FUNC_RET_OPERATION_TIMEOUT;
    *channel = FX_CHN_485A;
    *elapsed = 0;
    // A real terminal can hand back a reply in multiple reads.
    auto n = std::min<size_t>(5, reply.size());
    std::copy_n(reply.begin(), n, data);
    reply.erase(reply.begin(), reply.begin() + n);
    return static_cast<int>(n);
}

namespace {
using Bool = std_msgs::msg::Bool;
using Float = std_msgs::msg::Float32;
using State = std_msgs::msg::Int16MultiArray;
using Status = std_msgs::msg::Int32MultiArray;

class Input {
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Node::SharedPtr source;
    rclcpp::Publisher<Bool>::SharedPtr heartbeat;
    rclcpp::Publisher<State>::SharedPtr state;
    std::array<rclcpp::Publisher<Bool>::SharedPtr,2> enable;
    std::array<rclcpp::Publisher<Float>::SharedPtr,2> trigger;
    std::array<rclcpp::Subscription<Status>::SharedPtr,2> feedback;
public:
    bool connected = true;
    std::array<bool,2> grip{true,true};
    std::array<float,2> value{1,1};
    std::array<int,2> position{-1,-1};

    explicit Input(rclcpp::Node::SharedPtr owner) {
        source = std::make_shared<rclcpp::Node>("test_inputs", owner->get_namespace());
        executor.add_node(owner);
        executor.add_node(source);
        heartbeat = source->create_publisher<Bool>("info/vr_connected", 1);
        state = source->create_publisher<State>("info/robot_state", 1);
        for (int i=0; i<2; ++i) {
            std::string suffix = i ? "R" : "L";
            enable[i] = source->create_publisher<Bool>("control/enable"+suffix, 1);
            trigger[i] = source->create_publisher<Float>("control/gripperValue"+suffix, 1);
            feedback[i] = source->create_subscription<Status>("info/wrist485_"+suffix, 1,
                [this,i](Status::ConstSharedPtr msg) {
                    require(msg->data.size()==5 && msg->data[4]==0x1000,"bad feedback");
                    position[i]=msg->data[0];
                });
        }
    }
    void tick() {
        Bool flag;
        flag.data = connected;
        heartbeat->publish(flag);
        State mode;
        mode.data = {2,2};
        state->publish(mode);
        for (int i=0; i<2; ++i) {
            flag.data = grip[i];
            enable[i]->publish(flag);
            Float msg;
            msg.data = value[i];
            trigger[i]->publish(msg);
        }
        executor.spin_some();
        std::this_thread::sleep_for(10ms);
    }
    void dwell(std::chrono::milliseconds duration) {
        auto end=Clock::now()+duration;
        while (Clock::now()<end) tick();
    }
    template<typename Predicate>
    void until(const char *description, Predicate predicate,std::chrono::seconds timeout=10s) {
        auto end=Clock::now()+timeout;
        while (!predicate() && Clock::now()<end) tick();
        require(predicate(),description);
        std::cout << "PASS " << description << std::endl;
    }
};

void verify() {
    auto owner=std::make_shared<rclcpp::Node>("test_owner","/wrist_test_"+std::to_string(getpid()));
    Input input(owner);
    std::atomic_bool tool_enabled{true};
    Adapter adapter(*owner,true,{},[&]{return tool_enabled.load();});
    input.until("both preflights and ROS feedback", [&]{return input.position[0]==4200 && input.position[1]==4200;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(left_model_reads==2 && drives[0].starts==0 && drives[1].starts==0,
                "short model reply was not recovered with one read-only retry");
    }
    input.dwell(800ms);
    require(snapshot(0).starts==0 && snapshot(1).starts==0,"startup press actuated");
    input.value={0,0};
    input.dwell(600ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_mode_reads=100;
    }
    input.value[0]=1;
    input.until("three missing mode replies before start",[]{
        std::lock_guard<std::mutex> lock(sim_mutex); return drop_mode_reads<=97;
    });
    input.dwell(4900ms);
    require(snapshot(0).starts==0,"held press replayed after missing mode reads");
    input.grip[0]=false;
    input.value[0]=0;
    input.dwell(500ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_mode_reads=0;
    }
    input.grip[0]=true;
    input.dwell(350ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        empty_next_status[0]=true;
    }
    input.until("empty reply on idle ARM0",[]{
        std::lock_guard<std::mutex> lock(sim_mutex); return !empty_next_status[0];
    });
    input.dwell(4900ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        truncate_left_stage_ack=true;
        discard_left_stage_write=true;
        drives[0].params={0,0,60,60,60,60};
    }
    input.value[0]=1;
    input.until("truncated left staging reply injected",[]{
        std::lock_guard<std::mutex> lock(sim_mutex); return !truncate_left_stage_ack;
    });
    input.dwell(4900ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(left_stage_writes==1 && drives[0].starts==0,
                "truncated staging reply repeated the write or moved the drive");
    }
    input.value[0]=0;
    input.dwell(600ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        corrupt_next_mode_read=true;
        truncate_left_stage_ack=true;
    }
    input.value[0]=1;
    input.until("left closes on ARM0", [&]{return input.position[0]==9000;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(mode_replies_corrupted==1 && left_stage_writes==2 && drives[0].starts==1,
                "corrupt preparation read did not recover with one start");
    }
    require(snapshot(1).starts==0,"left press sent to ARM1");
    input.value[0]=0;
    input.until("left release opens ARM0", [&]{return input.position[0]==0;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_right_stage_ack=true;
    }
    input.value[1]=1;
    input.until("right closes on ARM1", [&]{return input.position[1]==9000;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(right_stage_ack_drops==1 && right_stage_writes==1 && drives[1].starts==1,
                "missing staging ACK duplicated a write or start");
    }
    require(snapshot(0).starts==2,"right press changed ARM0");
    input.value[1]=0;
    input.until("right release opens ARM1", [&]{return input.position[1]==0;});

    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[0].hold_motion=true;
    }
    input.value[0]=1;
    input.until("left motion in progress", []{return snapshot(0).moving;});
    auto disconnected=Clock::now();
    input.connected=false;
    input.until("disconnect stops ARM0", []{auto d=snapshot(0);return !d.moving && d.stops==1;});
    std::cout << "simulated disconnect to stop acknowledgement: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-disconnected).count()
              << " ms" << std::endl;
    input.connected=true;
    input.dwell(1400ms);
    require(snapshot(0).starts==3 && snapshot(1).starts==2,"held input retriggered after reconnect");
    input.value[0]=0;
    input.dwell(600ms);
    input.value[1]=1;
    input.until("fresh gesture accepted on reconnect", [&]{
        return snapshot(1).starts==3 && input.position[1]==9000;
    });

    // Release the side grip after parameter readback, before the start write.
    input.value[1]=0;
    input.until("right opened for cancellation test", [&]{
        return snapshot(1).starts==4 && input.position[1]==0;
    });
    unsigned baseline;
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        baseline=staged_readbacks[1];
    }
    input.value[1]=1;
    input.until("right prepared target, trigger pending", [&]{
        std::lock_guard<std::mutex> lock(sim_mutex);
        return staged_readbacks[1]>baseline;
    });
    input.grip[1]=false;
    input.dwell(900ms);
    require(snapshot(1).starts==4,"stale right trigger moved gripper");
    require(snapshot(1).stops==0,"stopped an idle gripper after cancellation");
    input.value[1]=0;
    input.grip[1]=true;
    input.dwell(500ms);
    input.value[1]=1;
    input.until("adapter accepts fresh gesture after cancellation", [&]{return snapshot(1).starts==5;});
    input.until("right reaches closed position before feedback-loss test",[&]{return input.position[1]==9000;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[1].hold_motion=true;
        drop_motion_status=2;
        drop_stopped_status_reads=1;
    }
    input.value[1]=0;
    input.until("lost moving feedback sends stop",[]{return snapshot(1).stops==1;});
    input.value[1]=1;
    input.until("first recovery round missing a post-stop reply",[]{
        std::lock_guard<std::mutex> lock(sim_mutex); return drop_stopped_status_reads==0;
    });
    input.dwell(4500ms);
    require(snapshot(1).starts==6 && snapshot(1).stops==1,"repeated ambiguous motion or stop");
    {
        std::lock_guard<std::mutex> lock(sim_mutex); drives[1].hold_motion=false;
    }
    input.value[1]=0;
    input.dwell(550ms);
    input.value[1]=1;
    input.until("fresh press accepted after verified stop",[]{return snapshot(1).starts==7;});
    tool_enabled=false;
    input.value[1]=0;
    input.dwell(1800ms);
    require(snapshot(1).starts==7,"revoked Tool session triggered a new movement");
    input.grip[1]=false;
    input.dwell(450ms);
    input.grip[1]=true;
    input.dwell(550ms);
    tool_enabled=true;
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[1].hold_motion=true;
        drop_motion_status=2;
    }
    input.value[1]=1;
    input.until("new simulated motion before sustained loss",[]{return snapshot(1).moving;});
    const auto before_sustained_loss=snapshot(1);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_stopped_status_reads=30;
    }
    input.until("stop sent once on sustained loss",[&]{
        return snapshot(1).stops==before_sustained_loss.stops+1;
    });
    input.dwell(17000ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_stopped_status_reads=0;
    }
    input.value[1]=0;
    input.dwell(700ms);

    input.value[1]=1;
    input.dwell(1400ms);
    require(snapshot(1).starts==before_sustained_loss.starts &&
            snapshot(1).stops==before_sustained_loss.stops+1,
            "sustained loss unlocked the wrist or repeated its stop");
    adapter.stop();
}

void verify_missing_start_ack() {
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives={};
        drives[0].hold_motion=true;
        lose_left_start_ack=true;
        lose_left_stop_ack=true;
        trace_left_stop=true;
    }
    auto owner=std::make_shared<rclcpp::Node>("ack_owner","/ack_test_"+std::to_string(getpid()));
    Input input(owner);
    input.value={0,0};
    Adapter adapter(*owner,true);
    input.until("both drives ready for lost start ACK", [&]{return input.position[0]==4200 && input.position[1]==4200;});
    input.dwell(350ms);
    input.value[0]=1;
    input.until("ambiguous start followed by one protective stop",[]{return snapshot(0).stops==1;});
    input.value[1]=1;
    input.until("right closes while left is suspended",[]{return snapshot(1).starts==1;});
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(left_checks.empty(),"first recovery check occurred too early");
    }
    input.dwell(2550ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(left_checks.size()==1 && left_checks.front()-left_stop_time>=1850ms &&
                left_checks.front()-left_stop_time<2600ms,"wrong first check schedule");
        trace_left_checks=false;
    }
    require(snapshot(0).starts==1 && !snapshot(0).moving,"held input repeated an ambiguous start");
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        lose_left_start_ack=true;
        lose_left_stop_ack=true;
        trace_left_stop=true;
        bad_recovery_modes=4;
    }
    input.value[0]=0;
    input.dwell(500ms);
    input.value[0]=1;
    input.until("fresh gesture accepted only after confirmed stop",[]{return snapshot(0).stops==2;});
    input.value[1]=0;
    input.until("peer opens during five-round recovery",[]{return snapshot(1).starts==2;});
    input.until("fifth left check reached",[&]{
        std::lock_guard<std::mutex> lock(sim_mutex); return left_checks.size()==5;
    },17s);
    input.dwell(1000ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        for (unsigned k=0;k<left_checks.size();++k) {
            const auto elapsed=left_checks[k]-left_stop_time;
            require(elapsed>=2s*(k+1)-150ms && elapsed<2s*(k+1)+600ms,"bad recovery round cadence");
        }
        require(drives[0].starts==2 && drives[0].stops==2,"held trigger replayed during recovery");
        trace_left_checks=false;
        lose_left_start_ack=true;
        trace_left_stop=true;
        bad_recovery_modes=5;
    }
    input.value[0]=0;
    input.dwell(600ms);
    input.value[0]=1;
    input.until("fifth healthy round allowed new input",[]{return snapshot(0).stops==3;});
    input.until("five consecutive bad rounds observed",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return left_checks.size()==5;
    },17s);
    input.dwell(800ms);
    input.value={0,1};
    input.until("peer responds while left is suspended",[]{return snapshot(1).starts==3;});
    input.value[0]=1;
    input.dwell(1300ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(left_checks.size()>=5 && drives[0].starts==3 && drives[0].stops==3,
                "fifth failure did not keep the affected wrist suspended");
    }
    input.until("sixth read-only recovery check reached",[]{
        std::lock_guard<std::mutex> lock(sim_mutex); return left_checks.size()>=6;
    },12s);
    input.dwell(600ms);
    require(snapshot(0).starts==3 && snapshot(0).stops==3,
            "held input replayed after recovery beyond five failures");
    input.value[0]=0;
    input.dwell(500ms);
    input.value[0]=1;
    input.until("fresh gesture accepted after sixth check",[]{return snapshot(0).starts==4;});
    adapter.stop();
}
}

void verify_trigger_without_position() {
    auto owner=std::make_shared<rclcpp::Node>("trigger_owner","/trigger_test_"+std::to_string(getpid()));
    Input input(owner);
    input.value={0,0};
    Adapter adapter(*owner,true);
    input.until("initial feedback before removing position telemetry",[&]{
        return input.position[0]==4200 && input.position[1]==4200;
    });
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_position=true;
    }
    input.until("position telemetry absent on both wrists",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);
        return missing_positions[0] && missing_positions[1];
    });
    for (unsigned edge=1; edge<=12; ++edge) {
        const bool close=(edge%2)==1;
        input.value.fill(close ? 1.0f : 0.0f);
        input.until("one command per wrist for this trigger edge",[&]{
            const auto l=snapshot(0),r=snapshot(1);
            const auto expected=close ? 9000 : 0;
            return l.starts==edge && r.starts==edge && l.position==expected && r.position==expected;
        });
    }
    input.dwell(1800ms);
    require(snapshot(0).starts==12 && snapshot(1).starts==12,"held trigger repeated a command");
    require(input.position[0]==4200 && input.position[1]==4200,"position telemetry unexpectedly delivered");
    std::cout<<"PASS six open-close cycles per hand without ordinary position feedback"<<std::endl;
    adapter.stop();
}

void verify_release_reliability() {
    auto owner=std::make_shared<rclcpp::Node>("release_owner","/release_test_"+std::to_string(getpid()));
    Input input(owner); input.value={0,0};
    Adapter adapter(*owner,true);
    input.until("release test preflight",[&]{return input.position[0]==4200 && input.position[1]==4200;});
    input.dwell(350ms);
    auto close_left=[&] {
        input.value[0]=1;
        input.until("left closed before release fault injection",[&]{return input.position[0]==9000;});
        input.dwell(300ms);
    };
    close_left();
    unsigned requests;
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        requests=start_requests[0]; drop_next_left_open_ack=true;
    }
    input.value[0]=0;
    input.until("lost opening ACK verified at open endpoint without a second gesture",[&]{return input.position[0]==0;});
    input.dwell(900ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+1,"already executed opening was sent twice");
    }
    close_left();
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        requests=start_requests[0]; drop_next_left_open_ack=true; discard_next_left_open=true;
    }
    input.value[0]=0;
    input.until("lost opening write retried after verified stationary feedback",[&]{return input.position[0]==0;});
    input.dwell(900ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+2,"opening retry was absent or unbounded");
    }
    close_left();
    {
        std::lock_guard<std::mutex> lock(sim_mutex); empty_next_status[0]=true;
    }
    input.until("single missing live status reply injected",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return !empty_next_status[0];
    });
    input.dwell(900ms);
    input.value[0]=0;
    input.until("release gesture preserved through transient status loss",[&]{return input.position[0]==0;});

    // Reverse a moving close while its stop ACK is lost. Two consistent,
    // fault-free stationary feedback samples must precede the opening.
    {
        std::lock_guard<std::mutex> lock(sim_mutex);drives[0].hold_motion=true;
    }
    input.value[0]=1;
    input.until("close moving before missing stop ACK",[]{return snapshot(0).moving;});
    unsigned stops=snapshot(0).stops;
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[0].hold_motion=false;lose_left_stop_ack=true;
        requests=start_requests[0];
    }
    input.value[0]=0;
    input.until("missing stop ACK confirmed before opening without regrip",[&]{
        std::lock_guard<std::mutex> lock(sim_mutex);
        return start_requests[0]==requests+1 && drives[0].position==0 && !drives[0].moving;
    });
    require(snapshot(0).stops==stops+1,"missing stop ACK caused duplicate stop writes");
    input.dwell(700ms);

    {
        std::lock_guard<std::mutex> lock(sim_mutex);drives[0].hold_motion=true;
    }
    input.value[0]=1;
    input.until("close moving before lost stop write",[]{return snapshot(0).moving;});
    unsigned stop_writes;
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[0].hold_motion=false;lose_left_stop_ack=true;discard_next_left_stop=true;
        requests=start_requests[0];stop_writes=stop_requests[0];
    }
    input.value[0]=0;
    input.until("lost stop write retried only after verified moving feedback",[&]{
        std::lock_guard<std::mutex> lock(sim_mutex);
        return start_requests[0]==requests+1 && drives[0].position==0 && !drives[0].moving;
    });
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(stop_requests[0]==stop_writes+2,"stop retry was absent or unbounded");
    }
    input.dwell(700ms);

    // A moving opening with a missing ACK must never be blindly restarted.
    close_left();
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drives[0].hold_motion=true;drop_next_left_open_ack=true;requests=start_requests[0];
    }
    input.value[0]=0;
    input.until("opening moving despite lost ACK",[]{return snapshot(0).moving;});
    input.dwell(1700ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+1 && drives[0].moving,
                "lost opening ACK restarted or falsely stopped a verified moving drive");
    }
    stops=snapshot(0).stops;
    input.grip[0]=false;
    input.until("side grip release still stops verified opening",[&]{return snapshot(0).stops==stops+1 && !snapshot(0).moving;});
    input.grip[0]=true;
    input.dwell(1200ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+1,"neutral regrip replayed an opening");
        drives[0].hold_motion=false;
    }
    close_left();

    // Cancel during the ACK wait after a lost write. Recovery must not retain
    // an opening across a released enable, even when the drive stayed closed.
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        requests=start_requests[0];drop_next_left_open_ack=true;discard_next_left_open=true;
    }
    input.value[0]=0;
    input.until("opening write loss injected before cancellation",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return !drop_next_left_open_ack;
    });
    input.grip[0]=false;
    input.dwell(2200ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+1 && drives[0].position==9000,
                "released side grip allowed an opening retry");
    }
    input.grip[0]=true;
    input.dwell(900ms);
    require(snapshot(0).position==9000,"regrip neutral sample opened a held object");
    input.value[0]=1;input.dwell(900ms);input.value[0]=0;
    input.until("fresh gesture works after cancelled opening",[&]{return input.position[0]==0;});
    input.dwell(500ms);close_left();
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        requests=start_requests[0];drop_next_left_open_ack=true;discard_next_left_open=true;
    }
    input.value[0]=0;
    input.until("first opening write loss injected",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return !drop_next_left_open_ack;
    });
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_next_left_open_ack=true;discard_next_left_open=true;
    }
    input.until("second opening write loss injected",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return !drop_next_left_open_ack;
    });
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        drop_next_left_open_ack=true;discard_next_left_open=true;
    }
    input.until("third opening write loss injected",[]{
        std::lock_guard<std::mutex> lock(sim_mutex);return !drop_next_left_open_ack;
    });
    input.dwell(4000ms);
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        require(start_requests[0]==requests+3 && drives[0].position==9000,
                "persistent loss repeated an opening or replayed it during recovery");
    }
    adapter.stop();
}

int main(int argc,char **argv) {
    auto env=[](const char *name){
        auto *value=std::getenv(name);
        return std::string(value ? value : "");
    };
    require(env("ROS_DOMAIN_ID")=="93" && env("ROS_LOCALHOST_ONLY")=="1","use isolated test domain");
    rclcpp::init(argc,argv);
    try {
        if (argc==2 && std::string(argv[1])=="--late-reply") {
            SharedTerminal bus;
            Motor<SharedTerminal> motor(bus,0);
            drives[0].position=4200;
            late_status_due=Clock::now()+50ms;
            // Both status and position return three words, with identical RTU headers.
            require(motor.read(0x0418,3)==Words{0,4200,0},
                    "accepted stale status as position after the pacing interval");
        }
        else if (argc==2 && std::string(argv[1])=="--no-position") verify_trigger_without_position();
        else if (argc==2 && std::string(argv[1])=="--recovery") verify_missing_start_ack();
        else if (argc==2 && std::string(argv[1])=="--release-reliability") verify_release_reliability();
        else verify();
    }
    catch (const std::exception &error) {
        std::cerr << "FAIL " << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
