#include "../manual_motion.hpp"
#include "fake_drive.hpp"
#include <functional>
#include <iostream>

using namespace wrist;

struct ManualBus {
    std::array<FakeDrive,2> drives;
    std::function<void()> before_start;
    bool retry_idle_reads=false;
    bool lose_second_ack=false, alarm_after_start=false;
    unsigned ignored_starts=0, start_requests=0;
    unsigned exchanges=0;
    Bytes operator()(int side, const Bytes &frame, size_t) {
        ++exchanges;
        const bool start=frame[1]==6 && frame[5]==1;
        if (start) {
            before_start();
            ++start_requests;
            if (ignored_starts) { --ignored_starts; return frame; }
        }
        auto reply=drives[side].exchange(frame);
        if (start && side==1 && lose_second_ack) return {};
        if (start && alarm_after_start) drives[side].alarm=0x1004;
        return reply;
    }
};

template<class F> void rejected(F f) {
    try { f(); } catch(const std::exception &) { return; }
    throw std::logic_error("expected command rejection");
}

int main() {
    ManualBus bus;
    auto run=[&](std::vector<int> sides,int target,int speed=60,int torque=60){
        run_manual(bus,sides,target,speed,torque,[]{});
    };
    for (int bad : {59,101}) {
        rejected([&]{run({0,1},9000,bad,60);});
        rejected([&]{run({0,1},9000,60,bad);});
    }
    assert(!bus.exchanges);
    run({0,1},-1);
    assert(bus.drives[0].params.empty() && bus.drives[1].params.empty());
    run({0},9000);
    assert(bus.drives[0].params==Words({0,9000,60,60,60,60}) && bus.drives[0].position==9000);
    assert(bus.drives[1].starts==0 && bus.drives[0].alarm==drop_alarm_b);
    run({1},0,100,75);
    assert(bus.drives[1].params==Words({0,0,100,75,60,60}));
    run({0,1},0);
    for(auto &d:bus.drives) assert(d.position==0 && d.stops==0);
    bus={};
    bus.drives[1].mismatch=true;
    rejected([&]{run({0,1},9000);});
    assert(bus.drives[0].starts==0 && bus.drives[1].starts==0);
    bus={};
    bus.drives[0].fault=1;
    rejected([&]{run({0},9000);});
    assert(bus.drives[0].starts==0);
    bus={};
    bus.alarm_after_start=true;
    rejected([&]{run({0,1},9000);});
    for(auto &d:bus.drives) assert(d.alarm==0x1004 && d.starts==1 && d.stops==1);
    bus={};
    bus.lose_second_ack=true;
    run({0,1},9000);
    for(auto &d:bus.drives) assert(d.position==9000 && d.starts==1 && d.stops==0);
    for (int target : {0,9000}) {
        const Feedback initial{4200,0,5,0,0};
        MotionPulse p;
        p.begin(target,initial);
        p.pulses=1;
        p.last_start=Clock::now()-1s;
        assert(p.observe(initial,Clock::now())==MotionResult::waiting);
        p.unknown();
        assert(p.observe(initial,Clock::now())==MotionResult::waiting);
        assert(p.observe(initial,Clock::now())==MotionResult::retry);
        assert(p.observe({target==0?3500:6000,18,0,0,0},Clock::now())==MotionResult::moving);
        auto intermediate=initial;
        intermediate.position=target==0?3000:7200;
        p.observe(intermediate,Clock::now());
        assert(p.observe(intermediate,Clock::now())==MotionResult::moved_and_stopped);
    }
    MotionPulse p;
    p.begin(9000,Feedback{0,0,5,0,0});
    assert(p.observe({8900,0,4,0,0},Clock::now())==MotionResult::reached);
    p.begin(9000,Feedback{0,0,5,0,0});
    assert(p.observe({8899,0,4,0,0},Clock::now())!=MotionResult::reached);
    for (int target : {0,9000}) {
        bus={};
        bus.ignored_starts=1;
        run({0},target);
        assert(bus.start_requests==2 && bus.drives[0].starts==1 && bus.drives[0].position==target);
    }
    bus={};
    bus.ignored_starts=20;
    rejected([&]{run({0},9000);});
    assert(bus.start_requests==3 && bus.drives[0].stops==1);
    std::cout<<"PASS manual selection, limits, drop alarm, mixed alarms, readback and lost ACK\n";
}
