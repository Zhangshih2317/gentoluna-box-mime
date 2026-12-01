#pragma once

#include "motion_pulse.hpp"
#include <iostream>

namespace wrist {
inline void show_feedback(int side, const Feedback &f) {
    std::cout << "ARM" << side << "/485A position=" << f.position << " speed=" << f.speed
              << " status=0x" << std::hex << f.status << " fault_A=0x" << f.fault
              << " alarm_B=0x" << f.alarm << std::dec << std::endl;
}

template<class Transport, class Check>
void run_manual(Transport &bus, const std::vector<int> &sides, int target,
                int speed, int torque, Check check, bool session_inspected=false) {
    // -1 is the read-only command. The launcher accepts open, close or status.
    require(target == -1 || target == 0 || target == 9000, "invalid target");
    require(speed >= minimum_motion_percent && speed <= 100, "speed must be 60..100 percent");
    require(torque >= minimum_motion_percent && torque <= 100, "torque must be 60..100 percent");
    std::array<Motor<Transport>,2> motors{{{bus,0},{bus,1}}};
    std::array<bool,2> pending{};
    std::array<MotionPulse,2> pulse{};
    int side = -1;
    // Before the first start only. Never repeat an actuating write in this loop.
    auto read_until_ready=[&](auto read) {
        const auto end=Clock::now()+12s;
        for (;;) {
            check();
            try { return read(); }
            catch (const RegisterTransportError &) {
                if (Clock::now()>=end) throw;
            }
        }
    };
    try {
        bus.retry_idle_reads=true;
        for (int i : sides) {
            side=i;
            check();
            auto &motor=motors.at(i);
            if (!session_inspected) read_until_ready([&]{motor.inspect();});
            auto f=read_until_ready([&]{return motor.feedback();});
            show_feedback(i,f);
            f.check();
            require(f.stationary(),"drive moved during preflight");
        }
        if (target == -1) return;
        for (int i : sides) {
            side=i;
            check();
            pulse[i].begin(target,motors[i].prepare(target,speed,torque,true,check));
        }
        bus.retry_idle_reads=false;
        bus.before_start=check;
        for (int i : sides) {
            side=i;
            check();
            pending[i]=true; // A missing ACK does not prove that the write failed.
            if (!pulse[i].start(motors[i]))
                std::cout<<"ARM"<<i<<" start ACK missing; observing motion"<<std::endl;
        }
        while (std::any_of(pending.begin(),pending.end(),[](bool v){return v;})) {
            for (int i : sides) {
                if (!pending[i]) continue;
                side=i;
                check();
                pulse[i].check_time();
                std::optional<Feedback> sample;
                uint16_t status{};
                try { sample=motors[i].observe(status); }
                catch (const RegisterTransportError &) { /* Recheck until the command deadline. */ }
                if (!sample) { pulse[i].unknown(); continue; }
                const auto &f=*sample;
                const bool previously_confirmed=pulse[i].progressed;
                const auto result=pulse[i].observe(f,Clock::now());
                if (result==MotionResult::moving && !previously_confirmed)
                    std::cout<<"ARM"<<i<<" execution confirmed at "<<f.position<<" speed="<<f.speed<<std::endl;
                if (result==MotionResult::retry) {
                    check();
                    if (pulse[i].retry_if_still_idle(motors[i],speed,torque))
                        std::cout<<"ARM"<<i<<" stationary at origin; start pulse "<<pulse[i].pulses<<std::endl;
                } else if (result==MotionResult::reached || result==MotionResult::moved_and_stopped) {
                    pending[i]=false;
                    std::cout<<"ARM"<<i<<(result==MotionResult::reached ? " reached target" :
                        " moved and stopped before endpoint")<<std::endl;
                    show_feedback(i,f);
                }
            }
        }
    } catch (const std::exception &error) {
        std::cerr << "ARM" << side << "/485A: " << error.what() << std::endl;
        bus.retry_idle_reads=false;
        // Issue both stops before waiting for either drive's feedback.
        for (int i : sides) if (pending[i]) {
            try { motors[i].command(true); }
            catch (const std::exception &e) {
                std::cerr << "ARM" << i << " stop acknowledgement missing: " << e.what() << std::endl;
            }
        }
        for (int i : sides) if (pending[i]) {
            try {
                auto end=Clock::now()+2s;
                do {
                    const auto f=motors[i].feedback();
                    if (f.stationary()) { pending[i]=false; break; }
                } while (Clock::now()<end);
            } catch (const std::exception &e) {
                std::cerr << "ARM" << i << " stop feedback: " << e.what() << std::endl;
            }
            std::cerr << "ARM" << i << (pending[i] ? " STOP UNCONFIRMED" : " stationary confirmed") << std::endl;
        }
        throw;
    }
}
}
