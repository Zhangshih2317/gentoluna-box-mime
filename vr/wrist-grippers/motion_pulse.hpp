#pragma once
#include "wrist_protocol.hpp"

namespace wrist {
enum class MotionResult { waiting, moving, reached, moved_and_stopped, retry };

struct MotionPulse {
    int target{};
    std::optional<int> origin;
    bool progressed=false;
    unsigned pulses=0, stationary_samples=0;
    Clock::time_point last_start{}, deadline{};

    void begin(int goal, const std::optional<Feedback> &initial) {
        *this=MotionPulse{};
        target=goal;
        if (initial && initial->stationary()) origin=initial->position;
        deadline=Clock::now()+12s;
    }
    void check_time() const {
        require(Clock::now()<deadline,"wrist motion observation timed out");
    }
    void unknown() { stationary_samples=0; }

    template<class MotorType>
    bool start(MotorType &motor) {
        if (!pulses) deadline=Clock::now()+12s;
        check_time();
        require(pulses<3,"wrist remained stationary after three starts");
        ++pulses;
        stationary_samples=0;
        last_start=Clock::now();
        try { motor.command(false); return true; }
        catch (const MissingStartAck &) { return false; }
    }
    MotionResult observe(const Feedback &f, Clock::time_point now) {
        f.check();
        const bool at_target=target==9000 ? (f.position>=8900 && f.position<=9000)
                                         : std::abs(f.position)<=20;
        const int travel=origin ? (f.position-*origin)*(target==0 ? -1 : 1) : 0;
        require(travel>=-20 || at_target,"wrist displaced opposite requested direction");
        const bool moving=f.speed!=0 && !(f.status&4);
        if (travel>20 || (moving && travel>=-20) || at_target) progressed=true;
        if (!f.stationary()) {
            unknown();
            return progressed ? MotionResult::moving : MotionResult::waiting;
        }
        const bool at_origin=origin && std::abs(travel)<=20 && !(f.status&8);
        if (progressed || at_origin) ++stationary_samples;
        else unknown();
        if (at_target) return MotionResult::reached;
        if (progressed && stationary_samples>=2) return MotionResult::moved_and_stopped;
        // Repeat only on positive, fresh evidence of a stationary, unobstructed wrist
        // still at the original position. A missing sample never justifies another start.
        if (!progressed && at_origin &&
            stationary_samples>=2 && now-last_start>=800ms) return MotionResult::retry;
        return MotionResult::waiting;
    }
    template<class MotorType>
    bool retry_if_still_idle(MotorType &motor,int speed,int torque) {
        try {
            motor.verify_prepared_target(target,speed,torque);
            if (observe(motor.feedback(),Clock::now())!=MotionResult::retry) return false;
        } catch (const RegisterTransportError &) {
            unknown();
            return false;
        }
        start(motor);
        return true;
    }
};
}
