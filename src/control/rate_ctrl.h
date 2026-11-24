// Rate controller: three independent PIDs (roll, pitch, yaw) on body rates.
// Gains default to the stock values; runtime-tunable via parameters.
#pragma once

#include "pid.h"
#include "../estimation/quaternion.h"

namespace fc {

class RateCtrl {
public:
    struct Gains {  // one set for roll+pitch, one for yaw [compat]
        float rpP = 0.05f, rpI = 0.2f, rpD = 0.001f;
        float rpWindup = 0.3f, rpDAlpha = 0.2f;
        float yP = 0.3f, yI = 0, yD = 0;
        float yWindup = 0.3f, yDAlpha = 0.2f;
    };

    void configure(const Gains& g) {
        Pid::Config c;
        c.p = g.rpP; c.i = g.rpI; c.d = g.rpD;
        c.windup = g.rpWindup; c.dAlpha = g.rpDAlpha;
        c.outLimit = 1.0f;  // torque is normalized
        pid_[0].configure(c);
        pid_[1].configure(c);
        c.p = g.yP; c.i = g.yI; c.d = g.yD;
        c.windup = g.yWindup; c.dAlpha = g.yDAlpha;
        pid_[2].configure(c);
    }

    // targets and measured rates in rad/s (body). Returns torque [-1, 1].
    Vec3 step(const Vec3& ratesTarget, const Vec3& rates, float dt) {
        return Vec3{pid_[0].step(ratesTarget.x, rates.x, dt),
                    pid_[1].step(ratesTarget.y, rates.y, dt),
                    pid_[2].step(ratesTarget.z, rates.z, dt)};
    }

    void reset() { for (auto& p : pid_) p.reset(); }
    void resetAxis(int a) { if (a >= 0 && a < 3) pid_[a].reset(); }

    // Gate all three integrators (see Pid::setIntegratorActive). The app
    // enables them only while armed with thrust >= I_THR_MIN.
    void setIntegratorActive(bool on) { for (auto& p : pid_) p.setIntegratorActive(on); }
    const Pid& pid(int axis) const { return pid_[axis]; }

private:
    Pid pid_[3];
};

}  // namespace fc
