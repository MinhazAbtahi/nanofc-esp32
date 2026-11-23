// Calibration helpers: move gyro bias between the estimator and the parameter
// registry (persisted via CAL_GYR_* / CAL_ACC_*).
#pragma once

#include "../estimation/attitude.h"
#include "params.h"

namespace fc {

class Calibration {
public:
    // Apply persisted biases to the estimator (call at boot).
    static void loadInto(AttitudeEstimator& est) {
        Params& p = Params::instance();
        est.setBias(Vec3{p.f32("CAL_GYR_X"), p.f32("CAL_GYR_Y"), p.f32("CAL_GYR_Z")});
    }

    // Store the estimator's current bias + accel bias into params (persisted).
    static void saveFrom(const AttitudeEstimator& est, const Vec3& accBiasG = Vec3{}) {
        Params& p = Params::instance();
        Vec3 b = est.bias();
        p.setF32("CAL_GYR_X", b.x);
        p.setF32("CAL_GYR_Y", b.y);
        p.setF32("CAL_GYR_Z", b.z);
        p.setF32("CAL_ACC_X", accBiasG.x);
        p.setF32("CAL_ACC_Y", accBiasG.y);
        p.setF32("CAL_ACC_Z", accBiasG.z);
        p.save();
    }
};

}  // namespace fc
