#include "torpedo_depth.h"

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#include <AP_Math/AP_Math.h>

const AP_Param::GroupInfo TorpedoDepth::var_info[] = {
    // @Param: DPT_P
    // @DisplayName: Torpedo depth P gain
    // @Description: Converts the depth error to a desired climb rate on the torpedo frame
    // @Units: Hz
    // @Range: 0.05 2
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("DPT_P", 1, TorpedoDepth, _depth_p, 0.5f),

    // @Param: PIT_MAX
    // @DisplayName: Torpedo depth control maximum pitch
    // @Description: Maximum pitch angle used to change depth on the torpedo frame, nose up and nose down
    // @Units: deg
    // @Range: 5 45
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("PIT_MAX", 2, TorpedoDepth, _pitch_max_deg, 20.0f),

    // @Param: DPT_MIN
    // @DisplayName: Torpedo minimum target depth
    // @Description: The target depth is kept at least this deep. Nose up pitch is reduced linearly to zero between twice this depth and the surface.
    // @Units: m
    // @Range: 0.2 5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("DPT_MIN", 3, TorpedoDepth, _depth_min_m, 0.5f),

    // @Param: SPD_MIN
    // @DisplayName: Torpedo depth control minimum speed
    // @Description: Below this forward speed the fins cannot change depth, the target pitch is level and the climb rate integrator is frozen
    // @Units: m/s
    // @Range: 0.05 5
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("SPD_MIN", 4, TorpedoDepth, _speed_min_ms, 0.5f),

    // @Param: CLMB_
    // @Path: ../libraries/AC_PID/AC_PID.cpp
    AP_SUBGROUPINFO(_pid_climb, "CLMB_", 5, TorpedoDepth, AC_PID),

    AP_GROUPEND
};

TorpedoDepth::TorpedoDepth()
{
    AP_Param::setup_object_defaults(this, var_info);
}

// set the target depth to the given depth and clear the integrator
void TorpedoDepth::reset(float depth_m)
{
    _target_depth_m = MAX(depth_m, _depth_min_m.get());
    _pid_climb.reset_I();
    _pid_climb.reset_filter();
    _pitch_limited = false;
}

// move the target depth with the climb rate demand and return the target pitch angle in radians
float TorpedoDepth::update(float climb_rate_cmd_ms, float depth_m, float climb_rate_ms, float speed_ms, float dt)
{
    const float pitch_max = radians(constrain_float(_pitch_max_deg, 5.0f, 45.0f));
    // reduce nose up authority close to the surface so the vehicle does not breach
    const float pitch_up_max = pitch_max * constrain_float(depth_m / (2.0f * _depth_min_m), 0.0f, 1.0f);

    const bool low_speed = speed_ms < _speed_min_ms;
    const float speed = MAX(speed_ms, _speed_min_ms.get());
    const float climb_max = speed * sinf(pitch_max);

    float climb_target;
    if (!is_zero(climb_rate_cmd_ms)) {
        // pilot is changing depth: follow the demanded climb rate and hold wherever the stick is released
        _target_depth_m = depth_m;
        climb_target = constrain_float(climb_rate_cmd_ms, -climb_max, climb_max);
    } else {
        // desired climb rate from the depth error, limited to what the pitch limit allows at this speed
        climb_target = constrain_float(_depth_p * (depth_m - _target_depth_m), -climb_max, climb_max);
    }
    _target_depth_m = MAX(_target_depth_m, _depth_min_m.get());

    // closed loop climb rate correction, the integrator absorbs buoyancy, hull pitching moments
    // and angle of attack. Working in climb rate keeps the loop gain independent of speed.
    const float correction = _pid_climb.update_all(climb_target, climb_rate_ms, dt, _pitch_limited || low_speed);
    if (low_speed) {
        return 0.0f;
    }

    // flight path angle for the corrected climb rate
    const float pitch = asinf(constrain_float((climb_target + correction) / speed, -1.0f, 1.0f));
    const float pitch_out = constrain_float(pitch, -pitch_max, pitch_up_max);
    _pitch_limited = !is_equal(pitch, pitch_out);
    return pitch_out;
}

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
