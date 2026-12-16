#include "torpedo_depth.h"

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>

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

    // @Group: CLMB_
    // @Path: ../libraries/AC_PID/AC_PID.cpp
    AP_SUBGROUPINFO(_pid_climb, "CLMB_", 5, TorpedoDepth, AC_PID),

    // @Param: FWD_CRUISE
    // @DisplayName: Torpedo GUIDED forward thrust
    // @Description: Forward thrust used in GUIDED on the torpedo frame when a depth and heading target arrives and no thrust has been commanded. MAV_CMD_DO_CHANGE_SPEED (throttle) and SET_ATTITUDE_TARGET (thrust) change it while in GUIDED.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("FWD_CRUISE", 6, TorpedoDepth, _fwd_cruise, 0.0f),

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
    _pilot_climb = false;
}

// set a new target depth, keeping the integrator
void TorpedoDepth::set_target_depth_m(float depth_m)
{
    _target_depth_m = MAX(depth_m, _depth_min_m.get());
    _pilot_climb = false;
}

// move the target depth with the climb rate demand and return the target pitch angle in radians
float TorpedoDepth::update(float climb_rate_cmd_ms, float depth_m, float climb_rate_ms, float speed_ms,
                           float pitch_rate_max_rads, float pitch_response_s, float dt)
{
    const float pitch_max = radians(constrain_float(_pitch_max_deg, 5.0f, 45.0f));
    // reduce nose up authority close to the surface so the vehicle does not breach
    const float pitch_up_max = pitch_max * constrain_float(depth_m / (2.0f * MAX(_depth_min_m, 0.1f)), 0.0f, 1.0f);

    const float speed_min = MAX(_speed_min_ms, 0.05f);
    const bool low_speed = speed_ms < speed_min;
    const float speed = MAX(speed_ms, speed_min);
    const float climb_max = speed * sinf(pitch_max);

    float climb_target;
    if (!is_zero(climb_rate_cmd_ms)) {
        // pilot is changing depth: follow the demanded climb rate
        _target_depth_m = depth_m;
        climb_target = constrain_float(climb_rate_cmd_ms, -climb_max, climb_max);
        _pilot_climb = true;
    } else {
        if (_pilot_climb && is_positive(pitch_rate_max_rads)) {
            // stick released: hold the depth where the vehicle can stop. The climb rate can only
            // change as fast as the flight path angle, so the vertical deceleration is limited to
            // speed times the pitch rate limit, after the time the pitch needs to respond.
            const float accel_max = speed * pitch_rate_max_rads;
            _target_depth_m = depth_m - climb_rate_ms * (MAX(pitch_response_s, 0.0f) + fabsf(climb_rate_ms) / (2.0f * accel_max));
        }
        _pilot_climb = false;
        // desired climb rate from the depth error, limited to what the pitch limit allows at this speed
        climb_target = constrain_float(_depth_p * (depth_m - _target_depth_m), -climb_max, climb_max);
    }
    _target_depth_m = MAX(_target_depth_m, _depth_min_m.get());

    // closed loop climb rate correction, the integrator absorbs buoyancy, hull pitching moments
    // and angle of attack. Working in climb rate keeps the loop gain independent of speed.
    const float correction = _pid_climb.update_all(climb_target, climb_rate_ms, dt, _pitch_limited || low_speed);

    float pitch_out = 0.0f;
    if (!low_speed) {
        // flight path angle for the corrected climb rate
        const float pitch = asinf(constrain_float((climb_target + correction) / speed, -1.0f, 1.0f));
        pitch_out = constrain_float(pitch, -pitch_max, pitch_up_max);
        _pitch_limited = !is_equal(pitch, pitch_out);
    }

#if HAL_LOGGING_ENABLED
    _log.update_ms = AP_HAL::millis();
    _log.depth_m = depth_m;
    _log.climb_target_ms = climb_target;
    _log.climb_rate_ms = climb_rate_ms;
    _log.speed_ms = speed_ms;
    _log.pitch_rad = pitch_out;
    _log.flags = 0;
    if (low_speed) {
        _log.flags |= uint8_t(LogFlags::LOW_SPEED);
    }
    if (_pitch_limited) {
        _log.flags |= uint8_t(LogFlags::PITCH_LIMITED);
    }
    if (!is_zero(climb_rate_cmd_ms)) {
        _log.flags |= uint8_t(LogFlags::PILOT_CLIMB);
    }
#endif

    return pitch_out;
}

#if HAL_LOGGING_ENABLED
// @LoggerMessage: TDPT
// @Description: Torpedo frame depth controller
// @Field: TimeUS: Time since system startup
// @Field: TDep: target depth
// @Field: Dep: depth
// @Field: DCRt: desired climb rate
// @Field: CRt: climb rate
// @Field: Spd: forward speed estimate
// @Field: P: climb rate correction, P term
// @Field: I: climb rate correction, I term
// @Field: D: climb rate correction, D term
// @Field: DPit: target pitch
// @Field: Flags: controller state
// @FieldBitmaskEnum: Flags: TorpedoDepth::LogFlags
void TorpedoDepth::Write_Log() const
{
    // only while the controller is running
    if (AP_HAL::millis() - _log.update_ms > 100) {
        return;
    }
    const AP_PIDInfo &pid = _pid_climb.get_pid_info();
    AP::logger().WriteStreaming("TDPT",
                                "TimeUS,TDep,Dep,DCRt,CRt,Spd,P,I,D,DPit,Flags",
                                "smmnnnnnnd-",
                                "F0000000000",
                                "QfffffffffB",
                                AP_HAL::micros64(),
                                _target_depth_m,
                                _log.depth_m,
                                _log.climb_target_ms,
                                _log.climb_rate_ms,
                                _log.speed_ms,
                                pid.P,
                                pid.I,
                                pid.D,
                                degrees(_log.pitch_rad),
                                _log.flags);
}
#endif

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
