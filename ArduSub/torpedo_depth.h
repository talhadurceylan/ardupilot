#pragma once

#include <AP_Motors/AP_Motors_config.h>

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#include <AP_Param/AP_Param.h>
#include <AC_PID/AC_PID.h>

/*
  depth control for a torpedo shaped vehicle that has no vertical thrust and
  changes depth by pitching while moving forward
 */
class TorpedoDepth {
public:
    TorpedoDepth();

    static const struct AP_Param::GroupInfo var_info[];

    // set the target depth to the given depth and clear the integrator
    void reset(float depth_m);

    // move the target depth with the climb rate demand and return the target pitch angle in radians
    // depth_m is positive down, climb rates are positive up, speed_ms is the forward speed
    float update(float climb_rate_cmd_ms, float depth_m, float climb_rate_ms, float speed_ms, float dt);

    float get_target_depth_m() const { return _target_depth_m; }

private:
    AP_Float _depth_p;
    AP_Float _pitch_max_deg;
    AP_Float _depth_min_m;
    AP_Float _speed_min_ms;

    // climb rate error to a climb rate correction in m/s
    AC_PID _pid_climb {
        AC_PID::Defaults{
            .p         = 0.4f,
            .i         = 0.15f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = 0.5f,
            .filt_T_hz = 0.0f,
            .filt_E_hz = 0.0f,
            .filt_D_hz = 5.0f,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };

    float _target_depth_m;
    bool _pitch_limited;
};

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
