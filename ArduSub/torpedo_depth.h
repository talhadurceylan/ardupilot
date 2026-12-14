#pragma once

#include <AP_Motors/AP_Motors_config.h>

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AC_PID/AC_PID.h>
#include <AP_Logger/AP_Logger_config.h>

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

    // set a new target depth, keeping the integrator
    void set_target_depth_m(float depth_m);

    // move the target depth with the climb rate demand and return the target pitch angle in radians
    // depth_m is positive down, climb rates are positive up, speed_ms is the forward speed
    // pitch_rate_max_rads is the attitude controller's pitch rate limit, 0 if unlimited, and
    // pitch_response_s the time it takes to reach that rate, both used for the stopping point
    float update(float climb_rate_cmd_ms, float depth_m, float climb_rate_ms, float speed_ms,
                 float pitch_rate_max_rads, float pitch_response_s, float dt);

    float get_target_depth_m() const { return _target_depth_m; }

    // default forward thrust in GUIDED, 0 to 1
    float get_fwd_cruise() const { return constrain_float(_fwd_cruise, 0.0f, 1.0f); }

#if HAL_LOGGING_ENABLED
    // bits of the TDPT Flags field
    enum class LogFlags : uint8_t {
        LOW_SPEED     = (1U << 0),  // below the minimum speed, pitch level and integrator frozen
        PITCH_LIMITED = (1U << 1),  // target pitch at the limit, integrator frozen
        PILOT_CLIMB   = (1U << 2),  // pilot is commanding a climb rate
    };

    // write a TDPT log message if the controller has run recently
    void Write_Log() const;
#endif

private:
    AP_Float _depth_p;
    AP_Float _pitch_max_deg;
    AP_Float _depth_min_m;
    AP_Float _speed_min_ms;
    AP_Float _fwd_cruise;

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
    bool _pilot_climb;

#if HAL_LOGGING_ENABLED
    // values from the last update for logging
    struct {
        uint32_t update_ms;
        float depth_m;
        float climb_target_ms;
        float climb_rate_ms;
        float speed_ms;
        float pitch_rad;
        uint8_t flags;
    } _log;
#endif
};

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
