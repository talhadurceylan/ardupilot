#pragma once

/// @file    AC_AttitudeControl_Sub.h
/// @brief   ArduSub attitude control library

#include "AC_AttitudeControl.h"
#include <AP_Motors/AP_MotorsMulticopter.h>

// default angle controller PID gains
// (Sub-specific defaults for parent class)
#define AC_ATC_SUB_ANGLE_P             6.0f
#define AC_ATC_SUB_ACCEL_Y_MAX_DEGSS   1100.0f

// default rate controller PID gains
#define AC_ATC_SUB_RATE_RP_P           0.135f
#define AC_ATC_SUB_RATE_RP_I           0.090f
#define AC_ATC_SUB_RATE_RP_D           0.0036f
#define AC_ATC_SUB_RATE_RP_IMAX        0.444f
#define AC_ATC_SUB_RATE_RP_FILT_HZ     30.0f
#define AC_ATC_SUB_RATE_YAW_P          0.180f
#define AC_ATC_SUB_RATE_YAW_I          0.018f
#define AC_ATC_SUB_RATE_YAW_D          0.0f
#define AC_ATC_SUB_RATE_YAW_IMAX       0.222f
#define AC_ATC_SUB_RATE_YAW_FILT_HZ    5.0f

#define MAX_YAW_ERROR                  radians(5)

#ifndef AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED
#define AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED 1
#endif

class AC_AttitudeControl_Sub : public AC_AttitudeControl {
public:
    AC_AttitudeControl_Sub(AP_AHRS_View &ahrs, AP_MotorsMulticopter& motors);

    // empty destructor to suppress compiler warning
    virtual ~AC_AttitudeControl_Sub() {}

    // pid accessors
    AC_PID& get_rate_roll_pid() override { return _pid_rate_roll; }
    AC_PID& get_rate_pitch_pid() override { return _pid_rate_pitch; }
    AC_PID& get_rate_yaw_pid() override { return _pid_rate_yaw; }
    const AC_PID& get_rate_roll_pid() const override { return _pid_rate_roll; }
    const AC_PID& get_rate_pitch_pid() const override { return _pid_rate_pitch; }
    const AC_PID& get_rate_yaw_pid() const override { return _pid_rate_yaw; }

    // Update Alt_Hold angle maximum
    void update_althold_lean_angle_max(float throttle_in) override;

    // Set output throttle
    void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;

    // Calculate body-frame throttle required to produce the given earth-frame throttle input (accounts for vehicle tilt)
	float get_throttle_boosted(float throttle_in);

    // Set desired throttle vs attitude mixing (actual mix is slewed toward this value over 1~2 seconds)
    // Low values favor pilot/autopilot throttle over attitude control; high values prioritize attitude control
    // Has no effect when throttle is above hover throttle
    void set_throttle_mix_min() override { _throttle_rpy_mix_desired = _thr_mix_min; }
    void set_throttle_mix_man() override { _throttle_rpy_mix_desired = _thr_mix_man; }
    void set_throttle_mix_max(float ratio) override { _throttle_rpy_mix_desired = _thr_mix_max; }

    // Returns true if throttle mix is near minimum (i.e., attitude control is deprioritised)
    bool is_throttle_mix_min() const override { return (_throttle_rpy_mix < 1.25f*_thr_mix_min); }

    // run lowest level body-frame rate controller and send outputs to the motors
    void rate_controller_run() override;

    // sanity check parameters.  should be called once before take-off
    void parameter_sanity_check() override;

    // set the PID notch sample rates
    void set_notch_sample_rate(float sample_rate) override;

    // Sets desired roll, pitch, and yaw angles (in centidegrees), with yaw slewing.
    // Slews toward target yaw at a fixed rate (in centidegrees/s) until the error is within 5 degrees.
    // Used to enforce consistent heading changes without large instantaneous yaw errors.
    void input_euler_angle_roll_pitch_slew_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_angle_cd, float slew_yaw_rate_cds);

    // returns true and the forward speed in m/s along the body x axis when the EKF has a horizontal velocity
    // estimate from a measurement, or for ATC_SPD_HOLD seconds after the measurement was lost an estimate
    // from the last measured speed. False in constant position mode after that.
    bool get_forward_speed_ms(float &speed_ms) const;

#if AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED
    // update the forward speed returned by get_forward_speed_ms, call every loop before the mode runs
    void update_forward_speed();

    // true while get_forward_speed_ms returns an estimate instead of a measurement
    bool forward_speed_estimated() const { return _spd_estimated; }

    // system time of the last measured forward speed in ms, 0 if there was none yet
    uint32_t forward_speed_measured_ms() const { return _spd_meas_time_ms; }
#endif

    // user settable parameters
    static const struct AP_Param::GroupInfo var_info[];

protected:

    // Slews the throttle-to-attitude mix ratio (_throttle_rpy_mix) toward the requested value (_throttle_rpy_mix_desired).
    // Increases rapidly and decreases more slowly to ensure stability during transitions.
    void update_throttle_rpy_mix();

    // Returns a throttle value that accounts for the priority of attitude control over throttle.
    // This allows graceful reduction of control authority as thrust approaches its minimum.
    // returns a throttle including compensation for roll/pitch angle
    // throttle value should be 0 ~ 1
    float get_throttle_avg_max(float throttle_in);

#if AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED
    // returns the rate controller output scaler for control surfaces whose effectiveness depends on forward speed
    // low_speed is set true below ATC_SPD_MIN or without a speed estimate, the integrators are then frozen
    float get_speed_scaler(bool &low_speed) const;
#endif

    AP_MotorsMulticopter& _motors_multi;

    // Roll and Pitch rate PIDs share the same defaults:
    const AC_PID::Defaults rp_defaults {
        AC_PID::Defaults{
            .p         = AC_ATC_SUB_RATE_RP_P,
            .i         = AC_ATC_SUB_RATE_RP_I,
            .d         = AC_ATC_SUB_RATE_RP_D,
            .ff        = 0.0f,
            .imax      = AC_ATC_SUB_RATE_RP_IMAX,
            .filt_T_hz = AC_ATC_SUB_RATE_RP_FILT_HZ,
            .filt_E_hz = 0.0,
            .filt_D_hz = AC_ATC_SUB_RATE_RP_FILT_HZ,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };
    AC_PID                _pid_rate_roll { rp_defaults };
    AC_PID                _pid_rate_pitch { rp_defaults };

    AC_PID                _pid_rate_yaw {
        AC_PID::Defaults{
            .p         = AC_ATC_SUB_RATE_YAW_P,
            .i         = AC_ATC_SUB_RATE_YAW_I,
            .d         = AC_ATC_SUB_RATE_YAW_D,
            .ff        = 0.0f,
            .imax      = AC_ATC_SUB_RATE_YAW_IMAX,
            .filt_T_hz = AC_ATC_SUB_RATE_YAW_FILT_HZ,
            .filt_E_hz = 0.0f,
            .filt_D_hz = AC_ATC_SUB_RATE_YAW_FILT_HZ,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };

    AP_Float              _thr_mix_man;     // throttle vs attitude control prioritisation used when using manual throttle (higher values mean we prioritise attitude control over throttle)
    AP_Float              _thr_mix_min;     // throttle vs attitude control prioritisation used when landing (higher values mean we prioritise attitude control over throttle)
    AP_Float              _thr_mix_max;     // throttle vs attitude control prioritisation used during active flight (higher values mean we prioritise attitude control over throttle)
#if AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED
    AP_Float              _spd_ref;         // forward speed the rate gains are tuned at, 0 disables speed scaling
    AP_Float              _spd_exp;         // speed scaling exponent
    AP_Float              _spd_min;         // speed below which the scaler is held and the integrators are frozen
    AP_Float              _spd_hold;        // time the speed is estimated after the measurement is lost, 0 disables

    bool                  _spd_valid;           // _spd_ms holds a measured or estimated speed
    bool                  _spd_estimated;       // _spd_ms is an estimate
    float                 _spd_ms;              // forward speed in m/s
    uint32_t              _spd_meas_time_ms;    // system time of the last measured speed
    // measured speed and forward input sampled once a second, the older sample is the base of the
    // estimate: the EKF resets its velocity in the same update in which it stops reporting a measurement
    struct {
        float speed_ms;
        float forward;
    } _spd_sample[2];
    uint32_t              _spd_sample_ms;       // system time of the newer sample
#endif

    // forward speed from the EKF when its horizontal velocity comes from a measurement
    bool get_measured_forward_speed_ms(float &speed_ms) const;
};
