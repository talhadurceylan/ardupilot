#pragma once

#include <AP_Motors/AP_Motors_config.h>

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_Logger/AP_Logger_config.h>

/*
  safety states of an autonomous torpedo mission. The thrust lock is the disarmed state: arming is
  only possible in READY and starts the mission, and once the mission has ended the vehicle can not
  be armed again until it is power cycled.
 */
class TorpedoSafety {
public:
    enum class State : uint8_t {
        SAFE   = 0,  // locked, waiting for the power-on delay, the arming checks and the warning
        READY  = 1,  // locked, waiting for the start (arm) command
        ACTIVE = 2,  // mission running, armed
        ENDED  = 3,  // locked until the next power cycle
    };

    // why the state was entered
    enum class Reason : uint8_t {
        BOOT           = 0,
        CHECKS_PASSED  = 1,
        CHECKS_FAILED  = 2,
        RESET          = 3,
        STARTED        = 4,
        DISARMED       = 5,  // disarm command or a failsafe that disarms, see the ARM message
        COMPANION_LOST = 6,
        MODE_CHANGED   = 7,
        WATCHDOG       = 8,
        LEAK           = 9,
        TIME_LIMIT     = 10,
        FIELD_LIMIT    = 11,
        DEPTH_LIMIT    = 12,
        SPEED_LOST     = 13,  // no measured horizontal velocity (DVL)
    };

    // run the state machine, called at 50Hz
    void update();

    // return true if the mission can be started, otherwise tell the user why not
    bool start_allowed() const;

    // go back to the start of SAFE, only possible before the mission
    bool reset();

    // return false if the message has to be refused in the current state
    bool accept_message(const mavlink_message_t &msg) const;

    // a reboot would release the lock of a finished mission
    bool reboot_allowed() const { return !enabled || (state != State::ACTIVE && state != State::ENDED); }

    bool is_enabled() const { return enabled; }
    State get_state() const { return state; }

private:
    void set_state(State new_state, Reason reason);
    void end_mission(Reason reason);
    void update_locked(uint32_t now_ms);
    void update_active(uint32_t now_ms);
    bool leak_confirmed() const;
    bool time_limit_reached(uint32_t now_ms) const;
    bool field_limit_exceeded(uint32_t now_ms);
    bool depth_limit_exceeded(uint32_t now_ms);
    bool speed_lost(uint32_t now_ms);

    bool initialised;
    bool enabled;           // TORP_SAFETY at boot
    State state;
    uint32_t wait_start_ms; // start of the power-on delay, 0 at boot
    uint32_t state_ms;      // time the state was entered
    bool warning;           // audible warning is running
    uint32_t warning_start_ms;
    uint32_t last_beep_ms;

    // field limits
    bool start_position_valid;
    Vector2f start_position_ne_m;
    float start_heading_rad;
    uint32_t inside_field_ms;   // last time the vehicle was inside the limits or had no position
    uint32_t above_depth_ms;    // last time the vehicle was above the depth limit or had no depth
    bool speed_estimated;       // the speed estimate is in use, for the messages
};

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
