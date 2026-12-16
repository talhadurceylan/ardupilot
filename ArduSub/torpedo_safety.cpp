#include "Sub.h"

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#define TORPEDO_SAFETY_POWER_ON_MS   60000  // thrust locked for this long after power on or a reset
#define TORPEDO_SAFETY_WARNING_MS    10000  // audible warning before the vehicle can be started
#define TORPEDO_SAFETY_COMPANION_MS   3000  // mission ends after this long without a GUIDED target

void TorpedoSafety::update()
{
    const uint32_t now_ms = AP_HAL::millis();

    if (!initialised) {
        initialised = true;
        enabled = sub.g2.torpedo_safety_enable != 0 && sub.is_torpedo_frame();
        if (enabled && hal.util->was_watchdog_armed()) {
            // not a power cycle: the mission must not start again
            set_state(State::ENDED, Reason::WATCHDOG);
        } else if (enabled) {
            set_state(State::SAFE, Reason::BOOT);
        }
    }
    if (!enabled) {
        return;
    }

    switch (state) {
    case State::SAFE:
    case State::READY:
        update_locked(now_ms);
        break;

    case State::ACTIVE: {
        if (!sub.motors.armed()) {
            end_mission(Reason::DISARMED);
            break;
        }
        if (sub.control_mode != Mode::Number::GUIDED) {
            end_mission(Reason::MODE_CHANGED);
            break;
        }
        // targets from before the start do not count, the companion has the full time to send the first
        const uint32_t since_target_ms = now_ms - sub.mode_guided.torpedo_last_target_ms();
        const uint32_t since_start_ms = now_ms - state_ms;
        if (MIN(since_target_ms, since_start_ms) > TORPEDO_SAFETY_COMPANION_MS) {
            end_mission(Reason::COMPANION_LOST);
        }
        break;
    }

    case State::ENDED:
        break;
    }
}

// SAFE and READY
void TorpedoSafety::update_locked(uint32_t now_ms)
{
    if (state == State::READY && sub.motors.armed()) {
        set_state(State::ACTIVE, Reason::STARTED);
        return;
    }

    if (!sub.ap.pre_arm_check) {
        warning = false;
        if (state == State::READY) {
            set_state(State::SAFE, Reason::CHECKS_FAILED);
        }
        return;
    }

    if (state == State::READY || now_ms - wait_start_ms < TORPEDO_SAFETY_POWER_ON_MS) {
        return;
    }

    if (!warning) {
        warning = true;
        warning_start_ms = now_ms;
        last_beep_ms = now_ms - 1000;
        gcs().send_text(MAV_SEVERITY_WARNING, "Torpedo: ready in %u s", unsigned(TORPEDO_SAFETY_WARNING_MS / 1000));
    }
    if (now_ms - warning_start_ms >= TORPEDO_SAFETY_WARNING_MS) {
        warning = false;
        set_state(State::READY, Reason::CHECKS_PASSED);
        return;
    }
    if (now_ms - last_beep_ms >= 1000) {
        last_beep_ms = now_ms;
        AP_Notify::play_tune("MFT200L8A");
    }
}

void TorpedoSafety::end_mission(Reason reason)
{
    // lock first so that nothing can arm in between
    set_state(State::ENDED, reason);
    if (sub.motors.armed()) {
        sub.arming.disarm(AP_Arming::Method::TERMINATION, false);
    }
}

void TorpedoSafety::set_state(State new_state, Reason reason)
{
    static const char *state_names[] { "SAFE", "READY", "ACTIVE", "ENDED" };
    static const char *reason_names[] { "boot", "checks passed", "checks failed", "reset", "started",
                                        "disarmed", "companion lost", "mode changed", "watchdog" };

    state = new_state;
    state_ms = AP_HAL::millis();

    gcs().send_text(MAV_SEVERITY_NOTICE, "Torpedo: %s (%s)", state_names[uint8_t(state)], reason_names[uint8_t(reason)]);

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: TSAF
    // @Description: Torpedo mission safety state changes
    // @Field: TimeUS: Time since system startup
    // @Field: St: State entered, 0:SAFE 1:READY 2:ACTIVE 3:ENDED
    // @Field: Rsn: Reason, 0:boot 1:checks passed 2:checks failed 3:reset 4:started 5:disarmed 6:companion lost 7:mode changed 8:watchdog
    AP::logger().WriteCritical("TSAF", "TimeUS,St,Rsn", "QBB",
                               AP_HAL::micros64(),
                               uint8_t(state),
                               uint8_t(reason));
#endif
}

bool TorpedoSafety::start_allowed() const
{
    if (!enabled) {
        return true;
    }
    if (state != State::READY) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Torpedo: start refused, %s",
                        state == State::SAFE ? "not ready" : "power cycle needed");
        return false;
    }
    if (sub.control_mode != Mode::Number::GUIDED) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Torpedo: start refused, not in GUIDED");
        return false;
    }
    return true;
}

bool TorpedoSafety::reset()
{
    if (!enabled || sub.motors.armed() || (state != State::SAFE && state != State::READY)) {
        return false;
    }
    warning = false;
    wait_start_ms = AP_HAL::millis();
    if (sub.control_mode == Mode::Number::GUIDED) {
        // forget the targets, the controllers are already held relaxed while disarmed
        sub.mode_guided.torpedo_control_start();
    }
    set_state(State::SAFE, Reason::RESET);
    return true;
}

// during the mission only the companion computer controls the vehicle. This keeps stray commands
// out, it is no protection against a sender that pretends to be the companion.
bool TorpedoSafety::accept_message(const mavlink_message_t &msg) const
{
    if (!enabled || state != State::ACTIVE) {
        return true;
    }
    if (msg.sysid == gcs().sysid_this_mav() && msg.compid == MAV_COMP_ID_ONBOARD_COMPUTER) {
        return true;
    }

    // from others only sensor data and messages that do not change anything
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
    case MAVLINK_MSG_ID_COMMAND_ACK:
    case MAVLINK_MSG_ID_TIMESYNC:
    case MAVLINK_MSG_ID_STATUSTEXT:
    case MAVLINK_MSG_ID_SYS_STATUS:     // remote leak sensor
    case MAVLINK_MSG_ID_RADIO:
    case MAVLINK_MSG_ID_RADIO_STATUS:
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
    case MAVLINK_MSG_ID_VISION_POSITION_DELTA:
    case MAVLINK_MSG_ID_VISION_SPEED_ESTIMATE:
    case MAVLINK_MSG_ID_ODOMETRY:
    case MAVLINK_MSG_ID_DISTANCE_SENSOR:
        return true;
    }
    return false;
}

#endif  // AP_MOTORS_FRAME_TORPEDO_ENABLED
