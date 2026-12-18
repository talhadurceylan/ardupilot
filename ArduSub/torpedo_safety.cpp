#include "Sub.h"

#if AP_MOTORS_FRAME_TORPEDO_ENABLED

#define TORPEDO_SAFETY_POWER_ON_MS   60000  // thrust locked for this long after power on or a reset
#define TORPEDO_SAFETY_WARNING_MS    10000  // audible warning before the vehicle can be started
#define TORPEDO_SAFETY_FIELD_MS       1000  // time outside the field limits that ends the mission
#define TORPEDO_SAFETY_DEPTH_MS       1000  // time below the depth limit that ends the mission

void TorpedoSafety::update()
{
    const uint32_t now_ms = AP_HAL::millis();

    if (!initialised) {
        initialised = true;
        enabled = sub.g2.torpedo_safety_enable != 0 && sub.is_torpedo_frame();
        if (enabled && hal.util->was_watchdog_reset()) {
            // not a power cycle. Also when disarmed, a finished mission must stay locked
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

    case State::ACTIVE:
        update_active(now_ms);
        break;

    case State::ENDED:
        break;
    }
}

// SAFE and READY
void TorpedoSafety::update_locked(uint32_t now_ms)
{
    if (state == State::READY && sub.motors.armed()) {
        start_position_valid = false;
        start_heading_rad = sub.ahrs.get_yaw_rad();
        inside_field_ms = now_ms;
        above_depth_ms = now_ms;
        speed_estimated = false;
        set_state(State::ACTIVE, Reason::STARTED);
        return;
    }

    // any detection counts here, waiting costs nothing before the mission
    const bool leak = is_positive(sub.g2.torpedo_fs_leak_s) && sub.leak_detector.get_status();
    if (!sub.ap.pre_arm_check || leak) {
        warning = false;
        if (state == State::READY) {
            set_state(State::SAFE, leak ? Reason::LEAK : Reason::CHECKS_FAILED);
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

void TorpedoSafety::update_active(uint32_t now_ms)
{
    if (!sub.motors.armed()) {
        end_mission(Reason::DISARMED);
    } else if (leak_confirmed()) {
        end_mission(Reason::LEAK);
    } else if (sub.control_mode != Mode::Number::GUIDED) {
        end_mission(Reason::MODE_CHANGED);
    } else if (sub.mode_guided.torpedo_target_timeout(state_ms)) {
        // targets from before the start do not count, the companion has the full time to send the first
        end_mission(Reason::COMPANION_LOST);
    } else if (time_limit_reached(now_ms)) {
        end_mission(Reason::TIME_LIMIT);
    } else if (field_limit_exceeded(now_ms)) {
        end_mission(Reason::FIELD_LIMIT);
    } else if (depth_limit_exceeded(now_ms)) {
        end_mission(Reason::DEPTH_LIMIT);
    } else if (speed_lost(now_ms)) {
        end_mission(Reason::SPEED_LOST);
    }
}

bool TorpedoSafety::leak_confirmed() const
{
    const float limit_s = sub.g2.torpedo_fs_leak_s;
    return is_positive(limit_s) && sub.leak_detector.get_detect_duration_ms() >= limit_s * 1000.0f;
}

bool TorpedoSafety::time_limit_reached(uint32_t now_ms) const
{
    const float limit_s = sub.g2.torpedo_fs_time_s;
    return is_positive(limit_s) && now_ms - state_ms >= limit_s * 1000.0f;
}

// true after TORPEDO_SAFETY_FIELD_MS outside the limits. Without a position there is nothing to
// compare, and the mission goes on.
bool TorpedoSafety::field_limit_exceeded(uint32_t now_ms)
{
    Vector2f position_ne_m;
    if (!sub.position_ok() || !sub.ahrs.get_relative_position_NE_origin_float(position_ne_m)) {
        inside_field_ms = now_ms;
        return false;
    }
    if (!start_position_valid) {
        // the first position of the mission
        start_position_valid = true;
        start_position_ne_m = position_ne_m;
    }

    // x ahead of and y to the right of the start
    Vector2f offset_m = position_ne_m - start_position_ne_m;
    offset_m.rotate(-start_heading_rad);

    const float fwd_m = sub.g2.torpedo_fs_fwd_m;
    const float back_m = sub.g2.torpedo_fs_back_m;
    const float side_m = sub.g2.torpedo_fs_side_m;
    const bool outside = (is_positive(fwd_m) && offset_m.x > fwd_m) ||
                         (is_positive(back_m) && offset_m.x < -back_m) ||
                         (is_positive(side_m) && fabsf(offset_m.y) > side_m);
    if (!outside) {
        inside_field_ms = now_ms;
        return false;
    }
    return now_ms - inside_field_ms >= TORPEDO_SAFETY_FIELD_MS;
}

// true after TORPEDO_SAFETY_DEPTH_MS below the limit, measured by the depth sensor so that an EKF
// error can not hide it. An unhealthy sensor is the depth sensor failsafe's job.
bool TorpedoSafety::depth_limit_exceeded(uint32_t now_ms)
{
    const float limit_m = sub.g2.torpedo_fs_depth_m;
    if (!is_positive(limit_m) || !sub.ap.depth_sensor_present || !sub.sensor_health.depth ||
        -sub.barometer.get_altitude() <= limit_m) {
        above_depth_ms = now_ms;
        return false;
    }
    return now_ms - above_depth_ms >= TORPEDO_SAFETY_DEPTH_MS;
}

// true when the EKF has had no measured horizontal velocity for TORP_FS_DVL. Time before the start
// does not count, so the mission can not end the moment it starts.
bool TorpedoSafety::speed_lost(uint32_t now_ms)
{
#if AC_ATTITUDE_CONTROL_SUB_SPEED_SCALING_ENABLED
    const bool estimated = sub.attitude_control.forward_speed_estimated();
    if (estimated != speed_estimated) {
        speed_estimated = estimated;
        const bool measured = now_ms - sub.attitude_control.forward_speed_measured_ms() < 100;
        gcs().send_text(estimated || !measured ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO, "Torpedo: speed %s",
                        estimated ? "lost, estimating" : (measured ? "measured again" : "estimate expired"));
    }
    const float limit_s = sub.g2.torpedo_fs_dvl_s;
    if (!is_positive(limit_s)) {
        return false;
    }
    const uint32_t measured_ms = MAX(sub.attitude_control.forward_speed_measured_ms(), state_ms);
    return now_ms - measured_ms >= limit_s * 1000.0f;
#else
    return false;
#endif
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
                                        "disarmed", "companion lost", "mode changed", "watchdog",
                                        "leak", "time limit", "field limit", "depth limit", "speed lost" };

    state = new_state;
    state_ms = AP_HAL::millis();

    gcs().send_text(MAV_SEVERITY_NOTICE, "Torpedo: %s (%s)", state_names[uint8_t(state)], reason_names[uint8_t(reason)]);

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: TSAF
    // @Description: Torpedo mission safety state changes
    // @Field: TimeUS: Time since system startup
    // @Field: St: State entered, 0:SAFE 1:READY 2:ACTIVE 3:ENDED
    // @Field: Rsn: Reason, 0:boot 1:checks passed 2:checks failed 3:reset 4:started 5:disarmed 6:companion lost 7:mode changed 8:watchdog 9:leak 10:time limit 11:field limit 12:depth limit 13:speed lost
    AP::logger().Write("TSAF", "TimeUS,St,Rsn", "QBB",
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
