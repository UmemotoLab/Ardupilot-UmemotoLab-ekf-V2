#include "Copter.h"

#if MODE_LOITER_ENABLED

/*
 * Init and run calls for loiter flight mode
 */

// loiter_init - initialise loiter controller
bool ModeLoiter::init(bool ignore_checks)
{
    float target_roll_rad, target_pitch_rad;
    // convert pilot input to lean angles
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

    // process pilot's roll and pitch input
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    loiter_nav->init_target();

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // invalidate explicit NED yaw hold; re-seeded from base target on first Flying tick
    _loiter_held_yaw_valid = false;

#if AC_PRECLAND_ENABLED
    _precision_loiter_active = false;
#endif

    return true;
}

#if AC_PRECLAND_ENABLED
bool ModeLoiter::do_precision_loiter()
{
    if (!_precision_loiter_enabled) {
        return false;
    }
    if (copter.ap.land_complete_maybe) {
        return false;        // don't move on the ground
    }
    // if the pilot *really* wants to move the vehicle, let them....
    if (loiter_nav->get_pilot_desired_acceleration_NE_mss().length() > 0.5) {
        return false;
    }
    if (!copter.precland.target_acquired()) {
        return false; // we don't have a good vector
    }
    return true;
}

void ModeLoiter::precision_loiter_xy()
{
    loiter_nav->clear_pilot_desired_acceleration();
    Vector2p target_pos_ne_m;
    Vector2f target_vel_ne_ms;
    if (!copter.precland.get_target_position_m(target_pos_ne_m)) {
        target_pos_ne_m = pos_control->get_pos_estimate_NED_m().xy();
    }
    // get the velocity of the target
    copter.precland.get_target_velocity_ms(pos_control->get_vel_estimate_NED_ms().xy(), target_vel_ne_ms);

    Vector2f zero;
    // target vel will remain zero if landing target is stationary
    pos_control->input_pos_vel_accel_NE_m(target_pos_ne_m, target_vel_ne_ms, zero);
    // run pos controller
    pos_control->NE_update_controller();
}
#endif

// loiter_run - runs the loiter controller
// should be called at 100hz or more
void ModeLoiter::run()
{
    float target_roll_rad, target_pitch_rad;
    float target_yaw_rate_rads = 0.0f;
    float target_climb_rate_ms = 0.0f;

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // convert pilot input to lean angles
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

    // process pilot's roll and pitch input
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    // get pilot's desired yaw rate
    target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();

    // get pilot desired climb rate
    target_climb_rate_ms = get_pilot_desired_climb_rate_ms();

    // relax loiter target if we might be landed
    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    // Loiter State Machine Determination
    AltHoldModeState loiter_state = get_alt_hold_state_D_ms(target_climb_rate_ms);

    // Loiter State Machine
    switch (loiter_state) {

    case AltHoldModeState::MotorStopped:
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->reset_yaw_target_and_rate();
        pos_control->D_relax_controller(0.0f);   // forces throttle output to decay to zero
        loiter_nav->init_target();
        _loiter_held_yaw_valid = false;
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        _loiter_held_yaw_valid = false;
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        loiter_nav->init_target();
        pos_control->D_relax_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHoldModeState::Takeoff:
        // initiate take-off
        if (!takeoff.running()) {
            takeoff.start_m(constrain_float(g2.pilot_takeoff_alt_m, 0.0, 10.0));
        }

        // get avoidance adjusted climb rate
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

        // set position controller targets adjusted for pilot input
        takeoff.do_pilot_takeoff_ms(target_climb_rate_ms);

        // run loiter controller
        loiter_nav->update();
        break;

    case AltHoldModeState::Flying:
#if AC_PRECLAND_ENABLED
        bool precision_loiter_old_state = _precision_loiter_active;
        if (do_precision_loiter()) {
            precision_loiter_xy();
            _precision_loiter_active = true;
        } else {
            _precision_loiter_active = false;
        }
        if (precision_loiter_old_state && !_precision_loiter_active) {
            // prec loiter was active, not any more, let's init again as user takes control
            loiter_nav->init_target();
        }
        // run loiter controller if we are not doing prec loiter
        if (!_precision_loiter_active) {
            loiter_nav->update();
        }
#else
        loiter_nav->update();
#endif


        // get avoidance adjusted climb rate
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

#if AP_RANGEFINDER_ENABLED
        // update the vertical offset based on the surface measurement
        copter.surface_tracking.update_surface_offset();
#endif

        // Send the commanded climb rate to the position controller
        pos_control->D_set_pos_target_from_climb_rate_ms(target_climb_rate_ms);
        break;
    }

    // call attitude controller
    // Candidate 1 (Loiter-only): hold explicit NED yaw while pilot yaw rate is
    // ~zero using the same NED thrust direction. Pilot shaping/limits and
    // the Flying-state reset behaviour are unchanged.
    // True RC deadzone: get_pilot_desired_yaw_rate_rads() is exactly
    // radians(rate) * input_expo(norm_input_dz(), expo). norm_input_dz() is
    // exactly zero inside RC4_TRIM +/- RC_DZ (RC_Channel.cpp), and
    // input_expo(0, expo) is 0 for any expo, so the product is exactly zero
    // on stick release. is_zero() only absorbs float noise; no speculative
    // secondary threshold. With zero held, nothing integrates: the heading
    // reference below is a held angle, not a rate integral, so release decay
    // is by construction (no lingering rate).
    const Vector3f thrust_vector_ned = loiter_nav->get_thrust_vector();
    if (loiter_state == AltHoldModeState::Flying
        && is_zero(target_yaw_rate_rads)) {
        // EKF yaw / primary-attitude resync lands via the same
        // inertial_frame_reset() path as the base target (ekf_check.cpp);
        // invalidate the hold so it re-seeds from the corrected base target.
        const uint16_t yaw_reset_count = ahrs.get_yaw_reset_count();
        const uint16_t att_reset_count = ahrs.get_last_attitude_reset_count();
        if (!_loiter_held_yaw_valid
            || yaw_reset_count != _loiter_held_yaw_reset_count
            || att_reset_count != _loiter_held_att_reset_count) {
            _loiter_held_yaw_rad = wrap_PI(attitude_control->get_att_target_euler_rad().z);
            _loiter_held_yaw_valid = true;
            _loiter_held_yaw_reset_count = yaw_reset_count;
            _loiter_held_att_reset_count = att_reset_count;
        }
        // Exact Euler yaw with the same NED thrust direction: rotate the
        // desired NED thrust into the held-heading frame BEFORE extracting
        // roll/pitch. Do NOT use the shortest-tilt x yaw helper here
        // (verified 2.94deg mismatch for exact Euler yaw).
        // get_thrust_vector() already returns accel target with z = -GRAVITY
        // (hover ~= (0,0,-G)), so use components directly, no gravity adjust.
        // Held-frame components (Rz(-held_yaw) * t):
        //   fwd   = cos(h)*tx + sin(h)*ty  (pitch plane)
        //   right = -sin(h)*tx + cos(h)*ty (roll plane)
        // with tilt-only Euler (r,p,0) mapping body -Z to
        //   t = (-sin(p)*cos(r), sin(r), -cos(p)*cos(r)) * |t|.
        const float thrust_x = thrust_vector_ned.x;
        const float thrust_y = thrust_vector_ned.y;
        const float thrust_z = thrust_vector_ned.z;
        const float thrust_norm = sqrtf(thrust_x * thrust_x + thrust_y * thrust_y + thrust_z * thrust_z);
        const float cos_h = cosf(_loiter_held_yaw_rad);
        const float sin_h = sinf(_loiter_held_yaw_rad);
        const float thrust_fwd = cos_h * thrust_x + sin_h * thrust_y;
        const float thrust_right = -sin_h * thrust_x + cos_h * thrust_y;
        float roll_rad = 0.0f;
        float pitch_rad = 0.0f;
        if (thrust_norm > 1.0e-6f && fabsf(thrust_z) > 1.0e-6f) {
            roll_rad = asinf(constrain_float(thrust_right / thrust_norm, -1.0f, 1.0f));
            pitch_rad = atan2f(-thrust_fwd, -thrust_z);
        }
        attitude_control->input_euler_angle_roll_pitch_yaw_rad(roll_rad, pitch_rad, _loiter_held_yaw_rad, false);
    } else {
        _loiter_held_yaw_valid = false;
        attitude_control->input_thrust_vector_rate_heading_rads(thrust_vector_ned, target_yaw_rate_rads, false);
    }
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();
}

float ModeLoiter::wp_distance_m() const
{
    return loiter_nav->get_distance_to_target_m();
}

float ModeLoiter::wp_bearing_deg() const
{
    return degrees(loiter_nav->get_bearing_to_target_rad());
}

#endif
