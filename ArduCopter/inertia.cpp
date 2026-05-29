#include "Copter.h"

// read_inertia - read inertia in from accelerometers
void Copter::read_inertia()
{
    // inertial altitude estimates. Use barometer climb rate during high vibrations
    pos_control->update_estimates(vibration_check.high_vibes);
#if MODE_FOLLOW_ENABLED
    g2.follow.update_estimates();
    update_swarm_state();
#endif

    // pull position from ahrs
    Location loc;
    ahrs.get_location(loc);
    current_loc.lat = loc.lat;
    current_loc.lng = loc.lng;

    // exit immediately if we do not have an altitude estimate
    float pos_d_m;
    if (!AP::ahrs().get_relative_position_D_origin_float(pos_d_m)) {
        return;
    }

    // current_loc.alt is alt-above-home, converted from AHRS's alt-above-ekf-origin
    const float alt_above_origin_m = -pos_d_m;
    current_loc.set_alt_m(alt_above_origin_m, Location::AltFrame::ABOVE_ORIGIN);
    if (!ahrs.home_is_set() || !current_loc.change_alt_frame(Location::AltFrame::ABOVE_HOME)) {
        // if home has not been set yet we treat alt-above-origin as alt-above-home
        current_loc.set_alt_m(alt_above_origin_m, Location::AltFrame::ABOVE_HOME);
    }
}

#if MODE_FOLLOW_ENABLED
void Copter::update_swarm_state()
{
    // Decentralised auto re-entry: a returning drone detected the new leader via SWARM
    // broadcast and signals that it should autonomously switch to FOLLOW mode.
    // Only switches to FOLLOW when genuinely airborne (>3m).
    // land_complete goes false as soon as NAV_TAKEOFF is accepted (before liftoff),
    // so real altitude is used to confirm the drone has left the ground.
    // Formation active: any drone in FOLLOW OR leader is airborne (>5m)
    // Distinguishes reconnect-to-active-formation from fresh start / kill-all (all on ground)
    bool formation_active = g2.follow.any_drone_in_follow_mode();
    if (!formation_active) {
        Vector3p lpos; Vector3f lvel, lacc;
        if (g2.follow.get_target_pos_vel_accel_NED_m(lpos, lvel, lacc)) {
            formation_active = (lpos.z < -5.0f);  // NED: negative = above ground
        }
    }
    if (g2.follow.wants_follow_mode() &&
        g2.follow.enabled() &&
        formation_active &&
        flightmode->mode_number() != Mode::Number::FOLLOW &&
        flightmode->mode_number() != Mode::Number::RTL &&
        flightmode->mode_number() != Mode::Number::LAND) {
        float pos_d_m = 0.0f;
        const bool have_alt = AP::ahrs().get_relative_position_D_origin_float(pos_d_m);
        const float alt_m = have_alt ? -pos_d_m : 0.0f;
        if (alt_m > 3.0f) {
            if (set_mode(Mode::Number::FOLLOW, ModeReason::GCS_COMMAND)) {
                g2.follow.clear_wants_follow_mode();
            }
        }
    }

    // Decentralised isolation detection: 5s without heartbeats → RTL.
    // All drones (including failover leaders) use this mechanism.
    // Reset on disarm prevents immediate RTL at the next takeoff.
    const bool now_armed = motors->armed();
    if (_prev_armed && !now_armed) {
        g2.follow.reset_last_heartbeat_ms();
        g2.follow.reset_follow_state();
    }
    _prev_armed = now_armed;

    // Skip isolation for 10s after coming back online — same window the SWARM
    // handler waits before setting _wants_follow_mode, so the drone has time
    // to receive the leader's broadcast and switch to FOLLOW mode in the air.
    const uint32_t came_online_ms = g2.follow.get_came_online_ms();
    const bool recently_came_online = (came_online_ms != 0 &&
        (AP_HAL::millis() - came_online_ms) < AP_Follow::CAME_ONLINE_WINDOW_MS);
    if (g2.follow.enabled() && now_armed && !ap.land_complete &&
        !recently_came_online) {
        uint32_t last_any = g2.follow.get_last_any_heartbeat_ms();
        uint32_t now_ms = AP_HAL::millis();
        if (last_any != 0) {
            uint32_t silent_ms = now_ms - last_any;
            Mode::Number cur = flightmode->mode_number();
            if (silent_ms > AP_Follow::HEARTBEAT_TIMEOUT_MS) {
                // Leader with no followers: distinguish isolation from natural follower death.
                // _isolation_suspected only works with n_stale >= 2. With a single follower
                // (n_stale=1) it cannot distinguish — use GCS as arbiter:
                // if GCS also died simultaneously, it is real isolation → RTL.
                // If GCS is alive, the follower died naturally → stay in GUIDED.
                const uint32_t gcs_last_ms = gcs().sysid_mygcs_last_seen_time_ms();
                const bool gcs_seen_recently = (gcs_last_ms != 0 &&
                    (AP_HAL::millis() - gcs_last_ms) < AP_Follow::HEARTBEAT_TIMEOUT_MS);
                bool skip_rtl = (g2.follow.get_role() == AP_Follow::DroneRole::LEADER)
                              && !g2.follow.is_isolation_suspected()
                              && gcs_seen_recently;
                if (!skip_rtl && cur != Mode::Number::RTL && cur != Mode::Number::LAND) {
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Swarm: isolated — RTL");
                    set_mode(Mode::Number::RTL, ModeReason::GCS_FAILSAFE);
                }
            }
        }
    }
}
#endif
