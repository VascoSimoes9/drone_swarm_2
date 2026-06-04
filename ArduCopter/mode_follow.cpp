#include "Copter.h"

#if MODE_FOLLOW_ENABLED

// Return true if this mode is enabled, used by MAVLink available modes
bool ModeFollow::enabled() const
{
    return g2.follow.enabled();
}

// initialise follow mode
bool ModeFollow::init(const bool ignore_checks)
{
    if (!enabled()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Set FOLL_ENABLE = 1");
        return false;
    }

#if HAL_MOUNT_ENABLED
    AP_Mount *mount = AP_Mount::get_singleton();
    if (g2.follow.option_is_enabled(AP_Follow::Option::MOUNT_FOLLOW_ON_ENTER) && mount != nullptr) {
        mount->set_target_sysid(g2.follow.get_target_sysid());
    }
#endif

    // Store this drone's own SYSID — set once in init(), never in run()
    g2.follow.set_my_sysid(mavlink_system.sysid);

    // Only assign the initial role if it hasn't already been set by a broadcast.
    // Avoids overwriting the role after re-entry or failover — for example,
    // if the bridge already sent NEW_STANDB to this drone, the role is STANDBY
    // and must not be reset to FOLLOWER by init().
    if (g2.follow.get_role() == AP_Follow::DroneRole::FOLLOWER &&
        !g2.follow.get_is_new_leader()) {

        // Only assume STANDBY by default if no failover has occurred yet.
        // After a failover, STANDBY is assigned by the broadcast handler.
        // Without this guard, Drone 1 would re-assume STANDBY on re-entry
        // even if the broadcast had already assigned another drone as STANDBY.
        // STANDBY = highest-priority alive non-leader drone.
        // Check heartbeats to skip drones not present in this swarm instance.
        // Falls back to static first non-leader if no heartbeats seen yet.
        uint8_t leader_sysid = (uint8_t)g2.follow.get_target_sysid();
        uint8_t initial_standby = 0;
        uint32_t now_init = AP_HAL::millis();
        for (uint8_t i = 0; i < AP_Follow::SWARM_MAX_DRONES; i++) {
            uint8_t candidate = AP_Follow::STANDBY_PRIORITY[i];
            if (candidate == leader_sysid) continue;
            if (!g2.follow.is_same_group(candidate)) continue;
            uint32_t hb = g2.follow.get_drone_heartbeat_ms(candidate);
            bool alive = (hb != 0 && (now_init - hb) < AP_Follow::HEARTBEAT_TIMEOUT_MS);
            if (alive) {
                initial_standby = candidate;
                break;
            }
        }
        // Fallback: no alive heartbeats seen yet — use static first non-leader in same group
        if (initial_standby == 0) {
            for (uint8_t i = 0; i < AP_Follow::SWARM_MAX_DRONES; i++) {
                uint8_t candidate = AP_Follow::STANDBY_PRIORITY[i];
                if (candidate == leader_sysid) continue;
                if (!g2.follow.is_same_group(candidate)) continue;
                initial_standby = candidate;
                break;
            }
        }
        // Don't assume STANDBY if we just came back online. The leader will broadcast
        // SWARM: LEADER=X within ~1s of detecting our heartbeat, which sets
        // _failover_active=true and promotes us to FOLLOWER with the correct leader.
        // Without this guard, a drone returning after being offline gets STANDBY
        // (because _failover_active is false — it missed the failover) and immediately
        // triggers check_leader_heartbeat_timeout() with a stale timestamp.
        uint32_t came_online_ms = g2.follow.get_came_online_ms();
        bool recently_came_online = (came_online_ms != 0 &&
            (AP_HAL::millis() - came_online_ms) < AP_Follow::CAME_ONLINE_WINDOW_MS);
        if (mavlink_system.sysid == initial_standby &&
            !g2.follow.get_failover_active() &&
            !recently_came_online) {
            g2.follow.set_role(AP_Follow::DroneRole::STANDBY);
            // Reset leader heartbeat timestamp so check_leader_heartbeat_timeout()
            // starts fresh. Prevents a stale pre-isolation timestamp from firing
            // the timeout immediately in the first run() call after re-entry.
            g2.follow.reset_last_leader_heartbeat_ms();
            gcs().send_text(MAV_SEVERITY_INFO, "Follow: I am STANDBY (SYSID=%d)", mavlink_system.sysid);
        } else {
            gcs().send_text(MAV_SEVERITY_INFO, "Follow: I am FOLLOWER (SYSID=%d)", mavlink_system.sysid);
        }
    } else {
        // Role was already set before init() (auto-STANDBY or failover) — report only, do not overwrite
        const char* role_str =
            g2.follow.get_role() == AP_Follow::DroneRole::STANDBY ? "STANDBY" :
            g2.follow.get_role() == AP_Follow::DroneRole::LEADER   ? "LEADER"  : "FOLLOWER";
        gcs().send_text(MAV_SEVERITY_INFO, "Follow: I am %s (SYSID=%d)", role_str, mavlink_system.sysid);
    }

    // Clear the leadership flag — no longer relevant once back in FOLLOW mode
    g2.follow.set_is_new_leader(false);

    // Mark that FOLLOW mode is active — used by the SWARM broadcast handler
    g2.follow.set_in_follow_mode(true);

    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    pos_control->D_init_controller();
    pos_control->NE_init_controller();

    auto_yaw.set_mode_to_default(false);

    return true;
}

void ModeFollow::exit()
{
    g2.follow.set_in_follow_mode(false);
    g2.follow.clear_offsets_if_required();
}

void ModeFollow::run()
{
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    g2.follow.init_offsets_if_required();

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    float yaw_rad = attitude_control->get_att_target_euler_rad().z;
    float yaw_rate_rads = 0.0f;

    // Merge/split leader: this drone was designated as the new leader — switch to GUIDED
    if (g2.follow.get_is_new_leader() &&
        g2.follow.get_role() == AP_Follow::DroneRole::LEADER) {
        g2.follow.set_is_new_leader(false);
        g2.follow.clear_wants_follow_mode();  // prevent inertia.cpp from switching back immediately
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: D%d assuming leadership → GUIDED", mavlink_system.sysid);
        copter.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND);
        return;
    }

    // Split B leader separation: fly 15m South, 1m below, then ascend back to original altitude
    uint8_t sep_phase = g2.follow.get_split_sep_phase();
    if (sep_phase > 0) {

        // Phase 3: merge ascent — Group B merge leader climbs 1m to formation altitude (10m)
        // before assuming GUIDED leadership, so all followers converge to 10m, not 9m.
        if (sep_phase == 3) {
            if (!g2.follow.split_sep_origin_set()) {
                const Vector3p &pos_ned = pos_control->get_pos_estimate_NED_m();
                float cur_u = -(float)pos_ned.z;  // NEU altitude (up = positive)
                g2.follow.set_split_sep_origin((float)pos_ned.x, (float)pos_ned.y, cur_u + 1.0f);
            }

            float target_n = g2.follow.get_split_sep_origin_north_m();
            float target_e = g2.follow.get_split_sep_origin_east_m();
            float target_u = g2.follow.get_split_sep_origin_up_m();
            float target_d = -target_u;  // NED down

            const Vector3p &cur_ned = pos_control->get_pos_estimate_NED_m();
            float cur_u  = -(float)cur_ned.z;
            float dist   = fabsf(cur_u - target_u);
            uint32_t elapsed = AP_HAL::millis() - g2.follow.get_split_sep_start_ms();
            bool done = (dist < 0.1f) || (elapsed > 15000);

            if (done) {
                g2.follow.set_split_sep_phase(0);
                g2.follow.set_role(AP_Follow::DroneRole::LEADER);
                g2.follow.set_is_new_leader(true);
                g2.follow.clear_wants_follow_mode();
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                    "Merge: D%d ascent done → GUIDED", mavlink_system.sysid);
                copter.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND);
                return;
            }

            Vector2p target_ne((double)target_n, (double)target_e);
            Vector2f vel_ne_zero, accel_ne_zero;
            float vel_d_zero = 0.0f, accel_d_zero = 0.0f;
            pos_control->input_pos_vel_accel_NE_m(target_ne, vel_ne_zero, accel_ne_zero, false);
            pos_control->input_pos_vel_accel_D_m(target_d, vel_d_zero, accel_d_zero, false);
            pos_control->NE_update_controller();
            pos_control->D_update_controller();
            attitude_control->input_thrust_vector_heading_rad(
                pos_control->get_thrust_vector(), yaw_rad, yaw_rate_rads);
            return;
        }

        // Phases 1 & 2: split B leader separation maneuver
        // Record origin position once on first entry (NED in meters)
        if (!g2.follow.split_sep_origin_set()) {
            const Vector3p &pos_ned = pos_control->get_pos_estimate_NED_m();
            float sep_alt_u = -(float)pos_ned.z;  // current altitude in NEU (up = positive)
            // Prevent altitude cascade on repeated split/merge cycles: if the B leader
            // hasn't fully risen back to formation altitude (10m) after a previous merge,
            // clamp to 10m so the descent target stays at 9m, not lower.
            if (sep_alt_u < 9.8f) {
                sep_alt_u = 10.0f;
            }
            g2.follow.set_split_sep_origin((float)pos_ned.x, (float)pos_ned.y, sep_alt_u);
        }

        float origin_n = g2.follow.get_split_sep_origin_north_m();
        float origin_e = g2.follow.get_split_sep_origin_east_m();
        float origin_u = g2.follow.get_split_sep_origin_up_m();

        // Phase 1: descend 1m in place → immediate vertical separation from Group A (10m→9m).
        // Phase 2: move 15m South at 9m. Followers (z-offset=0) track the B leader directly.
        float target_n   = (sep_phase == 1) ? origin_n : (origin_n - 15.0f);
        float target_e   = origin_e;
        float target_u   = origin_u - 1.0f;  // always 9m
        float target_d   = -target_u;  // NED down

        // Current position
        const Vector3p &cur_ned = pos_control->get_pos_estimate_NED_m();
        float cur_n = (float)cur_ned.x;
        float cur_e = (float)cur_ned.y;
        float cur_u = -(float)cur_ned.z;  // NEU up = -NED down

        float dist = sqrtf((cur_n - target_n) * (cur_n - target_n) +
                           (cur_e - target_e) * (cur_e - target_e) +
                           (cur_u - target_u) * (cur_u - target_u));

        uint32_t elapsed = AP_HAL::millis() - g2.follow.get_split_sep_start_ms();
        bool phase_done = (dist < 1.5f) ||
                          (sep_phase == 1 && elapsed > 12000) ||
                          (sep_phase == 2 && elapsed > 20000);

        if (phase_done) {
            if (sep_phase == 1) {
                g2.follow.set_split_sep_phase(2);
            } else {
                g2.follow.set_split_sep_phase(0);
                g2.follow.set_role(AP_Follow::DroneRole::LEADER);
                g2.follow.set_is_new_leader(true);
                g2.follow.clear_wants_follow_mode();  // prevent inertia.cpp from switching back to FOLLOW
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Split: B leader separation done → GUIDED");
                copter.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND);
                return;
            }
        }

        Vector2p target_ne((double)target_n, (double)target_e);
        Vector2f vel_ne_zero, accel_ne_zero;
        float vel_d_zero = 0.0f, accel_d_zero = 0.0f;
        pos_control->input_pos_vel_accel_NE_m(target_ne, vel_ne_zero, accel_ne_zero, false);
        pos_control->input_pos_vel_accel_D_m(target_d, vel_d_zero, accel_d_zero, false);
        pos_control->NE_update_controller();
        pos_control->D_update_controller();
        attitude_control->input_thrust_vector_heading_rad(pos_control->get_thrust_vector(), yaw_rad, yaw_rate_rads);
        return;
    }

    Vector3p pos_ofs_ned_m;
    Vector3f vel_ofs_ned_ms;
    Vector3f accel_ofs_ned_mss;

    if (g2.follow.get_ofs_pos_vel_accel_NED_m(pos_ofs_ned_m, vel_ofs_ned_ms, accel_ofs_ned_mss)) {

        // Group B followers: override altitude to the B-group target (1m below current formation).
        // Captured once on first entry; cleared on merge. Ensures 9m regardless of leader altitude
        // or any estimate delay — both following and hover paths enforce the same target.
        if (g2.follow.is_split_active() && g2.follow.get_my_group_id() == 2) {
            if (!g2.follow.get_split_b_hover_set()) {
                const Vector3p &cur_p = pos_control->get_pos_estimate_NED_m();
                float b_ned_z = (float)cur_p.z + 1.0f;
                if (b_ned_z > -9.0f) b_ned_z = -9.0f;  // clamp: never below 9m altitude (NED -9)
                g2.follow.set_split_b_hover_ned_d(b_ned_z);
            }
            pos_ofs_ned_m.z    = (postype_t)g2.follow.get_split_b_hover_ned_d();
            vel_ofs_ned_ms.z   = 0.0f;
            accel_ofs_ned_mss.z = 0.0f;
        }

        float target_heading_deg = 0.0f;
        float target_heading_rate_degs = 0.0f;
        g2.follow.get_target_heading_deg(target_heading_deg);
        g2.follow.get_target_heading_rate_degs(target_heading_rate_degs);

        pos_control->input_pos_vel_accel_NE_m(pos_ofs_ned_m.xy(), vel_ofs_ned_ms.xy(), accel_ofs_ned_mss.xy(), false);
        float pos_ofs_d_m = pos_ofs_ned_m.z;
        pos_control->input_pos_vel_accel_D_m(pos_ofs_d_m, vel_ofs_ned_ms.z, accel_ofs_ned_mss.z, false);

        switch (g2.follow.get_yaw_behave()) {
            case AP_Follow::YAW_BEHAVE_FACE_LEAD_VEHICLE: {
                Vector3p pos_ned_m;
                Vector3f vel_ned_ms;
                Vector3f accel_ned_mss;
                if (g2.follow.get_target_pos_vel_accel_NED_m(pos_ned_m, vel_ned_ms, accel_ned_mss)) {
                    if (pos_ned_m.xy().length_squared() > 1.0) {
                        yaw_rad = (pos_ned_m.xy() - pos_control->get_pos_target_NED_m().xy()).tofloat().angle();
                    }
                }
                break;
            }
            case AP_Follow::YAW_BEHAVE_SAME_AS_LEAD_VEHICLE: {
                yaw_rad = radians(target_heading_deg);
                yaw_rate_rads = radians(target_heading_rate_degs);
                break;
            }
            case AP_Follow::YAW_BEHAVE_DIR_OF_FLIGHT: {
                if (vel_ofs_ned_ms.xy().length_squared() > 1.0) {
                    yaw_rad = vel_ofs_ned_ms.xy().angle();
                }
                break;
            }
            case AP_Follow::YAW_BEHAVE_NONE:
            default:
                break;
        }

    } else {

        // Leader position expired. Distinguish isolation from genuine leader death.
        const uint32_t gcs_last_ms = gcs().sysid_mygcs_last_seen_time_ms();
        const bool gcs_alive = (gcs_last_ms != 0 &&
                                (AP_HAL::millis() - gcs_last_ms) < 2500);

        // GCS dead + leader position expired → isolation → RTL.
        // Does not use check_leader_heartbeat_timeout() because _came_online_ms can
        // block that function for up to 10s. Being here already confirms the leader
        // is not visible; a dead GCS is sufficient to conclude isolation.
        if (!gcs_alive) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Follow: isolated — RTL");
            copter.set_mode(Mode::Number::RTL, ModeReason::GCS_FAILSAFE);
            return;
        }

        // GCS alive → genuine leader death (not isolation).
        // STANDBY + heartbeat expired → assume leadership.
        const bool leader_timed_out = g2.follow.check_leader_heartbeat_timeout();
        if (g2.follow.get_role() == AP_Follow::DroneRole::STANDBY && leader_timed_out) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                "Failover: Drone %d assuming leadership", mavlink_system.sysid);

            uint8_t dead_leader = (uint8_t)g2.follow.get_target_sysid();
            uint8_t new_standby = g2.follow.find_next_standby(mavlink_system.sysid, dead_leader);

            g2.follow.broadcast_leadership_change(mavlink_system.sysid, new_standby);
            g2.follow.set_role(AP_Follow::DroneRole::LEADER);
            g2.follow.set_is_new_leader(true);
            g2.follow.set_became_leader_ms(AP_HAL::millis(), dead_leader);

            copter.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND);
            return;
        }

        // Follower with no leader for >CAME_ONLINE_WINDOW_MS and no failover → RTL.
        // Covers the case where only the bridge connection is cut (GCS alive)
        // and there is no STANDBY to assume leadership (e.g. 2-drone swarm).
        const uint32_t last_seen_ms = g2.follow.get_last_update_ms();
        const uint32_t came_online_ms_f = g2.follow.get_came_online_ms();
        const bool recently_online_f = (came_online_ms_f != 0 &&
            (AP_HAL::millis() - came_online_ms_f) < AP_Follow::CAME_ONLINE_WINDOW_MS);
        if (g2.follow.get_role() == AP_Follow::DroneRole::FOLLOWER &&
            !recently_online_f &&
            last_seen_ms != 0 &&
            (AP_HAL::millis() - last_seen_ms) > AP_Follow::CAME_ONLINE_WINDOW_MS) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Follow: no leader 10s — RTL");
            copter.set_mode(Mode::Number::RTL, ModeReason::GCS_FAILSAFE);
            return;
        }

        // Group B followers: during hover/grace, descend to B-group target altitude.
        if (g2.follow.is_split_active() && g2.follow.get_my_group_id() == 2) {
            if (!g2.follow.get_split_b_hover_set()) {
                const Vector3p &cur_p = pos_control->get_pos_estimate_NED_m();
                float b_ned_z = (float)cur_p.z + 1.0f;
                if (b_ned_z > -9.0f) b_ned_z = -9.0f;  // clamp: never below 9m altitude (NED -9)
                g2.follow.set_split_b_hover_ned_d(b_ned_z);
            }
            float b_target_d = g2.follow.get_split_b_hover_ned_d();
            float b_vel_d = 0.0f, b_accel_d = 0.0f;
            Vector2f vel_zero, accel_zero;
            pos_control->input_vel_accel_NE_m(vel_zero, accel_zero, false);
            pos_control->input_pos_vel_accel_D_m(b_target_d, b_vel_d, b_accel_d, false);
        } else {
            // Hover: GCS alive but leader unreachable — FOLLOWER waits for a new leader
            Vector2f vel_zero, accel_zero;
            float vel_d_zero = 0.0f, accel_d_zero = 0.0f;
            pos_control->input_vel_accel_NE_m(vel_zero, accel_zero, false);
            pos_control->input_vel_accel_D_m(vel_d_zero, accel_d_zero, false);
        }
    }

    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    attitude_control->input_thrust_vector_heading_rad(pos_control->get_thrust_vector(), yaw_rad, yaw_rate_rads);
}

// QGroundControl status accessors
float ModeFollow::wp_distance_m() const
{
    return g2.follow.get_distance_to_target_m();
}

float ModeFollow::wp_bearing_deg() const
{
    return g2.follow.get_bearing_to_target_deg();
}

bool ModeFollow::get_wp(Location &loc) const
{
    Vector3f vel_ned_ms;
    return g2.follow.get_target_location_and_velocity_ofs(loc, vel_ned_ms);
}

#endif // MODE_FOLLOW_ENABLED