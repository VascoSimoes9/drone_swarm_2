/*
    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

//==============================================================================
// AP_Follow Library
// Target Following Logic for ArduPilot Vehicles
//==============================================================================

#include "AP_Follow_config.h"

#if AP_FOLLOW_ENABLED

#include <AP_HAL/AP_HAL.h>
#include "AP_Follow.h"
#include <ctype.h>
#include <stdio.h>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Scheduler/AP_Scheduler.h>

extern const AP_HAL::HAL& hal;

//==============================================================================
// Constants and Definitions
//==============================================================================

#define AP_FOLLOW_TIMEOUT          3
#define AP_FOLLOW_SYSID_TIMEOUT_MS 10000

#define AP_FOLLOW_OFFSET_TYPE_NED       0
#define AP_FOLLOW_OFFSET_TYPE_RELATIVE  1

#define AP_FOLLOW_POS_P_DEFAULT 0.1f

#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
 #define AP_FOLLOW_ALT_TYPE_DEFAULT static_cast<float>(Location::AltFrame::ABSOLUTE)
 #define AP_FOLLOW_DIST_MAX_DEFAULT 0
#else
 #define AP_FOLLOW_ALT_TYPE_DEFAULT static_cast<float>(Location::AltFrame::ABOVE_HOME)
 #define AP_FOLLOW_DIST_MAX_DEFAULT 100
#endif

//==============================================================================
// Constructor
//==============================================================================

AP_Follow *AP_Follow::_singleton;

// Out-of-class definition required for ODR-use of static constexpr array (C++14)
constexpr uint8_t AP_Follow::STANDBY_PRIORITY[AP_Follow::SWARM_MAX_DRONES];

const AP_Param::GroupInfo AP_Follow::var_info[] = {

    AP_GROUPINFO_FLAGS("_ENABLE", 1, AP_Follow, _enabled, 0, AP_PARAM_FLAG_ENABLE),
    AP_GROUPINFO("_SYSID", 3, AP_Follow, _sysid, 0),
    AP_GROUPINFO("_DIST_MAX", 5, AP_Follow, _dist_max_m, AP_FOLLOW_DIST_MAX_DEFAULT),
    AP_GROUPINFO("_OFS_TYPE", 6, AP_Follow, _offset_type, AP_FOLLOW_OFFSET_TYPE_NED),
    AP_GROUPINFO("_OFS", 7, AP_Follow, _offset_m, 0),

#if !(APM_BUILD_TYPE(APM_BUILD_Rover))
    AP_GROUPINFO("_YAW_BEHAVE", 8, AP_Follow, _yaw_behave, 1),
#endif

    AP_SUBGROUPINFO(_p_pos, "_POS_", 9, AP_Follow, AC_P),

#if !(APM_BUILD_TYPE(APM_BUILD_Rover))
    AP_GROUPINFO("_ALT_TYPE", 10, AP_Follow, _alt_type, AP_FOLLOW_ALT_TYPE_DEFAULT),
#endif

    AP_GROUPINFO("_OPTIONS", 11, AP_Follow, _options, 0),
    AP_GROUPINFO("_ACCEL_NE", 12, AP_Follow, _accel_max_ne_mss, 2.5),
    AP_GROUPINFO("_JERK_NE", 13, AP_Follow, _jerk_max_ne_msss, 5.0),
    AP_GROUPINFO("_ACCEL_D", 14, AP_Follow, _accel_max_d_mss, 2.5),
    AP_GROUPINFO("_JERK_D", 15, AP_Follow, _jerk_max_d_msss, 5.0),
    AP_GROUPINFO("_ACCEL_H", 16, AP_Follow, _accel_max_h_degss, 90.0),
    AP_GROUPINFO("_JERK_H", 17, AP_Follow, _jerk_max_h_degsss, 360.0),
    AP_GROUPINFO("_TIMEOUT", 18, AP_Follow, _timeout, AP_FOLLOW_TIMEOUT),

    AP_GROUPEND
};

AP_Follow::AP_Follow() :
    _p_pos(AP_FOLLOW_POS_P_DEFAULT)
{
    _singleton = this;
    AP_Param::setup_object_defaults(this, var_info);

    // Failover state
    _isolation_suspected = false;
    _became_leader_ms = 0;
    _prev_leader_sysid = 0;
    _role = DroneRole::FOLLOWER;
    _is_new_leader = false;
    _my_sysid = 0;
    _last_leader_heartbeat_ms = 0;
    _failover_active = false;
    _alive_count = 0;
    _failover_start_ms = 0;
    _alive_ids_mask = 0;
    _runtime_sysid = 0;
    _dead_leader_sysid = 0;
    _formation_established = false;
    _last_leadership_broadcast_ms = 0;
    _wants_follow_mode = false;
    _last_any_heartbeat_ms = 0;
    _came_online_ms = 0;
    _failover_grace_ms = 0;
    _in_follow_mode = false;
    memset(_drone_heartbeat_ms,  0, sizeof(_drone_heartbeat_ms));
    memset(_drone_lat,           0, sizeof(_drone_lat));
    memset(_drone_lon,           0, sizeof(_drone_lon));
    memset(_drone_pos_valid,     0, sizeof(_drone_pos_valid));
    memset(_drone_reconnect_ms,  0, sizeof(_drone_reconnect_ms));
    memset(_drone_custom_mode,   0, sizeof(_drone_custom_mode));
    _follow_entry_ms = 0;
    _grace_duration_ms = RECONNECT_BLOCK_MS;
    _merge_block_ms = 0;
    _merge_regroup_ms = 0;
    memset(_group_seen_count,  0, sizeof(_group_seen_count));
    memset(_group_seen_leader, 0, sizeof(_group_seen_leader));
    memset(_group_seen_ms,     0, sizeof(_group_seen_ms));

    // Split/Merge state
    _my_group_id = 0;
    _split_active = false;
    memset(_drone_group,   0, sizeof(_drone_group));
    memset(_group_leader,  0, sizeof(_group_leader));
    memset(_group_standby, 0, sizeof(_group_standby));
    _split_sep_phase          = 0;
    _split_sep_start_ms       = 0;
    _split_sep_origin_north_m = 0.0f;
    _split_sep_origin_east_m  = 0.0f;
    _split_sep_origin_up_m    = 0.0f;
    _split_sep_origin_set     = false;
    _split_b_hover_ned_d      = 0.0f;
    _split_b_hover_set        = false;
}

//==============================================================================
// Dynamic Circle Formation
//==============================================================================

// Ghost avoidance removed — caused 90° formation offset when drones returned
// with an inconsistent _dead_leader_sysid (e.g. D4 with FOLL_SYSID=0).
// Collision risk with the dead leader is minimal: it RTLs within 5s and lands.
float AP_Follow::get_ghost_safe_base_angle(uint8_t count) const
{
    (void)count;
    return 0.0f;
}

Vector3f AP_Follow::get_circle_offset() const
{
    float z_ofs = _offset_m.get().z;

    uint8_t count = _alive_count;
    if (count <= 1) {
        count = 4;
    }

    uint8_t leader_id = runtime_leader();
    float radius = 6.0f;

    // Always use nearest-slot when positions are available, even with 1 follower.
    // With count=4 and 1 follower, nearest-slot picks the closest of the 4 slots
    // so the drone stays on the same side instead of always defaulting to South.
    // This prevents crossing through the leader when the count or leader changes.
    bool use_nearest = leader_id >= 1 && leader_id <= 5 &&
        _drone_pos_valid[leader_id - 1] &&
        _drone_pos_valid[mavlink_system.sysid - 1];

    uint8_t my_idx = use_nearest ? get_nearest_slot_index() : get_my_formation_index();

    float base_angle = get_ghost_safe_base_angle(count);
    float angle_rad = base_angle + (2.0f * M_PI * my_idx) / count;
    float target_n  = -radius * cosf(angle_rad);
    float target_e  =  radius * sinf(angle_rad);

    return Vector3f(target_n, target_e, z_ofs);
}

uint8_t AP_Follow::get_nearest_slot_index() const
{
    uint8_t leader_id = runtime_leader();
    if (leader_id < 1 || leader_id > SWARM_MAX_DRONES) return get_my_formation_index();
    if (!_drone_pos_valid[leader_id - 1]) return get_my_formation_index();

    float cos_lat = cosf(radians(_drone_lat[leader_id - 1] * 1.0e-7f));

    // Collect relative positions (NE) of all alive followers
    struct DronePos { uint8_t sysid; float dn, de; };
    DronePos drones[SWARM_MAX_DRONES];
    uint8_t n = 0;

    for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
        if (id == leader_id) continue;
        if (!(_alive_ids_mask & (1 << (id - 1)))) continue;
        if (!_drone_pos_valid[id - 1]) return get_my_formation_index();

        float dn = (_drone_lat[id - 1] - _drone_lat[leader_id - 1]) * 1.0e-7f * 111319.5f;
        float de = (_drone_lon[id - 1] - _drone_lon[leader_id - 1]) * 1.0e-7f * 111319.5f * cos_lat;
        drones[n++] = {id, dn, de};
    }

    if (n == 0) return 0;

    // slot_count mirrors get_circle_offset(): 4-slot fallback when only 1 follower.
    // This lets a solo follower stay on whichever side it is (N/S/E/W) instead of
    // always being forced to South (slot 0), which would cross through the leader.
    const uint8_t slot_count = (n <= 1) ? 4 : n;
    const float radius = 6.0f;
    float base_angle = get_ghost_safe_base_angle(slot_count);
    float slot_n[SWARM_MAX_DRONES], slot_e[SWARM_MAX_DRONES];
    for (uint8_t i = 0; i < slot_count; i++) {
        float a = base_angle + (2.0f * M_PI * i) / slot_count;
        slot_n[i] = -radius * cosf(a);
        slot_e[i] =  radius * sinf(a);
    }

    uint8_t drone_to_slot[SWARM_MAX_DRONES];

    // -------------------------------------------------------------------------
    // SPECIAL CASE: single follower — find the nearest slot among the 4.
    // Avoids crossing through the leader when the count or leader changes.
    // -------------------------------------------------------------------------
    if (n == 1) {
        float min_d2 = 1e30f;
        uint8_t best_s = 0;
        for (uint8_t s = 0; s < slot_count; s++) {
            float dist_n = drones[0].dn - slot_n[s];
            float dist_e = drones[0].de - slot_e[s];
            float d2 = dist_n * dist_n + dist_e * dist_e;
            if (d2 < min_d2) { min_d2 = d2; best_s = s; }
        }
        return best_s;
    }

    // -------------------------------------------------------------------------
    // STRATEGY A: FAILOVER (ANGULAR ROTATION)
    // Drones already in circular formation — sort by angle and try all n cyclic rotations,
    // choosing the one that minimises total angular cost.
    // -------------------------------------------------------------------------
    bool drone_assigned[SWARM_MAX_DRONES] = {};
    bool slot_assigned[SWARM_MAX_DRONES]  = {};

    if (_formation_established) {
        float drone_angle[SWARM_MAX_DRONES];
        uint8_t drone_order[SWARM_MAX_DRONES];
        float slot_angle[SWARM_MAX_DRONES];
        uint8_t slot_order[SWARM_MAX_DRONES];

        for (uint8_t i = 0; i < n; i++) {
            drone_angle[i] = atan2f(drones[i].de, drones[i].dn);
            drone_order[i] = i;
            slot_angle[i]  = atan2f(slot_e[i], slot_n[i]);
            slot_order[i]  = i;
        }

        for (uint8_t i = 1; i < n; i++) {
            for (uint8_t j = i; j > 0 && drone_angle[drone_order[j]] < drone_angle[drone_order[j-1]]; j--) {
                uint8_t t = drone_order[j]; drone_order[j] = drone_order[j-1]; drone_order[j-1] = t;
            }
            for (uint8_t j = i; j > 0 && slot_angle[slot_order[j]] < slot_angle[slot_order[j-1]]; j--) {
                uint8_t t = slot_order[j]; slot_order[j] = slot_order[j-1]; slot_order[j-1] = t;
            }
        }

        float best_cost = 1e30f;
        uint8_t best_k = 0;
        for (uint8_t k = 0; k < n; k++) {
            float cost = 0.0f;
            for (uint8_t i = 0; i < n; i++) {
                float diff = fabsf(wrap_PI(drone_angle[drone_order[i]] - slot_angle[slot_order[(i + k) % n]]));
                cost += diff;
            }
            if (cost < best_cost) { best_cost = cost; best_k = k; }
        }

        for (uint8_t i = 0; i < n; i++) {
            drone_to_slot[drone_order[i]] = slot_order[(i + best_k) % n];
        }
    }
    // -------------------------------------------------------------------------
    // STRATEGY B: STARTUP (EUCLIDEAN)
    // -------------------------------------------------------------------------
    else {
        for (uint8_t step = 0; step < n; step++) {
            float min_d2 = 1e30f;
            uint8_t best_d = 0, best_s = 0;

            for (uint8_t d = 0; d < n; d++) {
                if (drone_assigned[d]) continue;
                for (uint8_t s = 0; s < n; s++) {
                    if (slot_assigned[s]) continue;
                    float dist_n = drones[d].dn - slot_n[s];
                    float dist_e = drones[d].de - slot_e[s];
                    float d2 = dist_n * dist_n + dist_e * dist_e;
                    if (d2 < min_d2) { min_d2 = d2; best_d = d; best_s = s; }
                }
            }
            drone_assigned[best_d] = true;
            slot_assigned[best_s]  = true;
            drone_to_slot[best_d]  = best_s;
        }
    }

    for (uint8_t d = 0; d < n; d++) {
        if (drones[d].sysid == mavlink_system.sysid) {
            return drone_to_slot[d];
        }
    }

    return 0;
}

uint8_t AP_Follow::get_my_formation_index() const
{
    uint8_t current_leader = runtime_leader();

    // Normal path: use alive mask to skip dead drones
    if (_alive_ids_mask != 0) {
        uint8_t index = 0;
        for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
            if (id == current_leader) continue;
            if (!(_alive_ids_mask & (1 << (id - 1)))) continue;
            if (id == mavlink_system.sysid) return index;
            index++;
        }
    }

    // Fallback: alive mask not populated yet (startup).
    // Assign a unique slot purely from SYSID order so no two drones share the same slot.
    uint8_t index = 0;
    for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
        if (id == current_leader) continue;
        if (id == mavlink_system.sysid) return index;
        index++;
    }
    return 0;
}

uint8_t AP_Follow::find_next_standby(uint8_t new_leader_sysid, uint8_t dead_leader_sysid) const
{
    const uint8_t *priority = STANDBY_PRIORITY;
    uint32_t now = AP_HAL::millis();
    for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
        uint8_t id = priority[i];
        if (id == new_leader_sysid) continue;
        if (id == mavlink_system.sysid) continue;
        if (dead_leader_sysid != 0 && id == dead_leader_sysid) continue;
        if (_drone_heartbeat_ms[id - 1] == 0) continue;
        if ((now - _drone_heartbeat_ms[id - 1]) > HEARTBEAT_TIMEOUT_MS) continue;
        // When split is active, only consider drones in the same group
        if (!is_same_group(id)) continue;
        return id;
    }
    return 0;
}

//==============================================================================
// Target Estimation Update Functions
//==============================================================================

void AP_Follow::update_estimates()
{
    WITH_SEMAPHORE(_follow_sem);

    // Recompute ALIVE_N/ALIVE_IDS from directly received heartbeats
    update_alive_state();

    // Leader periodically re-announces itself ("SWARM: LEADER=X").
    // Drones returning after being offline receive this STATUSTEXT and
    // update _runtime_sysid without needing the bridge.
    // Guard: only send if continuously online (last_any is recent).
    // Prevents an ex-leader that returns from falsely announcing itself
    // before receiving the actual leader's broadcast.
    if (_role == DroneRole::LEADER) {
        uint32_t now_ms = AP_HAL::millis();
        bool was_online = (_last_any_heartbeat_ms != 0 &&
                           (now_ms - _last_any_heartbeat_ms) < RECONNECT_BLOCK_MS);
        // Block broadcast for RECONNECT_BLOCK_MS after re-entry so we can receive the
        // real leader's SWARM announcement before potentially announcing ourselves.
        bool recently_came_online = (_came_online_ms != 0 && (now_ms - _came_online_ms) < RECONNECT_BLOCK_MS);
        if (was_online && !recently_came_online &&
            now_ms - _last_leadership_broadcast_ms > LEADERSHIP_BROADCAST_MS) {
            _last_leadership_broadcast_ms = now_ms;
            if (_split_active && _my_group_id >= 1 && _my_group_id <= 2) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SWARM: LEADER=%d GROUP=%d COUNT=%d",
                    mavlink_system.sysid, _my_group_id, _alive_count);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SWARM: LEADER=%d", mavlink_system.sysid);
            }
        }
    }

    // Save own position for nearest-slot assignment
    if (mavlink_system.sysid >= 1 && mavlink_system.sysid <= SWARM_MAX_DRONES) {
        Location own_loc;
        if (AP::ahrs().get_location(own_loc)) {
            uint8_t my_idx = mavlink_system.sysid - 1;
            _drone_lat[my_idx]       = own_loc.lat;
            _drone_lon[my_idx]       = own_loc.lng;
            _drone_pos_valid[my_idx] = true;
        }
    }

    if (!have_target()) {
        clear_dist_and_bearing_to_target();
        _estimate_valid = false;
        return;
    }

    if (runtime_leader() != (uint8_t)_sysid_used) {
        _sysid_used = runtime_leader();
        _estimate_valid = false;
    }

    const uint32_t now = AP_HAL::millis();

    const float dt = (now - _last_location_update_ms) * 0.001f;

    Vector3f delta_pos_m = _target_vel_ned_ms * dt + _target_accel_ned_mss * 0.5f * sq(dt);
    Vector3f delta_vel_ms = _target_accel_ned_mss * dt;
    float delta_heading_rad = radians(_target_heading_rate_degs) * dt;

    const float e_dt = (now - _last_estimation_update_ms) * 0.001f;

    const bool valid_kinematic_params = (_accel_max_ne_mss > 0.0f) && (_jerk_max_ne_msss > 0.0f) &&
                                (_accel_max_d_mss > 0.0f) && (_jerk_max_d_msss > 0.0f) &&
                                (_accel_max_h_degss > 0.0f) && (_jerk_max_h_degsss > 0.0f);

    if (_estimate_valid && valid_kinematic_params) {
        update_pos_vel_accel_xy(_estimate_pos_ned_m.xy(), _estimate_vel_ned_ms.xy(), _estimate_accel_ned_mss.xy(), e_dt, Vector2f(), Vector2f(), Vector2f());
        update_pos_vel_accel(_estimate_pos_ned_m.z, _estimate_vel_ned_ms.z, _estimate_accel_ned_mss.z, e_dt, 0.0, 0.0, 0.0);

        shape_pos_vel_accel_xy(_target_pos_ned_m.xy() + delta_pos_m.xy().topostype(), _target_vel_ned_ms.xy() + delta_vel_ms.xy(), _target_accel_ned_mss.xy(),
                               _estimate_pos_ned_m.xy(), _estimate_vel_ned_ms.xy(), _estimate_accel_ned_mss.xy(),
                               0.0, _accel_max_ne_mss, _jerk_max_ne_msss, e_dt, false);

        shape_angle_vel_accel(radians(_target_heading_deg) + delta_heading_rad, radians(_target_heading_rate_degs), 0.0,
                              _estimate_heading_rad, _estimate_heading_rate_rads, _estimate_heading_accel_radss,
                              0.0, 0.0, radians(_accel_max_h_degss),
                              radians(_jerk_max_h_degsss), e_dt, false);

        postype_t estimate_heading_rad = _estimate_heading_rad;
        update_pos_vel_accel(estimate_heading_rad, _estimate_heading_rate_rads, _estimate_heading_accel_radss, e_dt, 0.0, 0.0, 0.0);
        _estimate_heading_rad = wrap_PI(float(estimate_heading_rad));
    } else {
        _estimate_pos_ned_m = _target_pos_ned_m + delta_pos_m.topostype();
        _estimate_vel_ned_ms = _target_vel_ned_ms + delta_vel_ms;
        _estimate_accel_ned_mss = _target_accel_ned_mss;
        _estimate_heading_rad = radians(_target_heading_deg) + delta_heading_rad;
        _estimate_heading_rate_rads = radians(_target_heading_rate_degs);
        _estimate_valid = true;
    }

    Vector3f offset_m = _offset_m.get();

    if (offset_m.is_zero() || (_offset_type == AP_FOLLOW_OFFSET_TYPE_NED)) {
        _ofs_estimate_pos_ned_m = _estimate_pos_ned_m + offset_m.topostype();
        _ofs_estimate_vel_ned_ms = _estimate_vel_ned_ms;
        _ofs_estimate_accel_ned_mss = _estimate_accel_ned_mss;
    } else {
        offset_m.xy().rotate(_estimate_heading_rad);
        _ofs_estimate_pos_ned_m = _estimate_pos_ned_m + offset_m.topostype();
        _ofs_estimate_vel_ned_ms = _estimate_vel_ned_ms;
        _ofs_estimate_accel_ned_mss = _estimate_accel_ned_mss;
        if (valid_kinematic_params) {
            Vector3f offset_cross = offset_m.cross(Vector3f{0.0, 0.0, 1.0});
            float offset_length_m = offset_m.length();
            _ofs_estimate_vel_ned_ms += offset_cross * offset_length_m * _estimate_heading_rate_rads;
            _ofs_estimate_accel_ned_mss += offset_cross * offset_length_m * _estimate_heading_accel_radss;
        }
    }

    update_dist_and_bearing_to_target();

    _last_estimation_update_ms = now;

    Vector3p current_position_ned_m;
    if (!AP::ahrs().get_relative_position_NED_origin(current_position_ned_m)) {
        _estimate_valid = false;
        return;
    }
    const Vector3p dist_vec_ned_m = _target_pos_ned_m - current_position_ned_m;
    if (is_positive(_dist_max_m.get()) && (dist_vec_ned_m.length() > _dist_max_m)) {
        _estimate_valid = false;
    }
}

//==============================================================================
// Target Information Retrieval Functions
//==============================================================================

bool AP_Follow::get_target_pos_vel_accel_NED_m(Vector3p &pos_ned_m, Vector3f &vel_ned_ms, Vector3f &accel_ned_mss) const
{
    if (!_estimate_valid) {
        return false;
    }
    pos_ned_m = _estimate_pos_ned_m;
    vel_ned_ms = _estimate_vel_ned_ms;
    accel_ned_mss = _estimate_accel_ned_mss;
    return true;
}

bool AP_Follow::get_ofs_pos_vel_accel_NED_m(Vector3p &pos_ofs_ned_m, Vector3f &vel_ofs_ned_ms, Vector3f &accel_ofs_ned_mss) const
{
    if (!_estimate_valid) {
        return false;
    }

    // Hover for 8s after leader failover (RECONNECT_BLOCK_MS).
    // Gives the dead leader time to leave the area before followers converge.
    const uint32_t now_ofs = AP_HAL::millis();
    if (_failover_grace_ms != 0 && (now_ofs - _failover_grace_ms) < _grace_duration_ms) {
        return false;
    }

    Vector3f offset_m = get_circle_offset();

    // Apply offset (direct NED or rotated by leader heading)
    if (offset_m.is_zero() || (_offset_type == AP_FOLLOW_OFFSET_TYPE_NED)) {
        pos_ofs_ned_m = _estimate_pos_ned_m + offset_m.topostype();
        vel_ofs_ned_ms = _estimate_vel_ned_ms;
        accel_ofs_ned_mss = _estimate_accel_ned_mss;
    } else {
        offset_m.xy().rotate(_estimate_heading_rad);
        pos_ofs_ned_m = _estimate_pos_ned_m + offset_m.topostype();
        vel_ofs_ned_ms = _estimate_vel_ned_ms;
        accel_ofs_ned_mss = _estimate_accel_ned_mss;

        const bool valid_kinematic_params = (_accel_max_ne_mss > 0.0f) && (_jerk_max_ne_msss > 0.0f);
        if (valid_kinematic_params) {
            Vector3f offset_cross = offset_m.cross(Vector3f{0.0, 0.0, 1.0});
            float offset_length_m = offset_m.length();
            vel_ofs_ned_ms += offset_cross * offset_length_m * _estimate_heading_rate_rads;
            accel_ofs_ned_mss += offset_cross * offset_length_m * _estimate_heading_accel_radss;
        }
    }

    // Transit altitude: while moving to the slot after entering FOLLOW mode, fly
    // 1m below the formation altitude to pass under existing drones safely.
    //
    // CORREÇÃO DEFINITIVA: A aproximação por baixo (z_offset) SÓ é permitida se a 
    // formação global AINDA NÃO tiver sido estabelecida (ou seja, apenas no Fresh Start).
    // Se !_formation_established for falso (o enxame já voa), esta lógica é completamente ignorada.
    if (!_formation_established && !_split_active && !_failover_active && _follow_entry_ms != 0 && (AP_HAL::millis() - _follow_entry_ms) < 60000U) {
        Vector3p my_pos_ned_m;
        if (AP::ahrs().get_relative_position_NED_origin(my_pos_ned_m)) {
            const float h_dist_m = (pos_ofs_ned_m.xy() - my_pos_ned_m.xy()).tofloat().length();
            const float far_m  = 2.0f;
            const float near_m = 0.5f;
            float z_offset = 0.0f;
            if (h_dist_m >= far_m) {
                z_offset = 1.0f;
            } else if (h_dist_m > near_m) {
                z_offset = (h_dist_m - near_m) / (far_m - near_m);
            }
            if (z_offset > 0.05f) {
                pos_ofs_ned_m.z += (postype_t)z_offset;  // NED +Z = down
                vel_ofs_ned_ms.z   = 0.0f;
                accel_ofs_ned_mss.z = 0.0f;
            }
        }
    }

    return true;
}

bool AP_Follow::get_target_dist_and_vel_NED_m(Vector3f &dist_ned, Vector3f &dist_with_offs, Vector3f &vel_ned)
{
    WITH_SEMAPHORE(_follow_sem);

    if (!_estimate_valid) {
        return false;
    }

    Vector3p current_position_ned_m;
    if (!AP::ahrs().get_relative_position_NED_origin(current_position_ned_m)) {
        return false;
    }

    const Vector3p dist_vec_ned_m = _estimate_pos_ned_m - current_position_ned_m;
    const Vector3p ofs_dist_vec = _ofs_estimate_pos_ned_m - current_position_ned_m;
    dist_ned = dist_vec_ned_m.tofloat();
    dist_with_offs = ofs_dist_vec.tofloat();
    vel_ned = _ofs_estimate_vel_ned_ms;

    return true;
}

bool AP_Follow::get_heading_heading_rate_rad(float &heading_rad, float &heading_rate_rads) const
{
    if (!_estimate_valid) {
        return false;
    }
    heading_rad = _estimate_heading_rad;
    heading_rate_rads = _estimate_heading_rate_rads;
    return true;
}

bool AP_Follow::get_target_location_and_velocity(Location &loc, Vector3f &vel_ned)
{
    WITH_SEMAPHORE(_follow_sem);

    if (!_estimate_valid) {
        return false;
    }
    if (!AP::ahrs().get_location_from_origin_offset_NED(loc, _estimate_pos_ned_m)) {
        return false;
    }
    vel_ned = _estimate_vel_ned_ms;
    return loc.change_alt_frame(_alt_type);
}

bool AP_Follow::get_target_location_and_velocity_ofs(Location &loc, Vector3f &vel_ned)
{
    WITH_SEMAPHORE(_follow_sem);

    if (!_estimate_valid) {
        return false;
    }
    if (!AP::ahrs().get_location_from_origin_offset_NED(loc, _ofs_estimate_pos_ned_m)) {
        return false;
    }
    vel_ned = _ofs_estimate_vel_ned_ms;
    return true;
}

bool AP_Follow::get_target_heading_deg(float &heading_deg)
{
    WITH_SEMAPHORE(_follow_sem);

    if (!_estimate_valid) {
        return false;
    }
    heading_deg = degrees(_estimate_heading_rad);
    return true;
}

bool AP_Follow::get_target_heading_rate_degs(float &heading_rate_degs)
{
    WITH_SEMAPHORE(_follow_sem);

    if (!_estimate_valid) {
        return false;
    }
    heading_rate_degs = degrees(_estimate_heading_rate_rads);
    return true;
}

//==============================================================================
// MAVLink Message Handling
//==============================================================================

void AP_Follow::handle_msg(const mavlink_message_t &msg)
{
    // IMPORTANT: process heartbeats from ALL drones BEFORE the sysid filter.
    // should_handle_message() rejects messages that are not from the leader,
    // but STANDBY needs the leader's heartbeat to monitor the timeout.
    // Since the leader passes the filter, its heartbeat is processed here AND in the switch.
    // Ignore our own messages
    if (msg.sysid == mavlink_system.sysid) {
        return;
    }

    // HEARTBEAT — track all drones (1..SWARM_MAX) for autonomous ALIVE_N computation
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT && msg.sysid >= 1 && msg.sysid <= SWARM_MAX_DRONES) {
        handle_heartbeat(msg);
    }

    // GLOBAL_POSITION_INT — store all drone positions for nearest-slot assignment.
    // Blocked in two cases:
    //  1. Stale heartbeat (≥5s gap) — GPI may arrive before the heartbeat in a
    //     reconnect burst; _drone_reconnect_ms not yet set. Blocking prevents a
    //     ground position from entering the cache.
    //  2. recently_reconnected — the 8s window after the first post-reconnect heartbeat.
    if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT && msg.sysid >= 1 && msg.sysid <= SWARM_MAX_DRONES) {
        mavlink_global_position_int_t gpi;
        mavlink_msg_global_position_int_decode(&msg, &gpi);
        uint8_t idx = msg.sysid - 1;
        uint32_t now = AP_HAL::millis();
        uint32_t hb_last = _drone_heartbeat_ms[idx];
        bool hb_was_stale = (hb_last != 0 && (now - hb_last) >= HEARTBEAT_TIMEOUT_MS);
        uint32_t rc_ms = _drone_reconnect_ms[idx];
        bool recently_reconnected = (rc_ms != 0 && (now - rc_ms) < RECONNECT_BLOCK_MS);
        // Also reject position if the drone is below the airborne threshold — it is still on the
        // ground or just lifting off. The reconnect window may expire before the drone reaches
        // altitude if takeoff is slow, so this ensures ground position never corrupts nearest-slot.
        bool drone_airborne = (gpi.relative_alt > (int32_t)AIRBORNE_ALT_MM);
        if (!hb_was_stale && !recently_reconnected && drone_airborne) {
            _drone_lat[idx]       = gpi.lat;
            _drone_lon[idx]       = gpi.lon;
            _drone_pos_valid[idx] = true;
        } else {
            _drone_pos_valid[idx] = false;
        }
    }

    // STATUSTEXT — parse STANDBY failover announcements directly in C++,
    // without relying on the bridge to interpret and relay NEW_LEADER.
    // This allows Scenario B (dead bridge) to work autonomously.
    if (msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
        mavlink_statustext_t pkt;
        mavlink_msg_statustext_decode(&msg, &pkt);
        uint8_t new_leader = 0, new_standby = 0;
        if (sscanf(pkt.text, "FAILOVER: LEADER=%hhu STANDBY=%hhu", &new_leader, &new_standby) == 2) {
            if (new_leader != mavlink_system.sysid) {
                if (_runtime_sysid != new_leader || !_failover_active) {
                    _dead_leader_sysid = runtime_leader();
                    _runtime_sysid = new_leader;
                    _sysid_used = 0;
                    _estimate_valid = false;
                    _using_follow_target = false;
                    _role = DroneRole::FOLLOWER;
                    _formation_established = true;
                    _failover_active = true;
                    _failover_start_ms = AP_HAL::millis();
                    _is_new_leader = false;
                    _last_leader_heartbeat_ms = AP_HAL::millis();
                    _failover_grace_ms = AP_HAL::millis();
                    // Transit altitude starts when the grace period ends (8s):
                    // drones fly 1m below the target slot during transit.
                    _follow_entry_ms = AP_HAL::millis() + RECONNECT_BLOCK_MS;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                        "Follow: failover C++ → leader=%d", new_leader);
                }
            }
            // STANDBY role is now determined autonomously by auto-STANDBY
        }

        // Periodic leader broadcast ("SWARM: LEADER=X") — a returning drone
        // updates the current leader without needing the bridge.
        // Parse GROUP and COUNT for auto-assignment of drones that missed the split
        {
            uint8_t bc_leader = 0, bc_group = 0, bc_count = 0;
            if (sscanf(pkt.text, "SWARM: LEADER=%hhu GROUP=%hhu COUNT=%hhu",
                       &bc_leader, &bc_group, &bc_count) == 3) {
                if (bc_group >= 1 && bc_group <= 2) {
                    uint8_t idx = bc_group - 1;
                    _group_seen_leader[idx] = bc_leader;
                    _group_seen_count[idx]  = bc_count;
                    _group_seen_ms[idx]     = AP_HAL::millis();
                }
                // Auto-assign: drone has no group and a split is active.
                // Blocked for 5s after merge — prevents stale GROUP= broadcasts from the
                // previous split leader re-activating _split_active on ex-group-B followers
                // whose _my_group_id was just cleared to 0 by handle_merge_command().
                bool merge_blocking_assign = (_merge_block_ms != 0 &&
                    (AP_HAL::millis() - _merge_block_ms) < 5000);
                if (!merge_blocking_assign && _my_group_id == 0 && mavlink_system.sysid != bc_leader) {
                    uint32_t now_auto = AP_HAL::millis();
                    bool have_a = (_group_seen_ms[0] != 0 && (now_auto - _group_seen_ms[0]) < 6000);
                    bool have_b = (_group_seen_ms[1] != 0 && (now_auto - _group_seen_ms[1]) < 6000);
                    // Only assign once we've heard from at least one group (or both)
                    if (have_a || have_b) {
                        uint8_t chosen_group = 0;
                        if (have_a && have_b) {
                            // Join the group with fewer drones; tie → group A
                            chosen_group = (_group_seen_count[1] < _group_seen_count[0]) ? 2 : 1;
                        } else if (have_a) {
                            chosen_group = 1;
                        } else {
                            chosen_group = 2;
                        }
                        _my_group_id   = chosen_group;
                        _split_active  = true;
                        _runtime_sysid = _group_seen_leader[chosen_group - 1];
                        _sysid_used    = 0;
                        _estimate_valid = false;
                        _failover_active = true;
                        _formation_established = false;
                        _grace_duration_ms = RECONNECT_BLOCK_MS;
                        _failover_grace_ms = AP_HAL::millis();
                        _follow_entry_ms   = AP_HAL::millis() + RECONNECT_BLOCK_MS;
                        _came_online_ms    = AP_HAL::millis();
                        _wants_follow_mode = true;
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                            "Split: D%d auto-joined group %d (leader=%d)",
                            mavlink_system.sysid, chosen_group, _runtime_sysid);
                    }
                }
            }
        }

        uint8_t swarm_leader = 0;
        // Ignore SWARM: LEADER from other groups during split, and for 5s after merge
        bool leader_blocked = (_split_active && !is_same_group(msg.sysid)) ||
                              (_merge_block_ms != 0 && (AP_HAL::millis() - _merge_block_ms) < 5000);
        if (!leader_blocked && sscanf(pkt.text, "SWARM: LEADER=%hhu", &swarm_leader) == 1) {
            // Update whenever we're not already in FOLLOW mode tracking this leader.
            // Key case: D4 (ex-leader) comes back in GUIDED mode. Its _runtime_sysid
            // may already equal swarm_leader (auto-detected before dying), so checking
            // _runtime_sysid != swarm_leader would silently skip the mode switch.
            // _in_follow_mode is the authoritative signal: if we're not in FOLLOW mode,
            // we always need to switch, regardless of _runtime_sysid.
            bool need_switch = !_in_follow_mode || (_runtime_sysid != swarm_leader);
            bool leader_changed = (_runtime_sysid != swarm_leader);
            if (swarm_leader != 0 && swarm_leader != mavlink_system.sysid) {
                if (leader_changed) {
                    // Leader changed: full reset so we re-acquire the new leader's position
                    _runtime_sysid = swarm_leader;
                    _sysid_used = 0;
                    _estimate_valid = false;
                    _role = DroneRole::FOLLOWER;
                    _is_new_leader = false;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: current leader = D%d (SWARM broadcast)", swarm_leader);
                }
                // Always update these on every SWARM broadcast
                _failover_active = true;
                _formation_established = true;
                _last_leader_heartbeat_ms = AP_HAL::millis();
                if (need_switch) {
                    _wants_follow_mode = true;
                }
            }
        }

        // SWARM: SPLIT A=l1,s1,f1 B=l2,s2,f2
        if (strncmp(pkt.text, "SWARM: SPLIT", 12) == 0) {
            handle_split_command(pkt.text);
        }

        // SWARM: MERGE LEADER=X
        if (strncmp(pkt.text, "SWARM: MERGE", 12) == 0) {
            handle_merge_command(pkt.text);
        }

        return;
    }

    // Timeout e reset de sysid automático
    if ((_last_location_update_ms == 0) ||
        (AP_HAL::millis() - _last_location_update_ms > AP_FOLLOW_SYSID_TIMEOUT_MS)) {
        // Don't reset _runtime_sysid if it was set by a SWARM/FAILOVER broadcast
        // (_failover_active=true). FOLL_SYSID=0 auto-detect must not override the
        // manually-assigned leader after a drone returns from being offline.
        if (_automatic_sysid && !_failover_active) {
            _runtime_sysid = 0;
            _sysid_used = 0;
        }
        _estimate_valid = false;
        _using_follow_target = false;
    }

    if (!should_handle_message(msg)) {
        return;
    }

    bool updated = false;

    switch (msg.msgid) {
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        updated = handle_global_position_int_message(msg);
        break;
    }
    case MAVLINK_MSG_ID_FOLLOW_TARGET: {
        updated = handle_follow_target_message(msg);
        break;
    }
    case MAVLINK_MSG_ID_HEARTBEAT: {
        // Leader heartbeat — already handled above; case here prevents the default branch
        break;
    }
    case MAVLINK_MSG_ID_NAMED_VALUE_INT: {
        mavlink_named_value_int_t pkt;
        mavlink_msg_named_value_int_decode(&msg, &pkt);

        // ALIVE_N and ALIVE_IDS are ignored — _alive_count and _alive_ids_mask are
        // computed locally by update_alive_state() from received heartbeats.
        // Bridge override caused wrong counts when apply_failover() included dead
        // drones in state["followers"].
        if (strncmp(pkt.name, "NEW_LEADER", 10) == 0) {
            uint8_t current_swarm_leader = (uint8_t)pkt.value;

            if (current_swarm_leader != mavlink_system.sysid) {
                if (_runtime_sysid != current_swarm_leader || !_failover_active) {
                    _dead_leader_sysid = runtime_leader();
                    _runtime_sysid = current_swarm_leader;
                    _sysid_used = 0;
                    _estimate_valid = false;
                    _using_follow_target = false;

                    _role = DroneRole::FOLLOWER;
                    _failover_active = true;
                    _formation_established = true;
                    _failover_start_ms = AP_HAL::millis();
                    _is_new_leader = false;
                    _last_leader_heartbeat_ms = AP_HAL::millis();
                    _follow_entry_ms = AP_HAL::millis() + RECONNECT_BLOCK_MS;

                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: following Drone %d (circular formation)", current_swarm_leader);
                }
            } else {
                // I AM THE LEADER — full failover state reset
                if (_failover_active || _role != DroneRole::LEADER) {
                    _failover_active = false;
                    _dead_leader_sysid = 0;
                    _role = DroneRole::LEADER;
                    _runtime_sysid = mavlink_system.sysid;

                    // Reset alive counters — will be recomputed
                    _alive_count = 0;
                    _alive_ids_mask = 0;

                    // Clear stale heartbeats so they don't skew the initial count
                    uint32_t now = AP_HAL::millis();
                    for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
                        if (i != mavlink_system.sysid - 1) {
                            if (_drone_heartbeat_ms[i] != 0 && (now - _drone_heartbeat_ms[i]) > HEARTBEAT_TIMEOUT_MS) {
                                _drone_heartbeat_ms[i] = 0;
                            }
                        }
                    }
                    
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: returned as LEADER, failover reset");
                }
            }
        }
        
        else if (strncmp(pkt.name, "NEW_STANDB", 10) == 0) {
            uint8_t new_standby_sysid = (uint8_t)pkt.value;
            if (new_standby_sysid == mavlink_system.sysid) {
                if (_role != DroneRole::STANDBY) {
                    _role = DroneRole::STANDBY;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: I am the new STANDBY");
                }
            }
        }
        // ALIVE_IDS ignored — see ALIVE_N comment above.
        break;
    }
    }

    if (updated) {
        if (estimate_error_too_large()) {
            _estimate_valid = false;
        }
#if HAL_LOGGING_ENABLED
        Log_Write_FOLL();
#endif
    }
}

bool AP_Follow::should_handle_message(const mavlink_message_t &msg) const
{
    if (!_enabled) {
        return false;
    }
    
    // Accept messages from the bridge (SYSID=254)
    if (msg.sysid == 254) {
        return true;
    }

    if (msg.sysid == mavlink_system.sysid) {
        return false;
    }

    if (runtime_leader() != 0 && msg.sysid != runtime_leader()) {
        return false;
    }
    
    return true;
}

bool AP_Follow::estimate_error_too_large() const
{
    const float timeout_sec = _timeout;

    const float pos_thresh_horiz_m = _accel_max_ne_mss.get() * sq(timeout_sec * 0.5);
    const float pos_thresh_vert_m  = _accel_max_d_mss.get()  * sq(timeout_sec * 0.5);

    const float vel_thresh_horiz_ms = calc_max_velocity_change(_accel_max_ne_mss.get(), _jerk_max_ne_msss.get(), timeout_sec);
    const float vel_thresh_vert_ms  = calc_max_velocity_change(_accel_max_d_mss.get(), _jerk_max_d_msss.get(), timeout_sec);

    const Vector3f pos_error = _estimate_pos_ned_m.tofloat() - _target_pos_ned_m.tofloat();
    const Vector3f vel_error = _estimate_vel_ned_ms - _target_vel_ned_ms;

    const bool pos_horiz_bad = pos_error.xy().length() > pos_thresh_horiz_m;
    const bool vel_horiz_bad = vel_error.xy().length() > vel_thresh_horiz_ms;
    const bool pos_vert_bad  = fabsf(pos_error.z) > pos_thresh_vert_m;
    const bool vel_vert_bad  = fabsf(vel_error.z) > vel_thresh_vert_ms;

    return pos_horiz_bad || vel_horiz_bad || pos_vert_bad || vel_vert_bad;
}

float AP_Follow::calc_max_velocity_change(float accel_max, float jerk_max, float timeout_sec) const
{
    const float t_jerk = accel_max / jerk_max;
    const float t_total_jerk = 2.0f * t_jerk;

    if (timeout_sec >= t_total_jerk) {
        const float t_const = timeout_sec - t_total_jerk;
        const float delta_v_jerk = 0.5f * accel_max * t_jerk;
        const float delta_v_const = accel_max * t_const;
        return 2.0f * delta_v_jerk + delta_v_const;
    } else {
        const float t_half = timeout_sec * 0.5f;
        return 0.5f * jerk_max * sq(t_half);
    }
}

bool AP_Follow::handle_global_position_int_message(const mavlink_message_t &msg)
{
    // When split is active, ignore position updates from drones in other groups
    if (!is_same_group(msg.sysid)) return false;

    mavlink_global_position_int_t packet;
    mavlink_msg_global_position_int_decode(&msg, &packet);

    if ((packet.lat == 0 && packet.lon == 0)) {
        return false;
    }
    if (_using_follow_target) {
        return false;
    }

    Location target_location;
    target_location.lat = packet.lat;
    target_location.lng = packet.lon;

    switch((Location::AltFrame)_alt_type) {
        case Location::AltFrame::ABSOLUTE:
            target_location.set_alt_cm(packet.alt * 0.1, Location::AltFrame::ABSOLUTE);
            break;
        case Location::AltFrame::ABOVE_HOME:
            target_location.set_alt_cm(packet.relative_alt * 0.1, Location::AltFrame::ABOVE_HOME);
            break;
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane) || APM_BUILD_TYPE(APM_BUILD_ArduCopter)
        case Location::AltFrame::ABOVE_TERRAIN:
            target_location.set_alt_cm(packet.alt * 0.1, Location::AltFrame::ABSOLUTE);
            if (!target_location.change_alt_frame(Location::AltFrame::ABOVE_TERRAIN)) {
                return false;
            }
            break;
#endif
        default:
            return false;
    }

    Vector3p target_pos_neu_m;
    if (!target_location.get_vector_from_origin_NEU_m(target_pos_neu_m)) {
        return false;
    }

    if (packet.hdg <= 36000) {
        _target_heading_deg = packet.hdg * 0.01f;
    } else if (_offset_type == AP_FOLLOW_OFFSET_TYPE_RELATIVE) {
        return false;
    } else {
        _target_heading_rate_degs = 0.0f;
    }

    _target_pos_ned_m.xy() = target_pos_neu_m.xy();
    _target_pos_ned_m.z = -target_pos_neu_m.z;

    _target_vel_ned_ms.x = packet.vx * 0.01f;
    _target_vel_ned_ms.y = packet.vy * 0.01f;
    _target_vel_ned_ms.z = packet.vz * 0.01f;

    _target_accel_ned_mss.zero();

    _last_location_update_ms = _jitter.correct_offboard_timestamp_msec(packet.time_boot_ms, AP_HAL::millis());

    if (_sysid.get() == 0 && _runtime_sysid == 0) {
        _runtime_sysid = msg.sysid;
        _sysid_used = 0;
        _estimate_valid = false;
        _automatic_sysid = true;
    }

    return true;
}

bool AP_Follow::handle_follow_target_message(const mavlink_message_t &msg)
{
    mavlink_follow_target_t packet;
    mavlink_msg_follow_target_decode(&msg, &packet);

    if ((packet.lat == 0 && packet.lon == 0)) {
        return false;
    }
    if ((packet.est_capabilities & (1<<0)) == 0) {
        return false;
    }

    const Location target_location {
        packet.lat,
        packet.lon,
        int32_t(packet.alt * 100),
        Location::AltFrame::ABSOLUTE
    };

    Vector3p target_pos_neu_m;
    if (!target_location.get_vector_from_origin_NEU_m(target_pos_neu_m)) {
        return false;
    }

    Location origin;
    if (!AP::ahrs().get_origin(origin)) {
        return false;
    }

    if (packet.est_capabilities & (1 << 3)) {
        Quaternion q{packet.attitude_q[0], packet.attitude_q[1], packet.attitude_q[2], packet.attitude_q[3]};
        float roll, pitch, yaw;
        q.to_euler(roll, pitch, yaw);
        _target_heading_deg = wrap_360(degrees(yaw));

        Matrix3f R;
        q.rotation_matrix(R);
        Vector3f omega_body = Vector3f{packet.rates[0], packet.rates[1], packet.rates[2]};
        Vector3f omega_world = R * omega_body;
        _target_heading_rate_degs = degrees(omega_world.z);
    } else if (_offset_type == AP_FOLLOW_OFFSET_TYPE_RELATIVE) {
        return false;
    } else {
        _target_heading_rate_degs = 0.0f;
    }

    _target_pos_ned_m.xy() = target_pos_neu_m.xy();
    _target_pos_ned_m.z = -packet.alt + origin.alt * 0.01;

    if (packet.est_capabilities & (1<<1)) {
        _target_vel_ned_ms.x = packet.vel[0];
        _target_vel_ned_ms.y = packet.vel[1];
        _target_vel_ned_ms.z = packet.vel[2];
    } else {
        _target_vel_ned_ms.zero();
    }

    if (packet.est_capabilities & (1 << 2)) {
        _target_accel_ned_mss.x = packet.acc[0];
        _target_accel_ned_mss.y = packet.acc[1];
        _target_accel_ned_mss.z = packet.acc[2];
    } else {
        _target_accel_ned_mss.zero();
    }

    _last_location_update_ms = _jitter.correct_offboard_timestamp_msec(packet.timestamp, AP_HAL::millis());

    if (_sysid.get() == 0 && _runtime_sysid == 0) {
        _runtime_sysid = msg.sysid;
        _automatic_sysid = true;
    }

    _using_follow_target = true;
    return true;
}

//==============================================================================
// Offset Initialization and Adjustment
//==============================================================================

void AP_Follow::init_offsets_if_required()
{
    if (!_offset_m.get().is_zero()) {
        return;
    }
    _offsets_were_zero = true;

    if (!_estimate_valid) {
        return;
    }

    Vector3p current_position_ned_m;
    if (!AP::ahrs().get_relative_position_NED_origin(current_position_ned_m)) {
        return;
    }
    Vector3f dist_vec_ned_m = (_target_pos_ned_m - current_position_ned_m).tofloat();
    // Do not capture the vertical offset: FOLL_OFS_Z=0 means same altitude as the leader.
    // Without this, a drone that re-entered at a different altitude would stay stuck below the formation.
    dist_vec_ned_m.z = 0.0f;

    if ((_offset_type == AP_FOLLOW_OFFSET_TYPE_RELATIVE)) {
        _offset_m.set(rotate_vector(-dist_vec_ned_m, -degrees(_estimate_heading_rad)));
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Relative follow offset loaded");
    } else {
        _offset_m.set(-dist_vec_ned_m);
        _offset_type.set(AP_FOLLOW_OFFSET_TYPE_NED);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "N-E-D follow offset loaded");
    }
}

Vector3f AP_Follow::rotate_vector(const Vector3f &vec, float angle_deg) const
{
    Vector3f ret = vec;
    ret.xy().rotate(radians(angle_deg));
    return ret;
}

void AP_Follow::clear_offsets_if_required()
{
    if (_offsets_were_zero) {
        _offset_m.set(Vector3f());
        _offsets_were_zero = false;
    }
}

//==============================================================================
// Distance and Bearing Management
//==============================================================================

void AP_Follow::clear_dist_and_bearing_to_target()
{
    _dist_to_target_m = 0.0f;
    _bearing_to_target_deg = 0.0f;
}


void AP_Follow::update_dist_and_bearing_to_target()
{
    Vector3p current_position_ned_m;
    if (!AP::ahrs().get_relative_position_NED_origin(current_position_ned_m)) {
        clear_dist_and_bearing_to_target();
    } else {
        current_position_ned_m.z = -current_position_ned_m.z;
        current_position_ned_m *= 0.01;

        const Vector3p ofs_dist_vec = _ofs_estimate_pos_ned_m - current_position_ned_m;

        if (ofs_dist_vec.xy().is_zero()) {
            clear_dist_and_bearing_to_target();
        } else {
            _dist_to_target_m = ofs_dist_vec.xy().length();
            _bearing_to_target_deg = degrees(ofs_dist_vec.xy().angle());
        }
    }
}

//==============================================================================
// Failover Helpers
//==============================================================================

// Returns true if the leader has stopped sending heartbeats beyond the configured timeout.
// Returns false if no heartbeat has ever been received (system still starting up).
bool AP_Follow::check_leader_heartbeat_timeout() const
{
    if (_last_leader_heartbeat_ms == 0) {
        return false;
    }
    // Grace period after coming back online: wait 10s before triggering failover.
    // The leader sends SWARM: LEADER=X when it detects this drone's heartbeat,
    // which sets _failover_active=true and demotes us from STANDBY to FOLLOWER.
    // Without this guard, a stale _last_leader_heartbeat_ms fires the timeout
    // immediately if init() ran before handle_heartbeat() cleared it.
    if (_came_online_ms != 0 && (AP_HAL::millis() - _came_online_ms) < CAME_ONLINE_WINDOW_MS) {
        return false;
    }
    return (AP_HAL::millis() - _last_leader_heartbeat_ms) > (uint32_t)(_timeout * 1000.0f);
}

// Processes every incoming heartbeat for swarm state tracking.
void AP_Follow::handle_heartbeat(const mavlink_message_t &msg)
{
    uint32_t now = AP_HAL::millis();

    // Track last heartbeat from any drone — used to detect if WE were offline.
    // A returning drone has a stale _last_any_heartbeat_ms; a continuously-online
    // leader has a recent one (< 8s).
    uint32_t last_any = _last_any_heartbeat_ms;
    _last_any_heartbeat_ms = now;

    // Detect re-entry after being offline (not initial startup where last_any==0).
    // _came_online_ms blocks SWARM broadcasts for 8s so we receive the real leader's
    // broadcast before potentially announcing ourselves as leader.
    // was_offline: either ≥8s gap in heartbeats, OR last_any==0 while holding LEADER role.
    // The second case occurs when a drone disarms (reset_last_heartbeat_ms() sets
    // _last_any_heartbeat_ms=0) and then reconnects. Because last_any is 0, the first
    // heartbeat after re-arm would not trigger the ≥8s check — but the drone may still
    // hold _role==LEADER from before the disarm, which must be cleared immediately.
    bool was_offline = (last_any != 0 && (now - last_any) >= RECONNECT_BLOCK_MS) ||
                       (last_any == 0 && _role == DroneRole::LEADER);
    if (was_offline) {
        _came_online_ms = now;
        // Reset leader heartbeat timestamp so check_leader_heartbeat_timeout() starts
        // fresh. Without this, a stale pre-isolation timestamp causes the STANDBY drone
        // to immediately assume leadership before it receives the SWARM broadcast.
        _last_leader_heartbeat_ms = 0;
        // An ex-leader that GENUINELY went offline (last_any==0, set by reset_last_heartbeat_ms
        // on disarm) cannot know if it is still the leader — demote so the real leader's SWARM
        // broadcast can correct it. Without this reset, the ex-leader broadcasts "SWARM: LEADER=me"
        // after the 8s block expires, causing the real leader to demote itself.
        // Do NOT demote a leader that was merely the sole survivor (last_any != 0 but stale):
        // that drone was continuously running and IS still the rightful leader.
        if (last_any == 0 && _role == DroneRole::LEADER) {
            _role = DroneRole::FOLLOWER;
        }
        // Invalidate cached positions for all other drones — they moved while we were
        // offline. Stale positions cause get_nearest_slot_index() to run on us with bad
        // data while the existing follower (no fresh GPI for us yet) falls back to
        // get_my_formation_index(). The two algorithms disagree → both drones target
        // the same slot instead of being 180° apart. Clearing forces both to use
        // get_my_formation_index() consistently until fresh GPI arrives (~250ms).
        for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
            if (i != (uint8_t)(mavlink_system.sysid - 1)) {
                _drone_pos_valid[i] = false;
            }
        }
    }
    bool i_was_online = (last_any != 0 && (now - last_any) < RECONNECT_BLOCK_MS);

    if (msg.sysid >= 1 && msg.sysid <= SWARM_MAX_DRONES) {
        // When split is active, ignore heartbeats from drones in other groups
        if (!is_same_group(msg.sysid)) return;

        uint8_t idx = msg.sysid - 1;
        uint32_t last = _drone_heartbeat_ms[idx];

        // Store custom_mode for heartbeat-based leader detection
        mavlink_heartbeat_t hb_pkt;
        mavlink_msg_heartbeat_decode(&msg, &hb_pkt);
        _drone_custom_mode[idx] = (uint8_t)(hb_pkt.custom_mode & 0xFF);

        // If this drone's heartbeat was stale (it was offline), its cached position
        // is stale too. Invalidate it so get_nearest_slot_index() falls back to
        // get_my_formation_index() — the same algorithm the returning drone uses
        // (which cleared ALL others' caches on reconnect). Both sides must use the
        // same algorithm or they target the same slot instead of 180° apart.
        if (last != 0 && (now - last) >= HEARTBEAT_TIMEOUT_MS) {
            _drone_pos_valid[idx] = false;
            _drone_reconnect_ms[idx] = now;
        }

        // Only send immediate SWARM broadcast if we were continuously online AND
        // we haven't just come back from being offline (grace window).
        bool recently_came_online = (_came_online_ms != 0 && (now - _came_online_ms) < RECONNECT_BLOCK_MS);
        if (_role == DroneRole::LEADER && last != 0 && (now - last) > HEARTBEAT_TIMEOUT_MS &&
            i_was_online && !recently_came_online) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SWARM: LEADER=%d", mavlink_system.sysid);
            _last_leadership_broadcast_ms = now;
        }

        _drone_heartbeat_ms[idx] = now;
    }

    if (msg.sysid == runtime_leader()) {
        _last_leader_heartbeat_ms = now;
    }
}

void AP_Follow::update_alive_state()
{
    // Update own position from AHRS
    uint8_t self = mavlink_system.sysid;
    if (self >= 1 && self <= SWARM_MAX_DRONES) {
        Location own_loc;
        if (AP::ahrs().get_location(own_loc)) {
            _drone_lat[self - 1] = own_loc.lat;
            _drone_lon[self - 1] = own_loc.lng;
            _drone_pos_valid[self - 1] = true;
        }
    }

    uint32_t now = AP_HAL::millis();
    uint8_t leader = runtime_leader();

    // If leader is unknown (runtime_leader()==0, e.g. D4 reconnected but has not yet
    // received the SWARM broadcast with the current leader), exclude all other drones
    // from the count — avoids counting the real leader as a follower and going to the
    // wrong position. count=1 → count=4 in get_circle_offset(), slot 0 = safe position.
    if (leader == 0 && _role != DroneRole::LEADER) {
        uint8_t s = mavlink_system.sysid;
        if (s >= 1 && s <= SWARM_MAX_DRONES) {
            _alive_count = 1;
            _alive_ids_mask = (1 << (s - 1));
        }
        return;
    }

    uint8_t count = 0;
    uint8_t mask = 0;

    // If I am the LEADER and failover is inactive, count includes ALL alive drones
    // (including the leader itself, counted separately below)
    bool is_leader_reset = (leader == mavlink_system.sysid && !_failover_active);

    for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
        if (!is_leader_reset && id == leader) continue;

        // Ghost avoidance: exclude the dead leader for HEARTBEAT_TIMEOUT_MS after failover.
        // After this window, normal heartbeat timeout handles it.
        // This allows the dead leader to rejoin the formation when it returns.
        bool ghost_window_active = _failover_active && _dead_leader_sysid != 0 &&
            (now - _failover_start_ms) < HEARTBEAT_TIMEOUT_MS;
        if (ghost_window_active && id == _dead_leader_sysid) {
            continue;
        }
        
        if (id == mavlink_system.sysid) {
            count++;
            mask |= (1 << (id - 1));
            continue;
        }
        
        if (_drone_heartbeat_ms[id - 1] == 0) continue;
        if ((now - _drone_heartbeat_ms[id - 1]) > HEARTBEAT_TIMEOUT_MS) continue;

        // Only count drones that have a valid (airborne) position.
        // A reconnecting drone has its position blocked until it rises above 3m.
        // Without this guard the formation count increases immediately on heartbeat,
        // forcing all existing drones to new rank-based slots before the newcomer
        // is even in the air — which looks like they're "going toward" it.
        if (!_drone_pos_valid[id - 1]) continue;

        count++;
        mask |= (1 << (id - 1));
    }
    
    // When the leader is resetting, it was not excluded from the loop above —
    // followers were already counted. Now add the leader to the mask.
    if (is_leader_reset) {
        mask |= (1 << (leader - 1));
        // count remains the number of followers, not including the leader
    }

    // Isolation detection for the LEADER: checks whether other drones' heartbeats
    // stopped simultaneously (isolation = iptables/network) or gradually (natural death).
    // Does not use 'count' because with is_leader_reset=true the leader counts itself,
    // keeping count>=1 and never triggering count==0.
    // Instead, examines _drone_heartbeat_ms[] directly for all OTHER drones.
    if (_role == DroneRole::LEADER) {
        bool any_other_alive = false;
        uint32_t min_hb = UINT32_MAX, max_hb = 0;
        uint8_t n_stale = 0;
        for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
            if (id == mavlink_system.sysid) continue;
            // For failover leaders: exclude the previous leader from the calculation.
            // The previous leader died — that is natural succession, not isolation.
            // Only the true followers count for real isolation detection.
            if (_became_leader_ms != 0 && id == _prev_leader_sysid) continue;
            uint32_t hb = _drone_heartbeat_ms[id - 1];
            if (hb == 0) continue;
            if ((now - hb) <= HEARTBEAT_TIMEOUT_MS) {
                any_other_alive = true;
                break;
            }
            // Recently stale (within ISOLATION_STALE_MS) — include in spread calculation
            if ((now - hb) < ISOLATION_STALE_MS) {
                if (hb < min_hb) min_hb = hb;
                if (hb > max_hb) max_hb = hb;
                n_stale++;
            }
        }
        if (any_other_alive) {
            _isolation_suspected = false;
        } else if (n_stale >= 2) {
            // n≥2: spread < ISOLATION_SPREAD_MS → stopped simultaneously → real isolation.
            //       spread ≥ ISOLATION_SPREAD_MS → stopped gradually → natural death → stay in GUIDED.
            _isolation_suspected = (max_hb - min_hb) < ISOLATION_SPREAD_MS;
        } else if (n_stale == 1) {
            // With 1 stale drone it is impossible to distinguish natural death from isolation.
            // GCS failsafe (FS_GCS_ENABLE) handles real isolation — no RTL here.
            _isolation_suspected = false;
        }
        // n_stale == 0: no other drone ever known — keep current value.
    }

    if (count != _alive_count || mask != _alive_ids_mask) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: alive=%d mask=0x%02x leader=%d failover=%d",
                      count, mask, leader, _failover_active);
        // Follower died → transit altitude starts immediately when formation shrinks.
        if (_role != DroneRole::LEADER && _alive_count > 0 && count < _alive_count) {
            _follow_entry_ms = now;  // transit altitude starts immediately when formation shrinks
        }
    }
    _alive_count = count;
    _alive_ids_mask = mask;

    if (_role != DroneRole::LEADER) {
        // Decentralised auto-STANDBY: each drone independently determines its role
        // from local heartbeats only — no bridge dependency.
        // Rule: highest-priority alive non-leader drone is always STANDBY.
        uint8_t expected_standby = 0;
        for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
            uint8_t id = STANDBY_PRIORITY[i];
            if (id == leader) continue;
            if (id == mavlink_system.sysid) {
                expected_standby = id;
                break;
            }
            if (_drone_heartbeat_ms[id - 1] != 0 &&
                (now - _drone_heartbeat_ms[id - 1]) < HEARTBEAT_TIMEOUT_MS) {
                expected_standby = id;
                break;
            }
        }

        if (expected_standby == mavlink_system.sysid && _role != DroneRole::STANDBY) {
            _role = DroneRole::STANDBY;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: STANDBY (highest priority alive, SYSID=%d)",
                          mavlink_system.sysid);
        } else if (expected_standby != mavlink_system.sysid && _role == DroneRole::STANDBY) {
            _role = DroneRole::FOLLOWER;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Follow: demoted to FOLLOWER (D%d has priority)",
                          expected_standby);
        }
    }

    // Heartbeat-based leader detection for drones that have lost track of their leader
    // after a failover. Only fires when _failover_active=true (a SWARM/FAILOVER broadcast
    // was received), meaning the FOLL_SYSID leader is no longer valid and we need to
    // track a new runtime leader. On fresh start or post-disarm reset with no failover
    // history, followers simply wait for the FOLL_SYSID leader — no dynamic scanning.
    // This prevents circular leader assignment (D1→D2, D2→D1) when drones restart
    // sequentially and the configured leader hasn't reconnected yet.
    if (_role != DroneRole::LEADER) {
        uint8_t cur_leader = runtime_leader();
        bool can_do_discovery = _failover_active;
        bool leader_truly_unknown = can_do_discovery && (
            (cur_leader == 0) ||
            (cur_leader <= SWARM_MAX_DRONES && (
                _drone_heartbeat_ms[cur_leader - 1] == 0 ||
                _drone_custom_mode[cur_leader - 1] == CUSTOM_MODE_RTL ||
                _drone_custom_mode[cur_leader - 1] == CUSTOM_MODE_LAND
            )));
        // Block heartbeat-based leader detection for 5s after merge to avoid
        // electing D5 (still showing GUIDED in stale heartbeat) as leader
        bool merge_blocking = (_merge_block_ms != 0 && (now - _merge_block_ms) < 5000);
        if (leader_truly_unknown && !merge_blocking) {
            for (uint8_t id = 1; id <= SWARM_MAX_DRONES; id++) {
                if (id == mavlink_system.sysid) continue;
                if (_drone_heartbeat_ms[id - 1] == 0) continue;
                if ((now - _drone_heartbeat_ms[id - 1]) > HEARTBEAT_TIMEOUT_MS) continue;
                if (!is_same_group(id)) continue;
                if (_drone_custom_mode[id - 1] == CUSTOM_MODE_GUIDED) {
                    if (_runtime_sysid != id) {
                        _runtime_sysid = id;
                        _sysid_used = 0;
                        _estimate_valid = false;
                        _failover_active = true;
                        if (!_in_follow_mode) {
                            _wants_follow_mode = true;
                        }
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                            "Follow: leader D%d (heartbeat)", id);
                    }
                    break;
                }
            }
        }
    }
}

// Broadcasts a leadership change via STATUSTEXT.
// The Python bridge detects "FAILOVER: LEADER=X STANDBY=Y" and relays
// NAMED_VALUE_INT "NEW_LEADER" and "NEW_STANDBY" to all followers.
void AP_Follow::broadcast_leadership_change(uint8_t new_leader, uint8_t new_standby)
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
        "FAILOVER: LEADER=%d STANDBY=%d", new_leader, new_standby);
}

//==============================================================================
// Logging
//==============================================================================

#if HAL_LOGGING_ENABLED
void AP_Follow::Log_Write_FOLL()
{
    Location loc_estimate{};
    Vector3f vel_estimate;
    UNUSED_RESULT(get_target_location_and_velocity(loc_estimate, vel_estimate));

    Location target_location;
    UNUSED_RESULT(AP::ahrs().get_location_from_origin_offset_NED(target_location, _target_pos_ned_m));

    AP::logger().WriteStreaming("FOLL",
                                "TimeUS,Lat,Lon,Alt,VelN,VelE,VelD,LatE,LonE,AltE,FrmE",
                                "sDUmnnnDUm-",
                                "F--B000--B-",
                                "QLLifffLLib",
                                AP_HAL::micros64(),
                                target_location.lat,
                                target_location.lng,
                                target_location.alt,
                                (double)_target_vel_ned_ms.x,
                                (double)_target_vel_ned_ms.y,
                                (double)_target_vel_ned_ms.z,
                                loc_estimate.lat,
                                loc_estimate.lng,
                                loc_estimate.alt,
                                loc_estimate.get_alt_frame());
}
#endif

//==============================================================================
// Accessors and Helpers
//==============================================================================

bool AP_Follow::have_target(void) const
{
    if (!_enabled) {
        return false;
    }
    if ((_last_location_update_ms == 0) ||
        ((AP_HAL::millis() - _last_location_update_ms) > (uint32_t)(_timeout * 1000.0f))) {
        return false;
    }
    return true;
}

//==============================================================================
// Split / Merge
//==============================================================================

// Parses "SWARM: SPLIT A=l1,s1,f1[,...] B=l2,s2,f2[,...]"
// First sysid of each group = leader, second = standby, rest = followers.
void AP_Follow::handle_split_command(const char *text)
{
    uint8_t a[SWARM_MAX_DRONES], b[SWARM_MAX_DRONES];
    uint8_t na = 0, nb = 0;

    const char *pa = strstr(text, "A=");
    const char *pb = strstr(text, "B=");
    if (!pa || !pb) return;

    // parse group A
    pa += 2;
    while (*pa && *pa != ' ' && na < SWARM_MAX_DRONES) {
        a[na++] = (uint8_t)atoi(pa);
        while (*pa && *pa != ',' && *pa != ' ') pa++;
        if (*pa == ',') pa++;
    }

    // parse group B
    pb += 2;
    while (*pb && *pb != ' ' && nb < SWARM_MAX_DRONES) {
        b[nb++] = (uint8_t)atoi(pb);
        while (*pb && *pb != ',' && *pb != ' ') pb++;
        if (*pb == ',') pb++;
    }

    if (na < 2 || nb < 2) return;

    // assign groups
    memset(_drone_group, 0, sizeof(_drone_group));
    for (uint8_t i = 0; i < na; i++) {
        if (a[i] >= 1 && a[i] <= SWARM_MAX_DRONES) _drone_group[a[i]-1] = 1;
    }
    for (uint8_t i = 0; i < nb; i++) {
        if (b[i] >= 1 && b[i] <= SWARM_MAX_DRONES) _drone_group[b[i]-1] = 2;
    }

    _group_leader[0]  = a[0];
    _group_standby[0] = a[1];
    _group_leader[1]  = b[0];
    _group_standby[1] = b[1];

    // set this drone's group — use mavlink_system.sysid as fallback when _my_sysid not yet set (GUIDED mode)
    uint8_t effective_sysid = (_my_sysid >= 1) ? _my_sysid : mavlink_system.sysid;
    if (effective_sysid >= 1 && effective_sysid <= SWARM_MAX_DRONES) {
        _my_group_id = _drone_group[effective_sysid - 1];
    }

    _split_active = true;

    // Clear heartbeat timestamps for drones in other groups so _alive_count
    // is immediately correct instead of waiting for HEARTBEAT_TIMEOUT_MS (~5s)
    for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
        uint8_t sysid = i + 1;
        if (!is_same_group(sysid)) {
            _drone_heartbeat_ms[i] = 0;
            _drone_pos_valid[i]    = false;
        }
    }

    // Update runtime leader to this drone's group leader and set hover grace
    // Update runtime leader to this drone's group leader and set hover grace
    // Update runtime leader to this drone's group leader and set hover grace
    if (_my_group_id >= 1 && _my_group_id <= 2) {
        uint8_t my_leader = _group_leader[_my_group_id - 1];
        if (my_leader != mavlink_system.sysid) {
            _runtime_sysid = my_leader;
            _sysid_used = 0;
            _estimate_valid = false;
            _failover_active = true;
            _formation_established = false;
            // Reset any previous LEADER role — a previous merge leader (e.g. D4) that is
            // now a follower in this split must not keep broadcasting SWARM: LEADER=<self>.
            _role = DroneRole::FOLLOWER;
            _is_new_leader = false;
            _grace_duration_ms = (_my_group_id == 2) ? SPLIT_GRACE_B_MS : SPLIT_GRACE_A_MS;
            _failover_grace_ms = AP_HAL::millis();
            _follow_entry_ms   = AP_HAL::millis() + _grace_duration_ms;
            _wants_follow_mode = true;
            
            // All non-leaders follow at the same altitude as their group leader (z=0).
            // Group B altitude separation comes from the B leader's separation maneuver (descends 1m).
            Vector3f ofs = _offset_m.get();
            ofs.z = 0.0f;
            _offset_m.set(ofs);
            _offsets_were_zero = false;
        }
    } else if (_my_group_id == 0) {
        // This drone is not assigned to any group — should not happen but handle gracefully
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Split: D%d not assigned to any group", mavlink_system.sysid);
    }

    // Reset Group B grace descent so it re-captures altitude on next run() call
    _split_b_hover_set = false;

    // Group A leader: if in FOLLOW mode, switch to GUIDED
    if (_my_group_id == 1 && effective_sysid == _group_leader[0]) {
        _role          = DroneRole::LEADER;
        _is_new_leader = true;
        _runtime_sysid = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Split: A leader D%d → GUIDED", mavlink_system.sysid);
    }

    // New group B leader: start separation maneuver.
    // _wants_follow_mode ensures the switch to FOLLOW mode even if this drone is
    // currently in GUIDED mode (e.g. it was the original swarm leader).
    if (_my_group_id == 2 && effective_sysid == _group_leader[1]) {
        _split_sep_phase      = 1;
        _split_sep_start_ms   = AP_HAL::millis();
        _split_sep_origin_set = false;  // mode_follow will set origin on first run
        _wants_follow_mode    = true;   // enter FOLLOW mode to execute the maneuver
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Split: B leader — starting separation");
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
        "Swarm: split active — I am in group %d", _my_group_id);
}

void AP_Follow::handle_merge_command(const char *text)
{
    // Parse "SWARM: MERGE LEADER=X"
    uint8_t global_leader = 0;
    const char *p = strstr(text, "LEADER=");
    if (p) {
        global_leader = (uint8_t)atoi(p + 7);
    }
    if (global_leader == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Swarm: merge ignored — no LEADER specified");
        return;
    }

    // Capture group state BEFORE clearing — needed to decide if merge leader must ascend
    uint8_t pre_merge_sysid = (_my_sysid >= 1) ? _my_sysid : mavlink_system.sysid;
    bool was_group_b_leader = (_split_active &&
                               _my_group_id == 2 &&
                               pre_merge_sysid == global_leader);

    _split_active = false;
    _my_group_id  = 0;
    memset(_drone_group,   0, sizeof(_drone_group));
    memset(_group_leader,  0, sizeof(_group_leader));
    memset(_group_standby, 0, sizeof(_group_standby));
    // Clear auto-assignment cache so stale group broadcasts from the previous
    // split cannot auto-assign drones if a new split arrives within 6s of merge.
    memset(_group_seen_count,  0, sizeof(_group_seen_count));
    memset(_group_seen_leader, 0, sizeof(_group_seen_leader));
    memset(_group_seen_ms,     0, sizeof(_group_seen_ms));

    // Reset separation maneuver state

    
    _split_sep_phase = 0;
    _split_sep_origin_set = false;
    _split_b_hover_set = false;
    _split_b_hover_ned_d = 0.0f;

    // FORCE RESET DO OFFSET VERTICAL
    // Quando voltamos ao enxame único, todos os drones devem voar à mesma altitude base do líder (10m)
    Vector3f ofs = _offset_m.get();
    ofs.z = 0.0f; // NED: 0.0f limpa o desvio de 1m e força o retorno à altitude original
    _offset_m.set(ofs);
    _offsets_were_zero = true; // Permite que o sistema reinicialize os offsets padrão se necessário

    // All non-leaders switch back to FOLLOW mode targeting the global leader
    if (global_leader != 0 && mavlink_system.sysid != global_leader) {
        _runtime_sysid   = global_leader;
        _sysid_used      = 0;
        _estimate_valid  = false;
        _failover_active = true;
        _formation_established = false;
        _role            = DroneRole::FOLLOWER;
        _is_new_leader   = false;
        _wants_follow_mode = true;
        _failover_grace_ms  = AP_HAL::millis();
        _grace_duration_ms  = RECONNECT_BLOCK_MS;
        _follow_entry_ms    = AP_HAL::millis() + RECONNECT_BLOCK_MS;
        // Grace window prevents "no leader 10s → RTL" before position updates arrive
        _came_online_ms  = AP_HAL::millis();
        // Suppress transit altitude during regroup: all drones reform simultaneously,
        // so there is no existing formation to fly under — target altitude directly.
        _merge_regroup_ms = AP_HAL::millis();
    }

    // If this drone is the merge leader, promote to LEADER role so it broadcasts and switches to GUIDED
    uint8_t effective_sysid = (_my_sysid >= 1) ? _my_sysid : mavlink_system.sysid;
    if (global_leader != 0 && effective_sysid == global_leader) {
        _role          = DroneRole::LEADER;
        _runtime_sysid = 0;  // leader doesn't follow anyone
        if (was_group_b_leader) {
            // Group B drones fly 1m below formation altitude (9m). Before assuming
            // leadership they must ascend to 10m so all followers converge correctly.
            // Phase 3 = merge ascent maneuver; handled in mode_follow.cpp::run().
            _split_sep_phase    = 3;
            _split_sep_start_ms = AP_HAL::millis();
            _split_sep_origin_set = false;  // mode_follow captures origin on first run
            _wants_follow_mode  = true;     // switch from GUIDED → FOLLOW to execute maneuver
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                "Merge: D%d from group B — ascending to formation alt", mavlink_system.sysid);
        } else {
            _is_new_leader = true;
        }
    }

    // Block stale SWARM: LEADER broadcasts for 5s after merge
    _merge_block_ms = AP_HAL::millis();

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Swarm: merge — leader=%d (Offsets Reset)", global_leader);
}

// Returns true while this Group B follower is in the split grace period.
// Used by mode_follow.cpp to command immediate 1m descent instead of plain hover.
bool AP_Follow::is_in_split_b_grace() const
{
    if (!_split_active || _my_group_id != 2 || _role == DroneRole::LEADER) return false;
    if (_failover_grace_ms == 0) return false;
    return (AP_HAL::millis() - _failover_grace_ms) < _grace_duration_ms;
}

// Returns true if sysid belongs to the same group as this drone.
// When no split is active, all drones are in the same group.
bool AP_Follow::is_same_group(uint8_t sysid) const
{
    if (!_split_active) return true;
    if (sysid < 1 || sysid > SWARM_MAX_DRONES) return false;
    return _drone_group[sysid - 1] == _my_group_id;
}

//==============================================================================
// AP_Follow Accessor
//==============================================================================

namespace AP {
    AP_Follow &follow()
    {
        return *AP_Follow::get_singleton();
    }
}

#endif // AP_FOLLOW_ENABLED