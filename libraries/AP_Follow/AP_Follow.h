#pragma once
#include "AP_Follow_config.h"

#if AP_FOLLOW_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AC_PID/AC_P.h>
#include <AP_RTC/JitterCorrection.h>

//==============================================================================
// AP_Follow Class
// Target Following Logic for ArduPilot Vehicles
//==============================================================================

class AP_Follow
{

public:
    //==========================================================================
    // Swarm constants — single source of truth for the whole library
    //==========================================================================

    // Maximum number of drones in the swarm (sysids 1..SWARM_MAX_DRONES)
    static constexpr uint8_t  SWARM_MAX_DRONES      = 6;

    // ArduCopter custom_mode values used in heartbeat-based state tracking
    static constexpr uint8_t  CUSTOM_MODE_STABILIZE  = 0;
    static constexpr uint8_t  CUSTOM_MODE_GUIDED      = 4;
    static constexpr uint8_t  CUSTOM_MODE_RTL         = 6;
    static constexpr uint8_t  CUSTOM_MODE_LAND        = 9;
    static constexpr uint8_t  CUSTOM_MODE_FOLLOW      = 23;

    // Timing constants (milliseconds)
    static constexpr uint32_t HEARTBEAT_TIMEOUT_MS    = 5000;  // drone considered offline after this
    static constexpr uint32_t RECONNECT_BLOCK_MS      = 8000;  // position blocked after reconnect
    static constexpr uint32_t CAME_ONLINE_WINDOW_MS   = 10000; // grace window after coming back online
    static constexpr uint32_t LEADERSHIP_BROADCAST_MS = 3000;  // interval between SWARM: LEADER= broadcasts
    static constexpr uint32_t ISOLATION_SPREAD_MS     = 5000;  // max spread for simultaneous dropout detection
    static constexpr uint32_t ISOLATION_STALE_MS      = 30000; // window within which a stale heartbeat counts for isolation
    static constexpr uint32_t AIRBORNE_ALT_MM         = 3000;  // minimum altitude (mm) for a drone to be counted as airborne
    static constexpr uint32_t SPLIT_GRACE_B_MS        = 8000;  // group B hover before moving to new formation
    static constexpr uint32_t SPLIT_GRACE_A_MS        = 20000; // group A hover (delayed 12s after group B)

    // Standby priority order (highest priority first, excluding leader).
    // Defined once here — referenced in AP_Follow.cpp and mode_follow.cpp.
    static constexpr uint8_t  STANDBY_PRIORITY[SWARM_MAX_DRONES] = {1, 2, 3, 5, 4,6};

    //==========================================================================
    // Public Enums
    //==========================================================================

    // enum for FOLLOW_OPTIONS parameter
    enum class Option {
        MOUNT_FOLLOW_ON_ENTER = 1
    };

    // enum for YAW_BEHAVE parameter
    enum YawBehave {
        YAW_BEHAVE_NONE = 0,
        YAW_BEHAVE_FACE_LEAD_VEHICLE = 1,
        YAW_BEHAVE_SAME_AS_LEAD_VEHICLE = 2,
        YAW_BEHAVE_DIR_OF_FLIGHT = 3
    };

    // Role of each drone in the swarm
    enum class DroneRole {
        FOLLOWER = 0,   // follows the leader with a fixed formation offset
        STANDBY  = 1,   // follows the leader and monitors heartbeat to assume leadership
        LEADER   = 2    // assumed leadership after a failover
    };

    //==========================================================================
    // Constructor and Singleton Access
    //==========================================================================

    AP_Follow();

    static AP_Follow *get_singleton(void) {
        return _singleton;
    }

    bool enabled() const { return _enabled; }

    void set_target_sysid(uint8_t sysid) { _sysid.set(sysid); }

    void clear_offsets_if_required();

    //==========================================================================
    // Target Estimation and Tracking Methods
    //==========================================================================

    bool have_target() const;

    void update_estimates();

    bool get_target_pos_vel_accel_NED_m(Vector3p &pos_ned_m, Vector3f &vel_ned_ms, Vector3f &accel_ned_mss) const;

    // Retorna a posição onde este drone deve estar (posição do líder + offset da formação)
    // Após failover usa formação triângulo fixa baseada no SYSID
    // Em operação normal usa o offset configurado nos parâmetros FOLL_OFS_X/Y/Z
    bool get_ofs_pos_vel_accel_NED_m(Vector3p &pos_ofs_ned_m, Vector3f &vel_ofs_ned_ms, Vector3f &accel_ofs_ned_mss) const;

    bool get_heading_heading_rate_rad(float &heading_rad, float &heading_rate_rads) const;

    //==========================================================================
    // Global Location and Velocity Retrieval (LUA Bindings)
    //==========================================================================

    bool get_target_location_and_velocity(Location &loc, Vector3f &vel_ned);

    bool get_target_location_and_velocity_ofs(Location &loc, Vector3f &vel_ned);

    bool get_target_heading_deg(float &heading);

    bool get_target_heading_rate_degs(float &_target_heading_rate_degs);

    bool get_target_dist_and_vel_NED_m(Vector3f &dist_ned, Vector3f &dist_with_ofs, Vector3f &vel_ned);

    //==========================================================================
    // Accessor Methods
    //==========================================================================

    uint32_t get_target_sysid() const { return _runtime_sysid ? _runtime_sysid : (uint32_t)_sysid.get(); }

    const AC_P& get_pos_p() const { return _p_pos; }

    YawBehave get_yaw_behave() const { return (YawBehave)_yaw_behave.get(); }

    void init_offsets_if_required();

    //==========================================================================
    // MAVLink Message Handling
    //==========================================================================

    void handle_msg(const mavlink_message_t &msg);

    //==========================================================================
    // GCS Reporting Methods
    //==========================================================================

    float get_distance_to_target_m() const { return _dist_to_target_m; }

    float get_bearing_to_target_deg() const { return _bearing_to_target_deg; }

    uint32_t get_last_update_ms() const { return _last_location_update_ms; }
    uint32_t get_last_any_heartbeat_ms() const { return _last_any_heartbeat_ms; }
    uint32_t get_came_online_ms() const { return _came_online_ms; }
    uint8_t  get_alive_count() const { return _alive_count; }
    bool     is_isolation_suspected() const { return _isolation_suspected; }
    // Returns timestamp of last heartbeat from drone with given sysid (1-5), or 0 if never seen
    uint32_t get_drone_heartbeat_ms(uint8_t sysid) const {
        if (sysid < 1 || sysid > 5) return 0;
        return _drone_heartbeat_ms[sysid - 1];
    }
    void     set_became_leader_ms(uint32_t ms, uint8_t prev_leader) {
        _became_leader_ms = ms;
        _prev_leader_sysid = prev_leader;
    }
    uint32_t get_became_leader_ms() const { return _became_leader_ms; }
    void reset_last_heartbeat_ms() { _last_any_heartbeat_ms = 0; }
    void reset_last_leader_heartbeat_ms() { _last_leader_heartbeat_ms = 0; }

    // True if any other drone is actively in FOLLOW mode.
    // Used to distinguish reconnect-to-active-formation from fresh start / kill-all.
    bool any_drone_in_follow_mode() const {
        const uint32_t now = AP_HAL::millis();
        for (uint8_t i = 0; i < SWARM_MAX_DRONES; i++) {
            if (_my_sysid > 0 && i == (uint8_t)(_my_sysid - 1)) continue;
            if (_drone_heartbeat_ms[i] != 0 &&
                (now - _drone_heartbeat_ms[i]) < HEARTBEAT_TIMEOUT_MS &&
                _drone_custom_mode[i] == CUSTOM_MODE_FOLLOW) {
                return true;
            }
        }
        return false;
    }

    // Reset all failover state on disarm — clean slate for next flight
    void reset_follow_state() {
        _role = DroneRole::FOLLOWER;
        _is_new_leader = false;
        _failover_active = false;
        _formation_established = false;
        _runtime_sysid = 0;
        _became_leader_ms = 0;
        _prev_leader_sysid = 0;
    }

    bool option_is_enabled(Option option) const { return (_options.get() & (uint16_t)option) != 0; }

    //==========================================================================
    // Parameter Group Info
    //==========================================================================

    static const struct AP_Param::GroupInfo var_info[];

    //==========================================================================
    // Failover API — used by mode_follow.cpp
    //==========================================================================

    void set_role(DroneRole role) { _role = role; }
    DroneRole get_role() const { return _role; }

    void set_is_new_leader(bool b) { _is_new_leader = b; }
    bool get_is_new_leader() const { return _is_new_leader; }

    // True after at least one failover has occurred — prevents STANDBY reset on re-entry
    bool get_failover_active() const { return _failover_active; }

    // Set when a SWARM broadcast identifies a new leader for this drone
    bool wants_follow_mode() const { return _wants_follow_mode; }
    void clear_wants_follow_mode() { _wants_follow_mode = false; }

    // Set/cleared by ModeFollow::init()/exit() — used to know if we're actually in FOLLOW mode
    void set_in_follow_mode(bool b) {
        _in_follow_mode = b;
        if (b) { _follow_entry_ms = AP_HAL::millis(); }
    }
    bool get_in_follow_mode() const { return _in_follow_mode; }

    // Grace period after a FAILOVER broadcast — drones hover before flying to new slots
    void set_failover_grace_ms(uint32_t ms) { _failover_grace_ms = ms; }

    // This drone's own sysid (set once in ModeFollow::init())
    void set_my_sysid(uint8_t sysid) { _my_sysid = sysid; }

    // Returns true if the leader has not sent a heartbeat within the leader timeout
    bool check_leader_heartbeat_timeout() const;

    // Processes every incoming heartbeat for swarm state tracking
    void handle_heartbeat(const mavlink_message_t &msg);

    // Recomputes _alive_count and _alive_ids_mask from current heartbeat timestamps
    void update_alive_state();

    // Broadcasts leadership change via STATUSTEXT so followers can parse it in C++
    void broadcast_leadership_change(uint8_t new_leader, uint8_t new_standby);

    // Finds the next standby by fixed priority, excluding the just-failed leader
    uint8_t find_next_standby(uint8_t new_leader_sysid, uint8_t dead_leader_sysid) const;

    // Split/Merge API
    uint8_t get_my_group_id() const { return _my_group_id; }
    bool    is_split_active() const { return _split_active; }
    uint8_t get_group_leader(uint8_t group) const { return (group == 1 || group == 2) ? _group_leader[group-1] : 0; }
    uint8_t get_group_standby(uint8_t group) const { return (group == 1 || group == 2) ? _group_standby[group-1] : 0; }
    uint8_t get_drone_group(uint8_t sysid) const { return (sysid >= 1 && sysid <= SWARM_MAX_DRONES) ? _drone_group[sysid-1] : 0; }
    void    handle_split_command(const char *text);
    void    handle_merge_command(const char *text);
    bool    is_same_group(uint8_t sysid) const;

    // Separation maneuver API
    uint8_t  get_split_sep_phase() const { return _split_sep_phase; }
    void     set_split_sep_phase(uint8_t p) { _split_sep_phase = p; }
    uint32_t get_split_sep_start_ms() const { return _split_sep_start_ms; }
    bool     split_sep_origin_set() const { return _split_sep_origin_set; }

    // Group B grace descent API — followers descend 1m immediately during split grace
    bool  is_in_split_b_grace() const;
    bool  get_split_b_hover_set() const { return _split_b_hover_set; }
    float get_split_b_hover_ned_d() const { return _split_b_hover_ned_d; }
    void  set_split_b_hover_ned_d(float d) { _split_b_hover_ned_d = d; _split_b_hover_set = true; }
    void     set_split_sep_origin(float north_m, float east_m, float up_m) {
        _split_sep_origin_north_m = north_m;
        _split_sep_origin_east_m  = east_m;
        _split_sep_origin_up_m    = up_m;
        _split_sep_origin_set     = true;
    }
    float get_split_sep_origin_north_m() const { return _split_sep_origin_north_m; }
    float get_split_sep_origin_east_m()  const { return _split_sep_origin_east_m;  }
    float get_split_sep_origin_up_m()    const { return _split_sep_origin_up_m;    }

private:
    //==========================================================================
    // Private Helper Functions and Singleton
    //==========================================================================

    static AP_Follow *_singleton;

    // Returns the current runtime leader sysid — never reads persisted EEPROM value after failover
    uint8_t runtime_leader() const { return _runtime_sysid ? _runtime_sysid : (uint8_t)_sysid.get(); }

    bool should_handle_message(const mavlink_message_t &msg) const;

    bool estimate_error_too_large() const;

    float calc_max_velocity_change(float accel_max, float jerk_max, float timeout_sec) const;

    Vector3f rotate_vector(const Vector3f &vec, float angle_deg) const;

    void clear_dist_and_bearing_to_target();
    void update_dist_and_bearing_to_target();

    bool handle_global_position_int_message(const mavlink_message_t &msg);
    bool handle_follow_target_message(const mavlink_message_t &msg);

    
    Vector3f get_circle_offset() const;
    uint8_t get_my_formation_index() const;
    uint8_t get_nearest_slot_index() const;
    float get_ghost_safe_base_angle(uint8_t count) const;

#if HAL_LOGGING_ENABLED
    void Log_Write_FOLL();
#endif

    //==========================================================================
    // Parameters
    //==========================================================================

    AP_Int8     _enabled;
    AP_Int16    _sysid;
    AP_Float    _dist_max_m;
    AP_Int8     _offset_type;
    AP_Vector3f _offset_m;
    AP_Int8     _yaw_behave;
    AP_Enum<Location::AltFrame> _alt_type;
    AC_P        _p_pos;
    AP_Int16    _options;
    AP_Float    _timeout;

    AP_Float    _accel_max_ne_mss;
    AP_Float    _jerk_max_ne_msss;
    AP_Float    _accel_max_d_mss;
    AP_Float    _jerk_max_d_msss;
    AP_Float    _accel_max_h_degss;
    AP_Float    _jerk_max_h_degsss;

    //==========================================================================
    // Internal State Variables
    //==========================================================================

    uint32_t    _last_location_update_ms;
    uint32_t    _last_estimation_update_ms;

    Vector3p    _target_pos_ned_m;
    Vector3f    _target_vel_ned_ms;
    Vector3f    _target_accel_ned_mss;
    float       _target_heading_deg;
    float       _target_heading_rate_degs;

    bool        _estimate_valid;
    Vector3p    _estimate_pos_ned_m;
    Vector3f    _estimate_vel_ned_ms;
    Vector3f    _estimate_accel_ned_mss;
    float       _estimate_heading_rad;
    float       _estimate_heading_rate_rads;
    float       _estimate_heading_accel_radss;

    Vector3p    _ofs_estimate_pos_ned_m;
    Vector3f    _ofs_estimate_vel_ned_ms;
    Vector3f    _ofs_estimate_accel_ned_mss;

    bool        _automatic_sysid;
    int16_t     _sysid_used;
    float       _dist_to_target_m;
    float       _bearing_to_target_deg;
    bool        _offsets_were_zero;
    bool        _using_follow_target;

    HAL_Semaphore _follow_sem;

    //==========================================================================
    // Failover State
    //==========================================================================
    uint8_t     _alive_count;
    bool        _isolation_suspected;       // true if all heartbeats stopped simultaneously (leader isolated)
    uint32_t    _became_leader_ms;          // when this drone actively assumed leadership (via failover)
    uint8_t     _prev_leader_sysid;         // sysid of the previous leader when this drone took over
    DroneRole   _role;                      // current role: FOLLOWER, STANDBY, or LEADER
    bool        _is_new_leader;             // true if this drone assumed leadership
    uint8_t     _my_sysid;                  // this drone's own sysid (set in ModeFollow::init)
    uint32_t    _last_leader_heartbeat_ms;  // timestamp of the last heartbeat from the leader
    bool        _failover_active;           // true after receiving a SWARM/FAILOVER broadcast
    bool        _formation_established;     // true once the formation has been flying (selects angular slot strategy)
    uint8_t     _alive_ids_mask;            // bitmask of alive followers
    uint32_t    _failover_start_ms;
    uint32_t    _last_leadership_broadcast_ms;
    uint32_t    _last_any_heartbeat_ms;     // last heartbeat received from any drone
    bool        _wants_follow_mode;         // set when a new leader is detected — triggers auto-switch to FOLLOW
    bool        _in_follow_mode;            // true only while ModeFollow is active
    uint8_t     _dead_leader_sysid;         // sysid of the failed leader (to avoid ghost collision)
    uint8_t     _runtime_sysid;             // runtime leader override — never persisted to EEPROM
    uint32_t    _came_online_ms;            // when this drone first received a heartbeat after being offline; 0 = never offline
    uint32_t    _failover_grace_ms;         // set on FAILOVER broadcast; followers hover before moving to new slots
    uint32_t    _grace_duration_ms;         // how long to hover after failover/split (default RECONNECT_BLOCK_MS)
    uint32_t    _merge_block_ms;            // blocks stale SWARM: LEADER broadcasts for 5s after merge
    uint32_t    _merge_regroup_ms;          // disables transit altitude for 30s after merge regroup

    // Auto group assignment for drones that missed the split command
    uint8_t     _group_seen_count[2];       // alive count reported by each group leader (index 0=A, 1=B)
    uint8_t     _group_seen_leader[2];      // leader sysid seen for each group
    uint32_t    _group_seen_ms[2];          // timestamp of last broadcast from each group
    // Per-drone heartbeat timestamps (index = sysid-1, sysids 1..SWARM_MAX_DRONES)
    uint32_t    _drone_heartbeat_ms[SWARM_MAX_DRONES];
    // Per-drone lat/lon for nearest-slot assignment
    int32_t     _drone_lat[SWARM_MAX_DRONES];   // lat * 1e7
    int32_t     _drone_lon[SWARM_MAX_DRONES];   // lon * 1e7
    bool        _drone_pos_valid[SWARM_MAX_DRONES];
    // Per-drone reconnect timestamp — position is blocked for RECONNECT_BLOCK_MS after reconnect
    // to prevent ground position from corrupting nearest-slot calculation during re-entry.
    uint32_t    _drone_reconnect_ms[SWARM_MAX_DRONES];
    // custom_mode from each drone's last heartbeat
    uint8_t     _drone_custom_mode[SWARM_MAX_DRONES];
    uint32_t    _follow_entry_ms;           // when FOLLOW mode was last entered (transit altitude window)

    //==========================================================================
    // Split/Merge State
    //==========================================================================
    uint8_t     _my_group_id;                        // 0=no split, 1=Group A, 2=Group B
    uint8_t     _drone_group[SWARM_MAX_DRONES];      // group id of each drone (index = sysid-1)
    uint8_t     _group_leader[2];                    // sysid of leader for each group (index 0=A, 1=B)
    uint8_t     _group_standby[2];                   // sysid of standby for each group (index 0=A, 1=B)
    bool        _split_active;                       // true after SWARM: SPLIT command received

    // Separation maneuver state (only used by new group B leader)
    uint8_t     _split_sep_phase;                    // 0=none, 1=going south+down, 2=going up, done→GUIDED
    uint32_t    _split_sep_start_ms;
    float       _split_sep_origin_north_m;           // NEU position at split time (set from mode_follow)
    float       _split_sep_origin_east_m;
    float       _split_sep_origin_up_m;
    bool        _split_sep_origin_set;               // true once mode_follow has set the origin

    // Group B grace descent state (used by Group B followers, not the B leader)
    float       _split_b_hover_ned_d;               // NED-D target for immediate 1m descent during grace
    bool        _split_b_hover_set;                  // true once target captured on first run() call

    //==========================================================================
    // Utilities
    //==========================================================================

    JitterCorrection _jitter{500};
};

//==============================================================================
// AP_Follow Accessor
//==============================================================================

namespace AP {
    AP_Follow &follow();
};

#endif // AP_FOLLOW_ENABLED