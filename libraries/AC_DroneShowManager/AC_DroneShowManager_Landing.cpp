#include "AC_DroneShowManager.h"
#include "DroneShow_Constants.h"

PostAction AC_DroneShowManager::get_action_at_end_of_show() const
{
    switch (_params.post_action) {
        case PostAction_Land:
            return PostAction_Land;

        case PostAction_Loiter:
            return PostAction_Loiter;

        case PostAction_RTL:
            return PostAction_RTL;

        case PostAction_RTLOrLand:
            return (
                _is_at_takeoff_position_xy(2 * DEFAULT_START_END_XY_DISTANCE_THRESHOLD_METERS) &&
                _trajectory_is_circular
            ) ? PostAction_RTL : PostAction_Land;

        default:
            // Legacy behaviour when we did not have a parameter for the
            // post-show action
            return PostAction_Land;
    }
}

bool AC_DroneShowManager::get_landing_position_NED_m(Vector3p& pos)
{
    sb_vector3_t end;
    Location loc;

    if (!loaded_show_data_successfully() || !is_trajectory_plausible()) {
        return false;
    }

    if (is_gdmb_show_loaded()) {
        // A .gdmb show is flown from the .gdmb file and its end is never
        // rewritten, so take the end from the file rather than from its
        // lower-precision libskybrush copy. The reader holds the final state
        // at and after the end of the timeline.
        gdmb_state_t st;
        if (gdmb_show_evaluate(&_gdmb_show, _gdmb_show.duration_us, &st) != GDMB_OK) {
            return false;
        }
        end.x = static_cast<float>(st.p[0] * 1000);
        end.y = static_cast<float>(st.p[1] * 1000);
        end.z = static_cast<float>(st.p[2] * 1000);
    } else if (!_get_skyb_trajectory_end_mm(end)) {
        return false;
    }

    _show_coordinate_system.convert_show_to_global_coordinate(end, loc);
    return loc.get_vector_from_origin_NED_m(pos);
}

bool AC_DroneShowManager::_get_skyb_trajectory_end_mm(sb_vector3_t& end)
{
    sb_trajectory_player_t player;
    sb_vector3_with_yaw_t end_with_yaw;

    // Evaluate the raw trajectory at its end with a dedicated player instead
    // of going through the show controller: the show controller's input is
    // screenplay wall-clock time, which may be warped by a non-identity time
    // axis (suspension / resume), and the screenplay scene duration goes
    // stale when the trajectory end is rewritten for circular trajectories
    // at takeoff. The raw trajectory is the single source of truth for where
    // the show intends the drone to land.
    sb_trajectory_t* trajectory = sb_screenplay_scene_get_trajectory(&_main_show_scene);
    if (trajectory == nullptr) {
        return false;
    }

    if (sb_trajectory_player_init(&player, trajectory) != SB_SUCCESS) {
        return false;
    }

    // The player clamps to the last trajectory point when evaluated at or
    // beyond the end of the trajectory
    const bool success = sb_trajectory_player_get_position_at(
        &player, _trajectory_stats.duration_sec, &end_with_yaw
    ) == SB_SUCCESS;
    sb_trajectory_player_destroy(&player);

    if (!success) {
        return false;
    }

    end.x = end_with_yaw.x;
    end.y = end_with_yaw.y;
    end.z = end_with_yaw.z;
    return true;
}

float AC_DroneShowManager::get_landing_speed_m_sec() const {
    float value = 0.0f;

    if (AP_Param::get("LAND_SPEED", value)) {
        if (value >= 0.0f && isfinite(value)) {
            return value / 100.0f; // Convert from cm/s to m/s
        }
    }

    return DEFAULT_LANDING_SPEED_METERS_PER_SEC;
}
