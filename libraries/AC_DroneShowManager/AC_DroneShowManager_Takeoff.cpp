#include "AC_DroneShowManager.h"

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Motors/AP_Motors.h>
#include <GCS_MAVLink/GCS.h>

bool AC_DroneShowManager::get_global_takeoff_position(Location& loc) const
{
    // This function may be called any time, not only during the show, so we
    // need to take the parameters provided by the user, convert them into a
    // ShowCoordinateSystem object, and then use that to get the GPS coordinates
    sb_vector3_t vec;

    if (!_tentative_show_coordinate_system.is_valid())
    {
        return false;
    }

    vec.x = _takeoff_position_mm.x;
    vec.y = _takeoff_position_mm.y;
    vec.z = _takeoff_position_mm.z;

    _tentative_show_coordinate_system.convert_show_to_global_coordinate(vec, loc);

    return true;
}

float AC_DroneShowManager::get_motor_spool_up_time_sec() const {
    float value = 0.0f;

    if (AP_Param::get("MOT_SPOOL_TIME", value)) {
        if (value >= 0.0f) {
            return value;
        }
    }

    return DEFAULT_MOTOR_SPOOL_UP_TIME_SEC;
}

float AC_DroneShowManager::get_takeoff_speed_m_sec() const {
    float result = _wp_nav ? _wp_nav->get_default_speed_up_ms() : 0;
    if (result <= 0 || !isfinite(result)) {
        /* safety check */
        result = DEFAULT_TAKEOFF_SPEED_METERS_PER_SEC;
    }
    return result;
}

float AC_DroneShowManager::get_time_until_takeoff_sec()
{
    if (
        isnan(_projected_wall_clock_time_at_takeoff_sec) ||
        _projected_for_following_from_pad != follows_show_from_pad()
    ) {
        _projected_for_following_from_pad = follows_show_from_pad();
        _projected_wall_clock_time_at_takeoff_sec = sb_screenplay_get_time_sec_for_scene_tag_and_warped_time_in_scene(
            &_screenplay, SceneTag_MainShow, get_takeoff_time_on_show_clock_sec()
        );
        
        if (isnan(_projected_wall_clock_time_at_takeoff_sec)) {
            // This should not happen, but if it does, we just use infinity
            _projected_wall_clock_time_at_takeoff_sec = INFINITY;
        }
    }

    return get_time_until_start_sec() + _projected_wall_clock_time_at_takeoff_sec;
}

bool AC_DroneShowManager::is_prepared_to_take_off() const
{
    return !_preflight_check_failures &&
           (_is_gps_time_ok() || !uses_gps_time_for_show_start());
}

bool AC_DroneShowManager::notify_takeoff_attempt()
{
    if (!is_prepared_to_take_off())
    {
        return false;
    }
    
    if (!_copy_show_coordinate_system_from_parameters_to(_show_coordinate_system))
    {
        return false;
    }

    // If the trajectory is circular (i.e. drone is supposed to land where it
    // took off from), tweak the end of the trajectory to account for placement
    // inaccuracies (we want to land where we took off from, not where we
    // _should_ have taken off from in a perfect world).
    //
    // This correction is nice to have but is not crucial. If an error happens
    // in the process below, we just bail out and proceed without the correction.
    //
    // A .gdmb show is flown exactly as certified, so its end is never modified.
    if (
        !is_gdmb_show_loaded() &&
        _has_option(DroneShowOption_CorrectLandingPositionForCircularTrajectories) &&
        _trajectory_is_circular && !_trajectory_modified_for_landing
    ) {
        Location takeoff_location;
        sb_trajectory_t* trajectory;
        sb_vector3_t end;
        float land_speed_mm_s;

        if (!get_current_location(takeoff_location))
        {
            goto exit;
        }

        _show_coordinate_system.convert_global_to_show_coordinate(takeoff_location, end);
        
        // Get a handle to the current trajectory from the show controller so we can
        // modify its end point
        trajectory = sb_screenplay_scene_get_trajectory(&_main_show_scene);
        if (trajectory != nullptr)
        {
            land_speed_mm_s = get_landing_speed_m_sec() * 1000.0f;   /* [mm/s] */
            if (sb_trajectory_replace_end_to_land_at(trajectory, &_trajectory_stats, end, land_speed_mm_s)) {
                goto exit;
            }

            _trajectory_modified_for_landing = true;
        }
    }

exit:
    return true;
}

void AC_DroneShowManager::begin_climb_from_pad(float height_above_ekf_origin_m)
{
    _climb_start_height_m = height_above_ekf_origin_m;
    _climb_start_pending = true;
}

void AC_DroneShowManager::_update_climb(float planned_height_m, float elapsed_sec)
{
    const uint32_t now = AP_HAL::millis();
    Vector3f vel_cms, accel_cmss;

    if (_climb_start_pending) {
        _climb_start_pending = false;
        _climb.start(now, _climb_start_height_m - planned_height_m, _get_pad_height_error_m());
    }

    if (!_climb.is_active()) {
        return;
    }

    // The plan itself, without the feed-forward gains of the guided command
    if (!get_desired_velocity_neu_in_cms_per_seconds_at_seconds(elapsed_sec, vel_cms)) {
        vel_cms.zero();
    }
    if (!get_desired_acceleration_neu_in_cms_per_seconds_squared_at_seconds(elapsed_sec, accel_cmss)) {
        accel_cmss.zero();
    }

    _climb.update(now, planned_height_m, vel_cms.z * 0.01f, accel_cmss.z * 0.01f);
}

float AC_DroneShowManager::_get_pad_height_error_m() const
{
    float reference_m;

    if (
        !_show_coordinate_system.origin_amsl_valid || isnan(_rest_height_m) ||
        !_get_height_above_ekf_origin_m(_show_coordinate_system.origin_amsl_mm, reference_m)
    ) {
        return 0.0f;
    }

    return _rest_height_m - reference_m - _takeoff_position_mm.z * 0.001f;
}

bool AC_DroneShowManager::_get_height_above_ekf_origin_m(int32_t amsl_mm, float& height_m)
{
    Location ekf_origin;

    if (!AP::ahrs().get_origin(ekf_origin)) {
        return false;
    }

    height_m = (amsl_mm - ekf_origin.alt * 10 /* [cm] -> [mm] */) * 0.001f;
    return true;
}

void AC_DroneShowManager::_sample_rest_height()
{
    Vector3f pos;

    if (AP::motors() && AP::motors()->armed()) {
        // The height estimate can sink while the motors are idling. The last
        // average that the preflight checks took stays valid.
        _rest_height.clear();
        return;
    }

    if (get_current_relative_position_NED_origin(pos)) {
        _rest_height.add(AP_HAL::millis(), -pos.z);
    } else {
        _rest_height.clear();
    }
}

void AC_DroneShowManager::_update_pad_height_check()
{
    const bool armed = AP::motors() && AP::motors()->armed();
    float reference_m = 0.0f;

    if (!armed && !_rest_height.get_average(_rest_height_m)) {
        _rest_height_m = NAN;
    }

    // Both values are read from the parameters, which are always written
    // together, and not from the tentative coordinate system, which follows
    // the parameters with a delay
    if (
        !has_explicit_show_altitude_set_by_user() ||
        is_zero(_params.max_z_placement_error_m) ||
        !loaded_show_data_successfully()
    ) {
        _pad_height_result = DroneShowPadHeightResult::NotChecked;
    } else if (isnan(_rest_height_m) || !_get_height_above_ekf_origin_m(_params.origin_amsl_mm, reference_m)) {
        _pad_height_result = DroneShowPadHeightResult::NotMeasured;
    } else {
        _pad_height_result = check_drone_show_pad_height(
            _rest_height_m - reference_m, _takeoff_position_mm.z * 0.001f,
            _params.pad_height_offset_m, _params.max_z_placement_error_m
        );
    }
}

bool AC_DroneShowManager::_is_at_takeoff_height() const
{
    return (
        _pad_height_result == DroneShowPadHeightResult::NotChecked ||
        _pad_height_result == DroneShowPadHeightResult::Ok
    );
}

bool AC_DroneShowManager::_is_standing_by_for_takeoff()
{
    // Without a start time the drone may as well be on a table or in storage
    return (
        !(AP::motors() && AP::motors()->armed()) &&
        loaded_show_data_successfully() &&
        has_scheduled_start_time() &&
        get_time_until_takeoff_sec() > 0
    );
}

void AC_DroneShowManager::_report_wrong_pad_height()
{
    const uint32_t now = AP_HAL::millis();
    float reference_m;

    if (_pad_height_result == _last_reported_pad_height_result) {
        if (now - _pad_height_reported_at_msec < PAD_HEIGHT_REPORT_INTERVAL_MSEC) {
            return;
        }
        if (_pad_height_failure_reported && _stage_in_drone_show_mode != DroneShow_WaitForStartTime) {
            return;
        }
    }

    _pad_height_failure_reported = true;
    _last_reported_pad_height_result = _pad_height_result;
    _pad_height_reported_at_msec = now;

#if HAL_LOGGING_ENABLED
    write_pad_height_log_message();
#endif

    if (
        _pad_height_result == DroneShowPadHeightResult::NotMeasured ||
        !_get_height_above_ekf_origin_m(_params.origin_amsl_mm, reference_m)
    ) {
        // Nothing is measured while the motors run
        const bool armed = AP::motors() && AP::motors()->armed();
        gcs().send_text(
            MAV_SEVERITY_WARNING, "%s", armed ?
            "Pad height unknown: disarm to measure it" :
            "Pad height not measured yet, takeoff refused"
        );
        return;
    }

    if (!is_positive(_params.max_z_placement_error_m)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SHOW_TKOFF_ERR_Z is invalid, takeoff refused");
        return;
    }

    // Heights above the height reference of the show
    const float height_m = _rest_height_m - reference_m;
    const float planned_height_m = _takeoff_position_mm.z * 0.001f;

    if (_pad_height_result == DroneShowPadHeightResult::OverLimit) {
        gcs().send_text(
            MAV_SEVERITY_WARNING, "Pad at %.2f m, planned %.2f m: over %.1f m limit",
            height_m, planned_height_m, DRONE_SHOW_MAX_PAD_HEIGHT_ERROR_M
        );
    } else {
        gcs().send_text(
            MAV_SEVERITY_WARNING, "Pad at %.2f m, expected %.2f m: takeoff refused",
            height_m, planned_height_m + _params.pad_height_offset_m
        );
    }
}

bool AC_DroneShowManager::_is_at_takeoff_position_xy(float xy_threshold) const
{
    Location takeoff_loc;
    
    if (!_tentative_show_coordinate_system.is_valid())
    {
        // User did not set up the takeoff position yet
        return false;
    }

    if (!get_global_takeoff_position(takeoff_loc))
    {
        // Show coordinate system not set up yet
        return false;
    }

    return _is_close_to_position(
        takeoff_loc,
        xy_threshold > 0 ? xy_threshold : _params.max_xy_placement_error_m,
        0
    );
}
