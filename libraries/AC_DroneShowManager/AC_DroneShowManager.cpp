#include <sys/types.h>

#include <AC_Fence/AC_Fence.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Notify/DroneShowNotificationBackend.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS.h>

#include "AC_DroneShowManager.h"

#include <skybrush/skybrush.h>

#include "DroneShow_Constants.h"
#include "DroneShowLEDFactory.h"
#include "DroneShowPyroDeviceFactory.h"

extern const AP_HAL::HAL &hal;

// LED factory that is used to create new RGB LED instances
static DroneShowLEDFactory _rgb_led_factory_singleton;

// Pyro device factory that is used to create new pyro device instances
static DroneShowPyroDeviceFactory _pyro_device_factory_singleton;

AC_DroneShowManager::AC_DroneShowManager() :
    hard_fence(),
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    _sock_rgb(true),
    _sock_rgb_open(false),
#endif
    _init_ok(false),
    _show_data(0),
    _gdmb_reference_valid(false),
    _show_identity(),
    _was_armed(false),
    _guided_command_warnings_sent(0),
    _accel_ff_clipped(false),
    _liftoff_time_sec(-1),
    _projected_wall_clock_time_at_takeoff_sec(NAN),
    _projected_for_following_from_pad(false),
    _start_time_requested_by(StartTimeSource::NONE),
    _start_time_on_internal_clock_usec(0),
    _start_time_unix_usec(0),
    _start_time_on_show_clock_usec(0),
    _start_time_on_show_clock_committed(false),
    _show_schedule_id(0),
    _dropped_start_cluster_usec(0),
    _last_show_schedule_log(),
    _rest_height_m(NAN),
    _pad_height_result(DroneShowPadHeightResult::NotChecked),
    _last_reported_pad_height_result(DroneShowPadHeightResult::NotChecked),
    _pad_height_reported_at_msec(0),
    _climb_start_pending(false),
    _climb_start_height_m(0),
    _stage_in_drone_show_mode(DroneShow_Off),
    _trajectory_is_circular(false),
    _controller_update_delta_msec(1000 / DEFAULT_UPDATE_RATE_HZ),
    _pyro_device(0),
    _rgb_leds(),
    _last_rgb_led_push_at_msec(0),
    _last_time_axis_config_seq_no(0xFFFF),    // 0xFFFF is never a valid sequence number
    _rc_switches_blocked_until(0),
    _shutdown_blackout_until_msec(0),
    _boot_count(0)
{
    bool ok = true;

    AP_Param::setup_object_defaults(this, var_info);
    AP_Param::setup_object_defaults(this, var_info2);

    gdmb_show_init(&_gdmb_show);
    
    ok &= (sb_trajectory_stats_init(&_trajectory_stats) == SB_SUCCESS);
    ok &= (sb_screenplay_init(&_screenplay) == SB_SUCCESS);
    ok &= (sb_screenplay_scene_init(&_main_show_scene) == SB_SUCCESS);
    ok &= (sb_show_controller_init(&_show_controller, &_screenplay) == SB_SUCCESS);
    
    _init_ok = ok;

    // Don't call _update_rgb_led_instance() or _update_pyro_device_instance()
    // here, servo framework is not set up yet
}

AC_DroneShowManager::~AC_DroneShowManager()
{
    for (uint8_t i = 0; i < RGB_LED_OUTPUT_COUNT; i++) {
        delete _rgb_leds[i];
        _rgb_leds[i] = nullptr;
    }

    sb_show_controller_destroy(&_show_controller);
    gdmb_show_free(&_gdmb_show);
    SB_DECREF_STATIC(&_main_show_scene);
    sb_screenplay_destroy(&_screenplay);
    sb_trajectory_stats_destroy(&_trajectory_stats);
}

void AC_DroneShowManager::early_init()
{
    _init_ok = _init_ok && _create_show_directory();
}

void AC_DroneShowManager::init(const AC_WPNav* wp_nav)
{
    // Get the boot count from the parameters
    enum ap_var_type ptype;
    AP_Int16* boot_count_param = static_cast<AP_Int16*>(AP_Param::find("STAT_BOOTCNT", &ptype));
    _boot_count = boot_count_param ? (*boot_count_param) : 0;

    // Get references to the RGB LED and pyro device factories
    _pyro_device_factory = &_pyro_device_factory_singleton;
    _rgb_led_factory = &_rgb_led_factory_singleton;
    
    // Store a reference to wp_nav so we can ask what the takeoff speed will be
    _wp_nav = wp_nav;

    // Clear start time and authorization now; at this point the parameter
    // subsystem has already loaded back the previous value from the EEPROM so
    // we are safe to overwrite it
    _params.start_time_gps_sec.set(-1);
    _params.start_time_gps_msec_offset.set(0);
    _params.authorization.set(DroneShowAuthorization_Revoked);
    // SHOW_SLOT_VER describes this firmware, whatever was stored before
    _params.slot_version.set(SHOW_SLOT_VERSION);

    _load_show_file_from_storage();
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    _open_rgb_led_socket();
#endif
    _update_pyro_device_instance();
    _update_rgb_led_instance();

    // initialise safety features
    hard_fence.init();
    bubble_fence.init();
}


bool AC_DroneShowManager::clear_scheduled_start_time(bool force)
{
    if (!force && _stage_in_drone_show_mode != DroneShow_WaitForStartTime)
    {
        // We are not in the "wait for start time" phase so we ignore the request
        return false;
    }

    _params.start_time_gps_sec.set(-1);
    _params.start_time_gps_msec_offset.set(0);
    _start_time_on_internal_clock_usec = 0;
    _start_time_requested_by = StartTimeSource::NONE;
    _start_time_unix_usec = 0;
    _start_time_on_show_clock_usec = 0;
    _start_time_on_show_clock_committed = false;

    return true;
}

bool AC_DroneShowManager::configure_show_coordinate_system(
    int32_t lat, int32_t lng, int32_t amsl_mm, float orientation_deg, float pad_height_offset_m
) {
    if (!check_latlng(lat, lng)) {
        return false;
    }

    if (!isfinite(pad_height_offset_m)) {
        return false;
    }

    if (amsl_mm >= LARGEST_VALID_AMSL) {
        return false;
    }

    // We need to set the new values _and_ save them to the EEPROM. The save
    // operation is asynchronous; it might not go through immediately, but it
    // should go through in a few milliseconds.
    _params.origin_lat.set_and_save(lat);
    _params.origin_lng.set_and_save(lng);
    _params.origin_amsl_mm.set_and_save(amsl_mm);
    _params.orientation_deg.set_and_save(orientation_deg);
    _params.pad_height_offset_m.set_and_save(pad_height_offset_m);

#if HAL_LOGGING_ENABLED
    // Log the new values
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger != nullptr) {
        logger->Write_Parameter("SHOW_ORIGIN_LAT", static_cast<float>(lat));
        logger->Write_Parameter("SHOW_ORIGIN_LNG", static_cast<float>(lng));
        logger->Write_Parameter("SHOW_ORIGIN_AMSL", static_cast<float>(amsl_mm));
        logger->Write_Parameter("SHOW_ORIENTATION", static_cast<float>(orientation_deg));
        logger->Write_Parameter("SHOW_PAD_OFS_Z", pad_height_offset_m);
    }
#endif

    // Do not let the result for the old values stand until the next check. Say
    // nothing yet: an upload configures the show before it reloads the file.
    _update_preflight_check_result(/* force = */ true, /* report = */ false);

    return true;
}

AC_BubbleFence::FenceAction AC_DroneShowManager::get_bubble_fence_action()
{
    Vector3f dist;
    AC_BubbleFence::FenceAction action;

    // Check the distance from the desired position during the performance
    // only, not in any of the other stages
    if (get_stage_in_drone_show_mode() == DroneShow_Performing) {
        get_distance_from_desired_position(dist);
        action = bubble_fence.notify_distance_from_desired_position(dist);
    } else {
        action = AC_BubbleFence::FenceAction::NONE;
    }

    return action;
}

bool AC_DroneShowManager::get_current_guided_mode_command_to_send(
    GuidedModeCommand& command,
    int32_t default_yaw_cd,
    bool altitude_locked_above_takeoff_altitude
) {
    Location loc;
    
    const uint8_t POSITION_WARNING = 1;
    const uint8_t VELOCITY_WARNING = 2;
    const uint8_t YAW_WARNING = 4;
    const uint8_t ACCELERATION_WARNING = 8;
    const uint8_t ACCELERATION_CLIPPED_WARNING = 16;
    // Each warning is sent once per show flown; see notify_drone_show_mode_entered_stage()
    uint8_t& warnings_sent = _guided_command_warnings_sent;
    // static uint8_t counter = 0;

    float elapsed = get_elapsed_time_since_start_sec();
    float alt_remainder_cm;
    float yaw_cd = default_yaw_cd;
    float yaw_rate_cd_s = 0;
    
    command.clear();
    command.yaw_cd = default_yaw_cd;
    _accel_ff_clipped = false;

    if (!get_desired_global_position_at_seconds(elapsed, loc, &alt_remainder_cm))
    {
        // Unable to get desired position. This is either because we have now reached
        // the end of the trajectory or because the show controller produced an output
        // without a global position. The former is not a problem so we handle that
        // gracefully.
        if (is_performance_completed()) {
            command.reached_end = true;
            return true;
        } else {
            return false;
        }
    }

    if (get_desired_yaw_cd_and_yaw_rate_cd_s_at_seconds(elapsed, yaw_cd, yaw_rate_cd_s))
    {
        // TODO(vasarhelyi): handle auto yaw mode as well

        // Prevent invalid yaw information from leaking into the guided
        // mode controller
        if (isnan(yaw_cd) || isinf(yaw_cd) || isnan(yaw_rate_cd_s) || isinf(yaw_rate_cd_s))
        {
            if (!(warnings_sent & YAW_WARNING))
            {
                gcs().send_text(MAV_SEVERITY_WARNING, "Invalid yaw or yaw rate command; not using yaw control");
                warnings_sent |= YAW_WARNING;
            }
        }
        else
        {
            command.yaw_cd = yaw_cd;
            command.yaw_rate_cds = yaw_rate_cd_s;
        }
    }

    if (loc.get_vector_from_origin_NEU(command.pos))
    {
        command.pos.z += alt_remainder_cm;

        const float planned_height_m = command.pos.z * 0.01f;
        _update_climb(planned_height_m, elapsed);

        /*
        counter++;
        if (counter > 4) {
            gcs().send_text(MAV_SEVERITY_INFO, "%.2f %.2f %.2f -- %.2f %.2f %.2f", pos.x, pos.y, pos.z, vel.x, vel.y, vel.z);
        }
        */

        if (is_velocity_control_enabled())
        {
            float gain = get_velocity_feedforward_gain();

            if (gain > 0)
            {
                if (!get_desired_velocity_neu_in_cms_per_seconds_at_seconds(elapsed, command.vel))
                {
                    // This should not happen, but let's pretend that we received
                    // a zero velocity command instead of bailing out here
                    command.vel.zero();
                }

                command.vel.z += _climb.offset_rate_ms() * 100.0f;
                command.vel *= gain;
            }

            // Prevent invalid velocity information from leaking into the guided
            // mode controller
            if (command.vel.is_nan() || command.vel.is_inf())
            {
                if (!(warnings_sent & VELOCITY_WARNING))
                {
                    gcs().send_text(MAV_SEVERITY_WARNING, "Invalid velocity command; using zero");
                    warnings_sent |= VELOCITY_WARNING;
                }
                command.vel.zero();
            }
        }

        if (is_acceleration_control_enabled())
        {
            if (!get_desired_acceleration_neu_in_cms_per_seconds_squared_at_seconds(elapsed, command.acc))
            {
                command.acc.zero();
            }

            command.acc.z += _climb.offset_accel_mss() * 100.0f;
            command.acc *= get_acceleration_feedforward_gain();

            // Validate before bounding. Constraining a non-finite value would
            // turn it into a finite one -- an infinite Z would clamp to the
            // full envelope instead of being rejected.
            if (command.acc.is_nan() || command.acc.is_inf())
            {
                if (!(warnings_sent & ACCELERATION_WARNING))
                {
                    gcs().send_text(MAV_SEVERITY_WARNING, "Invalid acceleration command; using zero");
                    warnings_sent |= ACCELERATION_WARNING;
                }
                command.acc.zero();
            }

            // Guided mode configures both the shaping limit and the correction
            // limit from WPNAV_ACCEL, so feed-forward and the corrective term
            // share a single acceleration envelope. Bounding feed-forward to
            // the whole envelope would let the trajectory consume all of it and
            // leave the position controller nothing to correct with. Reserve a
            // fraction for correction instead.
            if (_wp_nav) {
                const float envelope_fraction = constrain_float(
                    get_acceleration_feedforward_max_fraction(), 0.0f, 1.0f
                );
                // The show command remains in the manager's legacy NEU cm/s/s
                // convention. ArduPilot 4.7 renamed the WPNAV accessors and
                // exposes both metre and centimetre variants, so use the
                // centimetre variants explicitly here.
                const float max_accel_xy = _wp_nav->get_wp_acceleration_cmss() * envelope_fraction;
                const float max_accel_z = _wp_nav->get_accel_D_cmss() * envelope_fraction;

                Vector2f accel_xy = command.acc.xy();
                const bool clipped_xy = accel_xy.limit_length(max_accel_xy);
                command.acc.x = accel_xy.x;
                command.acc.y = accel_xy.y;

                const float unclipped_z = command.acc.z;
                command.acc.z = constrain_float(command.acc.z, -max_accel_z, max_accel_z);

                // Silent truncation would look identical to a well-tracked show
                // in the logs, so make the first occurrence visible. The show
                // trajectory is meant to be audited against this envelope
                // before flight; clipping here means that audit was wrong.
                // SHRF records every clipped command so that clipping can be audited
                _accel_ff_clipped = clipped_xy || !is_equal(unclipped_z, command.acc.z);
                if (_accel_ff_clipped &&
                    !(warnings_sent & ACCELERATION_CLIPPED_WARNING))
                {
                    gcs().send_text(
                        MAV_SEVERITY_WARNING,
                        "Show accel FF clipped to %.0f%% of WPNAV envelope",
                        static_cast<double>(envelope_fraction * 100)
                    );
                    warnings_sent |= ACCELERATION_CLIPPED_WARNING;
                }
            } else {
                // Without the WPNAV envelope there is nothing to bound the
                // feed-forward against, so send none rather than send it
                // unbounded.
                command.acc.zero();
            }
        }

        // Prevent the drone from temporarily sinking below the takeoff altitude
        // if the "real" trajectory has a slow takeoff
        if (altitude_locked_above_takeoff_altitude) {
            int32_t target_altitude_above_home_cm;
            int32_t takeoff_altitude_cm;

            if (loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, target_altitude_above_home_cm)) {
                takeoff_altitude_cm = get_takeoff_altitude_cm();
                if (target_altitude_above_home_cm < takeoff_altitude_cm) {
                    // clamp the position to the target altitude, and zero out
                    // the Z component of the velocity and the acceleration
                    loc.set_alt_cm(takeoff_altitude_cm, Location::AltFrame::ABOVE_HOME);
                    if (loc.get_vector_from_origin_NEU(command.pos)) {
                        command.vel.z = 0;
                        command.acc.z = 0;
                    } else {
                        // this should not happen either, but let's handle this
                        // gracefully
                        command.unlock_altitude = true;
                    }
                } else {
                    // we want to go above the takeoff altitude so we can
                    // release the lock
                    command.unlock_altitude = true;
                }
            } else {
                // let's not blow up if get_alt_cm() fails, it's not mission-critical,
                // just release the lock
                command.unlock_altitude = true;
            }
        }

        if (_climb.is_active()) {
            command.pos.z += _climb.offset_m() * 100.0f;
#if HAL_LOGGING_ENABLED
            write_show_climb_log_message(planned_height_m, command);
#endif
        }

        // Prevent invalid position information from leaking into the guided
        // mode controller
        if (command.pos.is_nan() || command.pos.is_inf())
        {
            if (!(warnings_sent & POSITION_WARNING))
            {
                gcs().send_text(MAV_SEVERITY_WARNING, "Invalid position command");
                warnings_sent |= POSITION_WARNING;
            }
            return false;
        }

#if HAL_LOGGING_ENABLED
        if (_has_option(DroneShowOption_LogShowReference)) {
            write_show_reference_log_message(elapsed);
        }
#endif

        return true;
    }
    else
    {
        // No EKF origin yet, this should not have happened
        return false;
    }
}

const sb_control_output_t* AC_DroneShowManager::_get_raw_show_control_output_at_seconds(float time)
{
    uint32_t time_msec = static_cast<uint32_t>(time * 1000.0f);
    
    if (sb_show_controller_update_time_msec(&_show_controller, time_msec))
    {
        return nullptr;
    }
    
    return sb_show_controller_get_current_output(&_show_controller);
}

bool AC_DroneShowManager::get_desired_global_position_at_seconds(float time, Location& loc, float* alt_remainder_cm)
{
    GdmbReference ref;
    if (_get_gdmb_reference_at_seconds(time, ref))
    {
        const sb_vector3_t position_mm { ref.pos_m.x * 1000.0f, ref.pos_m.y * 1000.0f, ref.pos_m.z * 1000.0f };
        _show_coordinate_system.convert_show_to_global_coordinate(position_mm, loc, alt_remainder_cm);
        return true;
    }

    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    sb_vector3_t position;

    if (!output || !sb_control_output_get_position_if_set(output, &position))
    {
        return false;
    }

    _show_coordinate_system.convert_show_to_global_coordinate(position, loc, alt_remainder_cm);
    return true;
}

bool AC_DroneShowManager::get_desired_velocity_neu_in_cms_per_seconds_at_seconds(float time, Vector3f& vel)
{
    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    sb_vector3_t vec;
    float vel_north, vel_east;
    float orientation_rad = _show_coordinate_system.orientation_rad;
    GdmbReference ref;

    if (_get_gdmb_reference_at_seconds(time, ref))
    {
        vec.x = ref.vel_ms.x * 1000.0f;   // [m/s] -> [mm/s]
        vec.y = ref.vel_ms.y * 1000.0f;
        vec.z = ref.vel_ms.z * 1000.0f;
    }
    else if (!output || !sb_control_output_get_velocity_if_set(output, &vec))
    {
        return false;
    }
    
    // We need to rotate the X axis by -_orientation_rad degrees so it
    // points North. At the same time, we also flip the Y axis so it points
    // East and not West.
    vel_north = cosf(orientation_rad) * vec.x + sinf(orientation_rad) * vec.y;
    vel_east = sinf(orientation_rad) * vec.x - cosf(orientation_rad) * vec.y;

    // We have mm/s so far, need to convert to cm/s
    vel.x = vel_north / 10.0f;
    vel.y = vel_east / 10.0f;
    vel.z = vec.z / 10.0f;
    
    return true;
}

bool AC_DroneShowManager::get_desired_acceleration_neu_in_cms_per_seconds_squared_at_seconds(float time, Vector3f& acc)
{
    const float orientation_rad = _show_coordinate_system.orientation_rad;
    GdmbReference ref;

    if (_get_gdmb_reference_at_seconds(time, ref)) {
        // Analytic acceleration of the .gdmb curve, already in wall-clock time
        acc.x = (cosf(orientation_rad) * ref.acc_mss.x + sinf(orientation_rad) * ref.acc_mss.y) * 100.0f;
        acc.y = (sinf(orientation_rad) * ref.acc_mss.x - cosf(orientation_rad) * ref.acc_mss.y) * 100.0f;
        acc.z = ref.acc_mss.z * 100.0f;
        return true;
    }

    // Keep the show controller and its output-time metadata synchronized with
    // the requested wall-clock instant.
    if (!_get_raw_show_control_output_at_seconds(time)) {
        return false;
    }

    sb_trajectory_player_t* player = _show_controller.trajectory_player;
    sb_screenplay_scene_t* scene = sb_show_controller_get_current_scene(&_show_controller);
    if (!player || !scene) {
        return false;
    }

    const sb_control_output_time_t output_time =
        sb_show_controller_get_current_output_time(&_show_controller);
    sb_time_axis_t* time_axis = sb_screenplay_scene_get_time_axis(scene);
    sb_vector3_with_yaw_t accel_vec;
    sb_vector3_with_yaw_t velocity_vec;
    float warped_rate = 1.0f;
    float rate_derivative = 0.0f;

    if (
        !time_axis ||
        sb_trajectory_player_get_acceleration_at(
            player, output_time.warped_time_in_scene_sec, &accel_vec
        ) != SB_SUCCESS ||
        sb_trajectory_player_get_velocity_at(
            player, output_time.warped_time_in_scene_sec, &velocity_vec
        ) != SB_SUCCESS
    ) {
        return false;
    }

    _get_time_axis_rate_and_derivative(
        scene, static_cast<int32_t>(output_time.time_msec), warped_rate, rate_derivative
    );

    // Chain rule for p(tau(t)):
    //   d2p/dt2 = p''(tau) * tau_dot^2 + p'(tau) * tau_ddot
    const float rate_squared = sq(warped_rate);
    accel_vec.x = accel_vec.x * rate_squared + velocity_vec.x * rate_derivative;
    accel_vec.y = accel_vec.y * rate_squared + velocity_vec.y * rate_derivative;
    accel_vec.z = accel_vec.z * rate_squared + velocity_vec.z * rate_derivative;

    const float acc_north = cosf(orientation_rad) * accel_vec.x + sinf(orientation_rad) * accel_vec.y;
    const float acc_east = sinf(orientation_rad) * accel_vec.x - cosf(orientation_rad) * accel_vec.y;

    // Show trajectory units are mm/s/s; Guided expects cm/s/s.
    acc.x = acc_north / 10.0f;
    acc.y = acc_east / 10.0f;
    acc.z = accel_vec.z / 10.0f;
    return true;
}

bool AC_DroneShowManager::get_desired_yaw_cd_and_yaw_rate_cd_s_at_seconds(float time, float& yaw_cd, float& yaw_rate_cd_s)
{
    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    float yaw_deg;
    float yaw_rate_deg_s;
    GdmbReference ref;

    if (_get_gdmb_reference_at_seconds(time, ref))
    {
        // .gdmb yaw is clockwise-positive from the show X axis, like .skyc
        // (AxioStack#89 decision 2), only in unwrapped radians
        yaw_cd = wrap_360_cd(_show_coordinate_system.convert_show_to_global_yaw_and_scale_to_cd(degrees(ref.yaw_rad)));
        yaw_rate_cd_s = degrees(ref.yaw_rate_rads) * 100.0f;
        return true;
    }
    
    if (
        !output ||
        !sb_control_output_get_yaw_if_set(output, &yaw_deg) ||
        !sb_control_output_get_yaw_rate_if_set(output, &yaw_rate_deg_s)
    )
    {
        return false;
    }

    yaw_cd = _show_coordinate_system.convert_show_to_global_yaw_and_scale_to_cd(yaw_deg);
    yaw_rate_cd_s = yaw_rate_deg_s * 100.0f; /* [deg] -> [cdeg] */

    return true;
}

void AC_DroneShowManager::get_distance_from_desired_position(Vector3f& vec) const
{
    if (_stage_in_drone_show_mode == DroneShow_Performing) {
        if (!get_current_relative_position_NED_origin(vec)) {
            // EKF does not know its own position yet
            vec.zero();
        } else {
            // Setpoints are in centimeters, so we need to convert the units.
            // Furthermore, the relative position is given in NED but the
            // setpoint is in NEU so we need to invert the Z axis.
            vec.z *= -1;
            vec -= (_last_setpoint.pos / 100.0f);
        }
    } else {
        vec.zero();
    }
}

bool AC_DroneShowManager::notify_drone_show_mode_initialized()
{
    _update_pyro_device_instance();
    _update_rgb_led_instance();
    _clear_start_time_if_set_by_switch();
    
    // If an error happened during initialization (in the constructor, where we cannot
    // sensibly return an error code), or in early_init() or init(), we return false here
    return _init_ok;
}

void AC_DroneShowManager::notify_drone_show_mode_entered_stage(DroneShowModeStage stage)
{
    if (stage == _stage_in_drone_show_mode) {
        return;
    }

    _stage_in_drone_show_mode = stage;

    // The .gdmb reference belongs to the performance; do not keep logging the
    // last one in the landing, loiter or error stages
    if (stage != DroneShow_Performing) {
        _gdmb_reference_valid = false;

        // The offset of a climb from the pad starts in the takeoff stage and
        // goes on into the performance; it never outlives them
        _climb_start_pending = false;
        _climb.reset();
    }

    // Force-update preflight checks so we see the errors immediately if we
    // switched to the "waiting for start time" stage
    _update_preflight_check_result(/* force = */ true);
    
    // If we have just started the takeoff, log the current time axis configuration
    // because the first one is typically not logged (since the motors are not armed
    // when we receive it)
    if (stage == DroneShow_Takeoff) {
        write_screenplay_log_messages();

        // Warnings about the guided mode commands are sent once per show
        _guided_command_warnings_sent = 0;
    }
}

void AC_DroneShowManager::notify_drone_show_mode_exited()
{
    _update_pyro_device_instance();
    _update_rgb_led_instance();
    _clear_start_time_if_set_by_switch();
    _last_setpoint.clear();
    _gdmb_reference_valid = false;
}

void AC_DroneShowManager::notify_guided_mode_command_sent(const GuidedModeCommand& command)
{
    _last_setpoint = command;   
}

void AC_DroneShowManager::handle_rc_start_switch()
{
    if (_are_rc_switches_blocked())
    {
        return;
    }

    // Drones whose switch is blocked or out of range would keep the committed
    // start while the others move it
    if (_start_time_on_show_clock_usec > 0 && _start_time_on_show_clock_committed) {
        return;
    }

    if (schedule_delayed_start_after(10000 /* msec */)) {
        // Rewrite the start time source to be "RC switch", not
        // "start method", even though we implemented it using
        // the schedule_delayed_start_after() method
        if (_start_time_requested_by == StartTimeSource::START_METHOD) {
            _start_time_requested_by = StartTimeSource::RC_SWITCH;
        }
    }
}

bool AC_DroneShowManager::schedule_delayed_start_after(uint32_t delay_ms)
{
    bool success = false;

    if (_stage_in_drone_show_mode != DroneShow_WaitForStartTime)
    {
        // We are not in the "wait for start time" phase so we ignore the request
        return false;
    }

    if (uses_gps_time_for_show_start()) {
        if (_is_gps_time_ok()) {
            uint32_t desired_start_time = AP::gps().time_week_ms() + delay_ms;
            success = set_scheduled_start_time_in_gps_time_of_week(
                (desired_start_time / 1000) % GPS_WEEK_LENGTH_SEC,
                desired_start_time % 1000
            );
        }
    } else {
        _start_time_on_internal_clock_usec = AP_HAL::micros64() + (delay_ms * 1000);
        _start_time_on_show_clock_usec = 0;
        success = true;
    }

    if (success) {
        _start_time_requested_by = StartTimeSource::START_METHOD;
    }

    return success;
}

bool AC_DroneShowManager::set_scheduled_start_time_in_gps_time_of_week(
    int32_t gps_sec, int16_t gps_msec_offset
) {
    bool success = true;

    if (gps_sec < 0) {
        _params.start_time_gps_sec.set(-1);
    } else if (gps_sec < GPS_WEEK_LENGTH_SEC) {
        _params.start_time_gps_sec.set(gps_sec);
    } else {
        success = false;
    }

    if (success) {
        _params.start_time_gps_msec_offset.set(gps_msec_offset);
    }

    return success;
}

void AC_DroneShowManager::update()
{
    static bool main_cycle = true;

    // Record which show is loaded at every arming; dataflash logs start at
    // arming, so every flight log carries it
    const bool armed = AP::motors() && AP::motors()->armed();
    if (armed && !_was_armed) {
        _announce_show_identity_at_arming();
#if HAL_LOGGING_ENABLED
        write_pad_height_log_message();
#endif
    }
    _was_armed = armed;

    // AXIOVEL fork (rtls-link-zephyr#120): evaluate the show lights on every
    // tick (50 Hz) instead of on alternating ticks (25 Hz) so that light
    // transitions -- most importantly the start-anchored pre-start blink --
    // are quantized to +/-20 ms instead of +/-40 ms across the fleet.
    // _update_lights() itself throttles pushes to the physical LEDs so the
    // effective output frame rate is unchanged; only the evaluation phase
    // improves. Everything else keeps its original 25 Hz alternating cadence.
    if (main_cycle) {
        _check_changes_in_parameters();
        _update_start_time_from_show_clock();
        _check_events();
        _check_radio_failsafe();
        _sample_rest_height();
        _update_preflight_check_result();
        _trigger_show_events();
        _update_lights();
        _update_pyro_device();
    } else {
        _update_lights();
        _repeat_last_rgb_led_command();
    }

    main_cycle = !main_cycle;
}

bool AC_DroneShowManager::_are_rc_switches_blocked()
{
    return _rc_switches_blocked_until && _rc_switches_blocked_until >= AP_HAL::millis();
}

void AC_DroneShowManager::_check_events()
{
    DroneShowNotificationBackend* backend = DroneShowNotificationBackend::get_singleton();

    if (DroneShowNotificationBackend::events.compass_cal_failed) {
        _flash_leds_after_failure();
    } else if (DroneShowNotificationBackend::events.compass_cal_saved) {
        _flash_leds_after_success();
    }

    if (backend) {
        backend->clear_events();
    }
}

void AC_DroneShowManager::_check_radio_failsafe()
{
    if (AP_Notify::flags.failsafe_radio) {
        // Block the handling of RC switches for the next second so we don't
        // accidentally trigger a function if the user changes the state of the
        // RC switch while we are not connected to the RC.
        //
        // (E.g., switch is low, drone triggers RC failsafe because it is out
        // of range, user changes the switch, then the drone reconnects)
        _rc_switches_blocked_until = AP_HAL::millis() + 1000;
    }
}

void AC_DroneShowManager::_clear_start_time_if_set_by_switch()
{
    if (_start_time_requested_by == StartTimeSource::RC_SWITCH) {
        clear_scheduled_start_time(/* force = */ true);
    }
}

bool AC_DroneShowManager::_ensure_scene_covers_relevant_part_of_trajectory(
    sb_screenplay_scene_t* scene, float initial_rate, float final_rate
)
{
    float duration_sec;
    sb_time_axis_t* time_axis;
    sb_time_segment_t segment;

    time_axis = scene ? sb_screenplay_scene_get_time_axis(scene) : nullptr;
    if (!time_axis) {
        return false;
    }

    if (sb_screenplay_scene_get_uncovered_trajectory_duration_sec(scene, &duration_sec) != SB_SUCCESS) {
        return false;
    }
    
    switch (sb_screenplay_scene_get_tag(scene)) {
        case SceneTag_MainShow:
            if (
                isfinite(_trajectory_stats.duration_sec) &&
                isfinite(_trajectory_stats.landing_time_sec) &&
                _trajectory_stats.duration_sec >= 0 &&
                _trajectory_stats.landing_time_sec >= 0 &&
                _trajectory_stats.landing_time_sec <= _trajectory_stats.duration_sec
            ) {
                duration_sec -= _trajectory_stats.duration_sec - _trajectory_stats.landing_time_sec;
            }
            break;

        default:
            break;
    }
    
    if (duration_sec <= 0) {
        return true;
    }
    
    // We need to add a new segment to the time axis to cover the relevant part of the trajectory
    segment = sb_time_segment_make_warped(duration_sec, initial_rate, final_rate);
    return sb_time_axis_append_segment(time_axis, segment) == SB_SUCCESS;
}

bool AC_DroneShowManager::_is_at_expected_position() const
{
    if (_stage_in_drone_show_mode != DroneShow_Performing)
    {
        // Not performing a show; any position is suitable
        return true;
    }

    Location expected_loc(_last_setpoint.pos.tofloat(), Location::AltFrame::ABOVE_ORIGIN);
    return _is_close_to_position(
        expected_loc, _params.max_xy_drift_during_show_m,
        _params.max_z_drift_during_show_m
    );
}

bool AC_DroneShowManager::_is_close_to_position(
    const Location& target_loc, float xy_threshold, float z_threshold
) const
{
    Location current_loc;
    ftype alt_dist;

    if (!get_current_location(current_loc)) {
        // EKF does not know its own position yet so we report that we are not
        // at the target position
        return false;
    }

    // Location.get_distance() checks XY distance only so this is okay
    if (xy_threshold > 0 && current_loc.get_distance(target_loc) > xy_threshold) {
        return false;
    }

    if (z_threshold > 0) {
        if (!current_loc.get_height_above(target_loc, alt_dist)) {
            // Altitude frame is not usable; this should not happen
            return false;
        }

        if (alt_dist > z_threshold) {
            return false;
        }
    }

    return true;
}

void AC_DroneShowManager::_update_preflight_check_result(bool force, bool report)
{
    static uint32_t last_updated_at = 0;

    uint32_t now = AP_HAL::millis();
    if (!force && (now - last_updated_at) < 1000) {
        return;
    }

    last_updated_at = now;

    _preflight_check_failures = 0;
    _update_pad_height_check();

    if (_is_at_takeoff_height()) {
        _pad_height_failure_reported = false;
    } else if (_stage_in_drone_show_mode == DroneShow_WaitForStartTime || _is_standing_by_for_takeoff()) {
        /* Drones enter show mode only when the show is authorized
         * (SHOW_MODE_BOOT 2), so a wrong pad height has to show before that */
        _preflight_check_failures |= DroneShowPreflightCheck_NotAtTakeoffPosition;
        if (report) {
            _report_wrong_pad_height();
        }
    }

    if (_stage_in_drone_show_mode != DroneShow_WaitForStartTime) {
        /* We are not in the "waiting for start time" stage so we don't perform
         * any other checks */
        return;
    }

    if (
        !loaded_show_data_successfully() ||
        !has_explicit_show_origin_set_by_user() ||
        !has_explicit_show_orientation_set_by_user()
    ) {
        _preflight_check_failures |= DroneShowPreflightCheck_ShowNotConfiguredYet;
    }

    if (_tentative_show_coordinate_system.is_valid() && !_is_at_takeoff_position_xy()) {
        _preflight_check_failures |= DroneShowPreflightCheck_NotAtTakeoffPosition;
    }
}

void AC_DroneShowManager::ShowCoordinateSystem::clear()
{
    origin_lat = origin_lng = origin_amsl_mm = 0;
    orientation_rad = 0;
    origin_amsl_valid = false;
}

float AC_DroneShowManager::ShowCoordinateSystem::convert_show_to_global_yaw_and_scale_to_cd(
    float yaw
) const {
    // show coordinates are in degrees relative to X axis orientation,
    // we need centidegrees relative to North
    return (degrees(orientation_rad) + yaw) * 100.0f;
}

void AC_DroneShowManager::ShowCoordinateSystem::convert_global_to_show_coordinate(
    const Location& loc, sb_vector3_t& vec
) const {
    Location origin;
    Vector3f diff;

    origin.zero();
    origin.lat = origin_lat;
    origin.lng = origin_lng;

    if (origin_amsl_valid) {
        // Show is controlled in AMSL
        origin.set_alt_cm(
            origin_amsl_mm / 10.0 /* [mm] -> [cm] */,
            Location::AltFrame::ABSOLUTE
        );
    } else {
        // Show is controlled in AGL. We use altitude above home because the
        // EKF origin could be anywhere -- it is typically established early
        // during the initialization process, while the home is set to the
        // point where the drone is armed.
        origin.set_alt_cm(0.0f, Location::AltFrame::ABOVE_HOME);
    }

    diff = origin.get_distance_NED_alt_frame(loc);

    diff.x *= 1000.0f;   // [m] -> [mm]
    diff.y *= -1000.0f;   // [m] -> [mm], East --> West
    diff.z *= -10.0f;     // [cm] -> [mm], Down --> Up

    // We need to rotate the X axis by -orientation_rad radians so it points
    // towards the orientation of the show axis
    vec.x = cosf(-orientation_rad) * diff.x + sinf(-orientation_rad) * diff.y;
    vec.y = -sinf(-orientation_rad) * diff.x + cosf(-orientation_rad) * diff.y;
    vec.z = diff.z;
}

void AC_DroneShowManager::ShowCoordinateSystem::convert_show_to_global_coordinate(
    sb_vector3_t vec, Location& loc, float* alt_remainder_cm
) const {
    float offset_north, offset_east;
    
    // We need to rotate the X axis by -orientation_rad radians so it points
    // North. At the same time, we also flip the Y axis so it points East and
    // not West.
    offset_north = cosf(orientation_rad) * vec.x + sinf(orientation_rad) * vec.y;
    offset_east = sinf(orientation_rad) * vec.x - cosf(orientation_rad) * vec.y;

    // We have millimeters so far, need to convert the North and East offsets
    // to meters in the XY plane first.
    offset_north = offset_north / 1000.0f; // [mm] -> [m]
    offset_east = offset_east / 1000.0f;   // [mm] -> [m]

    // Finally, we need to offset the show origin with the calculated North and
    // East offset to get a global position

    loc.zero();
    loc.lat = origin_lat;
    loc.lng = origin_lng;

    // The show is controlled in AMSL if the altitude of its origin is known,
    // otherwise in AGL. In AGL we use altitude above home because the EKF
    // origin could be anywhere -- it is typically established early during the
    // initialization process, while the home is set to the point where the
    // drone is armed.
    //
    // A Location holds whole centimeters, so the rest is returned separately.
    const int32_t origin_mm = origin_amsl_valid ? origin_amsl_mm : 0;
    const float above_origin_cm = (vec.z + origin_mm % 10) / 10.0f;   // [mm] -> [cm]
    const int32_t whole_cm = static_cast<int32_t>(above_origin_cm);

    loc.set_alt_cm(
        origin_mm / 10 /* [mm] -> [cm] */ + whole_cm,
        origin_amsl_valid ? Location::AltFrame::ABSOLUTE : Location::AltFrame::ABOVE_HOME
    );
    if (alt_remainder_cm) {
        *alt_remainder_cm = above_origin_cm - whole_cm;
    }

    loc.offset(offset_north, offset_east);
}
