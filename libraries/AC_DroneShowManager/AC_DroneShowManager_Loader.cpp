#include <sys/stat.h>

#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

#include <skybrush/skybrush.h>

#include "AC_DroneShowManager.h"
#include "DroneShow_Constants.h"
#include "skybrush/rth_plan.h"

extern const AP_HAL::HAL &hal;

bool AC_DroneShowManager::loaded_show_data_successfully() const
{
    return !sb_screenplay_is_empty(&_screenplay);
}

bool AC_DroneShowManager::reload_or_clear_show(bool do_clear)
{
    // Don't reload or clear the show if the motors are armed
    if (AP::motors()->armed()) {
        return false;
    }

    if (do_clear) {
        if (AP::FS().unlink(SHOW_FILE)) {
            // Error while removing the file; did it exist?
            if (errno == ENOENT) {
                // File was missing already, this is OK.
            } else {
                // This is a genuine failure
                return false;
            }
        }
    }

    const bool success = _load_show_file_from_storage();

    // Do not let the result for the old show stand until the next check
    _update_preflight_check_result(/* force = */ true);

    return success;
}

bool AC_DroneShowManager::reload_show_from_storage()
{
    return reload_or_clear_show(/* do_clear = */ false);
}

bool AC_DroneShowManager::_create_show_directory()
{
    // AP::FS().mkdir() apparently needs lots of free memory, see:
    // https://github.com/ArduPilot/ardupilot/issues/16103
    EXPECT_DELAY_MS(3000);

    if (AP::FS().mkdir(HAL_BOARD_AXIO_DIRECTORY) < 0) {
        if (errno == EEXIST) {
            // Directory already exists, this is okay
        } else {
            hal.console->printf(
                "Failed to create directory %s: %s (code %d)\n",
                HAL_BOARD_AXIO_DIRECTORY, strerror(errno), errno
            );
            return false;
        }
    }

    return true;
}

bool AC_DroneShowManager::_read_file_head(const char* path, uint8_t* buf, size_t length)
{
    const int fd = AP::FS().open(path, O_RDONLY);
    if (fd < 0)
    {
        return false;
    }

    const ssize_t actually_read = AP::FS().read(fd, buf, length);
    AP::FS().close(fd);
    return actually_read == static_cast<ssize_t>(length);
}

bool AC_DroneShowManager::_read_file_into_memory(
    const char* path, size_t max_size, uint8_t** data, size_t* length
)
{
    int fd = -1;
    struct stat stat_data;
    uint8_t *buf, *write_ptr, *end_ptr;
    ssize_t to_read, actually_read;
    bool success = false;

    *data = nullptr;
    *length = 0;

    if (AP::FS().stat(path, &stat_data)) {
        return false;
    }

    if (stat_data.st_size < 0 || static_cast<size_t>(stat_data.st_size) > max_size) {
        hal.console->printf(
            "Show file too large: %ld bytes\n",
            static_cast<long int>(stat_data.st_size));
        return false;
    }

    // Ensure that we have a sensible block size that we will use when reading
    // the show file
    if (stat_data.st_blksize < 1)
    {
        stat_data.st_blksize = 4096;
    }

    // Allocate memory for the whole content of the file
    buf = static_cast<uint8_t *>(calloc(stat_data.st_size, sizeof(uint8_t)));
    if (buf == 0)
    {
        hal.console->printf(
            "Show file too large: %ld bytes\n",
            static_cast<long int>(stat_data.st_size));
        return false;
    }

    // From this point onwards, buf is owned by us and must be freed unless it
    // is handed over to the caller. If you need an early return, jump to the
    // "exit" label.

    // Read the entire show file into memory
    fd = AP::FS().open(path, O_RDONLY);
    if (fd < 0)
    {
        goto exit;
    }

    write_ptr = buf;
    end_ptr = buf + stat_data.st_size;

    while (write_ptr < end_ptr)
    {
        to_read = end_ptr - write_ptr;
        if (to_read > stat_data.st_blksize)
        {
            to_read = stat_data.st_blksize;
        }

        if (to_read == 0)
        {
            break;
        }

        actually_read = AP::FS().read(fd, write_ptr, to_read);
        if (actually_read < 0)
        {
            /* Error while reading */
            hal.console->printf(
                "IO error while reading show file near byte %ld, errno = %d\n",
                static_cast<long int>(write_ptr - buf),
                static_cast<int>(errno)
            );
            goto exit;
        }
        else if (actually_read == 0)
        {
            /* EOF */
            break;
        }
        else
        {
            write_ptr += actually_read;
        }
    }

    if (write_ptr != end_ptr)
    {
        hal.console->printf("Show file is shorter than expected\n");
        goto exit;
    }

    *length = stat_data.st_size;
    *data = buf;
    buf = nullptr;
    success = true;

exit:
    if (buf)
    {
        free(buf);
    }

    if (fd >= 0)
    {
        AP::FS().close(fd);
    }

    return success;
}

bool AC_DroneShowManager::_load_show_file_from_storage()
{
    int retval;
    struct stat stat_data;
    uint8_t *show_data = nullptr;
    size_t show_length = 0;
    bool success = false;
    
    // Clear any previously loaded show, rewind the clock to zero and free up
    // any memory used by the previously loaded show
    sb_screenplay_clear(&_screenplay);
    sb_screenplay_scene_clear_contents(&_main_show_scene);
    sb_show_controller_notify_screenplay_changed(&_show_controller);
    sb_show_controller_update_time_msec(&_show_controller, 0);
    _invalidate_projected_wall_clock_time_at_takeoff();
    gdmb_show_free(&_gdmb_show);
    _gdmb_reference_valid = false;
    memset(&_show_identity, 0, sizeof(_show_identity));
    if (_show_data)
    {
        free(_show_data);
        _show_data = nullptr;
    }

    if (AP::FS().stat(SHOW_FILE, &stat_data))
    {
        // Show file does not exist. This basically means that the operation
        // was successful.
        return true;
    }

    // A .gdmb larger than the spec's cap is refused before anything is
    // allocated for it; only its magic is read
    if (static_cast<uint64_t>(stat_data.st_size) > GDMB_MAX_FILE_SIZE)
    {
        uint8_t magic[4];
        if (
            _read_file_head(SHOW_FILE, magic, sizeof(magic)) &&
            gdmb_detect_show_file_format(magic, sizeof(magic)) == GDMB_SHOW_FILE_GDMB
        ) {
            gcs().send_text(
                MAV_SEVERITY_ERROR, "Show rejected: E_SIZE (%ld bytes, cap %u)",
                static_cast<long int>(stat_data.st_size), static_cast<unsigned>(GDMB_MAX_FILE_SIZE)
            );
            return false;
        }
    }

    if (!_read_file_into_memory(SHOW_FILE, SIZE_MAX, &show_data, &show_length))
    {
        gcs().send_text(MAV_SEVERITY_ERROR, "Show file %s could not be read", SHOW_FILE);
        return false;
    }

    // The slot holds either format; the magic decides
    switch (gdmb_detect_show_file_format(show_data, show_length))
    {
        case GDMB_SHOW_FILE_GDMB:
            // If the .gdmb file is invalid, no show is loaded
            success = _load_gdmb_show_from_memory(show_data, show_length);
            break;

        case GDMB_SHOW_FILE_SKYB:
            // A valid CRC is required for both formats. libskybrush checks
            // the .skyb CRC only when the header declares one (version 2 with
            // the CRC feature bit), so a file without one is refused here.
            if (!gdmb_skyb_header_has_crc(show_data, show_length))
            {
                gcs().send_text(MAV_SEVERITY_ERROR, "Show rejected: .skyb without CRC");
                success = false;
                break;
            }

            // Parse the show file and find the trajectory, light program, yaw control data
            // and event list in it.
            retval = static_cast<int>(
                sb_screenplay_update_from_binary_file_in_memory(&_screenplay, show_data, show_length)
            );
            success = retval == SB_SUCCESS;
            if (!success)
            {
                hal.console->printf("Error while parsing show file, code: %d\n", retval);
                if (retval == SB_ECORRUPTED) {
                    gcs().send_text(MAV_SEVERITY_ERROR, "Show rejected: .skyb CRC mismatch");
                } else {
                    gcs().send_text(MAV_SEVERITY_ERROR, "Show rejected: .skyb parse error %d", retval);
                }
            }
            break;

        default:
        {
            char magic[9] = { 0 };
            for (size_t i = 0; i < 4 && i < show_length; i++)
            {
                hal.util->snprintf(magic + 2 * i, 3, "%02x", show_data[i]);
            }
            gcs().send_text(
                MAV_SEVERITY_ERROR, "Show rejected: unknown format (magic %s)",
                show_length > 0 ? magic : "empty"
            );
            success = false;
            break;
        }
    }
    
    if (success)
    {
        // Since the screenplay was updated, we need to let the show controller know
        // that any cached outputs are now invalid
        sb_show_controller_notify_screenplay_changed(&_show_controller);
        _invalidate_projected_wall_clock_time_at_takeoff();

        if (!_recalculate_trajectory_properties())
        {
            hal.console->printf("Error while calculating trajectory properties\n");
            gcs().send_text(MAV_SEVERITY_ERROR, "Show rejected: trajectory properties");
            success = false;
        }
        else if (!is_trajectory_plausible())
        {
            hal.console->printf("Takeoff or landing time is invalid\n");
            gcs().send_text(MAV_SEVERITY_ERROR, "Show rejected: takeoff or landing time invalid");
            success = false;
        }
        else
        {
            hal.console->printf(
                "Loaded show: %.1fs, takeoff at %.1fs (%.1fs from the pad), landing at %.1fs\n",
                _trajectory_stats.duration_sec, 
                _trajectory_stats.takeoff_time_sec, 
                _liftoff_time_sec,
                _trajectory_stats.landing_time_sec
            );

            if (is_gdmb_show_loaded())
            {
                // The show hash identifies the show on the ground (spec §3.3)
                const uint8_t* hash = _gdmb_show.show_hash;
                gcs().send_text(
                    MAV_SEVERITY_INFO, "Loaded .gdmb show %02x%02x%02x%02x, %.1fs, takeoff %.1fs",
                    hash[0], hash[1], hash[2], hash[3],
                    static_cast<double>(_gdmb_show.duration_us * 1.0e-6f),
                    static_cast<double>(get_takeoff_time_on_show_clock_sec())
                );
            }
        }
    }
    
    if (success)
    {
        // Adjust the timestamps of pyro events if needed. Also set the duration of
        // each scene to the duration of its trajectory to ensure that we consider the
        // show as finished when the trajectory ends.
        size_t i, num_scenes = sb_screenplay_size(&_screenplay);
        for (i = 0; i < num_scenes; i++)
        {
            sb_screenplay_scene_t* scene = sb_screenplay_get_scene_ptr(&_screenplay, i);
            sb_event_list_t* event_list = scene ? sb_screenplay_scene_get_events(scene) : nullptr;
            sb_trajectory_t* trajectory = scene ? sb_screenplay_scene_get_trajectory(scene) : nullptr;
            
            if (trajectory) {
                sb_screenplay_scene_set_duration_msec(scene, _trajectory_stats.duration_msec);
            }

            if (event_list && _params.pyro_spec.time_compensation_msec != 0)
            {
                sb_event_list_adjust_timestamps_by_type(
                    event_list, SB_EVENT_TYPE_PYRO,
                    -_params.pyro_spec.time_compensation_msec
                );
            }
        }
    }
    
    if (success)
    {
        // Remember which file this is: both formats carry their CRC in the
        // header (.gdmb at offset 8, .skyb v2 at offset 6)
        _show_identity.format = is_gdmb_show_loaded() ? ShowFileFormat_Gdmb : ShowFileFormat_Skyb;
        _show_identity.size = show_length;
        _show_identity.header_crc32 = is_gdmb_show_loaded()
            ? UINT32_VALUE(show_data[11], show_data[10], show_data[9], show_data[8])
            : UINT32_VALUE(show_data[9], show_data[8], show_data[7], show_data[6]);
        _show_identity.file_crc32 = gdmb_crc32(0, show_data, show_length);

        // move ownership of the show data to the class member
        _show_data = show_data;
        show_data = nullptr;
        
        // Update the main show scene from the first (and only) scene of the screenplay
        sb_screenplay_scene_t* first_scene = sb_screenplay_get_scene_ptr(&_screenplay, 0);
        if (first_scene)
        {
            sb_screenplay_scene_set_tag(first_scene, SceneTag_MainShow);
            sb_screenplay_scene_update_contents_from(&_main_show_scene, first_scene);
        }
    }
    else
    {
        sb_screenplay_clear(&_screenplay);
        sb_show_controller_notify_screenplay_changed(&_show_controller);
        gdmb_show_free(&_gdmb_show);
    }
    
    // Now that the screenplay is updated, forget the previous sequence number of
    // time axis configuration packets so we will process it again (with the new
    // screenplay) when the GCS sends one
    _last_time_axis_config_seq_no = 0xFFFF;    // 0xFFFF is never a valid sequence number

    // if we still have the show data here and its ownership was not moved to the
    // class member, free it now
    if (show_data)
    {
        free(show_data);
    }
    
    return success;
}

bool AC_DroneShowManager::_recalculate_trajectory_properties()
{
    sb_trajectory_stats_calculator_t stats_calculator;
    sb_screenplay_scene_t* scene;
    sb_trajectory_t* trajectory;
    bool success = false;

    if (sb_trajectory_stats_calculator_init(&stats_calculator, 1000.0f /* [mm] */) != SB_SUCCESS)
    {
        return false;
    }

    _trajectory_stats.duration_sec = 0;
    _trajectory_stats.takeoff_time_sec = _trajectory_stats.landing_time_sec = -1;
    _liftoff_time_sec = -1;
    _trajectory_is_circular = false;

    stats_calculator.min_ascent = get_takeoff_altitude_cm() * 10.0f; /* [mm] */
    stats_calculator.preferred_descent = stats_calculator.min_ascent;
    stats_calculator.takeoff_speed = get_takeoff_speed_m_sec() * 1000.0f; /* [mm/s] */
    stats_calculator.acceleration = get_takeoff_acceleration_m_ss() * 1000.0f; /* [mm/s/s] */
    
    if (is_gdmb_show_loaded())
    {
        // The takeoff and landing times of a .gdmb show come from its own curve
        // below. libskybrush solves for them in binary32, which overflows and
        // misses the crossing on pieces of the copy that are parabolas but for
        // the rounding to millimetres.
        sb_trajectory_stats_calculator_set_components(
            &stats_calculator,
            static_cast<sb_trajectory_stat_components_t>(
                SB_TRAJECTORY_STATS_DURATION | SB_TRAJECTORY_STATS_START_END_DISTANCE
            )
        );
    }

    // Rewind the show controller to the start of the show
    if (sb_show_controller_update_time_msec(&_show_controller, 0) != SB_SUCCESS)
    {
        return false;
    }
    
    // Get the trajectory from the show controller
    scene = sb_show_controller_get_current_scene(&_show_controller);
    trajectory = scene ? sb_screenplay_scene_get_trajectory(scene) : nullptr;
    if (trajectory == nullptr)
    {
        return false;
    }

    if (sb_trajectory_stats_calculator_run(&stats_calculator, trajectory, &_trajectory_stats) == SB_SUCCESS)
    {
        success = true;
    }

    const float min_ascent_mm = stats_calculator.min_ascent;
    const float preferred_descent_mm = stats_calculator.preferred_descent;
    const float climb_duration_sec = sb_get_travel_time_for_distance(
        min_ascent_mm, stats_calculator.takeoff_speed, stats_calculator.acceleration
    );
    sb_trajectory_stats_calculator_destroy(&stats_calculator);

    if (success && !is_gdmb_show_loaded())
    {
        // Moment when the trajectory leaves the ground, for a show followed
        // from the pad. An infinite acceleration and a speed of 1 km/s make
        // the proposed takeoff time the moment of the crossing itself.
        const float left_ground_at_sec = sb_trajectory_propose_takeoff_time_sec(
            trajectory, LIFTOFF_ASCENT_THRESHOLD_METERS * 1000.0f /* [mm] */,
            1.0e6f /* [mm/s] */, INFINITY
        );
        if (isfinite(left_ground_at_sec))
        {
            // The drone spends the lead time on the pad bringing its thrust up,
            // and it never takes off before the scheduled start of the show
            _liftoff_time_sec = MAX(left_ground_at_sec - get_liftoff_lead_time_sec(), 0.0f);
        }
    }

    if (success && is_gdmb_show_loaded())
    {
        constexpr uint32_t STEP_US = 10000;
        uint32_t climb_us;

        if (gdmb_show_climb_time(&_gdmb_show, LIFTOFF_ASCENT_THRESHOLD_METERS, STEP_US, &climb_us) == GDMB_OK)
        {
            _liftoff_time_sec = MAX(climb_us * 1.0e-6f - get_liftoff_lead_time_sec(), 0.0f);
        }

        if (
            isfinite(climb_duration_sec) &&
            gdmb_show_climb_time(&_gdmb_show, min_ascent_mm * 1.0e-3f, STEP_US, &climb_us) == GDMB_OK
        ) {
            _trajectory_stats.earliest_above_sec = climb_us * 1.0e-6f;
            _trajectory_stats.takeoff_time_sec = _trajectory_stats.earliest_above_sec - climb_duration_sec;
        } else {
            success = false;
        }
    }

    if (success && is_gdmb_show_loaded())
    {
        // The libskybrush copy of a .gdmb trajectory is cut into short
        // pieces, and libskybrush judges verticality per piece, so a final
        // descent that creeps sideways would look vertical and the automatic
        // landing would start too early, away from the pad. Take the landing
        // time from the .gdmb curve itself, with the same threshold (50 mm)
        // and preferred descent.
        uint32_t landing_us;
        gdmb_state_t st;
        if (
            gdmb_show_landing_time(
                &_gdmb_show, 0.05, preferred_descent_mm / 1000.0, 10000, &landing_us
            ) == GDMB_OK &&
            gdmb_show_evaluate(&_gdmb_show, landing_us, &st) == GDMB_OK
        ) {
            _trajectory_stats.landing_time_sec = landing_us / 1.0e6f;
            _trajectory_stats.pos_at_landing_time.x = st.p[0] * 1000.0f;
            _trajectory_stats.pos_at_landing_time.y = st.p[1] * 1000.0f;
            _trajectory_stats.pos_at_landing_time.z = st.p[2] * 1000.0f;
            _trajectory_stats.vel_at_landing_time.x = st.v[0] * 1000.0f;
            _trajectory_stats.vel_at_landing_time.y = st.v[1] * 1000.0f;
            _trajectory_stats.vel_at_landing_time.z = st.v[2] * 1000.0f;
        } else {
            success = false;
        }
    }

    if (success)
    {
        // Copy the first coordinate from the stats result
        _takeoff_position_mm.x = _trajectory_stats.initial_pos.x;
        _takeoff_position_mm.y = _trajectory_stats.initial_pos.y;
        _takeoff_position_mm.z = _trajectory_stats.initial_pos.z;
    
        // The trajectory is circular if the takeoff and landing positions are
        // sufficiently close in the XY plane
        _trajectory_is_circular = (
            _trajectory_stats.start_to_end_distance_xy <=
            DEFAULT_START_END_XY_DISTANCE_THRESHOLD_METERS * 1000.0f /* [mm] */
        );

        // Remember that we can modify the trajectory at takeoff to ensure
        // precise landing back at the takeoff position. This will be done only
        // if the trajectory is circular (i.e. we are meant to land at the
        // same position).
        _trajectory_modified_for_landing = false;

        // We need to takeoff earlier due to expected motor spool up time
        _trajectory_stats.takeoff_time_sec -= get_motor_spool_up_time_sec();

        // Make sure that we never take off before the scheduled start of the
        // show, even if we are going to be a bit late with the takeoff
        if (_trajectory_stats.takeoff_time_sec < 0)
        {
            _trajectory_stats.takeoff_time_sec = 0;
        }

        // Check whether the landing time is later than the takeoff time. If it is
        // earlier, it shows that there's something wrong with the trajectory so
        // let's not take off at all.
        success = _trajectory_stats.landing_time_sec >= _trajectory_stats.takeoff_time_sec;
    }

    if (!success)
    {
        // Clear the takeoff position
        // Copy the first coordinate from the stats result
        _takeoff_position_mm.x = 0;
        _takeoff_position_mm.y = 0;
        _takeoff_position_mm.z = 0;
    
        // This should ensure that is_trajectory_plausible() returns false
        _trajectory_stats.landing_time_sec = _trajectory_stats.takeoff_time_sec = -1;
        _liftoff_time_sec = -1;
    }
    
    // Invalidate the projected takeoff time because it depends on the trajectory
    // stats. It will be realculated later if needed.
    _invalidate_projected_wall_clock_time_at_takeoff();

    return true;
}

void AC_DroneShowManager::_set_show_data_and_take_ownership(uint8_t *value)
{
    if (_show_data == value)
    {
        return;
    }

    if (_show_data)
    {
        free(_show_data);
    }

    _show_data = value;
}
