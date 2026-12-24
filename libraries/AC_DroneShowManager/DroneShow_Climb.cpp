#include "DroneShow_Climb.h"

#include <AP_Math/AP_Math.h>

// Time in which the rest fades out after the start of the tracking
static constexpr float REST_FADE_SEC = 2.0f;

// Time in which the pad part fades out after the drone is clear of its pad.
// Together with the climb to that point it is over about 8 s after the takeoff;
// show files keep other drones away sideways only for that long.
static constexpr float PAD_FADE_SEC = 6.0f;

// Planned climb in which the pad part of a drone that stands too high fades out,
// unless time or the largest acceleration sets the pace
static constexpr float PAD_FADE_CLIMB_M = 0.8f;

// The target sinks during a planned climb if the pad part is larger than the
// climb in which it fades out divided by 1.5, the steepest slope of the fade.
// Pad errors above 0.5 m, possible only while the pad check is off, get a
// longer climb instead.
static constexpr float MIN_FADE_CLIMB_PER_PAD_ERROR = 1.6f;

// Largest vertical acceleration that the fade of a drone that stands too high
// adds to the plan. The fade is stretched over more height on a fast climb to
// keep to it. Leaves room for the acceleration of the plan itself within the
// feed-forward limit of the AXIOLIGHT-REVB defaults, 3.5 m/s/s.
static constexpr float PAD_FADE_MAX_ACCEL_MSS = 2.0f;

// Smooth step from 0 to 1 while u goes from 0 to 1
DroneShowClimb::Fade DroneShowClimb::_smooth_step(float u, float u_rate, float u_accel)
{
    if (u >= 1.0f) {
        return { 1.0f, 0.0f, 0.0f };
    }
    const float slope = 6.0f * u * (1.0f - u);
    return {
        u * u * (3.0f - 2.0f * u),
        slope * u_rate,
        (6.0f - 12.0f * u) * u_rate * u_rate + slope * u_accel
    };
}

void DroneShowClimb::start(uint32_t now_ms, float height_error_m, float pad_error_m)
{
    reset();
    _active = true;
    _started_at_ms = now_ms;
    _pad_error_m = pad_error_m;
    _rest_error_m = height_error_m - pad_error_m;

    // The plan of a late drone is above it already, so there is less for a drone
    // that stands too high to wait for, or nothing. Without this it would rise
    // above a plan that is level by then, and sink back to it.
    if (_pad_error_m > 0.0f && _rest_error_m < 0.0f) {
        const float covered_m = MIN(_pad_error_m, -_rest_error_m);
        _pad_error_m -= covered_m;
        _rest_error_m += covered_m;
    }
}

void DroneShowClimb::update(
    uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms, float planned_accel_mss
) {
    if (!_active) {
        return;
    }

    _rest_fade = _smooth_step((now_ms - _started_at_ms) * 0.001f / REST_FADE_SEC, 1.0f / REST_FADE_SEC, 0.0f);
    _update_pad_fade(now_ms, planned_height_m, planned_climb_rate_ms, planned_accel_mss);

    _offset_rate_ms = -_pad_error_m * _pad_fade.rate - _rest_error_m * _rest_fade.rate;
    _offset_accel_mss = -_pad_error_m * _pad_fade.accel - _rest_error_m * _rest_fade.accel;

    if (_rest_fade.value >= 1.0f && _pad_fade.value >= 1.0f) {
        reset();
    }
}

void DroneShowClimb::_update_pad_fade(
    uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms, float planned_accel_mss
) {
    if (!_clear_of_pad) {
        return;
    }

    if (!_pad_fading) {
        _pad_fading = true;
        _last_update_at_ms = now_ms;
        _last_planned_height_m = planned_height_m;
    }

    const float elapsed_sec = (now_ms - _last_update_at_ms) * 0.001f;
    const float climbed_m = planned_height_m - _last_planned_height_m;
    _last_update_at_ms = now_ms;
    _last_planned_height_m = planned_height_m;

    // The progress never goes back, and never stops: time alone completes it
    const float min_rate = 1.0f / PAD_FADE_SEC;
    float rate = min_rate;
    float accel = 0.0f;
    float step = elapsed_sec * min_rate;

    if (_pad_error_m > 0.0f) {
        const float climb_m = MAX(PAD_FADE_CLIMB_M, MIN_FADE_CLIMB_PER_PAD_ERROR * _pad_error_m);

        // The smooth step accelerates by at most 6 * rate^2
        const float max_rate = MAX(sqrtf(PAD_FADE_MAX_ACCEL_MSS / (6.0f * _pad_error_m)), min_rate);
        const float rate_with_height = planned_climb_rate_ms / climb_m;

        rate = constrain_float(rate_with_height, min_rate, max_rate);
        if (rate_with_height > min_rate && rate_with_height < max_rate) {
            accel = planned_accel_mss / climb_m;
        }
        step = constrain_float(climbed_m / climb_m, elapsed_sec * min_rate, elapsed_sec * max_rate);
    }

    _pad_progress = MIN(_pad_progress + step, 1.0f);
    _pad_fade = _smooth_step(_pad_progress, rate, accel);
}
