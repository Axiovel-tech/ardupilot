#include "DroneShow_Climb.h"

#include <AP_Math/AP_Math.h>

// Time in which the rest fades out after the start of the tracking
static constexpr float REST_FADE_SEC = 2.0f;

// Time in which the pad part fades out after the drone is clear of its pad.
// Together with the climb to that point it is over about 8 s after the takeoff;
// show files keep other drones away sideways only for that long.
static constexpr float PAD_FADE_SEC = 6.0f;

// Planned climb in which the pad part of a drone that stands too high fades out
static constexpr float PAD_FADE_CLIMB_M = 0.8f;

// The target sinks during a planned climb if the pad part is larger than the
// climb in which it fades out divided by 1.5, the steepest slope of the fade.
// Pad errors above 0.5 m, possible only while the pad check is off, get a
// longer climb instead.
static constexpr float MIN_FADE_CLIMB_PER_PAD_ERROR = 1.6f;

namespace {

struct Fade {
    float value;  // 0 to 1
    float rate;   // 1/s
};

// Smooth step from 0 to 1 while u goes from 0 to 1
Fade smooth_step(float u, float u_rate)
{
    if (u <= 0.0f) {
        return { 0.0f, 0.0f };
    }
    if (u >= 1.0f) {
        return { 1.0f, 0.0f };
    }
    return { u * u * (3.0f - 2.0f * u), 6.0f * u * (1.0f - u) * u_rate };
}

Fade fade_with_time(uint32_t elapsed_ms, float duration_sec)
{
    return smooth_step(elapsed_ms * 0.001f / duration_sec, 1.0f / duration_sec);
}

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

void DroneShowClimb::update(uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms)
{
    if (!_active) {
        return;
    }

    const Fade rest = fade_with_time(now_ms - _started_at_ms, REST_FADE_SEC);
    _rest_faded = rest.value;

    const float pad_rate = _update_pad_fade(now_ms, planned_height_m, planned_climb_rate_ms);
    _offset_rate_ms = -_pad_error_m * pad_rate - _rest_error_m * rest.rate;

    if (_rest_faded >= 1.0f && _pad_faded >= 1.0f) {
        reset();
    }
}

float DroneShowClimb::_update_pad_fade(uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms)
{
    if (!_clear_of_pad) {
        return 0.0f;
    }

    if (!_pad_fading) {
        _pad_fading = true;
        _pad_fade_started_at_ms = now_ms;
        _pad_fade_start_height_m = planned_height_m;
    }

    Fade fade = fade_with_time(now_ms - _pad_fade_started_at_ms, PAD_FADE_SEC);

    if (_pad_error_m > 0.0f) {
        const float climb_m = MAX(PAD_FADE_CLIMB_M, MIN_FADE_CLIMB_PER_PAD_ERROR * _pad_error_m);
        const Fade with_height = smooth_step(
            (planned_height_m - _pad_fade_start_height_m) / climb_m, planned_climb_rate_ms / climb_m
        );
        if (with_height.value > fade.value) {
            fade = with_height;
        }
    }

    // What has faded does not come back when the plan sinks again
    if (fade.value < _pad_faded) {
        return 0.0f;
    }

    _pad_faded = fade.value;
    return MAX(fade.rate, 0.0f);
}
