#include "DroneShow_PadHeight.h"

#include <AP_Math/AP_Math.h>

void DroneShowRestHeight::add(uint32_t now_ms, float height_m)
{
    const uint32_t elapsed_ms = now_ms - _last_sample_at_ms;

    if (_count > 0) {
        if (elapsed_ms < SAMPLE_INTERVAL_MS) {
            return;
        }
        if (elapsed_ms > MAX_GAP_MS) {
            clear();
        }
    }

    _samples[_next] = height_m;
    _next = (_next + 1) % NUM_SAMPLES;
    if (_count < NUM_SAMPLES) {
        _count++;
    }
    _last_sample_at_ms = now_ms;
}

bool DroneShowRestHeight::get_average(float& height_m) const
{
    if (_count < NUM_SAMPLES) {
        return false;
    }

    float sum = 0.0f;
    for (float sample : _samples) {
        sum += sample;
    }
    height_m = sum / NUM_SAMPLES;
    return true;
}

DroneShowPadHeightResult check_drone_show_pad_height(
    float height_m, float planned_height_m, float offset_m, float margin_m
) {
    const float error_m = height_m - planned_height_m;

    // Written so that a NaN fails the check
    if (!(fabsf(error_m) <= DRONE_SHOW_MAX_PAD_HEIGHT_ERROR_M)) {
        return DroneShowPadHeightResult::OverLimit;
    }
    if (!(fabsf(error_m - offset_m) <= margin_m)) {
        return DroneShowPadHeightResult::OffPad;
    }
    return DroneShowPadHeightResult::Ok;
}
