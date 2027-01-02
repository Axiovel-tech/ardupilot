#pragma once

/// @file   DroneShow_PadHeight.h
/// @brief  Check of the height of the pad that a drone stands on

#include <stdint.h>

// Average height of a drone that stands at rest with its motors off, over a
// sliding window. The height estimate can sink by 0.3 m while the motors idle,
// so the caller must stop adding samples when they start.
class DroneShowRestHeight {
public:
    void clear() { _count = _next = 0; }

    // Adds a height. Samples that come faster than needed are ignored; a gap
    // between the samples starts a new window.
    void add(uint32_t now_ms, float height_m);

    // Returns whether the window is full, and the average height in it
    bool get_average(float& height_m) const;

private:
    static constexpr uint32_t SAMPLE_INTERVAL_MS = 100;
    static constexpr uint32_t MAX_GAP_MS = 1000;
    static constexpr uint8_t NUM_SAMPLES = 30;  // 3 s

    float _samples[NUM_SAMPLES];
    uint8_t _count = 0;
    uint8_t _next = 0;
    uint32_t _last_sample_at_ms = 0;
};

// Result of the pad height check; logged in SHPH
enum class DroneShowPadHeightResult : uint8_t {
    NotChecked = 0,     // no common height reference, or the check is turned off
    Ok = 1,
    NotMeasured = 2,    // no average height at rest yet
    OffPad = 3,         // further than the margin from the expected height
    OverLimit = 4,      // too far from the planned height for the climb, whatever the offset
};

// Largest difference between the height of a drone at rest and the planned
// height of its pad that the climb of the show is designed for, in meters
static constexpr float DRONE_SHOW_MAX_PAD_HEIGHT_ERROR_M = 0.5f;

// Compares the height of a drone at rest with the planned height of its pad,
// both above the height reference of the show. offset_m is the height by which
// all the pads are known to differ from the plan.
DroneShowPadHeightResult check_drone_show_pad_height(
    float height_m, float planned_height_m, float offset_m, float margin_m
);
