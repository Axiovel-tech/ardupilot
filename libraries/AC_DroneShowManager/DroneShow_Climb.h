#pragma once

/// @file   DroneShow_Climb.h
/// @brief  Height offset of a drone that follows the show from its pad

#include <stdint.h>

// A drone that follows the show from the pad starts at a height that differs
// from the planned one. This class says how far above the planned height the
// drone has to be at any moment, so that the difference disappears without a
// jump. The difference has two parts:
//
// - the pad part: the drone stands higher or lower than the show planned. It
//   stays until the drone is clear of its pad, then it fades out with time. For
//   a drone that stands too high it also fades out with the height that the plan
//   gains, whichever is faster: the drone waits for the plan to come up to it.
// - the rest: the start was late, or the height estimate moved while the motors
//   were idling. It fades out with time from the start of the tracking. A rest
//   below the plan is first taken off a pad part above it.
class DroneShowClimb {
public:
    // Forgets the climb; the offset is zero from now on
    void reset() { *this = DroneShowClimb(); }

    // Starts the climb at the moment when the drone starts tracking the show.
    // height_error_m is the height of the drone above the planned height at
    // this moment; pad_error_m is the part of it that comes from its pad.
    void start(uint32_t now_ms, float height_error_m, float pad_error_m);

    // Notes that the drone is clear of its pad, which lets the pad part fade
    // out from the next update on
    void set_clear_of_pad() { _clear_of_pad = true; }

    // Moves on to the given time, planned height and planned climb rate
    void update(uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms);

    // Returns whether there is an offset that has not faded out yet
    bool is_active() const { return _active; }

    // Height above the planned height to fly at, and its rate of change
    float offset_m() const { return pad_offset_m() + rest_offset_m(); }
    float offset_rate_ms() const { return _offset_rate_ms; }

    // The two parts of the offset
    float pad_offset_m() const { return _pad_error_m * (1.0f - _pad_faded); }
    float rest_offset_m() const { return _rest_error_m * (1.0f - _rest_faded); }

private:
    bool _active = false;
    bool _clear_of_pad = false;
    bool _pad_fading = false;

    uint32_t _started_at_ms = 0;
    float _pad_error_m = 0.0f;
    float _rest_error_m = 0.0f;

    // Time and planned height when the pad part started to fade
    uint32_t _pad_fade_started_at_ms = 0;
    float _pad_fade_start_height_m = 0.0f;

    // Faded fraction of the two parts, 0 to 1
    float _pad_faded = 0.0f;
    float _rest_faded = 0.0f;

    float _offset_rate_ms = 0.0f;

    // Updates _pad_faded and returns its rate of change
    float _update_pad_fade(uint32_t now_ms, float planned_height_m, float planned_climb_rate_ms);
};
