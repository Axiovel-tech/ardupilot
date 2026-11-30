#include "DroneShow_WhiteMix.h"

#include <math.h>

/* Upper bound of the gain search when the gain is not capped. A single colour
 * die is at least this many times dimmer than the rest of the LED only for
 * nonsensical calibrations. */
#define MAX_UNCAPPED_GAIN 64.0f

/* Light of the white die is used only on channels where its reference is
 * positive; NaN fails the comparison and is ignored as well. */
static int has_white(const float white_ref[3], int i)
{
    return white_ref[i] > 0.0f;
}

/* Largest drive of the white die that does not exceed `light` on any channel,
 * capped at 255; 0 when the white die has no light on any channel. */
static float white_for(const float light[3], const float white_ref[3])
{
    float white = 255.0f;
    int constrained = 0;
    int i;

    for (i = 0; i < 3; i++) {
        if (has_white(white_ref, i)) {
            const float limit = light[i] / white_ref[i];
            if (limit < white) {
                white = limit;
            }
            constrained = 1;
        }
    }

    return (constrained && white > 0.0f) ? white : 0.0f;
}

/* Whether `light` (die units) can be produced: the white die takes as much as
 * it can, which leaves the least for every colour die at once. */
static int feasible(const float light[3], const float white_ref[3])
{
    const float white = white_for(light, white_ref);
    int i;

    for (i = 0; i < 3; i++) {
        float rest = light[i];
        if (has_white(white_ref, i)) {
            rest -= white * white_ref[i];
        }
        if (rest > 255.0f + 1e-3f) {
            return 0;
        }
    }

    return 1;
}

static float clamp_unit(float value)
{
    /* NaN compares false and becomes 0 */
    return value > 1.0f ? 1.0f : (value > 0.0f ? value : 0.0f);
}

static uint8_t to_drive(float value)
{
    value = roundf(value);
    return value <= 0.0f ? 0 : (value >= 255.0f ? 255 : (uint8_t) value);
}

void drone_show_color_mix(const uint8_t rgb[3], const float balance[3], const float white_ref[3],
                          float max_gain, uint8_t out[4])
{
    float bal[3], full[3], light[3], probe[3];
    float lo, hi, gain, white;
    uint8_t value;
    int i, step;

    out[0] = out[1] = out[2] = out[3] = 0;

    value = rgb[0];
    if (rgb[1] > value) {
        value = rgb[1];
    }
    if (rgb[2] > value) {
        value = rgb[2];
    }
    if (value == 0) {
        return;
    }

    /* An unusable balance (all zero or invalid) would turn the LED dark;
     * fall back to unbalanced dies instead */
    for (i = 0; i < 3; i++) {
        bal[i] = clamp_unit(balance[i]);
    }
    if (bal[0] + bal[1] + bal[2] <= 0.0f) {
        bal[0] = bal[1] = bal[2] = 1.0f;
    }

    /* The colour at full value (its largest component at 255), in die units */
    for (i = 0; i < 3; i++) {
        full[i] = bal[i] * rgb[i] * 255.0f / value;
    }

    /* Largest gain that the LED can still produce for this hue; feasibility
     * only gets harder as the gain grows, so a bisection finds the limit.
     * Gain 1 is always feasible because the balance is at most 1. */
    hi = (max_gain > 0.0f) ? max_gain : MAX_UNCAPPED_GAIN;
    if (!(hi >= 1.0f)) {
        hi = 1.0f;
    }
    for (i = 0; i < 3; i++) {
        probe[i] = full[i] * hi;
    }
    if (feasible(probe, white_ref)) {
        gain = hi;
    } else {
        lo = 1.0f;
        for (step = 0; step < 32; step++) {
            const float mid = 0.5f * (lo + hi);
            for (i = 0; i < 3; i++) {
                probe[i] = full[i] * mid;
            }
            if (feasible(probe, white_ref)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        gain = lo;
    }

    /* Light asked for this colour at its own value: the gain depends on the
     * hue only, so dimming stays linear */
    for (i = 0; i < 3; i++) {
        light[i] = bal[i] * rgb[i] * gain;
    }

    /* White is rounded down so that the colour dies only ever add light, and
     * they take the exact remainder */
    white = floorf(white_for(light, white_ref));
    for (i = 0; i < 3; i++) {
        float rest = light[i];
        if (has_white(white_ref, i)) {
            rest -= white * white_ref[i];
        }
        out[i] = to_drive(rest);
    }
    out[3] = (uint8_t) white;
}
