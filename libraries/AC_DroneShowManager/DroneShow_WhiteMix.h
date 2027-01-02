#pragma once

/// @file   DroneShow_WhiteMix.h
/// @brief  Calibrated RGB -> RGBW conversion for LEDs with a separate white die.
///
/// Plain C with no dependencies so that it can be unit-tested on its own.

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Converts a show colour to RGBW drive values using a measured description of
 * the LED.
 *
 * Light is counted in "die units": the light of the R, G and B dies at drive
 * value 1 each. The function works in three steps.
 *
 * 1. Balance. The colour dies of RGBW LEDs are rarely balanced: driving all
 *    three at 255 does not give a neutral white and driving red and green at
 *    255 does not give yellow. `balance` is the drive of each colour die per
 *    unit of the show colour: the show white (255, 255, 255) asks for the light
 *    of the dies at (255 * balance[0], 255 * balance[1], 255 * balance[2]), so
 *    `balance` is the die mix that looks like the wanted white, with its
 *    largest component normally 1. For example { 1, 0.55, 0.21 } dims green
 *    and blue so that white looks neutral and yellow looks yellow. Components
 *    are clamped to [0, 1]; if none is positive, { 1, 1, 1 } is used.
 *
 * 2. Brightness. The balanced colour is scaled by a gain k >= 1 when the LED can
 *    produce more of the same colour, the white die being much brighter than
 *    the colour dies. k depends only on the hue and saturation of the colour,
 *    not on its value, so dimming stays linear: (128, 0, 0) is half the light
 *    of (255, 0, 0). `max_gain` caps k: 1 keeps every colour at the light its
 *    balanced colour dies alone would give (brightness ratios between colours
 *    as on a screen), larger values allow that much more, and 0 or less means
 *    no cap (every colour as bright as the LED can make it).
 *
 * 3. White die. `white_ref` is the light of the white die at full drive (255),
 *    in die units divided by 255: { 2.7, 1.5, 0.58 } means the white die at
 *    255 matches the colour dies at (2.7 * 255, 1.5 * 255, 0.58 * 255).
 *    As much of the light as possible goes to the white die without changing
 *    it, white = min_i(light[i] / white_ref[i]) capped at 255, and the colour
 *    dies make up the remainder. A component of zero (or less, or NaN) means
 *    the white die has no light in that channel.
 *
 * `out` receives { red, green, blue, white }.
 */
void drone_show_color_mix(const uint8_t rgb[3], const float balance[3], const float white_ref[3],
                          float max_gain, uint8_t out[4]);

#ifdef __cplusplus
}
#endif
