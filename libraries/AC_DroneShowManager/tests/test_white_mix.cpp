/*
 * Tests of the calibrated RGB -> RGBW conversion (DroneShow_WhiteMix.c).
 */

#include <AP_gtest.h>

#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_DroneShowManager/DroneShow_WhiteMix.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

struct Calib {
    float balance[3];
    float white_ref[3];
    float max_gain;
};

struct Rgbw {
    uint8_t r, g, b, w;
};

// No correction at all: balanced dies, a white die equal to R+G+B, no gain
const Calib kIdentity = { { 1, 1, 1 }, { 1, 1, 1 }, 1 };

// First-pass calibration of drone 11 (2026-11-30/12-01): white die at 80
// matched RGB (218, 120, 46) in the camera; by eye #FF8C36 is a neutral white
// and #FF8C00 is yellow. (The board default uses blue 0.28, a compromise with
// magenta and cyan; these tests only exercise the arithmetic.)
const Calib kDrone11 = { { 1.0f, 0.55f, 0.21f }, { 2.724f, 1.499f, 0.578f }, 0 };

// AXIOLIGHT-REVB board default (hwdef defaults.parm)
const Calib kRevbDefault = { { 1.0f, 0.55f, 0.28f }, { 2.724f, 1.499f, 0.578f }, 0 };

Rgbw mix(uint8_t r, uint8_t g, uint8_t b, const Calib& c)
{
    const uint8_t rgb[3] = { r, g, b };
    uint8_t out[4];
    drone_show_color_mix(rgb, c.balance, c.white_ref, c.max_gain, out);
    return { out[0], out[1], out[2], out[3] };
}

Calib with_gain(Calib c, float max_gain)
{
    c.max_gain = max_gain;
    return c;
}

// Light produced on each channel (die units), counting the white die by its reference
void light(const Rgbw& o, const Calib& c, float result[3])
{
    const uint8_t dies[3] = { o.r, o.g, o.b };
    for (int i = 0; i < 3; i++) {
        result[i] = dies[i] + o.w * (c.white_ref[i] > 0 ? c.white_ref[i] : 0);
    }
}

int max3(int a, int b, int c)
{
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
}

} // namespace

// With no correction and no gain the conversion is exactly min-subtraction,
// the removed SHOW_LEDx_WMODE Auto: the code defaults keep it on boards without
// a measured calibration.
TEST(DroneShowColorMix, IdentityIsMinSubtraction)
{
    for (int r = 0; r < 256; r += 5) {
        for (int g = 0; g < 256; g += 5) {
            for (int b = 0; b < 256; b += 5) {
                const Rgbw o = mix(r, g, b, kIdentity);
                const int m = r < g ? (r < b ? r : b) : (g < b ? g : b);
                ASSERT_EQ(o.w, m);
                ASSERT_EQ(o.r, r - m);
                ASSERT_EQ(o.g, g - m);
                ASSERT_EQ(o.b, b - m);
            }
        }
    }
}

// With gain 1 the LED produces exactly the balanced colour: each channel gets
// balance * value, to within the rounding of the colour dies.
TEST(DroneShowColorMix, GainOneGivesBalancedLight)
{
    const Calib calibs[] = {
        with_gain(kDrone11, 1),
        { { 1, 1, 1 }, { 2.0f, 1.5f, 1.0f }, 1 },
        { { 0.8f, 1.0f, 0.5f }, { 0.5f, 0.5f, 0.5f }, 1 },
        { { 1, 0.6f, 0.3f }, { 3.0f, 2.2f, 0.9f }, 1 },
    };
    for (const auto& c : calibs) {
        for (int r = 0; r < 256; r += 3) {
            for (int g = 0; g < 256; g += 3) {
                for (int b = 0; b < 256; b += 3) {
                    const Rgbw o = mix(r, g, b, c);
                    float got[3];
                    light(o, c, got);
                    const int rgb[3] = { r, g, b };
                    for (int i = 0; i < 3; i++) {
                        ASSERT_NEAR(got[i], c.balance[i] * rgb[i], 0.5f + 1e-3f)
                            << "rgb " << r << "," << g << "," << b << " channel " << i;
                    }
                }
            }
        }
    }
}

// Whatever the gain, the light keeps the hue of the balanced colour and
// dimming a colour (scaling all its components) scales the light the same way.
TEST(DroneShowColorMix, HueKeptAndDimmingLinear)
{
    const Calib calibs[] = { kDrone11, with_gain(kDrone11, 2), { { 1, 1, 1 }, { 2.0f, 1.5f, 1.0f }, 0 } };
    const int colours[][3] = {
        { 255, 255, 255 }, { 255, 128, 128 }, { 200, 150, 255 }, { 128, 128, 255 }, { 255, 200, 150 },
        { 255, 255, 0 }, { 0, 0, 255 }, { 255, 0, 0 }, { 0, 255, 255 }, { 255, 166, 0 }, { 30, 60, 90 },
    };
    for (const auto& c : calibs) {
        for (const auto& col : colours) {
            const Rgbw full = mix(col[0], col[1], col[2], c);
            const Rgbw half = mix(col[0] / 2, col[1] / 2, col[2] / 2, c);
            float lf[3], lh[3];
            light(full, c, lf);
            light(half, c, lh);
            const float m = (float) max3(col[0], col[1], col[2]);
            const float mh = (float) max3(col[0] / 2, col[1] / 2, col[2] / 2);
            // gain shared by every channel of this colour, read on the channel
            // with the most light (least rounding error)
            int k = 0;
            for (int i = 1; i < 3; i++) {
                if (c.balance[i] * col[i] > c.balance[k] * col[k]) {
                    k = i;
                }
            }
            const float gain = lf[k] / (c.balance[k] * col[k]);
            ASSERT_GE(gain, 1.0f - 1e-3f);
            for (int i = 0; i < 3; i++) {
                const float want = gain * c.balance[i] * col[i];
                // colour dies round to half a step; the white die rounds down
                // and the remainder may clip at full drive
                const float tol = 0.5f + 3.0f;
                ASSERT_NEAR(lf[i], want, tol) << "colour " << col[0] << "," << col[1] << "," << col[2] << " ch " << i;
                ASSERT_NEAR(lh[i], want * mh / m, tol) << "half of " << col[0] << "," << col[1] << "," << col[2];
            }
        }
    }
}

// Drone 11 at gain 1 (brightness as on a screen): white is almost only the
// white die, at 92 (limited by blue: 0.21 * 255 / 0.578), yellow is #FF8C00,
// blue is dimmed to its balance.
TEST(DroneShowColorMix, Drone11GainOne)
{
    const Calib c = with_gain(kDrone11, 1);
    Rgbw o = mix(255, 255, 255, c);
    EXPECT_EQ(o.w, 92);
    EXPECT_EQ(o.r, 4);   // 255 - 92 * 2.724
    EXPECT_EQ(o.g, 2);   // 140.25 - 92 * 1.499
    EXPECT_EQ(o.b, 0);   // 53.55 - 92 * 0.578

    o = mix(255, 255, 0, c);
    EXPECT_EQ(o.r, 255);
    EXPECT_EQ(o.g, 140);
    EXPECT_EQ(o.b, 0);
    EXPECT_EQ(o.w, 0);

    o = mix(0, 0, 255, c);
    EXPECT_EQ(o.b, 54);
    EXPECT_EQ(o.w, 0);
}

// Drone 11 without a gain cap: every colour as bright as the LED allows.
// Pure colours drive their dies fully, white uses the white die fully plus
// the balanced colour dies, yellow keeps its #FF8C00 hue.
TEST(DroneShowColorMix, Drone11Uncapped)
{
    Rgbw o = mix(0, 0, 255, kDrone11);
    EXPECT_EQ(o.b, 255);
    EXPECT_EQ(o.r, 0);
    EXPECT_EQ(o.g, 0);
    EXPECT_EQ(o.w, 0);

    o = mix(255, 0, 0, kDrone11);
    EXPECT_EQ(o.r, 255);
    EXPECT_EQ(o.w, 0);

    o = mix(255, 255, 0, kDrone11);
    EXPECT_EQ(o.r, 255);
    EXPECT_EQ(o.g, 140);
    EXPECT_EQ(o.b, 0);
    EXPECT_EQ(o.w, 0);

    o = mix(255, 255, 255, kDrone11);
    EXPECT_EQ(o.w, 255);
    EXPECT_GE(o.r, 250);
    EXPECT_NEAR(o.g, 140, 3);
    EXPECT_NEAR(o.b, 54, 3);
}

// The board default: yellow, magenta and cyan come out as the eye-matched die
// mixes #FF8C00, #FF0047 and #00FF82, pure colours at full drive, and white
// uses the white die fully (it is a little warmer than this white point, so
// the blue die tops it up).
TEST(DroneShowColorMix, RevbDefault)
{
    Rgbw o = mix(255, 255, 0, kRevbDefault);
    EXPECT_EQ(o.r, 255);
    EXPECT_EQ(o.g, 140);
    EXPECT_EQ(o.b, 0);
    EXPECT_EQ(o.w, 0);

    o = mix(255, 0, 255, kRevbDefault);
    EXPECT_EQ(o.r, 255);
    EXPECT_EQ(o.g, 0);
    EXPECT_EQ(o.b, 71);
    EXPECT_EQ(o.w, 0);

    o = mix(0, 255, 255, kRevbDefault);
    EXPECT_EQ(o.r, 0);
    EXPECT_EQ(o.g, 255);
    EXPECT_EQ(o.b, 130);
    EXPECT_EQ(o.w, 0);

    o = mix(0, 0, 255, kRevbDefault);
    EXPECT_EQ(o.b, 255);
    EXPECT_EQ(o.r + o.g + o.w, 0);

    o = mix(255, 255, 255, kRevbDefault);
    EXPECT_EQ(o.w, 255);
    EXPECT_GE(o.r, 250);
    EXPECT_NEAR(o.g, 140, 3);
    EXPECT_NEAR(o.b, 118, 3);
}

// A cap at the white die's own gain (white_ref / balance, about 2.72 here)
// makes white almost only the white die at full drive; the colour dies only
// absorb the 1 % by which the measured white die and balance differ.
TEST(DroneShowColorMix, CapForWhiteDieOnlyWhite)
{
    const Calib c = with_gain(kDrone11, 2.72f);
    const Rgbw o = mix(255, 255, 255, c);
    EXPECT_GE(o.w, 250);
    EXPECT_LE(o.r, 10);
    EXPECT_LE(o.g, 10);
    EXPECT_LE(o.b, 10);
}

// Black stays black; an all-zero or NaN balance falls back to unbalanced dies;
// a zero or NaN white reference component does not limit white.
TEST(DroneShowColorMix, EdgeCases)
{
    Rgbw o = mix(0, 0, 0, kDrone11);
    EXPECT_EQ(o.r + o.g + o.b + o.w, 0);

    const Calib zero_balance = { { 0, 0, 0 }, { 1, 1, 1 }, 1 };
    o = mix(10, 20, 30, zero_balance);
    EXPECT_EQ(o.w, 10);
    EXPECT_EQ(o.r, 0);
    EXPECT_EQ(o.g, 10);
    EXPECT_EQ(o.b, 20);

    const Calib nan_balance = { { NAN, NAN, NAN }, { 1, 1, 1 }, 1 };
    o = mix(10, 20, 30, nan_balance);
    EXPECT_EQ(o.w, 10);

    const Calib red_free_white = { { 1, 1, 1 }, { 0, 1, 1 }, 1 };
    o = mix(0, 200, 200, red_free_white);
    EXPECT_EQ(o.w, 200);
    EXPECT_EQ(o.r + o.g + o.b, 0);

    const Calib no_white = { { 1, 1, 1 }, { NAN, NAN, NAN }, 1 };
    o = mix(10, 20, 30, no_white);
    EXPECT_EQ(o.w, 0);
    EXPECT_EQ(o.r, 10);
    EXPECT_EQ(o.g, 20);
    EXPECT_EQ(o.b, 30);
}

AP_GTEST_MAIN()
