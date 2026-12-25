#include <AP_gtest.h>

#include <functional>
#include <vector>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_DroneShowManager/DroneShow_Climb.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

constexpr uint32_t STEP_MS = 20;
constexpr float CLEAR_OF_PAD_M = 0.2f;

struct Sample {
    float t, planned, target, rate, accel;
};

// Flies a plan with a drone that is always on its target. The plan is the
// height above the planned start height at a time after the start of the tracking.
std::vector<Sample> fly(
    const std::function<float(float)>& plan, float pad_error, float rest_error,
    float duration = 12, uint32_t start_ms = 1000
) {
    DroneShowClimb climb;
    std::vector<Sample> result;
    const float start_height = plan(0) + pad_error + rest_error;

    climb.start(start_ms, pad_error + rest_error, pad_error);
    for (uint32_t ms = 0; ms <= duration * 1000; ms += STEP_MS) {
        const float t = ms * 0.001f;
        const float planned_rate = (plan(t + 0.01f) - plan(t - 0.01f)) / 0.02f;
        const float planned_accel = (plan(t + 0.05f) - 2 * plan(t) + plan(t - 0.05f)) / 0.0025f;
        climb.update(start_ms + ms, plan(t), planned_rate, planned_accel);
        const float target = plan(t) + climb.offset_m();
        result.push_back({ t, plan(t), target, planned_rate + climb.offset_rate_ms(),
                           planned_accel + climb.offset_accel_mss() });
        if (target - start_height >= CLEAR_OF_PAD_M) {
            climb.set_clear_of_pad();
        }
    }
    return result;
}

std::function<float(float)> climb_to(float rate, float height)
{
    return [=](float t) { return constrain_float(rate * t, 0, height); };
}

// Climb of a show: from rest to rest with a smooth acceleration, as the show files have it
std::function<float(float)> smooth_climb(float height, float duration)
{
    return [=](float t) {
        const float s = constrain_float(t / duration, 0, 1);
        return height * s * s * s * (10 - 15 * s + 6 * s * s);
    };
}

float largest_accel(const std::vector<Sample>& samples)
{
    float largest = 0;
    for (const Sample& s : samples) {
        largest = MAX(largest, fabsf(s.accel));
    }
    return largest;
}

float largest_drop(const std::vector<Sample>& samples)
{
    float highest = samples.front().target, drop = 0;
    for (const Sample& s : samples) {
        highest = MAX(highest, s.target);
        drop = MAX(drop, highest - s.target);
    }
    return drop;
}

float lowest_rate(const std::vector<Sample>& samples)
{
    float lowest = INFINITY;
    for (const Sample& s : samples) {
        lowest = MIN(lowest, s.rate);
    }
    return lowest;
}

float offset_gone_at(const std::vector<Sample>& samples)
{
    float gone_at = 0;
    for (const Sample& s : samples) {
        if (fabsf(s.target - s.planned) > 0.001f) {
            gone_at = s.t + STEP_MS * 0.001f;
        }
    }
    return gone_at;
}

}

TEST(DroneShowClimb, NoOffsetWithoutStart)
{
    DroneShowClimb climb;
    climb.set_clear_of_pad();
    climb.update(5000, 1, 1, 0);
    EXPECT_FALSE(climb.is_active());
    EXPECT_FLOAT_EQ(climb.offset_m(), 0);
    EXPECT_FLOAT_EQ(climb.offset_rate_ms(), 0);
}

TEST(DroneShowClimb, StartsWhereTheDroneIs)
{
    DroneShowClimb climb;
    climb.start(1000, -0.8f, -0.5f);
    climb.update(1000, 0.02f, 0.1f, 0);
    EXPECT_TRUE(climb.is_active());
    EXPECT_FLOAT_EQ(climb.pad_offset_m(), -0.5f);
    EXPECT_FLOAT_EQ(climb.rest_offset_m(), -0.3f);
    EXPECT_FLOAT_EQ(climb.offset_m(), -0.8f);
    EXPECT_FLOAT_EQ(climb.offset_rate_ms(), 0);
}

TEST(DroneShowClimb, LatenessIsTakenOffAHighPad)
{
    struct { float pad, rest, expected_pad, expected_rest; } cases[] = {
        { 0.5f, -0.3f, 0.2f, 0 },
        { 0.5f, -1.2f, 0, -0.7f },
        { 0.5f, 0.1f, 0.5f, 0.1f },
        { -0.5f, 0.3f, -0.5f, 0.3f },
    };
    for (const auto& c : cases) {
        DroneShowClimb climb;
        climb.start(0, c.pad + c.rest, c.pad);
        EXPECT_NEAR(climb.pad_offset_m(), c.expected_pad, 1e-6f);
        EXPECT_NEAR(climb.rest_offset_m(), c.expected_rest, 1e-6f);
    }
}

TEST(DroneShowClimb, PadPartWaitsUntilClearOfPad)
{
    DroneShowClimb climb;
    climb.start(0, 0.3f, 0.3f);
    climb.update(10000, 5, 1, 0);
    EXPECT_FLOAT_EQ(climb.offset_m(), 0.3f);
    EXPECT_TRUE(climb.is_active());
}

TEST(DroneShowClimb, RestFadesInTwoSeconds)
{
    DroneShowClimb climb;
    climb.start(0, -0.4f, 0);
    climb.update(1000, 0, 0, 0);
    EXPECT_FLOAT_EQ(climb.offset_m(), -0.2f);
    EXPECT_FLOAT_EQ(climb.offset_rate_ms(), 0.3f);
    climb.update(2000, 0, 0, 0);
    EXPECT_FLOAT_EQ(climb.offset_m(), 0);
}

TEST(DroneShowClimb, TooHighWaitsForThePlan)
{
    for (float rate : { 0.3f, 0.6f, 1.2f }) {
        const auto samples = fly(climb_to(rate, 2.5f), 0.5f, 0);
        EXPECT_LT(largest_drop(samples), 0.001f) << rate;
        EXPECT_GE(lowest_rate(samples), 0) << rate;
        // 0.2 m until clear of the pad, then 0.8 m of climb, or longer if that asks for more than 2 m/s/s
        EXPECT_NEAR(offset_gone_at(samples), 0.2f / rate + MAX(0.8f / rate, sqrtf(6 * 0.5f / 2)), 0.1f) << rate;
    }
}

TEST(DroneShowClimb, TooLowClimbsFaster)
{
    const auto samples = fly(climb_to(0.6f, 2.5f), -0.5f, 0);
    EXPECT_LT(largest_drop(samples), 0.001f);
    EXPECT_GE(lowest_rate(samples), 0);
    EXPECT_LT(offset_gone_at(samples), 8);
}

TEST(DroneShowClimb, LowShowSinksSlowly)
{
    const auto samples = fly(climb_to(0.6f, 0.5f), 0.5f, 0);
    // at most 1.5 * 0.5 m / 6 s with the clock, once the plan is level
    for (const Sample& s : samples) {
        if (s.t > 1) {
            EXPECT_GT(s.rate, -0.126f);
        }
    }
    EXPECT_LT(offset_gone_at(samples), 8);
}

TEST(DroneShowClimb, LateStart)
{
    // The drone stands at the planned start height plus the pad error, while
    // the plan is 2 s into its climb already
    const auto late = [](float t) { return constrain_float(0.6f * (t + 2), 0, 2.5f); };
    for (float pad_error : { -0.5f, 0.0f, 0.5f }) {
        const auto samples = fly(late, pad_error, -1.2f);
        EXPECT_NEAR(samples.front().target, pad_error, 0.001f);
        EXPECT_LT(offset_gone_at(samples), 8) << pad_error;
        EXPECT_LT(largest_drop(samples), 0.001f) << pad_error;
    }
}

TEST(DroneShowClimb, LateStartStaysBelowALevelPlan)
{
    const auto samples = fly([](float) { return 2.0f; }, 0.5f, -2.0f);
    for (const Sample& s : samples) {
        EXPECT_LE(s.target, 2.0f);
    }
    EXPECT_LE(offset_gone_at(samples), 2.0f);
}

TEST(DroneShowClimb, RateIsTheDerivativeOfTheTarget)
{
    // a climb to 2 m in 4 s that starts and ends at rest
    const auto plan = [](float t) { return 1 - cosf(constrain_float(t / 4, 0, 1) * M_PI); };
    for (float pad_error : { -0.5f, 0.2f, 0.5f }) {
        const auto samples = fly(plan, pad_error, -0.3f);
        for (size_t i = 1; i < samples.size(); i++) {
            const float mean_rate = (samples[i].rate + samples[i-1].rate) / 2;
            EXPECT_NEAR((samples[i].target - samples[i-1].target) / (STEP_MS * 0.001f), mean_rate, 0.02f)
                << "pad error " << pad_error << " at " << samples[i].t;
        }
    }
}

TEST(DroneShowClimb, AccelIsTheDerivativeOfTheRate)
{
    for (float pad_error : { -0.5f, 0.15f, 0.48f }) {
        const auto samples = fly(smooth_climb(3, 4), pad_error, 0.1f);
        for (size_t i = 1; i < samples.size(); i++) {
            const float mean_accel = (samples[i].accel + samples[i-1].accel) / 2;
            // steps only where a fade starts or ends
            if (fabsf(samples[i].accel - samples[i-1].accel) < 0.5f) {
                EXPECT_NEAR((samples[i].rate - samples[i-1].rate) / (STEP_MS * 0.001f), mean_accel, 0.25f)
                    << "pad error " << pad_error << " at " << samples[i].t;
            }
        }
    }
}

TEST(DroneShowClimb, TargetIsFlyable)
{
    // (height, duration) up to 1.56 m/s
    const float climbs[][2] = { {1.2f, 10}, {2, 4}, {2, 3}, {2.5f, 3}, {3, 4}, {3, 3.75f}, {5, 6} };
    for (const auto& climb : climbs) {
        for (float pad_error : { -0.48f, 0.15f, 0.3f, 0.48f }) {
            const auto samples = fly(smooth_climb(climb[0], climb[1]), pad_error, 0);
            // AXIOLIGHT-REVB: WP_ACC_Z 5 m/s/s, of which SHOW_ACC_FF_MAX leaves 3.5 to the show
            EXPECT_LT(largest_accel(samples), 3) << climb[0] << " m in " << climb[1] << " s, " << pad_error;
            EXPECT_LT(largest_drop(samples), 0.001f) << climb[0] << " m in " << climb[1] << " s, " << pad_error;
            float clear_at = 0;
            while (samples[clear_at / (STEP_MS * 0.001f)].target < pad_error + CLEAR_OF_PAD_M) {
                clear_at += STEP_MS * 0.001f;
            }
            EXPECT_LT(offset_gone_at(samples), clear_at + 6.1f) << climb[0] << " m in " << climb[1] << " s, " << pad_error;
        }
    }
}

TEST(DroneShowClimb, DoesNotComeBackWhenThePlanSinks)
{
    DroneShowClimb climb;
    climb.start(0, 0.4f, 0.4f);
    climb.set_clear_of_pad();
    climb.update(1000, 0.2f, 1, 0);
    climb.update(1500, 0.6f, 1, 0);
    const float offset = climb.offset_m();
    EXPECT_LT(offset, 0.4f);
    climb.update(1600, 0.4f, -1, 0);
    // goes on with time only
    EXPECT_LT(climb.offset_m(), offset);
    EXPECT_GT(climb.offset_m(), offset - 0.02f);
    EXPECT_NEAR(climb.offset_rate_ms(), (climb.offset_m() - offset) / 0.1f, 0.01f);
}

TEST(DroneShowClimb, LargeErrorDoesNotPushDown)
{
    EXPECT_LT(largest_drop(fly(climb_to(1, 8), 2, 0)), 0.001f);
}

TEST(DroneShowClimb, SurvivesTheWrapOfTheClock)
{
    const auto expected = fly(climb_to(0.6f, 2.5f), -0.3f, -0.1f);
    const auto wrapped = fly(climb_to(0.6f, 2.5f), -0.3f, -0.1f, 12, UINT32_MAX - 1500);
    ASSERT_EQ(expected.size(), wrapped.size());
    for (size_t i = 0; i < expected.size(); i++) {
        EXPECT_FLOAT_EQ(expected[i].target, wrapped[i].target);
    }
}

AP_GTEST_MAIN()
