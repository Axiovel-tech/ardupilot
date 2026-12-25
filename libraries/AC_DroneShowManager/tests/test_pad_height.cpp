#include <AP_gtest.h>

#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_DroneShowManager/DroneShow_PadHeight.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using Result = DroneShowPadHeightResult;

TEST(DroneShowPadHeight, TwoSided)
{
    EXPECT_EQ(check_drone_show_pad_height(0.50f, 0.5f, 0, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.58f, 0.5f, 0, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.42f, 0.5f, 0, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.70f, 0.5f, 0, 0.15f), Result::OffPad);
    EXPECT_EQ(check_drone_show_pad_height(0.30f, 0.5f, 0, 0.15f), Result::OffPad);
}

TEST(DroneShowPadHeight, CommonOffset)
{
    EXPECT_EQ(check_drone_show_pad_height(0.70f, 0.5f, 0.2f, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.30f, 0.5f, -0.2f, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.50f, 0.5f, 0.2f, 0.15f), Result::OffPad);
}

TEST(DroneShowPadHeight, LimitHoldsWhateverTheOffset)
{
    EXPECT_EQ(check_drone_show_pad_height(0.49f, 0, 0.5f, 0.15f), Result::Ok);
    EXPECT_EQ(check_drone_show_pad_height(0.51f, 0, 0.5f, 0.15f), Result::OverLimit);
    EXPECT_EQ(check_drone_show_pad_height(-0.51f, 0, -0.5f, 0.15f), Result::OverLimit);
    EXPECT_EQ(check_drone_show_pad_height(0.51f, 0, 0, 3), Result::OverLimit);
}

TEST(DroneShowPadHeight, NanFails)
{
    EXPECT_EQ(check_drone_show_pad_height(NAN, 0, 0, 0.15f), Result::OverLimit);
    EXPECT_EQ(check_drone_show_pad_height(0, 0, NAN, 0.15f), Result::OffPad);
    EXPECT_EQ(check_drone_show_pad_height(0, 0, 0, NAN), Result::OffPad);
}

TEST(DroneShowPadHeight, NegativeMarginFails)
{
    EXPECT_EQ(check_drone_show_pad_height(0, 0, 0, -0.15f), Result::OffPad);
}

TEST(DroneShowRestHeight, AveragesThreeSeconds)
{
    DroneShowRestHeight rest;
    float average = -1;
    uint32_t now = 1000;

    // 25 Hz, alternating around 2 m
    for (; now < 1000 + 2800; now += 40) {
        rest.add(now, 2);
    }
    EXPECT_FALSE(rest.get_average(average));
    for (; now < 1000 + 4000; now += 40) {
        rest.add(now, 2);
    }
    ASSERT_TRUE(rest.get_average(average));
    EXPECT_FLOAT_EQ(average, 2);

    // moved to another pad: only the new height counts once the window is full of it
    for (; now < 1000 + 8000; now += 40) {
        rest.add(now, (now / 40) % 2 ? 2.51f : 2.49f);
    }
    ASSERT_TRUE(rest.get_average(average));
    EXPECT_NEAR(average, 2.5f, 0.011f);
}

TEST(DroneShowRestHeight, GapStartsANewWindow)
{
    DroneShowRestHeight rest;
    float average;

    for (uint32_t now = 0; now <= 4000; now += 100) {
        rest.add(now, 1);
    }
    EXPECT_TRUE(rest.get_average(average));
    rest.add(6000, 5);
    EXPECT_FALSE(rest.get_average(average));
    rest.clear();
    EXPECT_FALSE(rest.get_average(average));
}

AP_GTEST_MAIN()
