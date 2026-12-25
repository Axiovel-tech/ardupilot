#include <AP_gtest.h>

#include <AP_AHRS/AP_AHRS.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <SITL/SIM_Aircraft.h>
#include <SITL/SITL.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static SITL::SIM sim;
static AP_AHRS ahrs;
static GCS_Dummy gcs_dummy;

// an aircraft moved by a given vertical thrust, on ground that is level and
// holds it like a copter
class GroundTest : public SITL::Aircraft
{
public:
    GroundTest() : SITL::Aircraft("ground")
    {
        ground_behavior = GROUND_BEHAVIOR_NO_MOVEMENT;
        frame_height = 0.1f;
        // an altitude that a float does not hold exactly
        set_start_location(Location{-353632621, 1491652374, 58409, Location::AltFrame::ABSOLUTE}, 0);
        // update_dynamics() moves the step rate towards this one
        sim.loop_rate_hz.set(1200);
        setup_frame_time(1200, 1);
        fly(GRAVITY_MSS, 1);
    }

    void update(const struct sitl_input &input) override {}

    // thrust is in m/s/s
    void fly(float thrust, uint32_t steps)
    {
        for (uint32_t i=0; i<steps; i++) {
            accel_body = Vector3f(0, 0, -thrust);
            update_dynamics(Vector3f());
        }
    }

    float height() const { return hagl(); }
    float climb_rate() const { return -velocity_ef.z; }
};

TEST(AircraftGround, leaves_at_any_climb_rate)
{
    GroundTest aircraft;
    aircraft.fly(GRAVITY_MSS + 2, 120);
    EXPECT_NEAR(aircraft.climb_rate(), 0.2, 0.002);
    EXPECT_NEAR(aircraft.height(), 0.01, 0.0005);
}

TEST(AircraftGround, holds_an_aircraft_that_is_too_heavy)
{
    GroundTest aircraft;
    aircraft.fly(GRAVITY_MSS * 0.9, 1200);
    EXPECT_NEAR(aircraft.height(), 0, 0.0002);
    EXPECT_FLOAT_EQ(aircraft.climb_rate(), 0);
}

TEST(AircraftGround, takes_back_an_aircraft_that_loses_its_thrust)
{
    GroundTest aircraft;
    // up by less than a millimetre
    aircraft.fly(GRAVITY_MSS + 2, 12);
    EXPECT_GT(aircraft.climb_rate(), 0.01);
    aircraft.fly(GRAVITY_MSS * 0.5, 120);
    EXPECT_NEAR(aircraft.height(), 0, 0.0002);
    EXPECT_FLOAT_EQ(aircraft.climb_rate(), 0);
}

AP_GTEST_MAIN()
