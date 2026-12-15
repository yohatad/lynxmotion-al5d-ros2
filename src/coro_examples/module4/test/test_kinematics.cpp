// Inverse kinematics, servo mapping and configuration parsing of the Lynxmotion AL5D utilities.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <module4/lynxmotionUtilities.h>

// The utilities call these hooks, which the applications normally provide.
void wait(int) {}
void prompt_and_exit(int status)
{
  ADD_FAILURE() << "prompt_and_exit(" << status << ") called";
  std::exit(status);
}

extern robotConfigurationDataType robotConfigurationData;

namespace
{

constexpr double kShoulderHeight = D1;  // mm
constexpr double kHumerus = A3;
constexpr double kUlna = A4;

struct Wrist
{
  double x, y, z;
};

// Forward kinematics of joints 1-3 (base, shoulder, elbow): position of the wrist in mm.
Wrist forward(const double q[5])
{
  const double reach = kHumerus * std::cos(q[1]) + kUlna * std::cos(q[1] + q[2]);
  return {reach * std::sin(q[0]), reach * std::cos(q[0]),
    kShoulderHeight + kHumerus * std::sin(q[1]) + kUlna * std::sin(q[1] + q[2])};
}

std::string dataFile(const std::string & name)
{
  return std::string(MODULE4_DATA_DIR) + "/" + name;
}

}  // namespace

TEST(Kinematics, DegreesAndRadiansAreInverse)
{
  EXPECT_NEAR(degrees(M_PI), 180.0, 1e-9);
  EXPECT_NEAR(radians(90.0), M_PI / 2, 1e-12);
  for (double d = -360; d <= 360; d += 15) {
    EXPECT_NEAR(degrees(radians(d)), d, 1e-9);
  }
}

TEST(Kinematics, InverseThenForwardReturnsTheRequestedWristPosition)
{
  int checked = 0;
  for (double x = -120; x <= 120; x += 40) {
    for (double y = 100; y <= 320; y += 55) {
      for (double z = 20; z <= 360; z += 70) {
        double q[5] = {};
        if (!computeJointAngles(x, y, z, 180.0, 0.0, q)) {
          continue;  // unreachable: covered by the next test
        }
        const Wrist w = forward(q);
        EXPECT_NEAR(w.x, x, 1e-2) << "pose " << x << "," << y << "," << z;
        EXPECT_NEAR(w.y, y, 1e-2) << "pose " << x << "," << y << "," << z;
        EXPECT_NEAR(w.z, z, 1e-2) << "pose " << x << "," << y << "," << z;
        ++checked;
      }
    }
  }
  EXPECT_GT(checked, 40) << "too few reachable poses were exercised";
}

// The joints of lynxmotion_al5d_pltw.xacro, the arm in the simulator: point on the gripper's axis at
// the height of the wrist, in mm.
Wrist forwardSimulator(const double q[5])
{
  const double reach = SIM_SHOULDER_OFFSET + SIM_A3 * std::cos(q[1]) + SIM_A4 * std::cos(q[1] + q[2]);
  return {reach * std::sin(q[0]) - SIM_GRIPPER_OFFSET * std::cos(q[0]),
    reach * std::cos(q[0]) + SIM_GRIPPER_OFFSET * std::sin(q[0]),
    SIM_D1 + SIM_A3 * std::sin(q[1]) + SIM_A4 * std::sin(q[1] + q[2])};
}

TEST(Kinematics, TheSimulatedArmHasItsOwnDimensions)
{
  robotConfigurationData.simulator = true;
  int checked = 0;
  for (double x = -120; x <= 120; x += 40) {
    for (double y = 100; y <= 300; y += 50) {
      for (double z = 60; z <= 210; z += 50) {
        for (double roll = -180; roll <= 180; roll += 45) {
          double q[5] = {};
          if (!computeJointAngles(x, y, z, -180.0, roll, q)) {
            continue;
          }
          const Wrist w = forwardSimulator(q);
          EXPECT_NEAR(w.x, x, 1e-2);
          EXPECT_NEAR(w.y, y, 1e-2);
          EXPECT_NEAR(w.z, z, 1e-2);
          EXPECT_LE(std::fabs(degrees(q[4])), 90.01) << "the wrist turns 90 degrees each way";
          // the gripper is turned as asked for, or by 180 degrees more
          const double turned = degrees(q[4]) - degrees(q[0]) + 90.0 + roll;
          EXPECT_NEAR(std::remainder(turned, 180.0), 0.0, 1e-6);
          ++checked;
        }
      }
    }
  }
  robotConfigurationData.simulator = false;
  EXPECT_GT(checked, 400);
}

TEST(Kinematics, UnreachablePosesAreRejected)
{
  double q[5] = {};
  EXPECT_FALSE(computeJointAngles(0, 600, 0, 180, 0, q));      // beyond the arm's reach
  EXPECT_FALSE(computeJointAngles(400, 400, 300, 180, 0, q));  // beyond the arm's reach
  EXPECT_FALSE(computeJointAngles(0, 0, D1, 180, 0, q));       // wrist at the shoulder axis
  EXPECT_FALSE(computeJointAngles(0, 1, D1 + 1, 180, 0, q));   // folded inside the minimum reach
}

TEST(Kinematics, BaseAngleFollowsTheDirectionOfTheTarget)
{
  double q[5] = {};
  ASSERT_TRUE(computeJointAngles(0, 200, 150, 180, 0, q));
  EXPECT_NEAR(q[0], 0.0, 1e-9);
  ASSERT_TRUE(computeJointAngles(100, 100, 150, 180, 0, q));
  EXPECT_NEAR(q[0], M_PI / 4, 1e-6);
  ASSERT_TRUE(computeJointAngles(-100, 100, 150, 180, 0, q));
  EXPECT_NEAR(q[0], -M_PI / 4, 1e-6);
}

TEST(Kinematics, ElbowIsBentTheSameWayForEveryReachablePose)
{
  for (double z = 40; z <= 340; z += 60) {
    double q[5] = {};
    if (computeJointAngles(0, 200, z, 180, 0, q)) {
      EXPECT_LT(q[2], 0.0) << "elbow joint must stay negative (elbow-up solution), z=" << z;
    }
  }
}

TEST(Kinematics, WristRollCompensatesBaseRotationWhenPointingDown)
{
  double a[5] = {}, b[5] = {};
  ASSERT_TRUE(computeJointAngles(0, 200, 100, 180, 0, a));
  ASSERT_TRUE(computeJointAngles(100, 173.2, 100, 180, 0, b));  // base rotated by 30 degrees
  // pointing down: roll = requested_roll - base + 90 degrees
  EXPECT_NEAR(degrees(a[4]), 90.0, 1e-6);
  EXPECT_NEAR(degrees(b[4]), 90.0 - degrees(b[0]), 1e-4);
}

TEST(WorkingEnvelope, InsideAndOutside)
{
  EXPECT_EQ(pose_within_working_env(0, 200, 100), 1);
  EXPECT_EQ(pose_within_working_env(MAX_X, MAX_Y, MAX_Z), 1);
  EXPECT_EQ(pose_within_working_env(MAX_X + 5, 200, 100), 0);
  EXPECT_EQ(pose_within_working_env(0, MIN_Y - 5, 100), 0);
  EXPECT_EQ(pose_within_working_env(0, 200, MAX_Z + 5), 0);
  EXPECT_EQ(pose_within_working_env(MIN_X - 5, 200, 100), 0);
}

class RobotConfiguration : public ::testing::TestWithParam<int> {};

TEST_P(RobotConfiguration, ShippedFileParses)
{
  const std::string path = dataFile("robot_" + std::to_string(GetParam()) + "_config.txt");
  char filename[MAX_FILENAME_LENGTH];
  std::strncpy(filename, path.c_str(), sizeof(filename) - 1);
  filename[sizeof(filename) - 1] = '\0';

  std::memset(&robotConfigurationData, 0, sizeof(robotConfigurationData));
  readRobotConfigurationData(filename);

  EXPECT_STREQ(robotConfigurationData.com, "/dev/ttyUSB0");
  EXPECT_EQ(robotConfigurationData.baud, 9600);
  EXPECT_GT(robotConfigurationData.speed, 0);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(robotConfigurationData.channel[i] >= 0, true);
    EXPECT_GT(robotConfigurationData.home[i], 0) << "servo " << i;
    EXPECT_LE(robotConfigurationData.home[i], MAX_PW) << "servo " << i;
    if (i < 5) {  // the gripper servo (index 5) uses a lower pulse-width range
      EXPECT_GE(robotConfigurationData.home[i], MIN_PW) << "servo " << i;
    }
    EXPECT_GT(robotConfigurationData.degree[i], 0.0f) << "servo " << i;
  }
  EXPECT_FALSE(robotConfigurationData.simulator) << "shipped configurations drive the real robot";
}

INSTANTIATE_TEST_SUITE_P(AllRobots, RobotConfiguration, ::testing::Values(1, 2, 3, 4, 5));

TEST(ServoMapping, HomePoseMapsToTheHomeServoPositions)
{
  const std::string path = dataFile("robot_1_config.txt");
  char filename[MAX_FILENAME_LENGTH];
  std::strncpy(filename, path.c_str(), sizeof(filename) - 1);
  filename[sizeof(filename) - 1] = '\0';
  readRobotConfigurationData(filename);

  const double home_pose[5] = {0.0, 1.57, -1.57, 0.0, 0.0};  // CURRENT line of the config
  int positions[6] = {};
  ASSERT_TRUE(computeServoPositions(const_cast<double *>(home_pose), positions));
  for (int i = 0; i < 5; ++i) {
    // the home offset is truncated to whole degrees: allow one degree of pulse width
    EXPECT_NEAR(positions[i], robotConfigurationData.home[i], robotConfigurationData.degree[i] + 1)
      << "servo " << i;
  }
}

TEST(ServoMapping, ServoPositionsMoveWithTheJointAngle)
{
  const std::string path = dataFile("robot_1_config.txt");
  char filename[MAX_FILENAME_LENGTH];
  std::strncpy(filename, path.c_str(), sizeof(filename) - 1);
  filename[sizeof(filename) - 1] = '\0';
  readRobotConfigurationData(filename);

  double q[5] = {0.0, 1.57, -1.57, 0.0, 0.0};
  int before[6] = {}, after[6] = {};
  ASSERT_TRUE(computeServoPositions(q, before));
  q[0] += radians(10.0);  // rotate the base by 10 degrees
  ASSERT_TRUE(computeServoPositions(q, after));
  // 10 degrees at degree[0] microseconds per degree
  EXPECT_NEAR(after[0] - before[0], 10.0 * robotConfigurationData.degree[0], 2);
  for (int i = 1; i < 5; ++i) {
    EXPECT_EQ(after[i], before[i]) << "servo " << i << " must not move";
  }
}

// A real robot whose servo commands go nowhere
void useRobotWithoutArm(int number)
{
  const std::string path = dataFile("robot_" + std::to_string(number) + "_config.txt");
  char filename[MAX_FILENAME_LENGTH];
  std::strncpy(filename, path.c_str(), sizeof(filename) - 1);
  filename[sizeof(filename) - 1] = '\0';
  readRobotConfigurationData(filename);
  std::strcpy(robotConfigurationData.com, "/dev/null");
}

// Wrist above (x, y) mm, gripper pointing down and turned by phi degrees
Frame gripperDown(float x, float y, float z, float phi)
{
  return trans(x, y, z) * rotz(phi) * roty(180.0);
}

TEST(JointRange, ServoPositionsOutsideTheRangeOfTheServosAreRejected)
{
  useRobotWithoutArm(1);
  // robot 1 at 10 us per degree: the base turns from -98 to 102 degrees, the wrist from -103 to 97;
  // up to 2 degrees more are cut off
  const struct { int joint; double angle; bool valid; } cases[] = {
    {0, -97, true}, {0, -99, true}, {0, -101, false}, {0, 103, true}, {0, 105, false},
    {4, -104, true}, {4, -106, false}, {4, 98, true}, {4, 100, false}};
  for (const auto & c : cases) {
    double q[5] = {0.0, 1.57, -1.57, 0.0, 0.0};
    int positions[6] = {};
    q[c.joint] = radians(c.angle);
    EXPECT_EQ(computeServoPositions(q, positions), c.valid)
      << "joint " << c.joint + 1 << " at " << c.angle << " degrees: " << positions[c.joint] << " us";
    if (c.valid) {
      EXPECT_GE(positions[c.joint], SERVO_MIN_PW);
      EXPECT_LE(positions[c.joint], SERVO_MAX_PW);
    }
  }
}

TEST(JointRange, TheSimulatedArmHasTheLimitsOfItsModel)
{
  double home[5] = {0.0, M_PI / 2, -M_PI / 2, 0.0, 0.0};
  EXPECT_TRUE(limitToSimulatorJoints(home));
  const double limits[5][2] = SIM_JOINT_LIMITS;
  for (int i = 0; i < 5; ++i) {
    for (int end = 0; end < 2; ++end) {
      double q[5];
      std::copy(home, home + 5, q);
      const double beyond = end == 0 ? -1.0 : 1.0;
      q[i] = radians(limits[i][end] + beyond);          // a little too far: stops at the limit
      EXPECT_TRUE(limitToSimulatorJoints(q)) << "joint " << i + 1;
      EXPECT_NEAR(degrees(q[i]), limits[i][end], 1e-9) << "joint " << i + 1;
      q[i] = radians(limits[i][end] + 3 * beyond);
      EXPECT_FALSE(limitToSimulatorJoints(q)) << "joint " << i + 1;
    }
  }
}

TEST(Move, ReportsPosesThatTheRobotCannotReach)
{
  useRobotWithoutArm(1);
  EXPECT_TRUE(move(gripperDown(60, 175, 120, 0)));
  EXPECT_FALSE(move(gripperDown(0, 600, 120, 0))) << "beyond the arm's reach";
  // on the left the wrist would have to turn to 109 degrees; turned by 180, the gripper fits
  EXPECT_FALSE(move(gripperDown(-60, 175, 120, 0)));
  EXPECT_TRUE(move(gripperDown(-60, 175, 120, 180)));
}
