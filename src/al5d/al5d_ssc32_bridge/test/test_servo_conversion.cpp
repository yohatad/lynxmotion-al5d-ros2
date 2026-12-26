// Command topic <-> servo pulses, checked against module 4's own formulas.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "al5d_ssc32_bridge/robot_config.hpp"
#include "al5d_ssc32_bridge/servo_conversion.hpp"
#include "coro_common/package_path.hpp"

using al5d_ssc32_bridge::commandFromModule4;
using al5d_ssc32_bridge::commandToPulses;
using al5d_ssc32_bridge::formatMove;
using al5d_ssc32_bridge::module4FromCommand;
using al5d_ssc32_bridge::module4Ranges;
using al5d_ssc32_bridge::pulsesToCommand;
using al5d_ssc32_bridge::RobotConfig;
using al5d_ssc32_bridge::Rounding;

namespace
{

// robot_3_config.txt as it was calibrated when these tests were written: a copy, so that a new
// calibration of the installed file does not change the expected numbers
const char * kRobot3 =
  "COM       /dev/ttyUSB0\n"
  "BAUD      9600\n"
  "SPEED     500\n"
  "CHANNEL   0 1 2 3 4 5\n"
  "HOME      1510 1450 1470 1410 1470 1000\n"
  "DEGREE    10.0 8.5 11.5 9.7 10.0 40.0 \n"
  "EFFECTOR  -2 -3 110\n"
  "WRIST     LIGHTWEIGHT\n"
  "CURRENT   0 1.57 -1.57 0 0 0\n"
  "SIMULATOR FALSE\n";

RobotConfig parse(const std::string & text)
{
  std::istringstream input(text);
  RobotConfig config;
  std::string error;
  EXPECT_TRUE(al5d_ssc32_bridge::parseRobotConfig(input, config, error)) << error;
  return config;
}

RobotConfig robot3() {return parse(kRobot3);}

double rad(double degrees) {return degrees * M_PI / 180.0;}

// [Joint1 .. Joint5 (rad), Gripper (m)] of the home pose: base 0, shoulder 90, elbow -90 degrees,
// wrist 0, roll 0, gripper 30 mm open
const std::vector<double> kHome = {0.0, M_PI / 2, -M_PI / 2, 0.0, 0.0, 0.030};

std::vector<int> pulses(const std::vector<double> & command, const RobotConfig & config,
  Rounding rounding = Rounding::Calibrated)
{
  const auto result = commandToPulses(command, config, rounding);
  EXPECT_TRUE(result.has_value());
  if (!result) {
    return {};
  }
  return std::vector<int>(result->pulses.begin(), result->pulses.end());
}

// ---- module 4, copied from lynxmotionUtilities.cpp: computeServoPositions() and grasp() ---------
double degrees(double radians) {return radians * (double) 180.0 / (double) M_PI;}

void computeServoPositions(const RobotConfig & c, const double joint_angles[], int positions[])
{
  int homeOffset[6];
  for (int i = 0; i < 5; i++) {
    homeOffset[i] = (int) ((float)c.home[i] / c.degree[i]);
  }
  double bas_pos = degrees(joint_angles[0]) + homeOffset[0];
  double shl_pos = (degrees(joint_angles[1]) - (float) 90.0) + homeOffset[1];
  double elb_pos = (-degrees(joint_angles[2]) - (float) 90.0) + homeOffset[2];
  double wri_pitch_pos = degrees(joint_angles[3]) + homeOffset[3];
  double wri_roll_pos;
  if (c.lightweight_wrist == true) {
    wri_roll_pos = -degrees(joint_angles[4]) + homeOffset[4];
  } else {
    wri_roll_pos = degrees(joint_angles[4]) + homeOffset[4];
  }
  positions[0] = (int)(bas_pos * c.degree[0]);
  positions[1] = (int)(shl_pos * c.degree[1]);
  positions[2] = (int)(elb_pos * c.degree[2]);
  positions[3] = (int)(wri_pitch_pos * c.degree[3]);
  positions[4] = (int)(wri_roll_pos * c.degree[4]);
}

int grasp(const RobotConfig & c, int d)
{
  return c.home[5] + (int) (float (30 - d) * c.degree[5]);
}

// What module 4 with SIMULATOR TRUE publishes for these joint angles and gripper opening:
// joints 1-4 as they are, the roll with the opposite sign, the opening in metres.
std::vector<double> publishedBySimulatorModule4(const double joint_angles[5], int d)
{
  return {joint_angles[0], joint_angles[1], joint_angles[2], joint_angles[3], -joint_angles[4],
    ((double) d) / 1000};
}

}  // namespace

TEST(ServoConversion, HomePoseGivesTheHomePulsesOfRobot3)
{
  const auto result = commandToPulses(kHome, robot3());
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(
    std::vector<int>(result->pulses.begin(), result->pulses.end()),
    (std::vector<int>{1510, 1450, 1470, 1410, 1470, 1000}));
  EXPECT_TRUE(result->clamped.empty());
}

TEST(ServoConversion, HomePoseGivesTheHomePulsesOfEveryInstalledConfiguration)
{
  const std::string directory = coro_common::dataDirectory("module4");
  ASSERT_FALSE(directory.empty()) << "module 4 is not installed";
  int files = 0;
  for (const auto & entry : std::filesystem::directory_iterator(directory)) {
    const std::string name = entry.path().filename().string();
    if (name.rfind("robot_", 0) != 0 || name.find("_config.txt") == std::string::npos) {
      continue;
    }
    RobotConfig config;
    std::string error;
    ASSERT_TRUE(al5d_ssc32_bridge::loadRobotConfig(entry.path().string(), config, error)) << error;
    EXPECT_EQ(pulses(kHome, config), std::vector<int>(config.home.begin(), config.home.end()))
      << name;
    ++files;
  }
  EXPECT_GE(files, 6);  // robot_1 .. robot_5 and robot_simulator
}

TEST(ServoConversion, GripperOpeningInMetres)
{
  const auto config = robot3();
  auto command = kHome;
  command[5] = 0.030;  // fully open: HOME[5]
  EXPECT_EQ(pulses(command, config)[5], 1000);
  command[5] = 0.015;  // module 4's GRIPPER_CLOSED: 1000 + 15 mm * 40 us/mm
  EXPECT_EQ(pulses(command, config)[5], 1600);
  command[5] = 0.0;
  EXPECT_EQ(pulses(command, config)[5], 2200);
  command[5] = 0.0125;  // fractions of a millimetre are kept
  EXPECT_EQ(pulses(command, config)[5], 1700);
}

TEST(ServoConversion, CalibratedPulsesAwayFromHome)
{
  const auto config = robot3();
  // each joint 10 degrees from home, one at a time
  struct Case
  {
    int joint;
    double command;   // rad (gripper m)
    int servo;
    int pulse;
  };
  const Case cases[] = {
    {0, rad(10), 0, 1510 + 100},          // base turns with the angle
    {1, rad(100), 1, 1450 + 85},          // shoulder raised 10 degrees
    {2, rad(-80), 2, 1470 - 115},         // elbow servo turns against the angle
    {3, rad(10), 3, 1410 + 97},           // wrist pitch
    {4, rad(10), 4, 1470 + 100},          // Joint5 +10 = module 4 roll -10, lightweight wrist
    {5, 0.020, 5, 1000 + 400},            // 20 mm open = 10 mm closed
  };
  for (const auto & c : cases) {
    auto command = kHome;
    command[c.joint] = c.command;
    EXPECT_EQ(pulses(command, config)[c.servo], c.pulse) << "joint " << c.joint;
  }
}

TEST(ServoConversion, HeavyDutyWristTurnsTheRollServoTheOtherWay)
{
  auto config = robot3();
  config.lightweight_wrist = false;
  auto command = kHome;
  command[4] = rad(10);
  EXPECT_EQ(pulses(command, config)[4], 1470 - 100);
}

TEST(ServoConversion, Module4RoundingRepeatsModule4AtHome)
{
  // module 4 truncates HOME / DEGREE to whole degrees: 1450 / 8.5 = 170.6 -> 170 -> 1445
  EXPECT_EQ(
    pulses(kHome, robot3(), Rounding::Module4),
    (std::vector<int>{1510, 1445, 1460, 1406, 1470, 1000}));
}

TEST(ServoConversion, Module4RoundingMatchesComputeServoPositionsAndGrasp)
{
  const auto config = robot3();
  // angles of module 4 (radians): base, shoulder, elbow, wrist pitch, roll
  std::vector<std::vector<double>> poses = {
    {0.0, M_PI / 2, -M_PI / 2, 0.0, 0.0},
    {rad(30), rad(120), rad(-100), rad(-20), rad(45)},
    {rad(-45.3), rad(60.7), rad(-30.2), rad(15.9), rad(-80.1)},
    {0.2, 1.1, -2.5, 1.2, -1.3},
    {-1.5, 2.9, -0.4, -1.5, 1.5},
  };
  std::mt19937 random(42);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  for (int n = 0; n < 2000; ++n) {
    std::vector<double> pose(5);
    for (int i = 0; i < 5; ++i) {
      const auto & range = module4Ranges()[i];
      pose[i] = rad(range.low + (range.high - range.low) * uniform(random));
    }
    poses.push_back(pose);
  }

  int compared = 0;
  for (std::size_t n = 0; n < poses.size(); ++n) {
    const double * angles = poses[n].data();
    int expected[5];
    computeServoPositions(config, angles, expected);
    bool reachable = true;
    for (int i = 0; i < 5; ++i) {
      reachable = reachable && expected[i] >= 500 && expected[i] <= 2500;
    }
    if (!reachable) {
      continue;   // module 4 refuses (or limits) these; the bridge limits them
    }
    const int d = static_cast<int>(n % 31);
    const auto command = publishedBySimulatorModule4(angles, d);
    const auto module4 = pulses(command, config, Rounding::Module4);
    const auto calibrated = pulses(command, config, Rounding::Calibrated);
    ASSERT_EQ(module4.size(), 6u);
    for (int i = 0; i < 5; ++i) {
      EXPECT_EQ(module4[i], expected[i]) << "pose " << n << " joint " << i;
      // the calibrated pulse is at most about one degree from module 4's
      EXPECT_LE(std::abs(calibrated[i] - expected[i]), std::ceil(config.degree[i]) + 1)
        << "pose " << n << " joint " << i;
    }
    EXPECT_EQ(module4[5], grasp(config, d)) << "opening " << d;
    EXPECT_EQ(calibrated[5], grasp(config, d)) << "opening " << d;
    ++compared;
  }
  EXPECT_GT(compared, 1000);
}

TEST(ServoConversion, PulsesToCommandAndBackGiveTheSamePulse)
{
  const auto config = robot3();
  for (const auto rounding : {Rounding::Calibrated, Rounding::Module4}) {
    for (int servo = 0; servo < 6; ++servo) {
      int checked = 0;
      for (int pulse = 500; pulse <= 2500; ++pulse) {
        std::array<int, 6> all = config.home;
        all[servo] = pulse;
        const auto command = pulsesToCommand(all, config, rounding);
        // only pulses within the joint ranges can come back unchanged
        const double angle = module4FromCommand(command)[servo];
        const auto & range = module4Ranges()[servo];
        if (angle < range.low || angle > range.high) {
          continue;
        }
        const auto back = pulses(std::vector<double>(command.begin(), command.end()), config,
          rounding);
        ASSERT_EQ(back.size(), 6u);
        EXPECT_EQ(back[servo], pulse) << "servo " << servo << " rounding "
                                      << static_cast<int>(rounding);
        ++checked;
      }
      EXPECT_GT(checked, 1000) << "servo " << servo;
    }
  }
}

TEST(ServoConversion, HomePulsesGiveTheHomeCommand)
{
  const auto command = pulsesToCommand(robot3().home, robot3());
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(command[i], kHome[i], 1e-12) << i;
  }
}

TEST(ServoConversion, Module4AnglesAndCommandAreInverse)
{
  const std::array<double, 6> command = {0.3, 1.2, -1.1, 0.4, -0.7, 0.012};
  const auto module4 = module4FromCommand(command);
  EXPECT_NEAR(module4[4], -degrees(command[4]), 1e-12);   // the roll changes sign
  EXPECT_NEAR(module4[5], 12.0, 1e-12);                   // mm
  const auto back = commandFromModule4(module4);
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(back[i], command[i], 1e-12) << i;
  }
}

TEST(ServoConversion, ValuesBeyondTheJointRangesAreLimited)
{
  const auto config = robot3();
  auto command = kHome;
  command[0] = 2.0;                 // 114.6 degrees: base limited to 90
  const auto base = commandToPulses(command, config);
  ASSERT_TRUE(base.has_value());
  EXPECT_EQ(base->pulses[0], 1510 + 900);
  ASSERT_EQ(base->clamped.size(), 1u);
  EXPECT_NE(base->clamped[0].find("Joint1"), std::string::npos);

  command = kHome;
  command[5] = 0.0317;              // the slider window opens to 31.7 mm; module 4 to 30
  const auto gripper = commandToPulses(command, config);
  ASSERT_TRUE(gripper.has_value());
  EXPECT_EQ(gripper->pulses[5], 1000);
  ASSERT_EQ(gripper->clamped.size(), 1u);
  EXPECT_NE(gripper->clamped[0].find("Gripper"), std::string::npos);

  command[5] = -0.01;
  EXPECT_EQ(pulses(command, config)[5], 2200);
}

TEST(ServoConversion, PulsesBeyondTheControllerAreLimited)
{
  const auto config = robot3();
  auto command = kHome;
  command[2] = -0.01;               // elbow almost straight: 1470 - 89.4 * 11.5 = 442 us
  const auto result = commandToPulses(command, config);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->pulses[2], 500);
  ASSERT_EQ(result->clamped.size(), 1u);
  EXPECT_NE(result->clamped[0].find("Joint3"), std::string::npos);
  EXPECT_NE(result->clamped[0].find("500"), std::string::npos);
}

TEST(ServoConversion, CommandsThatAreNotSixFiniteValuesAreRejected)
{
  const auto config = robot3();
  EXPECT_FALSE(commandToPulses({0, 1, -1, 0, 0}, config).has_value());
  EXPECT_FALSE(commandToPulses({0, 1, -1, 0, 0, 0.03, 0, 0}, config).has_value());
  EXPECT_FALSE(commandToPulses({}, config).has_value());
  for (int i = 0; i < 6; ++i) {
    for (double bad : {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
    {
      auto command = kHome;
      command[i] = bad;
      EXPECT_FALSE(commandToPulses(command, config).has_value()) << i;
    }
  }
}

TEST(ServoConversion, MoveLineInModule4Format)
{
  const auto config = robot3();
  const std::array<int, 6> home = config.home;
  EXPECT_EQ(
    formatMove({0, 1, 2, 3, 4, 5}, home, config, 500),
    " #0P1510S500 #1P1450S500 #2P1470S500 #3P1410S500 #4P1470S500 #5P1000S1000\r");
  EXPECT_EQ(formatMove({5}, home, config, 250), " #5P1000S500\r");
}

TEST(ServoConversion, MoveLineUsesTheConfiguredChannels)
{
  // robot 1 has its elbow servo on channel 8
  auto config = robot3();
  config.channel = {0, 1, 8, 3, 4, 5};
  EXPECT_EQ(formatMove({2}, config.home, config, 500), " #8P1470S500\r");
}
