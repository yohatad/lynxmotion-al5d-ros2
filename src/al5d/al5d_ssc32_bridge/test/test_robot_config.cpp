// Reading module 4's robot configuration files.
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "al5d_ssc32_bridge/robot_config.hpp"

using al5d_ssc32_bridge::loadRobotConfig;
using al5d_ssc32_bridge::parseRobotConfig;
using al5d_ssc32_bridge::resolveConfigPath;
using al5d_ssc32_bridge::RobotConfig;

namespace
{

const char * kComplete =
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

bool parse(const std::string & text, RobotConfig & config, std::string & error)
{
  std::istringstream input(text);
  return parseRobotConfig(input, config, error);
}

std::string replaceLine(const std::string & key, const std::string & line)
{
  std::istringstream input(kComplete);
  std::string text, current;
  while (std::getline(input, current)) {
    text += (current.rfind(key, 0) == 0 ? line : current) + "\n";
  }
  return text;
}

}  // namespace

TEST(RobotConfig, ReadsEveryKey)
{
  RobotConfig config;
  std::string error;
  ASSERT_TRUE(parse(kComplete, config, error)) << error;
  EXPECT_EQ(config.com, "/dev/ttyUSB0");
  EXPECT_EQ(config.baud, 9600);
  EXPECT_EQ(config.speed, 500);
  EXPECT_EQ(config.channel, (std::array<int, 6>{0, 1, 2, 3, 4, 5}));
  EXPECT_EQ(config.home, (std::array<int, 6>{1510, 1450, 1470, 1410, 1470, 1000}));
  EXPECT_EQ(config.degree[3], 9.7f);   // a float, as in module 4
  EXPECT_EQ(config.degree[5], 40.0f);
  EXPECT_EQ(config.effector, (std::array<int, 3>{-2, -3, 110}));
  EXPECT_TRUE(config.lightweight_wrist);
  EXPECT_FLOAT_EQ(config.current[1], 1.57f);
  EXPECT_FALSE(config.simulator);
}

TEST(RobotConfig, KeysInAnyOrderAndCase)
{
  const std::string text =
    "home 1480 1550 1560 1440 1470 600\n"
    "Channel 0 1 8 3 4 5\n"
    "wrist heavy\n"
    "Degree 10 8.5 11.5 9.9 10 35\n"
    "speed 250\n"
    "baud 9600\n"
    "com /dev/ttyUSB1\n"
    "simulator true\n";
  RobotConfig config;
  std::string error;
  ASSERT_TRUE(parse(text, config, error)) << error;
  EXPECT_EQ(config.channel[2], 8);
  EXPECT_EQ(config.home[5], 600);
  EXPECT_EQ(config.speed, 250);
  EXPECT_FALSE(config.lightweight_wrist);
  EXPECT_TRUE(config.simulator);
}

TEST(RobotConfig, OnlyTheFirstTenLinesCount)
{
  // module 4 reads ten lines: a key on line eleven is not seen
  std::string text = replaceLine("HOME", "# no home here") + "HOME 1510 1450 1470 1410 1470 1000\n";
  RobotConfig config;
  std::string error;
  EXPECT_FALSE(parse(text, config, error));
  EXPECT_NE(error.find("home"), std::string::npos) << error;
}

TEST(RobotConfig, MissingOrIncompleteValuesAreErrors)
{
  RobotConfig config;
  std::string error;
  EXPECT_FALSE(parse(replaceLine("DEGREE", "DEGREE 10 8.5 11.5"), config, error));
  EXPECT_NE(error.find("degree"), std::string::npos) << error;
  EXPECT_FALSE(parse(replaceLine("SPEED", ""), config, error));
  EXPECT_NE(error.find("speed"), std::string::npos) << error;
  EXPECT_FALSE(parse(replaceLine("WRIST", ""), config, error));
  EXPECT_FALSE(parse(replaceLine("SPEED", "SPEED 0"), config, error));
  EXPECT_FALSE(parse(replaceLine("DEGREE", "DEGREE 10 8.5 0 9.7 10 40"), config, error));
  EXPECT_FALSE(parse(replaceLine("CHANNEL", "CHANNEL 0 1 2 3 4 40"), config, error));
  EXPECT_FALSE(parse("", config, error));
}

TEST(RobotConfig, ReadsTheInstalledFilesOfModule4)
{
  for (const char * name : {"robot_1_config.txt", "robot_2_config.txt", "robot_3_config.txt",
      "robot_4_config.txt", "robot_5_config.txt", "robot_simulator_config.txt"})
  {
    RobotConfig config;
    std::string error;
    EXPECT_TRUE(loadRobotConfig(resolveConfigPath(name), config, error)) << error;
    EXPECT_EQ(config.simulator, std::string(name) == "robot_simulator_config.txt") << name;
  }
}

TEST(RobotConfig, AFileNameIsLookedUpInModule4sDataDirectory)
{
  const std::string path = resolveConfigPath("robot_3_config.txt");
  EXPECT_TRUE(std::filesystem::exists(path)) << path;
  EXPECT_NE(path.find("module4"), std::string::npos) << path;
  EXPECT_EQ(resolveConfigPath("/some/where/robot.txt"), "/some/where/robot.txt");
  EXPECT_EQ(resolveConfigPath("./robot.txt"), "./robot.txt");
}

TEST(RobotConfig, TheDataDirectoryCanBeOverriddenLikeModule4s)
{
  const auto directory = std::filesystem::temp_directory_path() / "al5d_ssc32_bridge_test";
  std::filesystem::create_directories(directory);
  std::ofstream(directory / "mine.txt") << kComplete;
  setenv("CORO_DATA_DIR_MODULE4", directory.c_str(), 1);
  const std::string path = resolveConfigPath("mine.txt");
  unsetenv("CORO_DATA_DIR_MODULE4");
  EXPECT_EQ(path, (directory / "mine.txt").string());
  RobotConfig config;
  std::string error;
  EXPECT_TRUE(loadRobotConfig(path, config, error)) << error;
  std::filesystem::remove_all(directory);
}

TEST(RobotConfig, AMissingFileIsAnError)
{
  RobotConfig config;
  std::string error;
  EXPECT_FALSE(loadRobotConfig("/nonexistent/robot_9_config.txt", config, error));
  EXPECT_NE(error.find("/nonexistent/robot_9_config.txt"), std::string::npos) << error;
}
