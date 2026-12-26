#pragma once

#include <array>
#include <istream>
#include <string>

namespace al5d_ssc32_bridge
{

/// One robot configuration file of module 4 (data/robot_N_config.txt), for example
///
///   COM       /dev/ttyUSB0
///   BAUD      9600
///   SPEED     500
///   CHANNEL   0 1 2 3 4 5
///   HOME      1510 1450 1470 1410 1470 1000
///   DEGREE    10.0 8.5 11.5 9.7 10.0 40.0
///   EFFECTOR  -2 -3 110
///   WRIST     LIGHTWEIGHT
///   CURRENT   0 1.57 -1.57 0 0 0
///   SIMULATOR FALSE
///
/// The six columns are base, shoulder, elbow, wrist pitch, wrist roll and gripper. The value types
/// are those of module 4 (DEGREE is a float there, which matters for the exact pulse values).
struct RobotConfig
{
  std::string com;
  int baud{0};
  int speed{0};                      // servo speed of module 4, us per second
  std::array<int, 6> channel{};      // SSC-32 channel of each servo
  std::array<int, 6> home{};         // pulse (us) of each servo in the home pose
  std::array<float, 6> degree{};     // us per degree (gripper: us per mm of closing)
  std::array<int, 3> effector{};
  bool lightweight_wrist{false};     // the lightweight wrist turns the roll servo the other way
  std::array<float, 6> current{};
  bool simulator{false};
};

/// Reads a configuration with the rules of module 4's readRobotConfigurationData(): the first ten
/// lines, one key per line in any order, keys in any case, unknown keys ignored, values read with
/// the same scanf formats. Stricter than module 4: COM, BAUD, SPEED, CHANNEL, HOME, DEGREE and WRIST
/// must be present and complete, the speed and the pulses per degree must be positive and the
/// channels 0 to 31, because a missing value would send the servos to arbitrary positions.
/// @return true on success; otherwise false with the reason in `error`
bool parseRobotConfig(std::istream & input, RobotConfig & config, std::string & error);

/// Opens `path` and parses it with parseRobotConfig().
bool loadRobotConfig(const std::string & path, RobotConfig & config, std::string & error);

/// The file that the `config` parameter names: a value containing a '/' is a path; any other
/// value is a file name in module 4's data directory (its installed share/module4/data, or the
/// directory in CORO_DATA_DIR_MODULE4, as module 4 itself looks it up).
std::string resolveConfigPath(const std::string & config);

}  // namespace al5d_ssc32_bridge
