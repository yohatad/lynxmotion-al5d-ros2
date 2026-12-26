#include "al5d_ssc32_bridge/servo_conversion.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace al5d_ssc32_bridge
{

namespace
{

// The conversions of module 4 (lynxmotionUtilities.cpp), with the same operations in the same
// order, so that Rounding::Module4 gives exactly its numbers.
double degrees(double radians) {return radians * 180.0 / M_PI;}
double radians(double degrees) {return degrees / (180.0 / M_PI);}

// Servo of joint i = HOME[i] + sign[i] * (angle[i] - reference[i]) * DEGREE[i]
constexpr std::array<double, 5> kReference = {0.0, 90.0, -90.0, 0.0, 0.0};

double sign(int joint, const RobotConfig & config)
{
  if (joint == 2) {
    return -1.0;
  }
  if (joint == 4) {
    return config.lightweight_wrist ? -1.0 : 1.0;
  }
  return 1.0;
}

// module 4: homeOffset[i] = (int) ((float) home[i] / degree[i])
int homeOffset(int joint, const RobotConfig & config)
{
  return static_cast<int>(static_cast<float>(config.home[joint]) / config.degree[joint]);
}

std::string format(const char * pattern, double a, double b = 0, double c = 0, double d = 0)
{
  char text[200];
  std::snprintf(text, sizeof(text), pattern, a, b, c, d);
  return text;
}

}  // namespace

const std::array<Range, kServoCount> & module4Ranges()
{
  // SIM_JOINT_LIMITS of module 4 (degrees) and the gripper opening of grasp() (mm)
  static const std::array<Range, kServoCount> ranges = {{
    {-90, 90}, {0, 180}, {-165, 0}, {-90, 90}, {-90, 90}, {kGripperClosedMm, kGripperOpenMm}}};
  return ranges;
}

const std::array<const char *, kServoCount> & jointNames()
{
  static const std::array<const char *, kServoCount> names = {
    "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Gripper"};
  return names;
}

std::array<double, kServoCount> module4FromCommand(const std::array<double, kServoCount> & command)
{
  return {degrees(command[0]), degrees(command[1]), degrees(command[2]), degrees(command[3]),
    -degrees(command[4]), command[5] * 1000.0};
}

std::array<double, kServoCount> commandFromModule4(const std::array<double, kServoCount> & module4)
{
  return {radians(module4[0]), radians(module4[1]), radians(module4[2]), radians(module4[3]),
    -radians(module4[4]), module4[5] / 1000.0};
}

std::optional<PulseCommand> commandToPulses(
  const std::vector<double> & command, const RobotConfig & config, Rounding rounding)
{
  if (command.size() != kServoCount) {
    return std::nullopt;
  }
  std::array<double, kServoCount> values{};
  for (int i = 0; i < kServoCount; ++i) {
    if (!std::isfinite(command[i])) {
      return std::nullopt;
    }
    values[i] = command[i];
  }

  PulseCommand result;
  auto angles = module4FromCommand(values);
  // The gripper opening to 0.01 mm, so that a value published as d / 1000 is d mm again.
  angles[kGripperIndex] = std::round(angles[kGripperIndex] * 100.0) / 100.0;

  const auto & ranges = module4Ranges();
  for (int i = 0; i < kServoCount; ++i) {
    const double limited = std::clamp(angles[i], ranges[i].low, ranges[i].high);
    if (limited != angles[i]) {
      if (i == kGripperIndex) {
        result.clamped.push_back(format(
            "Gripper %.4f m (%.1f mm) is beyond module 4's range %.0f to %.0f mm: limited",
            values[i], angles[i], ranges[i].low, ranges[i].high));
      } else {
        // reported in the angles of the command (Joint5 has the opposite sign in module 4)
        const double shown = (i == 4) ? -1.0 : 1.0;
        result.clamped.push_back(
          std::string(jointNames()[i]) + format(
            " %.3f rad (%.1f deg) is beyond module 4's range %.0f to %.0f deg: limited",
            values[i], degrees(values[i]), std::min(shown * ranges[i].low, shown * ranges[i].high),
            std::max(shown * ranges[i].low, shown * ranges[i].high)));
      }
      angles[i] = limited;
    }
  }

  for (int i = 0; i < kGripperIndex; ++i) {
    const double from_home = sign(i, config) * (angles[i] - kReference[i]);
    if (rounding == Rounding::Module4) {
      // module 4 computeServoPositions(): (int) ((angle + homeOffset) * degree)
      result.pulses[i] = static_cast<int>((from_home + homeOffset(i, config)) * config.degree[i]);
    } else {
      result.pulses[i] = static_cast<int>(
        std::lround(config.home[i] + from_home * config.degree[i]));
    }
  }
  const double closing = kGripperOpenMm - angles[kGripperIndex];
  if (rounding == Rounding::Module4) {
    // module 4 grasp(): home[5] + (int) (float (30 - d) * degree[5])
    result.pulses[kGripperIndex] = config.home[kGripperIndex] +
      static_cast<int>(static_cast<float>(closing) * config.degree[kGripperIndex]);
  } else {
    result.pulses[kGripperIndex] = static_cast<int>(
      std::lround(config.home[kGripperIndex] + closing * config.degree[kGripperIndex]));
  }

  for (int i = 0; i < kServoCount; ++i) {
    const int limited = std::clamp(result.pulses[i], kMinPulse, kMaxPulse);
    if (limited != result.pulses[i]) {
      result.clamped.push_back(
        std::string(jointNames()[i]) + format(
          " would need a pulse of %.0f us, outside the %.0f to %.0f us of the SSC-32U: limited",
          result.pulses[i], kMinPulse, kMaxPulse));
      result.pulses[i] = limited;
    }
  }
  return result;
}

std::array<double, kServoCount> pulsesToCommand(
  const std::array<int, kServoCount> & pulses, const RobotConfig & config, Rounding rounding)
{
  std::array<double, kServoCount> angles{};
  for (int i = 0; i < kGripperIndex; ++i) {
    double from_home;
    if (rounding == Rounding::Module4) {
      from_home = (pulses[i] + 0.5) / config.degree[i] - homeOffset(i, config);
    } else {
      from_home = (pulses[i] - config.home[i]) / static_cast<double>(config.degree[i]);
    }
    angles[i] = kReference[i] + sign(i, config) * from_home;
  }
  double closing_pulses = pulses[kGripperIndex] - config.home[kGripperIndex];
  if (rounding == Rounding::Module4 && closing_pulses != 0) {
    // the middle of the interval that module 4's truncation (towards zero) maps to this pulse
    closing_pulses += closing_pulses > 0 ? 0.5 : -0.5;
  }
  angles[kGripperIndex] = kGripperOpenMm - closing_pulses / config.degree[kGripperIndex];
  return commandFromModule4(angles);
}

std::string formatMove(
  const std::vector<int> & servos, const std::array<int, kServoCount> & pulses,
  const RobotConfig & config, int speed)
{
  // module 4 sends " #<channel>P<pulse>S<speed> " per servo; the leading space is from module 4,
  // which found that channel 0 sometimes missed a command without it
  std::string line;
  for (int i : servos) {
    const int servo_speed = (i == kGripperIndex) ? 2 * speed : speed;
    line += " #" + std::to_string(config.channel[i]) + "P" + std::to_string(pulses[i]) + "S" +
      std::to_string(servo_speed);
  }
  return line + "\r";
}

}  // namespace al5d_ssc32_bridge
