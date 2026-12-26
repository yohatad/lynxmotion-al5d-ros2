#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "al5d_ssc32_bridge/robot_config.hpp"

namespace al5d_ssc32_bridge
{

/// Conversion between the arm command topic and the servo pulses of module 4.
///
/// The command topic carries [Joint1 .. Joint5 (rad), Gripper (m)], as module 4 publishes it with
/// SIMULATOR TRUE. Module 4's own joint angles relate to it like this:
///
///   base, shoulder, elbow, wrist pitch = Joint1 .. Joint4   (same angles, same signs)
///   wrist roll                         = -Joint5            (the simulated wrist turns the other way)
///   gripper opening (mm)               = Gripper * 1000
///
/// and on the real arm module 4 turns its angles (degrees) into pulses in computeServoPositions()
/// and grasp():
///
///   base     = HOME[0] + base_deg * DEGREE[0]
///   shoulder = HOME[1] + (shoulder_deg - 90) * DEGREE[1]
///   elbow    = HOME[2] - (elbow_deg + 90) * DEGREE[2]
///   pitch    = HOME[3] + pitch_deg * DEGREE[3]
///   roll     = HOME[4] - roll_deg * DEGREE[4]    (+ with a heavy-duty wrist)
///   gripper  = HOME[5] + (30 - opening_mm) * DEGREE[5]
///
/// so the home pose (0, 90, -90, 0, 0 degrees, 30 mm open) gives the HOME pulses.
///
/// Module 4 itself truncates HOME/DEGREE to whole degrees and the result to whole microseconds,
/// which puts it up to one degree off HOME (robot 3 at home: 1510 1445 1460 1406 1470 1000).
/// Rounding::Calibrated (the default of the bridge) uses the formulas above, rounded to the nearest
/// microsecond; Rounding::Module4 repeats module 4's arithmetic exactly.
enum class Rounding { Calibrated, Module4 };

constexpr int kServoCount = 6;
constexpr int kGripperIndex = 5;
constexpr int kMinPulse = 500;      // the SSC-32U moves a servo between these pulse widths only
constexpr int kMaxPulse = 2500;
constexpr double kGripperOpenMm = 30.0;    // module 4: opening at HOME[5], its largest opening
constexpr double kGripperClosedMm = 0.0;   // module 4: grasp(d) takes 0 <= d <= 30 mm

/// Joint ranges of module 4 (SIM_JOINT_LIMITS, degrees, module 4's angles) and the gripper range.
struct Range
{
  double low;
  double high;
};
const std::array<Range, kServoCount> & module4Ranges();

const std::array<const char *, kServoCount> & jointNames();   // Joint1 .. Joint5, Gripper

struct PulseCommand
{
  std::array<int, kServoCount> pulses{};
  std::vector<std::string> clamped;   // one readable note per value that had to be limited
};

/// Module 4's joint angles in degrees (and the gripper opening in mm) for a command.
std::array<double, kServoCount> module4FromCommand(const std::array<double, kServoCount> & command);
/// The command (rad, gripper m) for module 4's joint angles (degrees, gripper mm).
std::array<double, kServoCount> commandFromModule4(const std::array<double, kServoCount> & module4);

/// Pulses for a command. Values are first limited to module4Ranges(), then to kMinPulse..kMaxPulse;
/// each limit applied is noted in `clamped`. std::nullopt if the command does not have exactly six
/// finite values.
std::optional<PulseCommand> commandToPulses(
  const std::vector<double> & command, const RobotConfig & config,
  Rounding rounding = Rounding::Calibrated);

/// The command that gives `pulses`: the inverse of commandToPulses() within the joint ranges.
/// With Rounding::Module4 the angle in the middle of the interval that truncates to the pulse.
std::array<double, kServoCount> pulsesToCommand(
  const std::array<int, kServoCount> & pulses, const RobotConfig & config,
  Rounding rounding = Rounding::Calibrated);

/// One SSC-32 move line for the given servos (indices 0..5 into the config), in module 4's format,
/// each servo with its own speed (module 4 moves the gripper at twice SPEED):
///   " #0P1510S500 #5P1000S1000\r"
std::string formatMove(
  const std::vector<int> & servos, const std::array<int, kServoCount> & pulses,
  const RobotConfig & config, int speed);

}  // namespace al5d_ssc32_bridge
