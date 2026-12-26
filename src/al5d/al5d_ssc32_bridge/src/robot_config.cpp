#include "al5d_ssc32_bridge/robot_config.hpp"

#include <cctype>
#include <cstdio>
#include <fstream>
#include <set>
#include <string>

#include "coro_common/package_path.hpp"

namespace al5d_ssc32_bridge
{

namespace
{

constexpr int kLinesRead = 10;  // module 4 reads one line per key, and there are ten keys

std::string lowercase(std::string text)
{
  for (auto & c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

}  // namespace

bool parseRobotConfig(std::istream & input, RobotConfig & config, std::string & error)
{
  RobotConfig parsed;
  std::set<std::string> found;
  std::string line;

  for (int i = 0; i < kLinesRead && std::getline(input, line); ++i) {
    char key_buffer[200] = {0};
    if (std::sscanf(line.c_str(), " %199s", key_buffer) != 1) {
      continue;
    }
    const std::string key = lowercase(key_buffer);
    const char * text = line.c_str();
    char value[200] = {0};
    bool complete = false;

    if (key == "com") {
      complete = std::sscanf(text, " %*s %199s", value) == 1;
      parsed.com = value;
    } else if (key == "baud") {
      complete = std::sscanf(text, " %*s %d", &parsed.baud) == 1;
    } else if (key == "speed") {
      complete = std::sscanf(text, " %*s %d", &parsed.speed) == 1;
    } else if (key == "channel") {
      auto & c = parsed.channel;
      complete = std::sscanf(
        text, " %*s %d %d %d %d %d %d", &c[0], &c[1], &c[2], &c[3], &c[4], &c[5]) == 6;
    } else if (key == "home") {
      auto & h = parsed.home;
      complete = std::sscanf(
        text, " %*s %d %d %d %d %d %d", &h[0], &h[1], &h[2], &h[3], &h[4], &h[5]) == 6;
    } else if (key == "degree") {
      auto & d = parsed.degree;
      complete = std::sscanf(
        text, " %*s %f %f %f %f %f %f", &d[0], &d[1], &d[2], &d[3], &d[4], &d[5]) == 6;
    } else if (key == "effector") {
      auto & e = parsed.effector;
      complete = std::sscanf(text, " %*s %d %d %d", &e[0], &e[1], &e[2]) == 3;
    } else if (key == "wrist") {
      complete = std::sscanf(text, " %*s %199s", value) == 1;
      parsed.lightweight_wrist = lowercase(value) == "lightweight";
    } else if (key == "current") {
      auto & c = parsed.current;
      complete = std::sscanf(
        text, " %*s %f %f %f %f %f %f", &c[0], &c[1], &c[2], &c[3], &c[4], &c[5]) == 6;
    } else if (key == "simulator") {
      complete = std::sscanf(text, " %*s %199s", value) == 1;
      parsed.simulator = lowercase(value) == "true";
    } else {
      continue;
    }
    if (!complete) {
      error = "the " + key + " line is incomplete: \"" + line + "\"";
      return false;
    }
    found.insert(key);
  }

  std::string missing;
  for (const char * key : {"com", "baud", "speed", "channel", "home", "degree", "wrist"}) {
    if (!found.count(key)) {
      missing += std::string(missing.empty() ? "" : ", ") + key;
    }
  }
  if (!missing.empty()) {
    error = "missing in the first ten lines: " + missing;
    return false;
  }
  if (parsed.speed <= 0) {
    error = "SPEED must be positive";
    return false;
  }
  for (int i = 0; i < 6; ++i) {
    if (!(parsed.degree[i] > 0.0f)) {
      error = "every DEGREE value must be positive";
      return false;
    }
    if (parsed.channel[i] < 0 || parsed.channel[i] > 31) {
      error = "every CHANNEL must be 0 to 31";
      return false;
    }
  }
  config = parsed;
  return true;
}

bool loadRobotConfig(const std::string & path, RobotConfig & config, std::string & error)
{
  std::ifstream file(path);
  if (!file) {
    error = "cannot open " + path;
    return false;
  }
  if (!parseRobotConfig(file, config, error)) {
    error = path + ": " + error;
    return false;
  }
  return true;
}

std::string resolveConfigPath(const std::string & config)
{
  if (config.find('/') != std::string::npos) {
    return config;
  }
  return coro_common::dataDirectory("module4") + config;
}

}  // namespace al5d_ssc32_bridge
