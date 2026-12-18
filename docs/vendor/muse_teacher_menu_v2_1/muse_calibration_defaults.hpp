#pragma once
#include <fstream>
#include <iterator>
#include <regex>
#include <stdexcept>
#include <string>

// Shared with launch and teleop. Read at startup, before opening the serial port.
inline int muse_default(const std::string &key, int fallback) {
  std::ifstream file("/home/bianbu/racecar/calibration/muse_calibration.json");
  if (!file.good()) throw std::runtime_error("Cannot read MUSE calibration JSON");
  const std::string data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  std::smatch match;
  const std::regex pattern("\\\"" + key + "\\\"\\s*:\\s*(-?[0-9]+)\\s*[,}]");
  if (!std::regex_search(data, match, pattern))
    throw std::runtime_error("Missing/invalid MUSE calibration key: " + key);
  const int value = std::stoi(match[1].str());
  const int low = key == "motor_stop" ? 1330 : 1470;
  const int high = key == "motor_stop" ? 1680 : 1590;
  if (value < low || value > high) throw std::runtime_error("MUSE calibration out of software bounds");
  (void)fallback;
  return value;
}
