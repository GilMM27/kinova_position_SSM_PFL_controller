#pragma once

#include <cstdint>
#include <limits>

struct BotaSample
{
  static constexpr const char * key = "BotaForceSensor::sample";
  bool valid = false;
  double age = std::numeric_limits<double>::infinity();
  uint32_t timestamp = 0;
};
