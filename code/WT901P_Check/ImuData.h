#pragma once
#include <stdint.h>

// WT901PWIFI 整帧快照，坐标系跟随带子上模块的 XYZ 标记。
struct ImuData {
  char id[13] = {};
  float accG[3] = {};
  float gyroDps[3] = {};
  float magUT[3] = {};
  float angleDeg[3] = {};
  float volts = 0;
  uint32_t receivedMs = 0;
  uint32_t count = 0;
  static constexpr uint32_t STALE_MS = 1000;
  constexpr bool fresh(uint32_t now) const {
    return id[0] && uint32_t(now - receivedMs) < STALE_MS;
  }
};
