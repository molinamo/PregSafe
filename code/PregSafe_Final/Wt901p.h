#pragma once
#include <stddef.h>
#include "ImuData.h"

// 厂商《WT901PWIFI协议》读格式。按表中序号减 1 取字节。
// https://wit-motion.yuque.com/wumwnr/docs/cutvgcs7up421vpu
namespace wt {
constexpr size_t SIZE = 54;
constexpr bool validId(const char *s, size_t n) {
  if (n != 12 || s[0]!='W' || s[1]!='T' || s[2]!='5' || s[3]!='5') return false;
  for (size_t i=4; i<12; ++i) if (s[i]<'0' || s[i]>'9') return false;
  return true;
}
constexpr int signedLE(const uint8_t *p) {
  const int v = p[0] + 256 * p[1];
  return v >= 32768 ? v - 65536 : v;
}
// 连续输出帧没有额外的 SUM 字段。只接收本次连接的设备和完整帧尾。
constexpr bool decode(const uint8_t *p, size_t n, const char *expected, ImuData &out) {
  if (n != SIZE || p[52]!=13 || p[53]!=10) return false;
  for (int i=0; i<12; ++i) if (!expected[i] || p[i]!=expected[i]) return false;
  if (expected[12] || !validId(expected, 12)) return false;
  ImuData d{};
  for (int i=0; i<12; ++i) d.id[i]=expected[i];
  for (int i=0; i<3; ++i) {
    d.accG[i] = signedLE(p+20+2*i) * (16.0f/32768);
    d.gyroDps[i] = signedLE(p+26+2*i) * (2000.0f/32768);
    d.magUT[i] = signedLE(p+32+2*i) * (100.0f/1024);
    d.angleDeg[i] = signedLE(p+38+2*i) * (180.0f/32768);
  }
  d.volts = signedLE(p+46) / 100.0f;
  out = d;
  return true;
}
}
