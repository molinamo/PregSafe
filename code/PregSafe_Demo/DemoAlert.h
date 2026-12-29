#pragma once
#include "ImuData.h"

// 桌面演示参数。FSR 的单位是 12 位 ADC 计数，百分数仅指信号变化。
namespace demo {
constexpr float WARN_FRAC = 0.25f, RED_FRAC = 0.60f;
constexpr float WARN_MIN = 200, RED_MIN = 500;
constexpr float ANG_WARN = 12, ANG_RED = 30;       // 任一轴相对参考的最短角差，度
constexpr int ABS_WARN = 2200, ABS_RED = 2800;    // 无参考或 IMU 离线时也保留
constexpr int CONTACT = 150, EMPTY = 50;
constexpr uint32_t LEARN_MS = 2000, WARN_MS = 300, RED_MS = 600, CLEAR_MS = 500;
constexpr uint32_t ON_MS = 80, SLOW_MS = 1000, FAST_MS = 200;
static_assert(FAST_MS > ON_MS && FAST_MS < SLOW_MS && RED_MS >= WARN_MS);
static_assert(WARN_FRAC < RED_FRAC && WARN_MIN < RED_MIN && ANG_WARN < ANG_RED && ABS_WARN < ABS_RED);

constexpr float mag(float x) { return x < 0 ? -x : x; }
constexpr float larger(float x, float y) { return x > y ? x : y; }
constexpr float angleDelta(float a, float b) {
  float d = mag(a-b);
  return d > 180 ? 360-d : d;
}
// 0~1 低于黄档，1~2 黄档，2 为红档。各项取最大值，互不抵消。
constexpr float severity(float x, float warn, float red) {
  if (x >= red) return 2;
  return x < warn ? x/warn : 1+(x-warn)/(red-warn);
}
constexpr uint32_t period(float score) {
  if (score <= 1) return SLOW_MS;
  if (score >= 2) return FAST_MS;
  return SLOW_MS - uint32_t((score-1)*(SLOW_MS-FAST_MS)+0.5f);
}

struct Reference {
  bool ready = false, collecting = false;
  uint32_t start = 0, samples = 0, firstPacket = 0;
  float adc[6] = {}, angles[3] = {};
  uint16_t low[6] = {}, high[6] = {};
  float first[3] = {};
  uint32_t sum[6] = {};
  // 无有效 IMU 或空载时不允许学成绿灯。建立后不自动跟随漂移。
  constexpr void learn(uint32_t now, const uint16_t *x, uint16_t peak, const ImuData &imu) {
    if (ready) return;
    if (!imu.id[0] || peak < CONTACT || peak >= ABS_WARN) {
      collecting = false;
      return;
    }
    if (!collecting) {
      start = now;
      firstPacket = imu.count;
      samples = 0;
      for (int i=0;i<6;i++) { low[i]=high[i]=x[i]; sum[i]=0; }
      for (int i=0;i<3;i++) first[i]=imu.angleDeg[i];
      collecting = true;
    }
    for (int i=0;i<6;i++) {
      if (x[i] < low[i]) low[i]=x[i];
      if (x[i] > high[i]) high[i]=x[i];
      if (high[i]-low[i] > larger(120,0.15f*high[i])) { collecting=false; return; }
      sum[i]+=x[i];
    }
    for (int i=0;i<3;i++) {
      if (angleDelta(imu.angleDeg[i],first[i])>4) { collecting=false; return; }
    }
    ++samples;
    if (now-start < LEARN_MS || imu.count==firstPacket || samples<20) return;
    for (int i=0;i<6;i++) adc[i]=float(sum[i])/samples;
    for (int i=0;i<3;i++) angles[i]=imu.angleDeg[i];
    ready=true;
    collecting=false;
  }
};

struct Timer {
  bool active=false;
  uint32_t since=0;
  constexpr bool held(bool check,uint32_t now,uint32_t duration) {
    if (!check) { active=false; return false; }
    if (!active) { active=true; since=now; }
    return now-since >= duration;
  }
};

struct Alert {
  Reference ref;
  Timer warning, strong, release;
  uint8_t stage=0, channel=0;
  bool online=false;
  float pressure=0, degrees=0, score=0;
  constexpr void update(uint32_t now,const uint16_t *x,uint16_t peak,const ImuData &imu) {
    online = imu.id[0]!=0;
    ref.learn(now,x,peak,imu);
    pressure=degrees=0;
    channel=0;
    for (int i=0;i<6;i++) {
      float s=severity(x[i],ABS_WARN,ABS_RED);
      if (ref.ready) {
        const float r=ref.adc[i];
        s=larger(s,severity(mag(x[i]-r),larger(WARN_MIN,r*WARN_FRAC),larger(RED_MIN,r*RED_FRAC)));
      }
      if (s>pressure) { pressure=s; channel=i+1; }
    }
    // 六路均近零可能是解除接触、掉电或断线，不能视为基准状态。
    if (ref.ready && peak<EMPTY) { pressure=2; channel=0; }
    if (ref.ready && online) {
      for (int i=0;i<3;i++) degrees=larger(degrees,angleDelta(imu.angleDeg[i],ref.angles[i]));
    }
    score=larger(pressure,severity(degrees,ANG_WARN,ANG_RED));
    const bool yellow=warning.held(score>=1,now,WARN_MS);
    const bool red=strong.held(score>=2,now,RED_MS);
    const bool drop=release.held((stage==2 && score<1.8f) || (stage==1 && score<0.8f),now,CLEAR_MS);
    if (red) stage=2;
    else if (drop) { stage=score>=0.8f ? 1 : 0; release.active=false; }
    else if (!stage && yellow) stage=1;
  }
};

// 每声独立计时，偏离程度变化不会把短响截断或产生阻塞。
struct Pulses {
  uint32_t start=0;
  bool running=false;
  constexpr bool sound(uint32_t now,float score) {
    if (!running || now-start >= period(score)) { start=now; running=true; }
    return now-start < ON_MS;
  }
};
}
