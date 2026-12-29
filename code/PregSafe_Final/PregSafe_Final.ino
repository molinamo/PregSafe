/*
 * PregSafe 无线 IMU 集成候选版 · ESP32-S3 N16R8 · Wiring 04
 * 仅用于台架联调。IMU 仅采集和显示，不参与压力分档和声光控制。
 * RUN 模式：任一路进入红档持续鸣响，全部低于 2720 后停止。
 * 门磁从断开变为闭合时快响两声，不改变 LED。压力长鸣优先，不补响。
 * 115200 波特。串口发 m 查看全部状态，p 只输出六路曲线，t 重做自检。
 * g / y / r 单独点亮绿 / 黄 / 红灯 1 秒，b 单独短鸣。忽略换行符。
 * 短按切换联动，长按 1.5 秒重做自检。暂停时仍采样并打印原始数据。
 * 三色只演示 ADC 分档，不判断佩戴、压力安全性或传感器是否断线。
 */
#include <Arduino.h>
#include "Imu.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select ESP32S3 Dev Module"
#endif

constexpr uint8_t FSR[] = {4, 5, 6, 7, 8, 9};  // FSR1 至 FSR6
constexpr uint8_t LEDS[] = {39, 40, 41};        // 绿、黄、红，长脚经 220 Ω
constexpr uint8_t BUTTON = 47, REED = 10, BUZZ = 21;
constexpr uint8_t BUZZ_ON = LOW, BUZZ_OFF = HIGH;  // 3.3 V 低电平触发有源模块
constexpr uint16_t YELLOW_AT = 800, RED_AT = 2800, HYST = 80;
constexpr uint32_t FRAME_MS = 50, DEBOUNCE_MS = 30, HOLD_MS = 1500;
constexpr uint32_t CHIRP_MS = 70, GAP_MS = 70;
constexpr uint8_t SAMPLES = 8;
static_assert(HYST < YELLOW_AT && YELLOW_AT + HYST < RED_AT && RED_AT <= 4095,
              "Check ADC demo thresholds");

// 常开触点接地。active 表示触点闭合，不推断磁铁方向或卡扣状态。
struct Contact {
  uint8_t pin;
  bool active, lastRaw;
  uint32_t changed;
  void begin(uint8_t gpio) {
    pin = gpio;
    pinMode(pin, INPUT_PULLUP);
    active = lastRaw = (digitalRead(pin) == LOW);
    changed = millis();
  }
  bool update(uint32_t now) {
    const bool raw = digitalRead(pin) == LOW;
    if (raw != lastRaw) {
      lastRaw = raw;
      changed = now;
    }
    if (active == raw || now - changed < DEBOUNCE_MS) return false;
    active = raw;
    return true;
  }
};

Contact button, reed;
uint16_t adc[6] = {};
uint16_t peak = 0;
enum Lamp : uint8_t { GREEN_LED, YELLOW_LED, RED_LED, DARK };
enum Mode : uint8_t { AUTO_MODE, SELF_TEST, TEST_GREEN, TEST_YELLOW, TEST_RED, TEST_BEEP };
Lamp level = GREEN_LED, lit = DARK;
Mode mode = SELF_TEST;
bool enabled = true, plotting = false, buzzing = false, held = false;
uint32_t pressedAt, testStart, chimeStart, lastFrame, lastReport;
uint32_t clicks = 0, reedChanges = 0, beepCount = 0;
bool chimeActive = false;

void samplePressure() {
  uint32_t sums[6] = {};
  for (uint8_t k = 0; k < SAMPLES; ++k) {
    for (uint8_t i = 0; i < 6; ++i) {
      analogRead(FSR[i]);  // 切换通道后丢弃第一次转换
      sums[i] += analogRead(FSR[i]);
    }
  }
  peak = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    adc[i] = (sums[i] + SAMPLES / 2) / SAMPLES;
    if (adc[i] > peak) peak = adc[i];
  }
  // 灯光和持续鸣响共用回差，串口显示的采样值不做归零或限幅。
  if (peak >= RED_AT || (level == RED_LED && peak >= RED_AT - HYST)) level = RED_LED;
  else if (peak >= YELLOW_AT || (level != GREEN_LED && peak >= YELLOW_AT - HYST)) level = YELLOW_LED;
  else level = GREEN_LED;
}

void startTest(Mode next, uint32_t now) {
  mode = next;
  testStart = now;
  chimeActive = false;
}

// 按时间分段，不用 delay 阻塞六路采样、按键和灯光更新。
bool runBuzzer(uint32_t now) {
  if (level == RED_LED) {
    chimeActive = false;
    return true;
  }
  if (!chimeActive) return false;
  const uint32_t elapsed = now - chimeStart;
  if (elapsed >= 2 * CHIRP_MS + GAP_MS) {
    chimeActive = false;
    return false;
  }
  return elapsed < CHIRP_MS || elapsed >= CHIRP_MS + GAP_MS;
}

void handleInputs(uint32_t now) {
  if (button.update(now)) {
    if (button.active) {
      pressedAt = now;
      held = false;
      ++clicks;
    } else if (!held) {
      enabled = !enabled;
      startTest(AUTO_MODE, now);
    }
  }
  if (button.active && !held && now - pressedAt >= HOLD_MS) {
    held = true;
    startTest(SELF_TEST, now);
  }
  if (reed.update(now)) {
    ++reedChanges;
    if (reed.active && enabled && mode == AUTO_MODE && level != RED_LED) {
      chimeStart = now;
      chimeActive = true;
    }
  }
  if (Serial.available()) {
    switch (Serial.read()) {
      case 'p': plotting = true; break;
      case 'm': plotting = false; break;
      case 't': startTest(SELF_TEST, now); break;
      case 'g': startTest(TEST_GREEN, now); break;
      case 'y': startTest(TEST_YELLOW, now); break;
      case 'r': startTest(TEST_RED, now); break;
      case 'b': startTest(TEST_BEEP, now); break;
    }
  }
}

void updateOutputs(uint32_t now) {
  const uint32_t dt = now - testStart;
  if ((mode == SELF_TEST && dt >= 1500) || (mode >= TEST_GREEN && dt >= 1000))
    mode = AUTO_MODE;
  lit = DARK;
  bool sound = false;
  switch (mode) {
    case AUTO_MODE:
      if (enabled) {
        lit = level;
        sound = runBuzzer(now);
      }
      break;
    case SELF_TEST:
      if (dt < 400) lit = GREEN_LED;
      else if (dt < 800) lit = YELLOW_LED;
      else if (dt < 1200) lit = RED_LED;
      else sound = dt < 1320;
      break;
    case TEST_GREEN: lit = GREEN_LED; break;
    case TEST_YELLOW: lit = YELLOW_LED; break;
    case TEST_RED: lit = RED_LED; break;
    case TEST_BEEP: sound = dt < 120; break;
  }
  if (sound && !buzzing) ++beepCount;
  buzzing = sound;
  for (uint8_t i = 0; i < 3; ++i) digitalWrite(LEDS[i], i == lit ? HIGH : LOW);
  digitalWrite(BUZZ, sound ? BUZZ_ON : BUZZ_OFF);
}

void report() {
  for (uint8_t i = 0; i < 6; ++i) {
    if (i) Serial.print('\t');
    Serial.printf("FSR%u:%u", unsigned(i + 1), unsigned(adc[i]));
  }
  if (!plotting) {
    const char *colors[] = {"GREEN", "YELLOW", "RED", "OFF"};
    Serial.printf(" | MAX=%u BTN=%u Press=%lu REED=%s Edge=%lu Mode=%s LED=%s BZ=%u Beeps=%lu",
                  unsigned(peak), unsigned(button.active), (unsigned long)clicks,
                  reed.active ? "CLOSED" : "OPEN", (unsigned long)reedChanges,
                  mode != AUTO_MODE ? "TEST" : (enabled ? "RUN" : "PAUSE"),
                  colors[lit], unsigned(buzzing), (unsigned long)beepCount);
    imuReport();
  }
  Serial.println();
}

void setup() {
  pinMode(BUZZ, OUTPUT);
  digitalWrite(BUZZ, BUZZ_OFF);
  for (uint8_t pin : LEDS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  button.begin(BUTTON);
  reed.begin(REED);
  pressedAt = millis();
  held = button.active;  // 上电时已按住，先松开再开始识别
  lastFrame = pressedAt - FRAME_MS;
  lastReport = pressedAt - 200;
  startTest(SELF_TEST, pressedAt);
  imuBegin();
}

void loop() {
  const uint32_t now = millis();
  handleInputs(now);
  const bool newFrame = now - lastFrame >= FRAME_MS;
  if (newFrame) {
    lastFrame = now;
    samplePressure();
  }
  updateOutputs(now);
  if (newFrame && (plotting || now - lastReport >= 200)) {
    lastReport = now;
    report();
  }
  delay(1);
}
