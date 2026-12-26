/*
 * PregSafe 六路 FSR 测试 | ESP32-S3 N16R8
 *
 * Arduino IDE 选择 ESP32S3 Dev Module。串口监视器或串口绘图器设为 115200。
 * 接 USB 转串口（UART）时关闭 USB CDC On Boot，接原生 USB 时开启。
 * 每路接法：3V3 ── FSR ── 采样点 ── 10 kΩ ── GND
 * 对应 GPIO 接采样点。每片 FSR 各用一只电阻，六路共用 3V3 和 GND。
 * 输出为 12 位 ADC 读数（0～4095），未换算为压力或重量。
 */

#include <Arduino.h>

// 数组顺序与串口的 FSR1～FSR6 一致。接线图从上往下是 FSR6～FSR1。
constexpr uint8_t FSR_PINS[] = {4, 5, 6, 7, 8, 9};
constexpr size_t CHANNELS = sizeof(FSR_PINS) / sizeof(FSR_PINS[0]);
constexpr uint8_t SAMPLES = 8;          // 每路取 8 次平均，减小读数抖动
constexpr uint32_t INTERVAL_MS = 50;    // 每秒约 20 组六路数据

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
}

void loop() {
  const uint32_t start = millis();
  uint32_t sums[CHANNELS] = {};

  // ADC 依次扫描六路。先完成整组采样，再输出，避免串口发送拉大通道间隔。
  for (uint8_t sample = 0; sample < SAMPLES; ++sample) {
    for (size_t ch = 0; ch < CHANNELS; ++ch) {
      analogRead(FSR_PINS[ch]);  // 切换通道后丢弃首次读数
      sums[ch] += analogRead(FSR_PINS[ch]);
    }
  }

  // 制表符分隔六个带标签的值，串口绘图器可直接显示六条曲线。
  for (size_t ch = 0; ch < CHANNELS; ++ch) {
    if (ch > 0) Serial.print('\t');
    Serial.print("FSR");
    Serial.print(ch + 1);
    Serial.print(':');
    Serial.print((sums[ch] + SAMPLES / 2) / SAMPLES);
  }
  Serial.println();

  const uint32_t elapsed = millis() - start;
  if (elapsed < INTERVAL_MS) delay(INTERVAL_MS - elapsed);
}
