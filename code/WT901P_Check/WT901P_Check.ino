// ESP32-S3 N16R8：仅接收指定 WT901PWIFI 的 54 字节数据，串口 115200。
// 测试期间 LED 和低电平触发的蜂鸣器保持关闭。不会发送校准、写寄存器或配网命令。
#include <Arduino.h>
#include <WiFi.h>
#include "Imu.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Choose ESP32S3 Dev Module"
#endif

void setup() {
  pinMode(21, OUTPUT);
  digitalWrite(21, HIGH);
  for (int pin = 39; pin <= 41; ++pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(115200);
  Serial.println("WT901P_Check ESP32-S3  UDP 1399");
  imuBegin();
}

void loop() {
  static uint32_t lastPrint = 0, epoch = 0, count = 0;
  static float rate = 0;
  const uint32_t now = millis();
  if (now-lastPrint >= 200) {
    lastPrint = now;
    ImuData d;
    const char *state = imuRead(d);
    if (now-epoch >= 1000) {
      rate = 1000.0f * (d.count-count) / (now-epoch);
      epoch = now;
      count = d.count;
    }
    Serial.printf("ms=%lu WiFi=%u", (unsigned long)now, unsigned(WiFi.isConnected()));
    if (WiFi.isConnected())
      Serial.printf(" IP=%s RSSI=%d", WiFi.localIP().toString().c_str(), int(WiFi.RSSI()));
    imuReport(d,state);
    if (d.id[0]) Serial.printf(" RxHz=%.1f",rate);
    Serial.println();
  }
  delay(2);
}
