#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "Imu.h"
#include "ImuInput.h"
#include "Wt901p.h"

namespace {
// 留空时仅在发现唯一匹配热点时连接。也可填写带子上模块的完整编号。
constexpr char TARGET_ID[] = "WT5500014327";
static_assert(sizeof(TARGET_ID)==1 || wt::validId(TARGET_ID, sizeof(TARGET_ID)-1),
              "Expected WT55 followed by 8 digits");
constexpr uint16_t DATA_PORT = 1399, DISCOVERY_PORT = 9250;

bool findSensor(String &id) {
  imuStatus("SCAN");
  int count = WiFi.scanNetworks(false, false, false, 200);
  int hits = 0;
  bool locked = false;
  String found;
  for (int i=0; i<count && i<256; ++i) {
    String name = WiFi.SSID(i);
    if (name == id && WiFi.encryptionType(i)!=WIFI_AUTH_OPEN) locked = true;
    if (!wt::validId(name.c_str(), name.length()) ||
        WiFi.encryptionType(i)!=WIFI_AUTH_OPEN || (id.length() && name!=id)) continue;
    found = name;
    ++hits;
  }
  WiFi.scanDelete();
  if (count < 0 || hits != 1) {
    imuStatus(count < 0 ? "SCAN_ERR" : hits ? "MULTIPLE" : locked ? "AP_LOCKED" : "NO_AP");
    return false;
  }
  id = found; // 本次开机后只重连该编号
  return true;
}

bool requestStream(WiFiUDP &udp) {
  String msg = String("WIT") + WiFi.localIP().toString() + "\r\n";
  if (!udp.beginPacket(IPAddress(255,255,255,255), DISCOVERY_PORT)) return false;
  udp.print(msg);
  return udp.endPacket() == 1;
}

void receive(const String &id) {
  WiFiUDP udp;
  if (!udp.begin(DATA_PORT)) {
    imuStatus("UDP_ERR");
    return;
  }
  uint8_t buf[1460];
  uint32_t lastGood = millis(), lastRequest = lastGood - 2000;
  bool streaming = false;
  const IPAddress source = WiFi.gatewayIP();
  imuStatus("WAIT_UDP");
  while (WiFi.status() == WL_CONNECTED) {
    const uint32_t now = millis();
    if (streaming && now - lastGood >= ImuData::STALE_MS) {
      streaming = false;
      imuStatus("STALE");
    }
    if (!streaming && now - lastRequest >= 2000) {
      lastRequest = now;
      if (!requestStream(udp)) imuStatus("SEND_ERR");
    }
    const int n = udp.parsePacket();
    if (n > 0) {
      const int bytes = udp.read(buf, sizeof(buf));
      if (udp.remoteIP() == source) {
        bool accepted = false;
        if (bytes == n && n % wt::SIZE == 0) {
          for (int offset=0; offset<n; offset+=wt::SIZE) {
            ImuData d;
            if (wt::decode(buf+offset, wt::SIZE, id.c_str(), d)) {
              imuPublish(d);
              accepted = true;
            }
          }
        }
        if (accepted) {
          lastGood = millis();
          streaming = true;
        } else if (!streaming) imuStatus("BAD_FRAME");
      }
    }
    delay(n > 0 ? 1 : 2);
  }
  imuStatus("OFFLINE");
  udp.stop();
}

void wifiTask(void *) {
  WiFi.persistent(false);
  while (!WiFi.mode(WIFI_STA)) {
    imuStatus("WIFI_ERR");
    delay(3000);
  }
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  String id(TARGET_ID);
  for (;;) {
    if (findSensor(id)) {
      imuStatus("JOIN");
      WiFi.begin(id.c_str());
      const uint32_t start = millis();
      while (WiFi.status()!=WL_CONNECTED && millis()-start < 10000) delay(100);
      if (WiFi.status()==WL_CONNECTED && WiFi.SSID()==id) receive(id);
      else imuStatus("JOIN_ERR");
      WiFi.disconnect();
    }
    delay(2500);
  }
}
}

void imuBegin() {
  if (xTaskCreate(wifiTask, "wt901p", 8192, nullptr, 1, nullptr) != pdPASS)
    imuStatus("TASK_ERR");
}
