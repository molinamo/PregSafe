#pragma once
#include "WiFi.h"
struct WiFiUDP {
  static inline int dataPort=0, requestPort=0, packets=0;
  static inline String lastRequest;
  static inline uint8_t packet[54] = {};
  bool begin(int port) { dataPort=port; return true; }
  bool beginPacket(IPAddress,int port) { requestPort=port; return true; }
  void print(const String& s) { lastRequest=s; }
  int endPacket() { return 1; }
  IPAddress remoteIP() { return WiFi.gatewayIP(); }
  int parsePacket() {
    if (!packets) { WiFi.connected=false; return 0; }
    return 54;
  }
  int read(uint8_t* out,size_t capacity) {
    if (capacity<54 || packets<=0) return 0;
    --packets;
    memcpy(out,packet,54);
    return 54;
  }
  void stop() {}
};
