#pragma once
#include "Arduino.h"
#define WIFI_AUTH_OPEN 0
#define WIFI_STA 1
#define WL_CONNECTED 3
struct String {
  char value[96] = {};
  String(const char* s="") { snprintf(value,sizeof(value),"%s",s); }
  const char* c_str() const { return value; }
  bool operator==(const String& b) const { return strcmp(value,b.value)==0; }
  bool operator!=(const String& b) const { return !(*this==b); }
  String operator+(const String& b) const {
    String result;
    snprintf(result.value,sizeof(result.value),"%s%s",value,b.value);
    return result;
  }
};
struct IPAddress {
  int octet;
  IPAddress(int,int,int,int d):octet(d) {}
  String toString() const { return "192.168.4.2"; }
  bool operator==(const IPAddress& b) const { return octet==b.octet; }
};
struct WifiMock {
  bool connected = true;
  bool isConnected() { return connected; }
  int status() { return connected ? WL_CONNECTED : 0; }
  int scanNetworks(bool,bool,bool,int) { return 2; }
  String SSID(int i=0) { return i==0 ? "WT5500014327" : "WT5511111111"; }
  int encryptionType(int) { return WIFI_AUTH_OPEN; }
  void scanDelete() {}
  IPAddress localIP() { return IPAddress(192,168,4,2); }
  IPAddress gatewayIP() { return IPAddress(192,168,4,1); }
  void persistent(bool) {}
  bool mode(int) { return true; }
  void setAutoReconnect(bool) {}
  void setSleep(bool) {}
  void begin(const char*) {}
  void disconnect() {}
} WiFi;
