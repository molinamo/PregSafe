#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#define CONFIG_IDF_TARGET_ESP32S3 1
#define LOW 0
#define HIGH 1
#define INPUT_PULLUP 2
#define OUTPUT 3
#define ADC_11db 4

static uint32_t clockMs;
static int inputs[50], outputs[50], adcIn[50], adcReads[50];
static bool trace = false;
inline uint32_t millis() { return clockMs; }
inline void delay(uint32_t ms) { clockMs += ms; }
inline void pinMode(int, int) {}
inline void analogReadResolution(int) {}
inline void analogSetAttenuation(int) {}
inline int digitalRead(int pin) { return inputs[pin]; }
inline void digitalWrite(int pin, int val) { outputs[pin] = val; }
inline int analogRead(int pin) { ++adcReads[pin]; return adcIn[pin]; }
struct SerialMock {
  char key = 0;
  void begin(unsigned) {}
  bool available() { return key != 0; }
  int read() { int v = key; key = 0; return v; }
  void print(const char* s) { if (trace) fputs(s,stdout); }
  void print(char ch) { if (trace) putchar(ch); }
  void print(int v) { if (trace) ::printf("%d",v); }
  void println() { print('\n'); }
  template<typename T> void println(T s) { print(s); println(); }
  void printf(const char* fmt, ...) {
    if (!trace) return;
    va_list args;
    va_start(args,fmt); vprintf(fmt,args); va_end(args);
  }
} Serial;

// The mock does not start the Wi-Fi task. Tests inject frames synchronously.
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define pdPASS 1
static int calls=0;
#define portENTER_CRITICAL(lock) do { if (strcmp(__func__,"imuRead")==0) ++calls; } while (0)
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline int xTaskCreate(void (*)(void*), const char*, int, void*, int, void*) { return pdPASS; }
