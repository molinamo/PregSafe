#include <Arduino.h>
#include "Imu.h"
#include "ImuInput.h"

namespace {
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
const char *state = "INIT";
ImuData latest;
}

void imuStatus(const char *status) {
  portENTER_CRITICAL(&mux);
  state = status;
  latest.id[0] = 0;
  portEXIT_CRITICAL(&mux);
}

void imuPublish(const ImuData &data) {
  if (!data.id[0]) return;
  portENTER_CRITICAL(&mux);
  const uint32_t next = latest.count + 1;
  latest = data;
  latest.count = next;
  latest.receivedMs = millis();
  state = "OK";
  portEXIT_CRITICAL(&mux);
}

const char *imuRead(ImuData &d) {
  portENTER_CRITICAL(&mux);
  const uint32_t now = millis();
  if (latest.id[0] && !latest.fresh(now)) {
    latest.id[0] = 0;
    state = "STALE";
  }
  d = latest;
  const char *status = state;
  portEXIT_CRITICAL(&mux);
  return status;
}

void imuReport(const ImuData &d, const char *status) {
  const uint32_t now = millis();
  Serial.printf(" | IMU=%s N=%lu", status, (unsigned long)d.count);
  if (!d.id[0]) return;
  Serial.printf(" ID=%s AgeMs=%lu", d.id, (unsigned long)(now - d.receivedMs));
  Serial.printf(" AngleDeg=%.2f,%.2f,%.2f", d.angleDeg[0], d.angleDeg[1], d.angleDeg[2]);
  Serial.printf(" AccG=%.3f,%.3f,%.3f", d.accG[0], d.accG[1], d.accG[2]);
  Serial.printf(" GyroDps=%.2f,%.2f,%.2f", d.gyroDps[0], d.gyroDps[1], d.gyroDps[2]);
  Serial.printf(" MagUT=%.2f,%.2f,%.2f Vbat=%.2f", d.magUT[0], d.magUT[1], d.magUT[2], d.volts);
}
