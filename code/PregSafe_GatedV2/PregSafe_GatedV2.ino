#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>

/*
 * PregSafe 门磁联动 V2 · ESP32-S3 N16R8 · Wiring 04 · 串口 115200
 * 仅台架演示。绿灯表示姿态监测已启用且没有已确认的报警。
 * 无压力参考时仅检查压力绝对值。绿灯不确认接触、正确佩戴或人体安全。
 * GPIO10 吸合电平可在下方翻转。分开时停止采样，Wi-Fi 仍可连接。
 * 短按暂停/恢复声光，长按 3 秒重建参考。串口 m 中文，p 曲线，c 重建，t 自检。
 */

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select ESP32S3 Dev Module"
#endif

// 上版在 LOW 时响，实物分开时响，因此本版默认 HIGH 代表磁铁合上。
// 若串口显示与实物相反，只改下面这一处 HIGH 为 LOW。切勿同时改按钮逻辑。
constexpr uint8_t REED_CLOSED_LEVEL = HIGH;
constexpr uint32_t CHIRP_MS = 40, GAP_MS = 110, LEAD_MS = 60;
constexpr uint32_t FRAME_MS = 50, DEBOUNCE_MS = 40, HOLD_MS = 3000;
constexpr uint8_t FSR[] = {4, 5, 6, 7, 8, 9};
constexpr uint8_t LEDS[] = {39, 40, 41};
constexpr uint8_t BUTTON = 47, REED = 10, BUZZ = 21;
constexpr uint8_t BUZZ_ON = LOW, BUZZ_OFF = HIGH, SAMPLES = 8;

enum Lamp : uint8_t { GREEN_LED, YELLOW_LED, RED_LED, DARK };
enum Mode : uint8_t { AUTO_MODE, SELF_TEST, TEST_GREEN, TEST_YELLOW, TEST_RED, TEST_BEEP };
void startTest(Mode next, uint32_t now);

// 与 WT901P_Readable 相同，只连接这台设备的开放热点。
constexpr char TARGET_ID[] = "WT5500014327";

// WT901PWIFI 整帧快照，坐标系跟随带子上模块的 XYZ 标记。
struct ImuData {
  char id[13] = {};
  float accG[3] = {};
  float gyroDps[3] = {};
  float magUT[3] = {};
  float angleDeg[3] = {};
  float volts = 0;
  uint32_t receivedMs = 0;
  uint32_t count = 0;
  static constexpr uint32_t STALE_MS = 1000;
  constexpr bool fresh(uint32_t now) const {
    return id[0] && uint32_t(now - receivedMs) < STALE_MS;
  }
};

// 厂商《WT901PWIFI协议》读格式。按表中序号减 1 取字节。
// https://wit-motion.yuque.com/wumwnr/docs/cutvgcs7up421vpu
struct wt {
static constexpr size_t SIZE = 54;
static constexpr bool validId(const char *s, size_t n) {
  if (n != 12 || s[0]!='W' || s[1]!='T' || s[2]!='5' || s[3]!='5') return false;
  for (size_t i=4; i<12; ++i) if (s[i]<'0' || s[i]>'9') return false;
  return true;
}
static constexpr int signedLE(const uint8_t *p) {
  const int v = p[0] + 256 * p[1];
  return v >= 32768 ? v - 65536 : v;
}
// 连续输出帧没有额外的 SUM 字段。只接收本次连接的设备和完整帧尾。
static constexpr bool decode(const uint8_t *p, size_t n, const char *expected, ImuData &out) {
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
};

// 桌面演示参数。FSR 的单位是 12 位 ADC 计数，百分数仅指信号变化。
struct demo {
static constexpr float WARN_FRAC = 0.25f, RED_FRAC = 0.60f;
static constexpr float WARN_MIN = 200, RED_MIN = 500;
static constexpr float ANG_WARN = 12, ANG_RED = 30;       // 任一轴相对参考的最短角差，度
static constexpr int ABS_WARN = 2200, ABS_RED = 2800;    // 无参考或 IMU 离线时也保留
static constexpr int CONTACT = 150, EMPTY = 50;
static constexpr uint32_t LEARN_MS = 2000, WARN_MS = 300, RED_MS = 600, CLEAR_MS = 500;
static constexpr uint32_t ON_MS = 80, SLOW_MS = 1000, FAST_MS = 200;
static_assert(FAST_MS > ON_MS && FAST_MS < SLOW_MS && RED_MS >= WARN_MS);
static_assert(WARN_FRAC < RED_FRAC && WARN_MIN < RED_MIN && ANG_WARN < ANG_RED && ABS_WARN < ABS_RED);

static constexpr float mag(float x) { return x < 0 ? -x : x; }
static constexpr float larger(float x, float y) { return x > y ? x : y; }
static constexpr float angleDelta(float a, float b) {
  float d = mag(a-b);
  return d > 180 ? 360-d : d;
}
// 0~1 低于黄档，1~2 黄档，2 为红档。各项取最大值，互不抵消。
static constexpr float severity(float x, float warn, float red) {
  if (x >= red) return 2;
  return x < warn ? x/warn : 1+(x-warn)/(red-warn);
}
static constexpr uint32_t period(float score) {
  if (score <= 1) return SLOW_MS;
  if (score >= 2) return FAST_MS;
  return SLOW_MS - uint32_t((score-1)*(SLOW_MS-FAST_MS)+0.5f);
}

// 姿态不等压力。一帧只能计入一次，在 ±180° 处先展开再取三帧中值。
// 不用连续旋转的角度反复覆盖参考值。掉线前已建立的参考保留到开合或手动重置。
struct PoseReference {
  bool ready = false;
  uint8_t frames = 0;
  uint32_t lastPacket = 0;
  float angles[3] = {}, first[3] = {}, second[3] = {};

  static constexpr float wrap(float a) {
    return a > 180 ? a-360 : (a < -180 ? a+360 : a);
  }
  static constexpr float middle(float b, float c) {
    // 0、b、c 的中位数
    if (b>0 && c>0) return b<c ? b : c;
    if (b<0 && c<0) return b>c ? b : c;
    return 0;
  }
  constexpr void learn(const ImuData &imu) {
    if (ready) return;
    if (!imu.id[0]) { frames=0; return; }
    if (lastPacket==imu.count) return;
    lastPacket=imu.count;
    for (int i=0;i<3;i++) {
      const float x=imu.angleDeg[i];
      if (frames==0) first[i]=x;
      else if (frames==1) second[i]=wrap(x-first[i]);
      else angles[i]=wrap(first[i]+middle(second[i],wrap(x-first[i])));
    }
    ready = ++frames == 3;
  }
};

struct Reference {
  bool ready = false, collecting = false;
  uint32_t start = 0, samples = 0;
  float adc[6] = {};
  uint16_t low[6] = {}, high[6] = {};
  uint32_t sum[6] = {};
  // 只在压力有接触且稳定的情况下学习相对值。绝对值判断始终独立生效。
  constexpr void learn(uint32_t now, const uint16_t *x, uint16_t peak) {
    if (ready) return;
    if (peak < CONTACT || peak >= ABS_WARN) {
      collecting = false;
      return;
    }
    if (!collecting) {
      start = now;
      samples = 0;
      for (int i=0;i<6;i++) { low[i]=high[i]=x[i]; sum[i]=0; }
      collecting = true;
    }
    for (int i=0;i<6;i++) {
      if (x[i] < low[i]) low[i]=x[i];
      if (x[i] > high[i]) high[i]=x[i];
      if (high[i]-low[i] > larger(120,0.15f*high[i])) { collecting=false; return; }
      sum[i]+=x[i];
    }
    ++samples;
    if (now-start < LEARN_MS || samples<20) return;
    for (int i=0;i<6;i++) adc[i]=float(sum[i])/samples;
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
  PoseReference pose;
  Timer warning, strong, release;
  uint8_t stage=0, channel=0, axis=0;
  bool online=false;
  float pressure=0, degrees=0, score=0;
  constexpr void update(uint32_t now,const uint16_t *x,uint16_t peak,const ImuData &imu) {
    online = imu.id[0]!=0;
    ref.learn(now,x,peak);
    pose.learn(imu);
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
    axis=0;
    if (pose.ready && online) {
      for (int i=0;i<3;i++) {
        const float d=angleDelta(imu.angleDeg[i],pose.angles[i]);
        if (d>degrees) { degrees=d; axis=i; }
      }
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
};

static_assert(wt::validId(TARGET_ID, sizeof(TARGET_ID)-1), "Expected WT55 followed by 8 digits");
constexpr uint16_t DATA_PORT = 1399, DISCOVERY_PORT = 9250;

void imuBegin();
void imuSetActive(bool active);
const char *imuLinkStatus();
bool imuWifiConnected();
const char *imuRead(ImuData &d);

// 仅 Wi-Fi 任务操作 UDP。门磁每次切换都更换序号，奇数表示允许收数。
// 跨任务只共享一帧快照。旧会话即使刚好收到包，也不能提交给新会话。
static portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
static const char *linkState = "INIT";
static ImuData latest;
static uint32_t gateSeq = 0;

void imuSetActive(bool active) {
  portENTER_CRITICAL(&imuMux);
  if (bool(gateSeq & 1U) != active) {
    ++gateSeq;
    latest = ImuData{};
    if (!strcmp(linkState,"OK") || !strcmp(linkState,"STALE") ||
        !strcmp(linkState,"WAIT_UDP") || !strcmp(linkState,"IDLE") ||
        !strcmp(linkState,"SEND_ERR") || !strcmp(linkState,"BAD_FRAME"))
      linkState = active ? "WAIT_UDP" : "IDLE";
  }
  portEXIT_CRITICAL(&imuMux);
}

uint32_t imuSession() {
  portENTER_CRITICAL(&imuMux);
  const uint32_t seq = gateSeq;
  portEXIT_CRITICAL(&imuMux);
  return seq;
}

void imuStatus(const char *status) {
  portENTER_CRITICAL(&imuMux);
  linkState = status;
  latest.id[0] = 0;
  portEXIT_CRITICAL(&imuMux);
}

void imuPublish(const ImuData &data, uint32_t seq) {
  portENTER_CRITICAL(&imuMux);
  if (seq == gateSeq && (seq & 1U)) {
    const uint32_t next = latest.count + 1;
    latest = data;
    latest.count = next;
    latest.receivedMs = millis();
    linkState = "OK";
  }
  portEXIT_CRITICAL(&imuMux);
}

const char *imuRead(ImuData &d) {
  portENTER_CRITICAL(&imuMux);
  if (latest.id[0] && !latest.fresh(millis())) {
    latest.id[0] = 0;
    linkState = "STALE";
  }
  d = latest;
  const char *s = linkState;
  portEXIT_CRITICAL(&imuMux);
  return s;
}

const char *imuLinkStatus() {
  portENTER_CRITICAL(&imuMux);
  const char *s = linkState;
  portEXIT_CRITICAL(&imuMux);
  return s;
}

bool imuWifiConnected() { return WiFi.isConnected(); }

bool findSensor(const String &id) {
  imuStatus("SCAN");
  const int count = WiFi.scanNetworks(false, false, false, 200);
  int hits = 0;
  bool locked = false;
  for (int i=0; i<count && i<256; ++i) {
    if (WiFi.SSID(i) != id) continue;
    if (WiFi.encryptionType(i) != WIFI_AUTH_OPEN) locked = true;
    else ++hits;
  }
  WiFi.scanDelete();
  if (count < 0 || hits != 1) {
    imuStatus(count < 0 ? "SCAN_ERR" : hits ? "MULTIPLE" : locked ? "AP_LOCKED" : "NO_AP");
    return false;
  }
  return true;
}

bool requestStream(WiFiUDP &udp) {
  String msg = String("WIT") + WiFi.localIP().toString() + "\r\n";
  if (!udp.beginPacket(IPAddress(255,255,255,255), DISCOVERY_PORT)) return false;
  udp.print(msg);
  return udp.endPacket() == 1;
}

void receiveSession(const String &id, uint32_t seq) {
  WiFiUDP udp;
  if (!udp.begin(DATA_PORT)) {
    imuStatus("UDP_ERR");
    delay(500);
    return;
  }
  uint8_t buf[1460];
  uint32_t lastGood = millis(), lastRequest = lastGood - 2000;
  bool streaming = false;
  const IPAddress source = WiFi.gatewayIP();
  imuStatus("WAIT_UDP");
  while (imuSession() == seq && WiFi.status() == WL_CONNECTED) {
    const uint32_t now = millis();
    if (streaming && now - lastGood >= ImuData::STALE_MS) {
      streaming = false;
      imuStatus("STALE");
    }
    if (!streaming && now - lastRequest >= 2000) {
      lastRequest = now;
      if (!requestStream(udp)) imuStatus("SEND_ERR");
    }
    // 即使热点仍在线，长时间无有效帧也会重新绑定 UDP 端口。
    if (now - lastGood >= 15000 || imuSession() != seq) break;
    const int n = udp.parsePacket();
    if (n > 0) {
      const int bytes = udp.read(buf, sizeof(buf));
      if (imuSession() != seq) break;
      if (udp.remoteIP() == source) {
        bool accepted = false;
        if (bytes == n && n % wt::SIZE == 0) {
          for (int offset=0; offset<n && imuSession()==seq; offset+=wt::SIZE) {
            ImuData d;
            if (wt::decode(buf+offset, wt::SIZE, id.c_str(), d)) {
              imuPublish(d,seq);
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
  const String id(TARGET_ID);
  for (;;) {
    if (findSensor(id)) {
      imuStatus("JOIN");
      WiFi.begin(id.c_str());
      const uint32_t start = millis();
      while (WiFi.status()!=WL_CONNECTED && millis()-start < 10000) delay(100);
      if (WiFi.status()==WL_CONNECTED && WiFi.SSID()==id) {
        while (WiFi.status()==WL_CONNECTED) {
          const uint32_t seq = imuSession();
          if (seq & 1U) receiveSession(id,seq);
          else {
            imuStatus("IDLE");
            while (imuSession()==seq && WiFi.status()==WL_CONNECTED) delay(10);
          }
        }
        imuStatus("OFFLINE");
      } else imuStatus("JOIN_ERR");
      WiFi.disconnect();
    }
    delay(2500);
  }
}

void imuBegin() {
  if (xTaskCreate(wifiTask, "wt901p", 8192, nullptr, 1, nullptr) != pdPASS)
    imuStatus("TASK_ERR");
}

struct Contact {
  uint8_t pin, level, raw;
  uint32_t changed;
  void begin(uint8_t gpio) {
    pin = gpio;
    pinMode(pin,INPUT_PULLUP);
    level = raw = digitalRead(pin);
    changed = millis();
  }
  bool update(uint32_t now) {
    const uint8_t v = digitalRead(pin);
    if (v != raw) { raw = v; changed = now; }
    if (level == raw || now - changed < DEBOUNCE_MS) return false;
    level = raw;
    return true;
  }
};

// 只用于门磁。长鸣中分开时先留一段静音，确保听得出两声。
// 快速连续开合时按顺序播放，门磁实际状态和采样许可立即更新。
struct Chime {
  uint32_t start = 0;
  uint8_t pending = 0;
  void add(uint32_t now) {
    if (!pending) start = now;
    if (pending < 4) ++pending;
  }
  bool tick(uint32_t now) {
    if (!pending) return false;
    const uint32_t t = now - start;
    if (t < LEAD_MS) return false;
    const uint32_t x = t - LEAD_MS;
    if (x < CHIRP_MS) return true;
    if (x < CHIRP_MS + GAP_MS) return false;
    if (x < 2 * CHIRP_MS + GAP_MS) return true;
    if (x >= 2 * CHIRP_MS + GAP_MS + 50) { --pending; start = now; }
    return false;
  }
};

Contact button, reed;
Chime chime;
demo::Alert alarmState;
demo::Pulses pulses;
ImuData imu;
const char *imuState = "INIT";
uint16_t adc[6] = {}, peak = 0;
Lamp lit = DARK;
Mode mode = AUTO_MODE;
bool closed = false, enabled = true, plotting = false, buzzing = false;
bool held = false, reportNow = true, sampled = false;
uint32_t pressedAt = 0, testStart = 0, lastFrame = 0, lastReport = 0;

void samplePressure() {
  uint32_t sums[6] = {};
  for (uint8_t k=0; k<SAMPLES; ++k) {
    for (uint8_t i=0; i<6; ++i) {
      analogRead(FSR[i]);
      sums[i] += analogRead(FSR[i]);
    }
  }
  peak = 0;
  for (uint8_t i=0; i<6; ++i) {
    adc[i] = (sums[i]+SAMPLES/2)/SAMPLES;
    if (adc[i] > peak) peak = adc[i];
  }
}

void startTest(Mode next, uint32_t now) {
  mode = next;
  testStart = now;
  pulses.running = false;
  reportNow = true;
}

void restartReference(uint32_t now) {
  alarmState = demo::Alert{};
  // 手动重建时排除之前已经显示过的那一帧。
  alarmState.pose.lastPacket = imu.count;
  enabled = true;
  lastFrame = now - FRAME_MS;
  startTest(AUTO_MODE,now);
}

void setGate(bool isClosed, uint32_t now, bool notify) {
  closed = isClosed;
  imuSetActive(closed);
  // 开合不继承上一次的暂停、报警、手动自检、姿态或压力参考。
  imu = ImuData{};
  restartReference(now);
  held = (button.level == LOW);
  imuState = "INIT";
  sampled = false;
  peak = 0;
  for (auto &v : adc) v = 0;
  if (notify) chime.add(now);
}

void handleInputs(uint32_t now) {
  if (reed.update(now)) setGate(reed.level == REED_CLOSED_LEVEL,now,true);
  if (button.update(now)) {
    if (button.level == LOW) {
      pressedAt = now;
      held = !closed;
    } else if (!held && closed) {
      enabled = !enabled;
      startTest(AUTO_MODE,now);
    }
  }
  if (closed && button.level == LOW && !held && now-pressedAt >= HOLD_MS) {
    held = true;
    restartReference(now);
  }
  if (!Serial.available()) return;
  const int cmd = Serial.read();
  if (cmd=='p') { plotting=true; return; }
  if (cmd=='m') { plotting=false; reportNow=true; return; }
  if (!closed) return;
  switch (cmd) {
    case 'c': restartReference(now); break;
    case 't': startTest(SELF_TEST,now); break;
    case 'g': startTest(TEST_GREEN,now); break;
    case 'y': startTest(TEST_YELLOW,now); break;
    case 'r': startTest(TEST_RED,now); break;
    case 'b': startTest(TEST_BEEP,now); break;
  }
}

void updateOutputs(uint32_t now) {
  const uint32_t dt = now-testStart;
  if ((mode==SELF_TEST && dt>=1500) || (mode>=TEST_GREEN && dt>=1000))
    startTest(AUTO_MODE,now);
  lit = DARK;
  bool sound = false;
  if (closed && mode!=AUTO_MODE) {
    switch (mode) {
      case SELF_TEST:
        if (dt<400) lit=GREEN_LED;
        else if (dt<800) lit=YELLOW_LED;
        else if (dt<1200) lit=RED_LED;
        else sound = dt<1320;
        break;
      case TEST_GREEN: lit=GREEN_LED; break;
      case TEST_YELLOW: lit=YELLOW_LED; break;
      case TEST_RED: lit=RED_LED; break;
      case TEST_BEEP: sound=dt<120; break;
      default: break;
    }
  } else if (closed && enabled) {
    if (alarmState.stage==2) lit=RED_LED;
    else if (alarmState.stage==1) lit=YELLOW_LED;
    else if (!alarmState.online) lit=(now/150)%2 ? DARK : YELLOW_LED;
    else if (!alarmState.pose.ready) lit=(now/500)%2 ? DARK : YELLOW_LED;
    else lit=GREEN_LED;
    if (alarmState.stage==2) sound=true;
    else if (alarmState.stage==1 && !chime.pending)
      sound=pulses.sound(now,alarmState.score);
    if (alarmState.stage!=1) pulses.running=false;
  }
  // 分开时只允许门磁提示。关合后若已经达到红档，不打断持续报警。
  if (chime.pending) {
    const bool note = chime.tick(now);
    if (!(closed && enabled && mode==AUTO_MODE && alarmState.stage==2)) sound=note;
  }
  buzzing=sound;
  for (uint8_t i=0;i<3;++i) digitalWrite(LEDS[i],i==lit ? HIGH : LOW);
  digitalWrite(BUZZ,buzzing ? BUZZ_ON : BUZZ_OFF);
}

const char *explainStatus(const char *s) {
  if (!strcmp(s,"WAIT_UDP")) return "已连热点，等待有效数据（UDP 1399）";
  if (!strcmp(s,"STALE")) return "数据中断超过 1 秒，正在重新请求";
  if (!strcmp(s,"BAD_FRAME")) return "收到数据包，格式或设备编号不匹配";
  if (!strcmp(s,"NO_AP")) return "找不到指定热点，请检查 IMU 开关和电量";
  if (!strcmp(s,"SCAN")) return "正在搜索指定热点";
  if (!strcmp(s,"JOIN")) return "正在连接热点";
  if (!strcmp(s,"JOIN_ERR")) return "连接失败，稍后重试";
  if (!strcmp(s,"OFFLINE")) return "热点已断开，等待重连";
  if (!strcmp(s,"AP_LOCKED")) return "热点需要密码，本程序仅连接开放热点";
  if (!strcmp(s,"MULTIPLE")) return "发现多个同名热点";
  if (!strcmp(s,"SEND_ERR")) return "数据请求发送失败";
  if (!strcmp(s,"UDP_ERR")) return "无法监听 UDP 1399";
  if (!strcmp(s,"SCAN_ERR")) return "扫描热点失败";
  if (!strcmp(s,"WIFI_ERR")) return "Wi-Fi 初始化失败";
  if (!strcmp(s,"TASK_ERR")) return "接收任务启动失败，请复位";
  if (!strcmp(s,"IDLE")) return "等待启动接收";
  return "正在启动";
}

const char *headline() {
  if (!closed) return "待机｜停止采样和报警";
  if (mode!=AUTO_MODE) return "手动声光测试";
  if (!enabled) return "声光已暂停｜仍在采样";
  if (alarmState.stage==2) return "红灯｜持续长响";
  if (alarmState.stage==1) return "黄灯｜变速短响";
  if (!alarmState.online) return "黄灯快闪｜没有有效 IMU 数据";
  if (!alarmState.pose.ready) return "黄灯慢闪｜正在接收前三帧姿态";
  if (alarmState.score>=1) return "绿灯｜偏离待确认";
  if (!alarmState.ref.ready) return "绿灯｜姿态监测中，压力仅查绝对值";
  return "绿灯｜姿态和压力参考均已建立";
}

void printReason() {
  if (alarmState.stage && alarmState.score < (alarmState.stage==2 ? 1.8f : 0.8f))
    Serial.println("恢复中，等待连续 0.5 秒确认降档");
  if (alarmState.pressure>=1) {
    if (alarmState.channel==0) Serial.println("压力异常  六路均接近零，请检查接触和供电");
    else {
      const unsigned i = alarmState.channel-1;
      Serial.printf("压力偏离  FSR%u  当前 %u",i+1,unsigned(adc[i]));
      if (alarmState.ref.ready) Serial.printf("  参考 %.0f",alarmState.ref.adc[i]);
      Serial.println();
    }
  }
  if (alarmState.online && alarmState.pose.ready && alarmState.degrees>=demo::ANG_WARN)
    Serial.printf("姿态偏离  %c 轴达到%s阈值\n","XYZ"[alarmState.axis],
                  alarmState.degrees>=demo::ANG_RED?"红灯":"黄灯");
}

void report(uint32_t now) {
  Serial.printf("\n===== V2  %lu 秒  【%s】 =====\n",(unsigned long)(now/1000),headline());
  Serial.printf("门磁  %s  |  GPIO10 = %s\n",closed?"合上":"分开",reed.level==HIGH?"HIGH":"LOW");
  const bool wifi = imuWifiConnected();
  Serial.printf("Wi-Fi  %s  |  %s\n",wifi?"已连接":"未连接",TARGET_ID);
  if (!closed) {
    if (!wifi) Serial.println(explainStatus(imuLinkStatus()));
    Serial.println("合上门磁后开始读取六路压力和 IMU");
    return;
  }
  if (!sampled) return;
  if (imu.id[0] && wifi && imu.fresh(millis())) {
    Serial.printf("IMU  【读取成功】第 %lu 帧  |  距今 %lu 毫秒\n",
      (unsigned long)imu.count,(unsigned long)(millis()-imu.receivedMs));
    Serial.printf("角度  X %6.1f°   Y %6.1f°   Z %6.1f°\n",imu.angleDeg[0],imu.angleDeg[1],imu.angleDeg[2]);
    if (alarmState.pose.ready) {
      const unsigned i = alarmState.axis;
      Serial.printf("姿态  已启用  |  最大偏离 %.1f°（%c 轴）  |  参考 %.1f°\n",
                    alarmState.degrees,"XYZ"[i],alarmState.pose.angles[i]);
    } else Serial.printf("姿态  建立参考 %u/3 帧，请短暂保持不动\n", unsigned(alarmState.pose.frames));
  } else {
    Serial.printf("IMU  【未读到】%s\n",!strcmp(imuState,"OK")?"等待下一帧":explainStatus(imuState));
  }
  Serial.printf("压力  ① %4u   ② %4u   ③ %4u   ④ %4u   ⑤ %4u   ⑥ %4u\n",
    unsigned(adc[0]),unsigned(adc[1]),unsigned(adc[2]),unsigned(adc[3]),unsigned(adc[4]),unsigned(adc[5]));
  if (!alarmState.ref.ready) {
    if (peak<demo::CONTACT) Serial.println("压力  未检测到足够接触，仅查绝对值");
    else if (peak>=demo::ABS_WARN) Serial.println("压力  初始读数过高，仅查绝对值");
    else if (alarmState.ref.collecting)
      Serial.printf("压力  建立参考 %.1f / 2.0 秒，当前仅查绝对值\n",(now-alarmState.ref.start)*0.001f);
    else Serial.println("压力  波动中，仅查绝对值");
  } else Serial.println("压力  已建立参考，检查相对变化和绝对值");
  printReason();
}

void setup() {
  pinMode(BUZZ,OUTPUT);
  digitalWrite(BUZZ,BUZZ_OFF);
  for (uint8_t pin:LEDS) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  button.begin(BUTTON);
  reed.begin(REED);
  setGate(reed.level==REED_CLOSED_LEVEL,millis(),false);
  imuBegin();
}

void loop() {
  const uint32_t now=millis();
  handleInputs(now);
  const bool frame=closed && now-lastFrame>=FRAME_MS;
  if (frame) {
    lastFrame=now;
    samplePressure();
    imuState=imuRead(imu);
    const uint8_t prev=alarmState.stage;
    const bool hadIMU=alarmState.online, hadRef=alarmState.ref.ready, hadPose=alarmState.pose.ready;
    alarmState.update(now,adc,peak,imu);
    sampled=true;
    if (prev!=alarmState.stage || hadIMU!=alarmState.online ||
        hadRef!=alarmState.ref.ready || hadPose!=alarmState.pose.ready) reportNow=true;
  }
  updateOutputs(now);
  if (plotting) {
    if (frame) {
      for (int i=0; i<6; ++i) Serial.printf("FSR%d:%u%c",i+1,unsigned(adc[i]),i==5?'\n':'\t');
    }
  } else if (reportNow || now-lastReport>=(closed?1000U:2500U)) {
    reportNow=false;
    lastReport=now;
    report(now);
  }
  delay(1);
}
