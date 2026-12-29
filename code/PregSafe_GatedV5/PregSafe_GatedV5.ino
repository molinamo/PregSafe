#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>
#include <esp_sleep.h>
#include <atomic>
#include <esp_system.h>
#include <driver/gpio.h>

/*
 * PregSafe 台架测试 V5 · ESP32-S3 N16R8 · Wiring 04 · 串口 115200
 * 仅台架演示。绿灯表示姿态监测已启用且没有已确认的报警。
 * 各路只判断相对本轮参考的增减。绿灯不确认接触、正确佩戴或人体安全。
 * GPIO10 吸合电平可在下方翻转。分开时停止采样，Wi-Fi 仍可连接。
 * 合上自动启动。长按 3 秒后保持稳定 1 秒，或串口发 c。校准前确认无外力压住 FSR1。
 * 若仅 FSR1 稳定达到 2800且其余五路均近零，手动校准会将其隔离，红闪故障提示。
 * 短按松开进入轻睡眠，再按同一按钮启动。串口 m 中文，p 曲线，t 自检。断电或分开门磁会清除隔离。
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
// 仅用于本机 FSR1 空载异常排查，不用于给压力分档。
static constexpr int SUSPECT_HIGH = 2800, EMPTY = 50;
static constexpr uint32_t LEARN_MS = 2000, WARN_MS = 300, RED_MS = 600, CLEAR_MS = 500;
static constexpr uint32_t ON_MS = 80, SLOW_MS = 1000, FAST_MS = 200;
static_assert(FAST_MS > ON_MS && FAST_MS < SLOW_MS && RED_MS >= WARN_MS);
static_assert(WARN_FRAC < RED_FRAC && WARN_MIN < RED_MIN && ANG_WARN < ANG_RED);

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
  bool ready = false, suspect1 = false, valid[6] = {};
  uint32_t start[6]={}, samples[6]={};
  float adc[6]={};
  uint16_t low[6]={}, high[6]={};
  uint32_t sum[6]={};
  // 单路波动不妨碍其余通道。稳定的空载值也可以作为台架参考。
  constexpr void learn(uint32_t now,const uint16_t *x) {
    if (ready) return;
    ready=true;
    for (int i=0;i<6;i++) {
      if (valid[i]) continue;
      if (!samples[i]) { start[i]=now; low[i]=high[i]=x[i]; sum[i]=0; }
      if (x[i]<low[i]) low[i]=x[i];
      if (x[i]>high[i]) high[i]=x[i];
      if (high[i]-low[i] > larger(120,0.15f*high[i])) { samples[i]=0; ready=false; continue; }
      sum[i]+=x[i];
      ++samples[i];
      if (now-start[i]<LEARN_MS || samples[i]<20) { ready=false; continue; }
      adc[i]=float(sum[i])/samples[i];
      valid[i]=true;
    }
    if (ready) {
      suspect1=low[0]>=SUSPECT_HIGH;
      for (int i=1;i<6;i++) if (high[i]>=EMPTY) suspect1=false;
    }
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
  bool isolate1=false;
  Timer warning, strong, release;
  uint8_t stage=0, channel=0, axis=0;
  bool online=false;
  float pressure=0, degrees=0, score=0;
  constexpr void update(uint32_t now,const uint16_t *x,uint16_t peak,const ImuData &imu) {
    online = imu.id[0]!=0;
    ref.learn(now,x);
    pose.learn(imu);
    pressure=degrees=0;
    channel=0;
    for (int i=isolate1 ? 1 : 0;i<6;i++) {
      if (!ref.valid[i]) continue;
      const float r=ref.adc[i];
      const float s=severity(mag(x[i]-r),larger(WARN_MIN,r*WARN_FRAC),larger(RED_MIN,r*RED_FRAC));
      if (s>pressure) { pressure=s; channel=i+1; }
    }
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

// 合上时长按 3 秒或发送 c。独立收集一个窗口，成功才整体替换两套参考。
// 空载需由操作者确认。只有第 1 路稳定偏高、其余五路全程接近零才隔离。
struct Calibration {
  static constexpr uint32_t WINDOW=1000;
  bool active=false, moving=false;
  uint32_t start=0, count=0;
  uint32_t sum[6]={};
  uint16_t lo[6]={},hi[6]={};
  float initial[3]={};
  PoseReference pose;
  const char *result=nullptr;

  void begin(uint32_t now,uint32_t lastFrame) {
    *this=Calibration{};
    active=true;
    start=now;
    pose.lastPacket=lastFrame;
  }

  bool collect(uint32_t now,const uint16_t *x,const ImuData &d,Alert &alarm) {
    if (!active) return false;
    for (int i=0;i<6;i++) {
      if (!count || x[i]<lo[i]) lo[i]=x[i];
      if (!count || x[i]>hi[i]) hi[i]=x[i];
      sum[i]+=x[i];
    }
    ++count;
    if (d.id[0] && d.count!=pose.lastPacket) {
      for (int i=0;i<3;i++) {
        if (!pose.frames) initial[i]=d.angleDeg[i];
        else if (angleDelta(initial[i],d.angleDeg[i])>4.0f) moving=true;
      }
      pose.learn(d);
    }
    if (now-start<WINDOW) return false;
    active=false;
    if (!pose.ready || !d.id[0] || !d.fresh(millis())) {
      result="未更新：IMU 新帧不足，请确认连接后重试";
      return true;
    }
    if (moving || count<10) {
      result="未更新：请将 IMU 放稳后重试";
      return true;
    }
    bool onlyOneHigh=lo[0]>=SUSPECT_HIGH;
    for (int i=0;i<6;i++) {
      if (hi[i]-lo[i]>larger(120,0.15f*hi[i])) {
        result="未更新：压力波动过大，请保持稳定后重试";
        return true;
      }
      if (i>0 && hi[i]>=EMPTY) onlyOneHigh=false;
    }
    alarm=Alert{};
    alarm.pose=pose;
    alarm.isolate1=onlyOneHigh;
    alarm.ref.ready=true;
    for (int i=0;i<6;i++) {
      alarm.ref.adc[i]=float(sum[i])/count;
      alarm.ref.valid[i]=true;
    }
    result=onlyOneHigh ? "已更新：FSR1 异常已隔离，监测 FSR2～6 和 IMU"
                       : "已更新：六路压力与 IMU 均按新参考监测";
    return true;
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

static std::atomic<bool> stopRadio{false}, radioStopped{true};
void wifiTask(void *) {
  WiFi.persistent(false);
  while (!stopRadio && !WiFi.mode(WIFI_STA)) {
    imuStatus("WIFI_ERR");
    delay(3000);
  }
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  const String id(TARGET_ID);
  while (!stopRadio) {
    if (findSensor(id) && !stopRadio) {
      imuStatus("JOIN");
      WiFi.begin(id.c_str());
      const uint32_t start = millis();
      while (!stopRadio && WiFi.status()!=WL_CONNECTED && millis()-start < 10000) delay(100);
      if (WiFi.status()==WL_CONNECTED && WiFi.SSID()==id) {
        while (!stopRadio && WiFi.status()==WL_CONNECTED) {
          const uint32_t seq = imuSession();
          if (seq & 1U) receiveSession(id,seq);
          else {
            imuStatus("IDLE");
            while (!stopRadio && imuSession()==seq && WiFi.status()==WL_CONNECTED) delay(10);
          }
        }
        imuStatus("OFFLINE");
      } else imuStatus("JOIN_ERR");
      WiFi.disconnect();
    }
    for(int k=0;k<100 && !stopRadio;k++) delay(25);
  }
  WiFi.mode(WIFI_OFF);
  radioStopped=true;
  vTaskDelete(nullptr);
}

void imuBegin() {
  radioStopped=false;
  if (xTaskCreate(wifiTask, "wt901p", 8192, nullptr, 1, nullptr) != pdPASS)
    { radioStopped=true; imuStatus("TASK_ERR"); }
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
demo::Calibration calibration;
demo::Pulses pulses;
ImuData imu;
const char *imuState = "INIT";
uint16_t adc[6] = {}, peak = 0;
Lamp lit = DARK;
Mode mode = AUTO_MODE;
bool closed = false, poweredOff = false, plotting = false, buzzing = false;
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

void beginCalibration(uint32_t now) {
  if (!closed || calibration.active) return;
  ImuData boundary;
  imuRead(boundary);
  calibration.begin(now,boundary.count);
  plotting = false;
  lastFrame = now - FRAME_MS;
  startTest(AUTO_MODE,now);
}

void setGate(bool isClosed, uint32_t now, bool notify) {
  closed = isClosed;
  imuSetActive(closed);
  // 开合不继承上一次的报警、手动自检、姿态或压力参考。
  imu = ImuData{};
  alarmState = demo::Alert{};
  calibration = demo::Calibration{};
  lastFrame = now - FRAME_MS;
  startTest(AUTO_MODE,now);
  imuState = "INIT";
  sampled = false;
  peak = 0;
  for (auto &v : adc) v = 0;
  if (notify) chime.add(now);
}

// 休眠期间只接受 GPIO47 唤醒。开机采用软件复位，重新读取门磁并初始化连接。
void shutdownBoard() {
  poweredOff=true;
  closed=false;
  imuSetActive(false);
  calibration.active=false;
  chime.pending=0;
  buzzing=false;
  lit=DARK;
  digitalWrite(BUZZ,BUZZ_OFF);
  for (uint8_t pin:LEDS) digitalWrite(pin,LOW);
  Serial.println("已停测｜再按一次同一按钮开机");
  stopRadio=true;
  const uint32_t start=millis();
  while (!radioStopped && millis()-start<2000 && digitalRead(BUTTON)==HIGH) delay(10);
  // 未能安全停下网络任务或不能睡眠时，仍保留按键轮询，避免装盒后无法恢复。
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  bool canSleep=radioStopped && gpio_wakeup_enable((gpio_num_t)BUTTON,GPIO_INTR_LOW_LEVEL)==ESP_OK
                && esp_sleep_enable_gpio_wakeup()==ESP_OK;
  if (canSleep) {
    gpio_hold_en((gpio_num_t)BUZZ);
    for (uint8_t pin:LEDS) gpio_hold_en((gpio_num_t)pin);
  }
  for (;;) {
    if (digitalRead(BUTTON)==LOW) {
      delay(DEBOUNCE_MS);
      if (digitalRead(BUTTON)==LOW) {
        // 等开机按键松开且稳定，不把这次按键送给开机后的关机或校准逻辑。
        uint32_t released=millis();
        while (millis()-released<DEBOUNCE_MS) {
          if (digitalRead(BUTTON)==LOW) released=millis();
          delay(5);
        }
        gpio_wakeup_disable((gpio_num_t)BUTTON);
        esp_restart();
      }
    } else if (canSleep) {
      // 定时检查只用于兜底，不能启动采样或声光。
      esp_sleep_enable_timer_wakeup(150000);
      if (esp_light_sleep_start()!=ESP_OK) canSleep=false;
    } else delay(10);
  }
}

void handleInputs(uint32_t now) {
  if (button.update(now)) {
    if (button.level==LOW) {
      pressedAt=now;
      held=false;
      reportNow=true;
    } else if (!held) {
      if (now-pressedAt < HOLD_MS) { shutdownBoard(); return; }
      if (closed) beginCalibration(now);
    }
  }
  if (reed.update(now)) setGate(reed.level == REED_CLOSED_LEVEL,now,true);
  if (button.level==LOW && !held && now-pressedAt>=HOLD_MS) {
    held=true;
    if (closed) beginCalibration(now);
  }
  if (!Serial.available()) return;
  const int cmd = Serial.read();
  if (calibration.active) return;
  if (cmd=='p') { plotting=true; return; }
  if (cmd=='m') { plotting=false; reportNow=true; return; }
  if (!closed) return;
  switch (cmd) {
    case 'c': beginCalibration(now); break;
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
  if (closed && calibration.active) {
    lit=(now/100)%2 ? GREEN_LED : YELLOW_LED;
  } else if (closed && mode!=AUTO_MODE) {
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
  } else if (closed) {
    if (alarmState.stage==2) lit=RED_LED;
    else if (alarmState.stage==1) lit=YELLOW_LED;
    else if (alarmState.isolate1 || alarmState.ref.suspect1) lit=(now/350)%2 ? DARK : RED_LED;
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
    if (!(closed && mode==AUTO_MODE && alarmState.stage==2)) sound=note;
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
  if (calibration.active) return "正在重设初始值｜保持不动 1 秒";
  if (mode!=AUTO_MODE) return "手动声光测试";
  if (alarmState.stage==2) return "红灯｜持续长响";
  if (alarmState.stage==1) return "黄灯｜变速短响";
  if (alarmState.isolate1) return "红灯闪烁｜FSR1 已隔离";
  if (alarmState.ref.suspect1) return "红灯闪烁｜FSR1 初始值异常，请确认空载";
  if (!alarmState.online) return "黄灯快闪｜没有有效 IMU 数据";
  if (!alarmState.pose.ready) return "黄灯慢闪｜正在接收前三帧姿态";
  if (alarmState.score>=1) return "绿灯｜偏离待确认";
  if (!alarmState.ref.ready) return "绿灯｜姿态监测中，部分压力参考待建立";
  return "绿灯｜姿态和压力参考均已建立";
}

void printReason() {
  if (alarmState.stage && alarmState.score < (alarmState.stage==2 ? 1.8f : 0.8f))
    Serial.println("恢复中，等待连续 0.5 秒确认降档");
  if (alarmState.pressure>=1) {
    if (alarmState.channel) {
      const unsigned i = alarmState.channel-1;
      Serial.printf("压力偏离  FSR%u  当前 %u",i+1,unsigned(adc[i]));
      if (alarmState.ref.valid[i]) Serial.printf("  参考 %.0f",alarmState.ref.adc[i]);
      Serial.println();
    }
  }
  if (alarmState.online && alarmState.pose.ready && alarmState.degrees>=demo::ANG_WARN)
    Serial.printf("姿态偏离  %c 轴达到%s阈值\n","XYZ"[alarmState.axis],
                  alarmState.degrees>=demo::ANG_RED?"红灯":"黄灯");
}

void report(uint32_t now) {
  Serial.printf("\n===== V5  %lu 秒  【%s】 =====\n",(unsigned long)(now/1000),headline());
  Serial.printf("门磁  %s  |  GPIO10 = %s\n",closed?"合上":"分开",reed.level==HIGH?"HIGH":"LOW");
  const bool wifi = imuWifiConnected();
  Serial.printf("Wi-Fi  %s  |  %s\n",wifi?"已连接":"未连接",TARGET_ID);
  if (!closed) {
    if (!wifi) Serial.println(explainStatus(imuLinkStatus()));
    Serial.println("合上门磁后开始读取六路压力和 IMU");
    return;
  }
  if (!sampled) return;
  if (button.level==LOW && !held)
    Serial.printf("按钮  已按住 %.1f / 3.0 秒\n",(now-pressedAt)*0.001f);
  if (calibration.result) Serial.printf("上次校准  %s\n",calibration.result);
  if (alarmState.isolate1)
    Serial.println("故障  FSR1 仅显示，不参与报警。其余五路继续监测");
  if (imu.id[0] && wifi && imu.fresh(millis())) {
    Serial.printf("IMU  【读取成功】第 %lu 帧  |  距今 %lu 毫秒\n",
      (unsigned long)imu.count,(unsigned long)(millis()-imu.receivedMs));
    Serial.printf("角度  X %6.1f°   Y %6.1f°   Z %6.1f°\n",imu.angleDeg[0],imu.angleDeg[1],imu.angleDeg[2]);
    if (alarmState.pose.ready && !calibration.active) {
      const unsigned i = alarmState.axis;
      Serial.printf("参考  X %6.1f°   Y %6.1f°   Z %6.1f°\n",
        alarmState.pose.angles[0],alarmState.pose.angles[1],alarmState.pose.angles[2]);
      Serial.printf("姿态  已启用  |  最大偏离 %.1f°（%c 轴）  |  参考 %.1f°\n",
                    alarmState.degrees,"XYZ"[i],alarmState.pose.angles[i]);
    } else if (!calibration.active)
      Serial.printf("姿态  建立参考 %u/3 帧，请短暂保持不动\n",unsigned(alarmState.pose.frames));
  } else {
    Serial.printf("IMU  【未读到】%s\n",!strcmp(imuState,"OK")?"等待下一帧":explainStatus(imuState));
  }
  Serial.println("通道       原始值   参考值   偏差");
  for (unsigned i=0;i<6;i++) {
    Serial.printf("FSR%u       %4u",i+1,unsigned(adc[i]));
    if (alarmState.ref.valid[i] && !calibration.active) {
      const int base=int(alarmState.ref.adc[i]+0.5f);
      Serial.printf("     %4d    %+5d",base,int(adc[i])-base);
    } else Serial.print("       --       --");
    if (i==0 && alarmState.isolate1) Serial.print("  已隔离");
    else if (i==0 && alarmState.ref.suspect1) Serial.print("  请检查空载值");
    Serial.println();
  }
  if (calibration.active) return;
  if (alarmState.ref.suspect1)
    Serial.println("FSR1 单路高值：确认全部空载后长按 3 秒，可隔离 FSR1。请检查 GPIO4 和分压电阻");
  if (!alarmState.ref.ready) Serial.println("压力  -- 表示该路未稳定，不参与判断。保持稳定 2 秒");
  else Serial.println("压力  只看每路相对参考的变化，保留原始值");
  printReason();
}

void setup() {
  pinMode(BUZZ,OUTPUT);
  digitalWrite(BUZZ,BUZZ_OFF);
  for (uint8_t pin:LEDS) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)BUZZ);
  for (uint8_t pin:LEDS) gpio_hold_dis((gpio_num_t)pin);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  button.begin(BUTTON);
  held=(button.level==LOW);
  reed.begin(REED);
  setGate(reed.level==REED_CLOSED_LEVEL,millis(),false);
  imuBegin();
}

void loop() {
  if (poweredOff) { delay(200); return; }
  const uint32_t now=millis();
  handleInputs(now);
  if (poweredOff) return;
  const bool frame=closed && now-lastFrame>=FRAME_MS;
  if (frame) {
    lastFrame=now;
    samplePressure();
    imuState=imuRead(imu);
    const uint8_t prev=alarmState.stage;
    const bool hadIMU=alarmState.online, hadRef=alarmState.ref.ready, hadPose=alarmState.pose.ready;
    if (calibration.active && calibration.collect(now,adc,imu,alarmState)) {
      pulses.running=false;
      reportNow=true;
    }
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
