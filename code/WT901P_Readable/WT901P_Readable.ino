// WT901PWIFI 单机读数测试 | ESP32S3 Dev Module | 串口 115200
// 只依赖 Arduino ESP32 开发板包。每秒刷新一次，数据过期时隐藏角度。
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Choose ESP32S3 Dev Module"
#endif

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

void setup();
void loop();
void imuBegin();
const char *imuRead(ImuData &d);
void imuStatus(const char *status);
void imuPublish(const ImuData &data);
bool findSensor(String &id);
bool requestStream(WiFiUDP &udp);
void receive(const String &id);
void wifiTask(void *);
const char *explainStatus(const char *s);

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

// 留空时仅在发现唯一匹配热点时连接。也可填写带子上模块的完整编号。
constexpr char TARGET_ID[] = "WT5500014327";
static_assert(sizeof(TARGET_ID)==1 || wt::validId(TARGET_ID, sizeof(TARGET_ID)-1),
              "Expected WT55 followed by 8 digits");
constexpr uint16_t DATA_PORT = 1399, DISCOVERY_PORT = 9250;

void setup() {
  pinMode(21, OUTPUT);
  digitalWrite(21, HIGH);  // 项目接线图中的低电平触发蜂鸣器，测试期间关闭
  for (int pin = 39; pin <= 41; ++pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(115200);
  Serial.println("\nWT901PWIFI 读数测试 | 每秒刷新一次");
  imuBegin();
}

void loop() {
  static uint32_t lastPrint = 0, lastCount = 0;
  delay(2);
  const uint32_t now = millis();
  const uint32_t dt = now - lastPrint;
  if (dt < 1000) return;
  lastPrint = now;

  ImuData d{};
  const char *status = imuRead(d);
  const bool connected = WiFi.isConnected();
  const uint32_t added = d.count - lastCount;
  lastCount = d.count;
  const uint32_t age = millis() - d.receivedMs;
  const bool ok = connected && d.id[0] && added && age < ImuData::STALE_MS;

  Serial.printf("\n========== 运行 %lu 秒 ==========\n", (unsigned long)(now / 1000));
  Serial.println(ok ? "【读取成功】IMU 数据正在更新" : "【未读到】当前没有可用的新数据");
  Serial.printf("Wi-Fi  %s  |  %s\n", connected ? "已连接" : "未连接", TARGET_ID);
  if (!ok) {
    if (strcmp(status, "OK") == 0)
      Serial.println(connected ? "数据暂停，等待下一帧" : "连接已断开，等待重连");
    else
      Serial.printf("%s  [%s]\n", explainStatus(status), status);
    Serial.printf("累计有效帧  %lu\n", (unsigned long)d.count);
    return;
  }
  Serial.printf("横滚 X  %8.2f°\n", d.angleDeg[0]);
  Serial.printf("俯仰 Y  %8.2f°\n", d.angleDeg[1]);
  Serial.printf("航向 Z  %8.2f°\n", d.angleDeg[2]);
  Serial.printf("接收  %.1f 帧/秒  |  累计 %lu 帧\n", added * 1000.0f / dt, (unsigned long)d.count);
  Serial.printf("最近一帧  %lu 毫秒前  |  电压 %.2f V\n", (unsigned long)age, d.volts);
}

const char *explainStatus(const char *s) {
  if (!strcmp(s, "WAIT_UDP")) return "等待 IMU 发来有效数据（UDP 1399）";
  if (!strcmp(s, "STALE"))    return "数据中断，已超过 1 秒没有新帧";
  if (!strcmp(s, "BAD_FRAME"))return "收到数据包，但格式或设备编号不匹配";
  if (!strcmp(s, "NO_AP"))    return "未找到指定热点，请检查 IMU 电源";
  if (!strcmp(s, "SCAN"))     return "正在搜索 IMU 热点";
  if (!strcmp(s, "JOIN"))     return "正在连接 IMU 热点";
  if (!strcmp(s, "JOIN_ERR")) return "连接热点失败，稍后重试";
  if (!strcmp(s, "OFFLINE"))  return "热点已断开，等待重连";
  if (!strcmp(s, "AP_LOCKED"))return "热点需要密码，当前程序仅连接开放热点";
  if (!strcmp(s, "MULTIPLE")) return "找到多个匹配热点";
  if (!strcmp(s, "SEND_ERR")) return "请求 IMU 发送数据失败";
  if (!strcmp(s, "UDP_ERR"))  return "无法监听 UDP 1399 端口";
  if (!strcmp(s, "SCAN_ERR")) return "热点扫描失败";
  if (!strcmp(s, "WIFI_ERR")) return "Wi-Fi 初始化失败";
  if (!strcmp(s, "TASK_ERR")) return "接收任务启动失败，请复位开发板";
  return "正在启动";
}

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

void imuBegin() {
  if (xTaskCreate(wifiTask, "wt901p", 8192, nullptr, 1, nullptr) != pdPASS)
    imuStatus("TASK_ERR");
}
