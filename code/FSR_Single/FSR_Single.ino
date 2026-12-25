/*
 * 单个 FSR 薄膜压力传感器测试
 *
 * 打开串口监视器，将波特率设为 115200。先观察空闲读数，再逐渐按压。
 * 本例假设按得越重，分压点电压越高。对应的分压接法为
 *   3.3 V ── FSR ──┬── 固定电阻 ── GND
 *                  └── ADC 输入
 * 如果 FSR 和固定电阻的位置互换，读数的变化方向也会反过来。
 */

// 34 是原程序中的 Arduino 引脚编号。请对照所用 STM32 板的引脚表，
// 确认它对应分压点接入的 ADC 引脚，不要直接按芯片封装的第 34 脚接线。
#define PIN_FSR 34

void setup() {
  Serial.begin(115200);
  // 若使用 STM32duino 且默认读数不是 12 位，可取消下一行的注释。
  // analogReadResolution(12);
  delay(1000);  // 启动时等待 1 秒，方便打开串口监视器查看提示。
  Serial.println("");
  Serial.println("================================");
  Serial.println("   FSR 压力传感器测试开始");
  Serial.println("   请用手按压传感器试试");
  Serial.println("================================");
}

void loop() {
  // 读取分压点的 ADC 原始值。下方换算和分档假定 analogRead 返回 12 位数据。
  int raw = analogRead(PIN_FSR);

  // 12 位读数范围为 0～4095。按 3.3 V 满量程线性估算，实际电压取决于 ADC 配置和校准。
  float v = raw / 4095.0 * 3.3;

  // 按原始读数分档。阈值可根据实测调整，档位仅表示相对力度，未经标定不能换算为牛顿。
  String msg;
  if (raw < 100)       msg = "没按（空闲）";  // 0～99
  else if (raw < 800)  msg = "轻轻按";        // 100～799
  else if (raw < 2000) msg = "中等力度";      // 800～1999
  else                 msg = "用力按！";      // 2000～4095

  // c_str() 将状态文本传给 %s，%4d 显示原始整数，%.2f 将估算电压保留两位小数。
  // 此处需要开发板支持 Serial.printf 和浮点格式化。
  Serial.printf("状态: %-10s  数值: %4d  电压: %.2fV\n", msg.c_str(), raw, v);
  delay(300);  // 每次输出后等待 300 毫秒，便于观察数值变化。
}
