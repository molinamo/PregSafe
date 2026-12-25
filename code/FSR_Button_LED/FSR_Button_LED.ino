/*
 * 单个 FSR 压力传感器测试（按钮启停 + LED 超阈值提示）
 *
 * 上电后待机，按一次按钮开始测量，再按一次停止测量并熄灯。
 * 串口监视器设为 115200。测量时，每次输出相对力度、ADC 原始值和估算电压。
 *
 * 本例假设按压越重，FSR 分压点电压越高。引脚编号沿用原接线，
 * 使用 STM32 时请核对板卡的 Arduino 引脚映射和 ADC 读数范围。
 */

#define PIN_FSR   34    // FSR 分压点接到支持 ADC 的模拟输入
#define PIN_BTN   15    // 按钮接在此引脚与 GND 之间，按下时读到 LOW
#define PIN_LED   26    // 高电平点亮 LED，低电平熄灭
#define THRESHOLD 2800  // LED 阈值，单位为 ADC 计数，可根据实测调整

bool measuring = false;  // false 表示待机，true 表示正在测量

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN, INPUT_PULLUP);  // 启用内部上拉，松开按钮时默认为 HIGH
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);      // 上电时先熄灯
  delay(1000);
  Serial.println("");
  Serial.println("================================");
  Serial.println("  按下按钮开始测量");
  Serial.println("================================");
}

void loop() {
  // 先检测按钮，待机时也能响应。间隔 50 毫秒再读一次，减少触点抖动造成的误触发。
  if (digitalRead(PIN_BTN) == LOW) {
    delay(50);
    if (digitalRead(PIN_BTN) == LOW) {
      measuring = !measuring;  // 每次确认按下后，在测量和待机之间切换
      Serial.println("");
      if (measuring) {
        Serial.println(">>> 开始测量 <<<");
      } else {
        Serial.println(">>> 已停止测量 <<<");
        digitalWrite(PIN_LED, LOW);  // 即使上一次读数超标，停止测量也要熄灯
      }
    }

    // 等待松手，避免长按时反复切换。等待期间不采样，也不更新 LED。
    while (digitalRead(PIN_BTN) == LOW) {
    }
  }

  // 待机时跳过本轮采样和串口输出，下一轮 loop() 继续检查按钮。
  if (!measuring) {
    delay(50);
    return;
  }

  // 按 12 位 ADC（0～4095）和 3.3 V 满量程估算分压点电压。
  // 如果实际读数只有 10 位（0～1023），就无法超过当前的 2800 阈值。
  int raw = analogRead(PIN_FSR);
  float v = raw / 4095.0 * 3.3;

  // 这四档只描述相对力度。串口从 2000 起显示“用力按！”，亮灯另由 THRESHOLD 决定。
  String msg;
  if (raw < 100)       msg = "没按（空闲）";  // 0～99
  else if (raw < 800)  msg = "轻轻按";        // 100～799
  else if (raw < 2000) msg = "中等力度";      // 800～1999
  else                 msg = "用力按！";      // 2000～4095

  // 依次输出状态、原始值和保留两位小数的电压。需要串口支持 printf 和浮点格式化。
  Serial.printf("状态: %-10s  数值: %4d  电压: %.2fV\n", msg.c_str(), raw, v);

  // 严格大于阈值才亮灯。默认 2800 时灯灭，2801 时灯亮，回落到 2800 或以下即熄灭。
  if (raw > THRESHOLD) {
    digitalWrite(PIN_LED, HIGH);
  } else {
    digitalWrite(PIN_LED, LOW);
  }

  // 每次采样后等待 300 毫秒。这段时间内按下又松开的短按可能被漏掉。
  delay(300);
}
