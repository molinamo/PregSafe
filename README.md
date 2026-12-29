# PregSafe｜孕期三点式安全带佩戴监测器

[实物图册 · 底座迭代、带体布线与装机](./photos/)

[V5 运行逻辑与灯光速查表](./code/PregSafe_GatedV5/LOGIC.md) · 报警阈值、蜂鸣节奏、门磁与校准

PregSafe 是一款面向孕期驾驶员和乘客的 ESP32 硬件原型。我们希望在整个行程中持续监测安全带的受力和姿态变化。当任一信号出现异常时，设备会通过指示灯和蜂鸣器提醒使用者检查安全带的位置。

**当前台架版 [V5](./code/PregSafe_GatedV5/README.md)** · [下载 Arduino 工程](./hardware/firmware/PregSafe_GatedV5.zip?raw=true) · [单文件源码](./code/PregSafe_GatedV5/PregSafe_GatedV5.ino) · [各版测试问题与改进清单](./code/README.md) · [截至 V4 的历史源码包](./hardware/firmware/PregSafe-history.zip?raw=true)

装盒后用 GPIO47 同一个按钮开关机。短按松开停测，再按约半秒并松开即可重启。门磁无法唤醒主机。运行时合上门磁开始监测六路压力和带上的 IMU，长按 3 秒后保持稳定 1 秒可重新校准。

| 版本 | 关键变化 |
| --- | --- |
| [V1](./code/PregSafe_Gated/) | 门磁开合双响，分开停止采样，串口改为中文分区显示 |
| [V2](./code/PregSafe_GatedV2/) | 将姿态参考与压力参考分开，解决 IMU 有数据却无法触发报警的问题 |
| [V3](./code/PregSafe_GatedV3/) | 增加手动校准反馈和 FSR1 临时隔离，作为过渡版保留 |
| [V4](./code/PregSafe_GatedV4/) | 按各路相对变化报警，短按关机，门磁不能唤醒 |
| [V5](./code/PregSafe_GatedV5/) | 装盒后用原按钮重新开机，无需改线、复位或重新供电 |

**验证进度** · V5 已通过 ESP32-S3 编译，样机实测确认同键开关机可用。[按键模拟](./tests/gated-v5/check.cjs)通过 16 组组合和长按校准检查。待机电流未测，FSR1 空载高值原因仍需定位。

### 分项测试

[面包板有线程序](./code/PregSafe_Bench/PregSafe_Bench.ino) · [整板接线图](./hardware/PregSafe-Bench/PregSafe-Bench.png) · [测试流程与记录表](./hardware/PregSafe-Bench/测试流程.md) · [下载有线测试包](./hardware/PregSafe-Bench/PregSafe-Bench.zip?raw=true)

**无线 IMU 单独测试** · [Arduino 源码](./code/WT901P_Readable/WT901P_Readable.ino) · [下载 ZIP](./hardware/WT901P_Readable/WT901P_Readable.zip?raw=true)

解压后用 Arduino IDE 打开同名 `.ino`，选择 `ESP32S3 Dev Module`。程序默认连接实测设备，换设备时请将 `TARGET_ID` 改为对应的热点名称。串口监视器设为 `115200`，每秒刷新一次。只有收到新的有效帧才会显示“读取成功”和三轴角度。

## 为什么做 PregSafe

在项目前期观察中，我们发现约 **78%** 的受观察孕妇没有正确佩戴三点式安全带。这个比例仅反映本次观察的样本，不能推及所有孕妇。

根据[美国国家公路交通安全管理局（NHTSA）的孕期安全带指南](https://www.nhtsa.gov/vehicle-safety/seat-belts)，腰带应贴合腹部下方的髋部和骨盆，肩带应从双乳之间斜跨胸前，避开颈部并保持在肩上。

我们关心的是扣好安全带之后的变化。比如，孕妇调整坐姿后，腰带可能从髋部滑到腹部。能否从受力和角度的变化中识别这类移位，及时提醒她检查安全带？这正是 PregSafe 要探索的问题。

## 监测与提醒如何工作

按设计，6 个薄膜压力传感器（FSR）将分别采集不同接触点的相对受力，记录各处压力的变化。同时，1 个惯性测量单元（IMU）将跟踪安装位置的倾角和运动变化。

ESP32 将持续分析这两类信号。**压力分布异常或姿态异常，任一情况都可触发声光提醒**，无需两者同时出现。

下一步将通过台架和假人测试，比较正常坐姿调整与安全带移位时的信号差异，确定报警条件，并记录误报和漏报。

## 主要硬件

| 部件 | 数量 | 设计用途 |
| --- | ---: | --- |
| ESP32-S3 开发板 | 1 | 处理传感器数据，控制指示灯和蜂鸣器 |
| 薄膜压力传感器（FSR） | 6 | 采集六个接触点的相对受力 |
| 惯性测量单元（IMU） | 1 | 感知倾角和运动变化 |
| LED 指示灯 | 3 | 显示工作状态和异常提示 |
| 蜂鸣器（Buzzer） | 1 | 发出声音提醒 |
| 按钮（Push Button） | 1 | V5 短按停测，再按开机。运行时长按 3 秒重设参考 |
| 磁簧开关 | 1 | 合上启动监测，分开停止采样，关机时无效 |
| 弹簧环 | 1 | 机械结构件 |
| 5 V 电池 | 1 | 为主机供电 |

## 原型与代码

| 目录 | 当前内容 |
| --- | --- |
| [code](./code/) | [各版测试与改进](./code/README.md) · [V5 联调程序](./code/PregSafe_GatedV5/) · [单路压力读数](./code/FSR_Single/FSR_Single.ino) · [按钮启停与 LED 超阈值提示](./code/FSR_Button_LED/FSR_Button_LED.ino) · [六路压力采集](./code/FSR_Six/FSR_Six.ino) · [有线模块联调](./code/PregSafe_Bench/PregSafe_Bench.ino) · [无线 IMU 读数](./code/WT901P_Readable/WT901P_Readable.ino) |
| [appearance](./appearance/) | [A2](./appearance/A2/) → [A5](./appearance/A5/) → [A6](./appearance/A6/) → [A7](./appearance/A7/) → [A8](./appearance/A8/) → [A8 最终使用版](./appearance/A8-final/)，含改动原因和打印文件 |
| [hardware](./hardware/) | ESP32-S3 接线图 04、分压电阻位置说明与[面包板测试资料](./hardware/PregSafe-Bench/) |

固件使用的串口波特率为 `115200`。按钮示例中，单路 ADC 读数大于 `2800` 时 LED 亮起。这个值仅用于测试指示灯，不能用来判断安全带是否佩戴正确。

## 使用限制

PregSafe 目前仅用于台架和假人测试，尚未验证实车使用安全性。仅凭压力和姿态信号无法确认腰带位于腹部下方，也无法确认锁扣已扣紧。**没有报警并不代表佩戴正确。** 请勿将原型用于实际行车或改装原车安全带。
