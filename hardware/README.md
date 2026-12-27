# ESP32-S3 接线图 04

[查看原图](PregSafe-ESP32-S3-Wiring-04.png)

这是本仓库收录的接线图基准。用于 [A6](../appearance/A6/) 和 [A7](../appearance/A7/) 时，六只 10 kΩ 分压电阻移到带子里，图中的盒内分压区仅代表电气关系。A7 三灯改在上端短壁，限流电阻飞线。[A8](../appearance/A8/) 沿用带内分压和飞线方式，三灯移至下端。

## 六路压力测试

[面包板图](PregSafe-FSR6-breadboard.png) · [矢量图](PregSafe-FSR6-breadboard.svg) · [配套程序](../code/FSR_Six/FSR_Six.ino)

测试程序的 FSR1 至 FSR6 依次使用 GPIO 4 至 9。面包板用于台架测试，装盒排针位置见各版外壳说明。

## 有线模块完整联调

[Arduino 程序](../code/PregSafe_Bench/PregSafe_Bench.ino) · [测试流程与记录表](PregSafe-Bench/测试流程.md) · [逐孔接线清单](PregSafe-Bench/接线与测试清单.txt) · [下载完整测试包](PregSafe-Bench/PregSafe-Bench.zip?raw=true)

| 从哪里开始 | 接线图 | 矢量版 |
| --- | --- | --- |
| 第一次搭建整块面包板 | [六路 FSR、按钮、磁簧、三灯和蜂鸣器](PregSafe-Bench/PregSafe-Bench.png) | [SVG](PregSafe-Bench/PregSafe-Bench.svg) |
| 已接好右侧六路 FSR | [仅新增左侧声光和开关模块](PregSafe-Bench/Controls.png) | [SVG](PregSafe-Bench/Controls.svg) |

两张图使用同一块面包板，左右两侧电源轨分别接开发板 3V3 和 GND。上电后会先自检。串口使用 115200 波特，发 `p` 查看六路曲线，发 `m` 返回全部状态。
