# ESP32-S3 接线图 04

[查看原图](PregSafe-ESP32-S3-Wiring-04.png)

这是本仓库收录的接线图基准。用于 [A6](../appearance/A6/) 和 [A7](../appearance/A7/) 时，六只 10 kΩ 分压电阻移到带子里，图中的盒内分压区仅代表电气关系。A7 三灯改在上端短壁，限流电阻飞线。[A8](../appearance/A8/) 沿用带内分压和飞线方式，三灯移至下端。

## 六路压力测试

[面包板图](PregSafe-FSR6-breadboard.png) · [矢量图](PregSafe-FSR6-breadboard.svg) · [配套程序](../code/FSR_Six/FSR_Six.ino)

测试程序的 FSR1 至 FSR6 依次使用 GPIO 4 至 9。面包板用于台架测试，装盒排针位置见各版外壳说明。
