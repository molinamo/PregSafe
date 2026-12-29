# V4 的 12 组模拟测试

[测试程序](./test4.cpp) 直接包含 [V4 单文件](../../code/PregSafe_GatedV4/PregSafe_GatedV4.ino)。用模拟时钟、GPIO、串口和无线数据包检查代码执行结果。每组重新初始化。归档时 12 组均通过。

| 用例 | 核对内容 |
| --- | --- |
| base | 待机不采样，两次门磁变化各双响，开合清空参考，验证报警、超时和重新连接 |
| closed | 上电已合上时无额外双响，检查目标热点、UDP 请求、54 字节数据和错误编号过滤 |
| isolation | 注入 FSR1 读数 3180～3200，确认手动隔离、红闪、其余五路及姿态报警 |
| tare | 空载校准、重新定义姿态和六路压力参考、失去接触 |
| restore | 其他通道不满足空载条件时拒绝隔离，恢复后可重新启用 FSR1 |
| abort | 姿态移动、缺帧或开合中断校准 |
| unstable | 压力不稳定时保留旧参考 |
| offClosed | 合上时短按关机 |
| offOpen | 分开时短按关机 |
| offAlert | 长鸣时短按关机 |
| relative | 稳定高基准本身不触发压力报警，改变单路后依次验证黄档和红档 |
| independent | 一路持续波动不阻塞其他通道建立参考 |

关机用例检查软件调用、输出电平和后续采样计数。模拟无法测量真实休眠电流、GPIO 保持效果、蜂鸣器音量或无线链路质量。

## 本地复测

在本目录运行，使用 Zig 0.14.1 和 Node.js。命令适用于 PowerShell，已有 build 目录时可跳过第一行。

```powershell
New-Item -ItemType Directory -Path build -Force
zig cc -target wasm32-freestanding -x c++ -std=c++17 -fno-threadsafe-statics -fno-exceptions -fno-rtti -O2 -I. -Iwasm -nostdlib '-Wl,--no-entry' '-Wl,--export=simulate' test4.cpp -o build/v4.wasm
node check4.cjs
```

最后一行应为 `OK v4 independent`。若断言失败，运行器会报告代码行号、模拟时刻和未满足的条件。
