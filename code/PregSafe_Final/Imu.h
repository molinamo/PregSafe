#pragma once

// 接收任务与有线主循环分开。串口仅由主循环写入，保持每行数据完整。
void imuBegin();
void imuReport();
