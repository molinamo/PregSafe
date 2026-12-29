#pragma once
#include "ImuData.h"

// status 必须是常量字符串。切换连接状态后立即清除之前的读数。
void imuStatus(const char *status);
void imuPublish(const ImuData &data);
