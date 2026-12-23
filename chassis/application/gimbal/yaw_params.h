#pragma once
#ifndef GIMBAL_BENCH
#include "robot_def.h"
#endif

// 正式版参数驻留 Flash；台架保留原符号和 EP 可写性。
#if GIMBAL_BENCH
#define YAW_PARAM volatile
#else
#define YAW_PARAM const
#endif
