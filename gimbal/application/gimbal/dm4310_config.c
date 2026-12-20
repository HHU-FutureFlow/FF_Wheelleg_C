#include "dm4310_config.h"

// 量程保持 {12.5, 45, 54}（dmmotor.h 全局宏）不变：Pitch 增益是同事按这套标尺整定的，
// 改成 4310 出厂值 30/10 会破坏已调参数。PMAX 两套一致，零点/限位不受影响。
const DMMotorRange_s dm4310_range = {DM_P_MAX, DM_V_MAX, DM_T_MAX};
const uint8_t dm4310_calibrated = 1;
