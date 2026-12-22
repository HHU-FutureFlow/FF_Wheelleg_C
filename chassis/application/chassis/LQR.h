#ifndef _LQR_H
#define _LQR_H

#include <stdint.h>
#include "balance.h"

typedef struct
{
    float position_deadband;
    float wheel_theta_scale;
    float hip_pitch_scale;
} LQR_FeedbackOptions_s;

extern volatile uint8_t lqr_k_band; /* K 与 LESO 同步，0..7 对应 100..400 mm */
void LQR_SelectInitialBand(float length); /* 仅普通收腿转 S4 时按实测平均腿长选最近档 */
float LQR_PositionError(float error, float deadband);

/* 两个掩码位序为左、右。受阻侧切轮，只有 step_leg_mask 侧读动作参考，
 * 支撑侧仍使用普通平衡参考，普通空侧保持世界系竖直。 */
void LQR_calc(const ten_balance_observation *observe, const ten_balance_target *balance_targets,
              const ten_balance_target *step_targets, uint8_t wheel_block_mask,
              uint8_t step_leg_mask, const LQR_FeedbackOptions_s *options,
              four_control_data *control_datas);

#endif
