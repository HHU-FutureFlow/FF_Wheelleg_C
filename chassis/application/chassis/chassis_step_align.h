#ifndef CHASSIS_STEP_ALIGN_H
#define CHASSIS_STEP_ALIGN_H

#include <stdint.h>

/* ===== 8x8 多区 ToF 一帧 =====
 * 行 0~7 = 第 1~8 行（上到下），列 0~7 = 第 1~8 列（左到右），
 * idx = row * 8 + col。dist_mm 为格子的测量距离 (mm)。 */
#define STEP_ALIGN_ROWS 8
#define STEP_ALIGN_COLS 8
#define STEP_ALIGN_ZONES (STEP_ALIGN_ROWS * STEP_ALIGN_COLS)

typedef struct
{
    uint16_t dist_mm[STEP_ALIGN_ZONES];
    uint8_t valid[STEP_ALIGN_ZONES]; /* 1 = 本格数据可信 */
    uint32_t tick_ms;                /* 采样时刻，0 = 无效帧 */
} StepAlignFrame_s;

/* 传感器安装参数。车体系：x 向前、y 向左、z 向上。 */
typedef struct
{
    float offset_x_m; /* 传感器在车体中心前方 m */
    float height_m;   /* 传感器离地高度 m */
    float pitch_rad;  /* 中心轴向下俯仰角 rad */
    float hfov_rad;   /* 水平视场角 rad */
    float vfov_rad;   /* 垂直视场角 rad */
} StepAlignMount_s;

/* 单帧几何解算结果。 */
typedef struct
{
    uint8_t found;       /* 1 = 识别到台阶 */
    uint8_t yaw_valid;   /* 1 = 左右两侧都有前缘点，yaw_err_rad 可用 */
    uint8_t step_cnt;    /* 台阶点数 */
    uint32_t stamp_ms;   /* 采样时刻，来自 frame->tick_ms，0 = 无效帧 */
    float dist_m;        /* 车体中心到台阶前缘的水平距离 m */
    float height_m;      /* 台阶高度 m */
    float yaw_err_rad;   /* 车头偏角 rad，左正右负：正 = 应向左转 */
    float lateral_err_m; /* 横向偏移 m，左正右负（第一版不做） */
} StepAlignDetect_s;

/* ===== 对齐状态机 =====
 * IDLE -> TURN（转正）-> LOCK（带内确认）-> DONE（对正完成）
 * 任一状态数据丢失/超时/失能 -> IDLE。 */
typedef enum
{
    STEP_ALIGN_IDLE = 0,
    STEP_ALIGN_TURN,
    STEP_ALIGN_LOCK,
    STEP_ALIGN_DONE
} StepAlignState_e;

typedef struct
{
    uint8_t state;
    uint8_t filter_init;
    uint8_t have_frame;
    uint32_t last_stamp_ms;     /* 上次采纳的检测帧采样时刻 */
    uint32_t last_frame_ms;     /* 上次采纳的检测帧到达本机的时刻 */
    uint32_t last_update_ms;    /* 上次 StepAlign_Update 的 now_ms */
    uint32_t attempt_since_ms;  /* 本次对齐开始时刻，用于超时 */
    uint32_t state_since_ms;    /* 当前状态进入时刻 */
    float yaw_filt_rad;         /* 滤波后的 yaw 误差 */
    float yaw_corr_rad;         /* 限速后的输出修正量 */
    float dist_m;
    float height_m;
} StepAlignContext_s;

typedef struct
{
    uint8_t state;
    uint8_t active;      /* 1 = 本拍接管 yaw 目标：yaw_target = yaw + yaw_corr_rad */
    uint8_t aligned;     /* 1 = 已对正，可继续上台阶 */
    float yaw_corr_rad;  /* 加到当前航向的修正量 rad，左正右负 */
    float yaw_err_rad;   /* 滤波后的偏角 rad */
    float dist_m;
    float height_m;
} StepAlignOutput_s;

/* ===== 对外接口 ===== */

/* 默认安装参数：前方 0.24 m、离地 0.25 m、下俯 15°、视场 45°。
 * 实际安装后务必按实测重填，尤其是离地高度。 */
void StepAlign_DefaultMount(StepAlignMount_s *mount);

/* 一帧 8x8 距离 -> 台阶检测 + 偏角。返回 1 = 找到台阶。 */
uint8_t StepAlign_Detect(const StepAlignFrame_s *frame,
                         const StepAlignMount_s *mount,
                         StepAlignDetect_s *out);

/* 清零状态机上下文。 */
void StepAlign_Init(StepAlignContext_s *ctx);

/* 底盘 1 kHz 调用。detect 传最近一次 StepAlign_Detect 的结果（可重复传）。
 * enable 是用户总开关，allow 是车辆当前允许对齐（驱动模式/平衡正常/非跳跃）。
 * 返回 1 = 本拍接管 yaw 目标。 */
uint8_t StepAlign_Update(StepAlignContext_s *ctx,
                         const StepAlignDetect_s *detect,
                         uint8_t enable,
                         uint8_t allow,
                         uint32_t now_ms,
                         StepAlignOutput_s *out);

#endif // CHASSIS_STEP_ALIGN_H
