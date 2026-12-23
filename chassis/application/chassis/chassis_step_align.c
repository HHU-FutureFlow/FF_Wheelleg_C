#include "chassis_step_align.h"
#include <math.h>

/* 台阶判定阈值（第一版，上车后按实测调整，UNTESTED） */
#define STEP_ALIGN_Z_STEP_MIN  0.04f /* m，高于地面 4cm 才算台阶点 */
#define STEP_ALIGN_Z_STEP_MAX  0.45f /* m，太高的是墙/其它物体 */
#define STEP_ALIGN_DIST_MIN    0.15f /* m，太近是无效值 */
#define STEP_ALIGN_DIST_MAX    1.00f /* m，太远不可信 */
#define STEP_ALIGN_MIN_STEP    8u    /* 至少 8 个台阶点 */

void StepAlign_DefaultMount(StepAlignMount_s *mount)
{
    if (!mount)
        return;
    mount->offset_x_m = 0.24f;
    mount->height_m = 0.25f;
    mount->pitch_rad = 0.2618f; /* 15 deg */
    mount->hfov_rad = 0.7854f;  /* 45 deg */
    mount->vfov_rad = 0.7854f;  /* 45 deg */
}

uint8_t StepAlign_Detect(const StepAlignFrame_s *frame,
                         const StepAlignMount_s *mount,
                         StepAlignDetect_s *out)
{
    if (!frame || !mount || !out)
        return 0;
    *out = (StepAlignDetect_s){0};
    out->stamp_ms = frame->tick_ms;

    const float half_w = 0.5f * mount->hfov_rad;
    const float half_h = 0.5f * mount->vfov_rad;
    const float cell_w = mount->hfov_rad / STEP_ALIGN_COLS;
    const float cell_h = mount->vfov_rad / STEP_ALIGN_ROWS;
    const float ca = cosf(mount->pitch_rad);
    const float sa = sinf(mount->pitch_rad);

    /* 每列最靠前的台阶点，作为台阶前缘点 */
    float edge_x[STEP_ALIGN_COLS];
    float edge_y[STEP_ALIGN_COLS];
    uint8_t edge_ok[STEP_ALIGN_COLS];
    for (int c = 0; c < STEP_ALIGN_COLS; ++c)
    {
        edge_x[c] = 0.0f;
        edge_y[c] = 0.0f;
        edge_ok[c] = 0;
    }

    uint8_t step_cnt = 0;
    float height_max = 0.0f;

    for (int r = 0; r < STEP_ALIGN_ROWS; ++r)
    {
        const float phi = half_h - ((float)r + 0.5f) * cell_h; /* 上正下负 */
        for (int c = 0; c < STEP_ALIGN_COLS; ++c)
        {
            const int idx = r * STEP_ALIGN_COLS + c;
            if (!frame->valid[idx])
                continue;

            const float d = (float)frame->dist_mm[idx] * 0.001f;
            if (d < STEP_ALIGN_DIST_MIN || d > STEP_ALIGN_DIST_MAX)
                continue;

            const float theta = half_w - ((float)c + 0.5f) * cell_w; /* 左正右负 */
            const float cp = cosf(phi);
            const float ux = cp * cosf(theta);
            const float uy = cp * sinf(theta); /* y 向左为正 */
            const float uz = sinf(phi);

            /* 先绕 y 轴向下俯仰，再加安装位置 */
            const float px = mount->offset_x_m + d * (ux * ca + uz * sa);
            const float py = d * uy;
            const float pz = mount->height_m + d * (-ux * sa + uz * ca);

            if (pz > STEP_ALIGN_Z_STEP_MIN && pz < STEP_ALIGN_Z_STEP_MAX)
            {
                ++step_cnt;
                if (pz > height_max)
                    height_max = pz; /* 立面最高点即台阶上沿 */
                if (!edge_ok[c] || px < edge_x[c])
                {
                    edge_ok[c] = 1;
                    edge_x[c] = px;
                    edge_y[c] = py;
                }
            }
        }
    }

    out->step_cnt = step_cnt;
    if (step_cnt < STEP_ALIGN_MIN_STEP)
        return 0;

    /* 距离：取中间 4 列（第 3~6 列）前缘点的均值 */
    float mid_sum = 0.0f;
    uint8_t mid_n = 0;
    for (int c = 2; c < 6; ++c)
    {
        if (edge_ok[c])
        {
            mid_sum += edge_x[c];
            ++mid_n;
        }
    }
    if (mid_n == 0)
        return 0;
    out->dist_m = mid_sum / (float)mid_n;
    out->height_m = height_max;

    /* yaw：左 4 列与右 4 列的前缘平均位置。
     * 台阶在左侧更近 (lx < rx) -> yaw_err > 0 -> 应向左转。 */
    float lx = 0.0f, ly = 0.0f, rx = 0.0f, ry = 0.0f;
    uint8_t ln = 0, rn = 0;
    for (int c = 0; c < 4; ++c)
    {
        if (edge_ok[c])
        {
            lx += edge_x[c];
            ly += edge_y[c];
            ++ln;
        }
    }
    for (int c = 4; c < 8; ++c)
    {
        if (edge_ok[c])
        {
            rx += edge_x[c];
            ry += edge_y[c];
            ++rn;
        }
    }
    if (ln > 0 && rn > 0)
    {
        lx /= (float)ln;
        ly /= (float)ln;
        rx /= (float)rn;
        ry /= (float)rn;
        const float baseline = ly - ry; /* 左正右负，正常应 > 0 */
        if (baseline > 0.02f)
        {
            out->yaw_err_rad = atan2f(rx - lx, baseline);
            out->yaw_valid = 1;
        }
    }

    out->found = 1;
    return 1;
}

/* ===== 对齐状态机参数（第一版，UNTESTED） ===== */
#define STEP_ALIGN_ALIGN_TOL_RAD 0.0261799f /* 1.5 deg，进入带内 */
#define STEP_ALIGN_EXIT_TOL_RAD  0.0523599f /* 3.0 deg，超过就退回 TURN */
#define STEP_ALIGN_DEADBAND_RAD  0.0087266f /* 0.5 deg，输出死区 */
#define STEP_ALIGN_FILTER_ALPHA  0.5f       /* 每个新 ToF 帧的一阶低通系数 */
#define STEP_ALIGN_CORR_RATE     0.0006f    /* rad/ms = 0.6 rad/s，修正量变化率限制 */
#define STEP_ALIGN_STABLE_MS     150u       /* 进入带内连续保持多久才 DONE */
#define STEP_ALIGN_TIMEOUT_MS    3000u      /* 一次对齐最长耗时 */
#define STEP_ALIGN_LOST_MS       200u       /* 多久没有新帧算数据丢失 */

void StepAlign_Init(StepAlignContext_s *ctx)
{
    if (!ctx)
        return;
    *ctx = (StepAlignContext_s){0};
}

/* 释放控制。保留最近帧时间戳，避免同一帧被反复当作新样本。 */
static void StepAlign_Release(StepAlignContext_s *ctx)
{
    const uint32_t last_update = ctx->last_update_ms;
    const uint32_t last_stamp = ctx->last_stamp_ms;
    *ctx = (StepAlignContext_s){0};
    ctx->last_update_ms = last_update;
    ctx->last_stamp_ms = last_stamp;
}

uint8_t StepAlign_Update(StepAlignContext_s *ctx,
                         const StepAlignDetect_s *detect,
                         uint8_t enable,
                         uint8_t allow,
                         uint32_t now_ms,
                         StepAlignOutput_s *out)
{
    if (!ctx || !out)
        return 0;
    *out = (StepAlignOutput_s){0};

    uint32_t dt_ms = 0u;
    if (ctx->last_update_ms != 0u && now_ms > ctx->last_update_ms)
        dt_ms = now_ms - ctx->last_update_ms;
    if (dt_ms > 100u)
        dt_ms = 100u;
    ctx->last_update_ms = now_ms;

    if (!enable || !allow)
    {
        StepAlign_Release(ctx);
        out->state = STEP_ALIGN_IDLE;
        return 0;
    }

    /* 只在新来的有效检测帧上更新滤波器 */
    if (detect && detect->found && detect->yaw_valid && detect->stamp_ms != 0u &&
        detect->stamp_ms != ctx->last_stamp_ms &&
        now_ms >= detect->stamp_ms &&
        (now_ms - detect->stamp_ms) <= STEP_ALIGN_LOST_MS)
    {
        ctx->last_stamp_ms = detect->stamp_ms;
        ctx->last_frame_ms = now_ms;
        ctx->have_frame = 1u;
        if (!ctx->filter_init)
        {
            ctx->yaw_filt_rad = detect->yaw_err_rad;
            ctx->filter_init = 1u;
        }
        else
        {
            ctx->yaw_filt_rad += STEP_ALIGN_FILTER_ALPHA *
                                 (detect->yaw_err_rad - ctx->yaw_filt_rad);
        }
        ctx->dist_m = detect->dist_m;
        ctx->height_m = detect->height_m;
    }

    /* 数据丢失：释放控制 */
    if (!ctx->have_frame || (now_ms - ctx->last_frame_ms) > STEP_ALIGN_LOST_MS)
    {
        StepAlign_Release(ctx);
        out->state = STEP_ALIGN_IDLE;
        return 0;
    }

    const float err = ctx->yaw_filt_rad;

    switch (ctx->state)
    {
    case STEP_ALIGN_IDLE:
        ctx->state = STEP_ALIGN_TURN;
        ctx->state_since_ms = now_ms;
        ctx->attempt_since_ms = now_ms;
        break;

    case STEP_ALIGN_TURN:
        if (fabsf(err) <= STEP_ALIGN_ALIGN_TOL_RAD)
        {
            ctx->state = STEP_ALIGN_LOCK;
            ctx->state_since_ms = now_ms;
        }
        else if (now_ms - ctx->attempt_since_ms > STEP_ALIGN_TIMEOUT_MS)
        {
            StepAlign_Release(ctx);
            out->state = STEP_ALIGN_IDLE;
            return 0;
        }
        break;

    case STEP_ALIGN_LOCK:
        if (fabsf(err) > STEP_ALIGN_EXIT_TOL_RAD)
        {
            ctx->state = STEP_ALIGN_TURN;
            ctx->state_since_ms = now_ms;
        }
        else if (fabsf(err) > STEP_ALIGN_ALIGN_TOL_RAD)
        {
            ctx->state_since_ms = now_ms; /* 未进带，重新计时 */
        }
        else if (now_ms - ctx->state_since_ms >= STEP_ALIGN_STABLE_MS)
        {
            ctx->state = STEP_ALIGN_DONE;
            ctx->state_since_ms = now_ms;
        }
        else if (now_ms - ctx->attempt_since_ms > STEP_ALIGN_TIMEOUT_MS)
        {
            StepAlign_Release(ctx);
            out->state = STEP_ALIGN_IDLE;
            return 0;
        }
        break;

    case STEP_ALIGN_DONE:
    default:
        if (fabsf(err) > STEP_ALIGN_EXIT_TOL_RAD)
        {
            ctx->state = STEP_ALIGN_TURN;
            ctx->state_since_ms = now_ms;
            ctx->attempt_since_ms = now_ms;
        }
        break;
    }

    /* 输出航向修正量：死区 + 变化率限制 */
    float target = err;
    if (fabsf(target) < STEP_ALIGN_DEADBAND_RAD)
        target = 0.0f;
    const float max_step = STEP_ALIGN_CORR_RATE * (float)dt_ms;
    float delta = target - ctx->yaw_corr_rad;
    if (delta > max_step)
        delta = max_step;
    else if (delta < -max_step)
        delta = -max_step;
    ctx->yaw_corr_rad += delta;

    out->state = ctx->state;
    out->active = 1u;
    out->aligned = (ctx->state == STEP_ALIGN_DONE) ? 1u : 0u;
    out->yaw_corr_rad = ctx->yaw_corr_rad;
    out->yaw_err_rad = err;
    out->dist_m = ctx->dist_m;
    out->height_m = ctx->height_m;
    return 1;
}
