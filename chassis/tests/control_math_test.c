/* 在仓库根目录运行 python tests/run_control_tests.py。 */
#include <assert.h>
#include <math.h>
#include "controller.h"
#include "user_lib.h"
#include "balance.h"
#include "VMC.h"
#include "chassis_step_align.h"
#include "motor_def.h"

float DWT_GetDeltaT(uint32_t *last)
{
    ++*last;
    return 0.001f;
}

static void TestFeedback(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.Kp = 1600, .Kd = 200, .MaxOut = 150};
    PIDInit(&pid, &config);
    assert(PIDCalculateWithRate(&pid, 0.25f, 0.25f, 0.25f, 0) == -50);
    assert(PIDCalculateWithRate(&pid, 0, 0, 0.25f, 0.25f) == 0);
    pid.DeadBand = 0.01f;
    assert(PIDCalculateWithRate(&pid, 0, 0.005f, 0.25f, 0) == -50);
    pid.MaxOut = 60;
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == 60);
    assert(PIDCalculateWithRate(&pid, 1, 0, 0, 0) == -60);

    pid = (PIDInstance){.Ki = 400, .dt = 0.001f, .IntegralLimit = 25, .MaxOut = 150};
    PIDSetIntegral(&pid, 24.9f);
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == 25);
    PIDSetIntegral(&pid, -24.9f);
    assert(PIDCalculateWithRate(&pid, 1, 0, 0, 0) == -25);
    pid.IntegralFrozen = 1;
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == -25);
    pid.Bias = 3;
    PIDReset(&pid);
    assert(pid.Bias == 0 && pid.Output == 0 && pid.Last_Err == 0);
    assert(!pid.IntegralFrozen && !pid.Iout && pid.dt == 0.001f && pid.Ki == 400);

    pid = (PIDInstance){.Kp = 6, .Ki = 3, .Kd = 0.6f, .MaxOut = FLT_MAX,
                        .IntegralLimit = 1.2f, .dt = 0.001f};
    for (int i = -100; i <= 100; ++i) {
        float error = i * 0.01f, speed = i * -0.13f;
        float integral = 0.3f + 3 * error * 0.001f;
        for (int sign = -1; sign <= 1; sign += 2) {
            PIDSetIntegral(&pid, 0.3f);
            float expected = sign * (6 * error + integral) - 0.6f * speed;
            float actual = sign * PIDCalculateWithRate(&pid, 0, error, sign * speed, 0);
            assert(fabsf(expected - actual) < 2e-6f);
        }
        PIDSetIntegral(&pid, 0.3f);
        pid.Bias = i * 0.003f;
        float expected = 6 * error + pid.Bias + integral + 0.6f * (2 - speed);
        assert(fabsf(PIDCalculateWithRate(&pid, 0, error, speed, 2) - expected) < 2e-6f);
        pid.Bias = 0;
    }
    PIDInit(&pid, &config);
    assert(PIDCalculate(&pid, 0, 1) == 150);
    assert(PIDCalculate(&pid, 0, 0) == 0);
}

static void TestGeometry(void)
{
    assert(WrapPi(PI) == -PI && WrapPi(-PI) == PI);
    assert(fabsf(WrapPi(PI2 + 0.25f) - 0.25f) < 1e-6f);
    assert(WrapAngleFrom(PI, -PI) == -PI);
    assert(!FloatIsFinite(LegForwardKinematics(0, 0, 0.21f, 0.25f).length));
    for (int i = 1; i < 300; ++i) {
        float beta = i * 0.01f;
        LegPose p = LegForwardKinematics(-beta / 2, beta, 0.21f, 0.25f);
        assert(fabsf(p.theta) < 1e-5f);
        float height = 0.21f * cosf(beta / 2) +
                       sqrtf(0.25f * 0.25f - powf(0.21f * sinf(beta / 2), 2));
        assert(fabsf(p.length - height) < 1e-6f);
        four_control_data u = {.r_Tleg = 1};
        r_leg_motor_torque tr;
        r_leg_Resolve leg = {.r_beta = beta};
        VMC_Calc(&u, &tr, &leg);
        float deriv = tr.r_Tb;
        assert(deriv < 0 && FloatIsFinite(deriv));
    }
}

/* 用射线投射造一帧 8x8 ToF：台阶为 n·p = c 的半平面，法线方向 yaw，
 * 高度 step_h，step_h = 0 表示平地。 */
static void CastStepFrame(StepAlignFrame_s *f, const StepAlignMount_s *m,
                          float step_x, float step_h, float yaw)
{
    *f = (StepAlignFrame_s){0};
    const float half_w = 0.5f * m->hfov_rad;
    const float half_h = 0.5f * m->vfov_rad;
    const float cell_w = m->hfov_rad / STEP_ALIGN_COLS;
    const float cell_h = m->vfov_rad / STEP_ALIGN_ROWS;
    const float ca = cosf(m->pitch_rad), sa = sinf(m->pitch_rad);
    const float nx = cosf(yaw), ny = sinf(yaw);
    const float c = step_x * nx;
    const float ox = m->offset_x_m, oz = m->height_m;

    for (int r = 0; r < STEP_ALIGN_ROWS; ++r) {
        const float phi = half_h - (r + 0.5f) * cell_h;
        for (int col = 0; col < STEP_ALIGN_COLS; ++col) {
            const int idx = r * STEP_ALIGN_COLS + col;
            const float theta = half_w - (col + 0.5f) * cell_w;
            const float cp = cosf(phi);
            const float ux = cp * cosf(theta), uy = cp * sinf(theta), uz = sinf(phi);
            const float dx = ux * ca + uz * sa;
            const float dy = uy;
            const float dz = -ux * sa + uz * ca;
            float best = 1e9f;

            if (dz < -1e-6f) {
                const float d = -oz / dz;
                if (d > 0.0f && d < best && nx * (ox + d * dx) + ny * (d * dy) < c)
                    best = d;
            }
            if (step_h > 0.0f) {
                const float den = nx * dx + ny * dy;
                if (fabsf(den) > 1e-6f) {
                    const float d = (c - nx * ox) / den;
                    if (d > 0.0f && d < best) {
                        const float z = oz + d * dz;
                        if (z >= 0.0f && z <= step_h)
                            best = d;
                    }
                }
                if (dz < -1e-6f) {
                    const float d = (oz - step_h) / dz;
                    if (d > 0.0f && d < best && nx * (ox + d * dx) + ny * (d * dy) >= c)
                        best = d;
                }
            }
            if (best < 3.0f) {
                f->dist_mm[idx] = (uint16_t)(best * 1000.0f + 0.5f);
                f->valid[idx] = 1;
            } else {
                f->dist_mm[idx] = 0;
                f->valid[idx] = 0;
            }
        }
    }
}

static void TestStepAlign(void)
{
    StepAlignMount_s mount;
    StepAlign_DefaultMount(&mount);
    StepAlignFrame_s f;
    StepAlignDetect_s out;

    CastStepFrame(&f, &mount, 0.0f, 0.0f, 0.0f);
    assert(StepAlign_Detect(&f, &mount, &out) == 0 && out.found == 0);

    CastStepFrame(&f, &mount, 0.5f, 0.20f, 0.0f);
    assert(StepAlign_Detect(&f, &mount, &out) == 1 && out.found == 1);
    assert(fabsf(out.dist_m - 0.5f) < 0.03f);
    assert(fabsf(out.yaw_err_rad) < 0.05f);
    assert(out.height_m > 0.15f);
    assert(out.yaw_valid == 1);

    CastStepFrame(&f, &mount, 0.5f, 0.20f, 0.20f);
    assert(StepAlign_Detect(&f, &mount, &out) == 1);
    assert(out.yaw_err_rad > 0.10f);
    assert(out.yaw_valid == 1);

    CastStepFrame(&f, &mount, 0.5f, 0.20f, -0.20f);
    assert(StepAlign_Detect(&f, &mount, &out) == 1);
    assert(out.yaw_err_rad < -0.10f);
    assert(out.yaw_valid == 1);
}

typedef struct
{
    StepAlignFrame_s frame;
    StepAlignDetect_s detect;
} AlignSim_s;

static void AlignSimStep(AlignSim_s *sim, StepAlignContext_s *ctx,
                         const StepAlignMount_s *m, float step_yaw, float step_h,
                         uint32_t now_ms, uint8_t feed,
                         uint8_t enable, uint8_t allow,
                         StepAlignOutput_s *out)
{
    if (feed)
    {
        CastStepFrame(&sim->frame, m, 0.5f, step_h, step_yaw);
        sim->frame.tick_ms = now_ms;
        StepAlign_Detect(&sim->frame, m, &sim->detect);
    }
    StepAlign_Update(ctx, &sim->detect, enable, allow, now_ms, out);
}

static void TestStepAlignStateMachine(void)
{
    StepAlignMount_s m;
    StepAlign_DefaultMount(&m);
    StepAlignContext_s ctx;
    StepAlign_Init(&ctx);
    StepAlignOutput_s out;
    AlignSim_s sim = {0};
    uint32_t t = 1u;

    /* 平地：没有台阶，一直 IDLE */
    for (; t <= 400u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.0f, 0.0f, t, (t % 80u) == 1u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_IDLE && out.active == 0u && out.aligned == 0u);

    /* 台阶偏左 0.2 rad：进入 TURN，输出正向修正 */
    for (; t <= 1600u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.2f, 0.20f, t, (t % 80u) == 1u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_TURN);
    assert(out.active == 1u && out.yaw_corr_rad > 0.05f);

    /* 车头转正：LOCK -> DONE */
    for (; t <= 3400u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.0f, 0.20f, t, (t % 80u) == 1u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_DONE);
    assert(out.aligned == 1u);
    assert(fabsf(out.yaw_corr_rad) < 0.03f);

    /* 再次偏斜：回到 TURN */
    for (; t <= 3900u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.2f, 0.20f, t, (t % 80u) == 1u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_TURN && out.active == 1u);

    /* 关闭总开关：立即释放 */
    AlignSimStep(&sim, &ctx, &m, 0.2f, 0.20f, t, 0u, 0u, 1u, &out);
    assert(out.state == STEP_ALIGN_IDLE && out.active == 0u);

    /* 数据丢失：停止新帧 300ms 后释放 */
    StepAlign_Init(&ctx);
    sim = (AlignSim_s){0};
    t = 1u;
    for (; t <= 300u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.2f, 0.20f, t, (t % 80u) == 1u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_TURN);
    for (; t <= 700u; ++t)
        AlignSimStep(&sim, &ctx, &m, 0.2f, 0.20f, t, 0u, 1u, 1u, &out);
    assert(out.state == STEP_ALIGN_IDLE && out.active == 0u);

    /* 一直对不正：超时后释放 */
    StepAlign_Init(&ctx);
    sim = (AlignSim_s){0};
    t = 1u;
    uint8_t was_turn = 0u, aborted = 0u;
    for (; t <= 3600u; ++t)
    {
        AlignSimStep(&sim, &ctx, &m, 0.3f, 0.20f, t, (t % 80u) == 1u, 1u, 1u, &out);
        if (out.state == STEP_ALIGN_TURN)
            was_turn = 1u;
        if (was_turn && out.state == STEP_ALIGN_IDLE)
        {
            aborted = 1u;
            break;
        }
    }
    assert(aborted == 1u);
}

int main(void)
{
    TestFeedback();
    TestGeometry();
    TestStepAlign();
    TestStepAlignStateMachine();
    assert(!FloatIsFinite(NAN) && !FloatIsFinite(INFINITY) && FloatIsFinite(-1.0f));
    assert(LowPassStep(2, 4, 0.25f) == 2.5f);
    for (unsigned bits = 12; bits <= 16; bits += 4) {
        unsigned full = (1u << bits) - 1;
        assert(MotorFloatToUint(0, -10, 10, bits) == full / 2);
        assert(MotorUintToFloat(full, -10, 10, bits) == 10);
        assert(MotorUintToFloat(0, -10, 10, bits) == -10);
    }
    return 0;
}
