#include "recovery_path.h"
#include <math.h>

volatile float rec_ground_gap = 0.005f;
volatile float rec_max_omega = 6.2f;
volatile float rec_max_vlen = 0.60f;

volatile RecoveryState rec_state;
volatile RecoveryFault rec_fault;
volatile float rec_progress, rec_ground_gap_l, rec_ground_gap_r;
volatile uint32_t rec_state_ms, rec_total_ms;

volatile float rec_cut_angle[2];
volatile uint8_t rec_path_phase[2];

RecoveryRef rec_target[2];

static RecoveryRef start[2];
static uint32_t entered, began;
static float gap, da, dl, release_angle;

static void Enter(RecoveryState state, uint32_t now)
{
    rec_state = state;
    entered = now;
    rec_state_ms = 0;
}

static void BeginPath(RecoveryState state, uint32_t now, const RecoveryLeg m[2])
{
    rec_progress = 0;
    for (unsigned i=0; i<2; ++i)
    {
        start[i] = rec_target[i] = (RecoveryRef){m[i].l,m[i].a};
        rec_path_phase[i] = 0;
        rec_cut_angle[i] = NAN;
    }
    Enter(state,now);
}

static float Toward(float x, float end, float step)
{
    return x < end ? fminf(x + step, end) : fmaxf(x - step, end);
}

// 两个方向都从各侧起始实测角出发，按同一进度插值。
static float Angle(unsigned i, float p)
{
    return start[i].a*(1-p) + (rec_state == PARK_RELEASE ? release_angle*p : 0);
}

// 共用自由段和贴地包络。停车终点按 380 mm 和预留间隙反算，
// 中途上拨时从实测位形切入，不先回到短腿或水平位。
static float Length(unsigned i, float p, uint8_t *phase)
{
    const float h = REC_HEIGHT, c = cosf(Angle(i,p));
    const float end = rec_state == PARK_RELEASE ? REC_LONG : h;
    float free_l = end + (start[i].l - end) * (1 - p);
    if (p == 1 && rec_state == PARK_RELEASE)
    {
        if (phase) *phase = 2;
        return end;
    }
    if (phase) *phase = 0;
    if (c <= 0 || free_l <= h) return free_l;
    float clearance = fminf(gap, fminf(0.06f * p, h * (1 - c)));
    // 初始几何偏差随轨迹推进消除，实测轮心低于理论地面也能从原位启动。
    float offset = fmaxf(0, start[i].l*cosf(start[i].a)-h);
    float bound = (h + offset*(1-p) - clearance) / c;
    float width = fminf(0.004f, fminf(free_l - h, bound - h));
    // 释放端自由线与包络相交，圆滑区随剩余行程缩至零，避免末拍长度跳变。
    if (rec_state == PARK_RELEASE) width = fminf(width,0.004f*(1-p));
    float d = fabsf(free_l - bound);
    if (phase) *phase = d < width ? 1 : free_l >= bound ? 2 : 0;
    float round = d < width ? (width-d)*(width-d)/(4*width) : 0;
    return fminf(free_l, bound) - round;
}

static void AdvancePath(void)
{
    float dp = 1 - rec_progress;
    for (unsigned i = 0; i < 2; ++i)
    {
        float span = fabsf(start[i].l - REC_HEIGHT), arc = fabsf(Angle(i,1)-start[i].a);
        if (arc > 0) dp = fminf(dp, da / arc);
        // 收腿保留原自由段步长。释放按当前局部斜率分速，起步可先摆角。
        if (rec_state == RETRACT && span > 0) dp = fminf(dp, dl / span);
    }
    // 贴地段按两侧当前曲线斜率分速，释放末段斜率增大，再按缩小后的步长复算一次。
    unsigned passes = rec_state == PARK_RELEASE ? 2u : 1u;
    for (unsigned k=0; k<passes; ++k)
        for (unsigned i=0; i<2; ++i)
        {
            float delta = fabsf(Length(i,rec_progress+dp,0)-rec_target[i].l);
            if (delta > dl) dp *= dl/delta;
        }
    float p = fminf(1, rec_progress+dp);
    RecoveryRef next[2];
    uint8_t phase[2];
    for (unsigned i=0; i<2; ++i)
    {
        next[i].l = Toward(rec_target[i].l, Length(i,p,&phase[i]), dl);
        next[i].a = Angle(i,p);
    }
    rec_progress = p;
    for (unsigned i=0; i<2; ++i)
    {
        rec_target[i] = next[i];
        rec_path_phase[i] = p == 1 ? 2 : phase[i];
        if (rec_path_phase[i] == 2 && isnan(rec_cut_angle[i])) rec_cut_angle[i] = next[i].a;
    }
}

// 正式版由底盘状态机决定何时起停；台架只在外层处理 SW0。
int RecoveryPath_Start(RecoveryState phase, uint32_t now, const RecoveryLeg m[2])
{
    gap = rec_ground_gap;
    da = rec_max_omega*REC_DT;
    dl = (phase == PARK_RELEASE ? REC_EXTEND_RATE : rec_max_vlen)*REC_DT;
    if (!isfinite(gap) || !isfinite(da) || !isfinite(dl) || da<=0 || dl<=0)
        return 0;
    if (phase == PARK_RELEASE)
    {
        release_angle = -acosf((REC_HEIGHT-gap)/REC_LONG);
        if (!isfinite(release_angle)) return 0;
    }
    else if (phase != RETRACT) return 0;
    BeginPath(phase,now,m);
    return 1;
}

int RecoveryPath_Advance(uint32_t now, const RecoveryLeg m[2])
{
    rec_state_ms = now-entered;
    if (rec_state == HOLD) return 1;
    AdvancePath();
    if (rec_state == PARK_RELEASE)
        return m[0].l >= REC_LONG-REC_RELEASE_TOL && m[1].l >= REC_LONG-REC_RELEASE_TOL;
    if (rec_progress == 1 && rec_target[0].l == REC_HEIGHT && rec_target[1].l == REC_HEIGHT)
        Enter(HOLD,now);
    return rec_state == HOLD;
}

void RecoveryFail(RecoveryFault reason)
{
    if (rec_state != FAULT || rec_fault == LINK_LOST_REC) rec_fault = reason;
    rec_state = FAULT;
}

int RecoveryStep(uint32_t now, uint8_t sw, RecoveryFault fault, const RecoveryLeg m[2])
{
    if (sw != REC_UP && sw != REC_DOWN) fault = LINK_LOST_REC;
    for (unsigned i=0; i<2; ++i)
    {
        const RecoveryLeg x = m[i];
        if (!fault && (!isfinite(x.l) || !isfinite(x.a) || !isfinite(x.v) ||
                       !isfinite(x.w) || x.l <= 0.05f || x.l >= 0.46f)) fault = BAD_POSE;
    }
    if (fault)
    {
        if (rec_state != WAIT_ARM) RecoveryFail(fault);
        else rec_fault = fault;
        return 0;
    }
    rec_ground_gap_l = REC_HEIGHT-m[0].l*cosf(m[0].a);
    rec_ground_gap_r = REC_HEIGHT-m[1].l*cosf(m[1].a);
    if (rec_state == WAIT_ARM || rec_state == FAULT)
    {
        if (rec_state == WAIT_ARM) rec_fault = OK_REC;
        if (sw == REC_UP) Enter(PARKED,now);
        return 0;
    }
    if (rec_state == PARKED)
    {
        if (sw != REC_DOWN) return 0;
        rec_fault = OK_REC;
        began = now;
        Enter(PLAN,now);
    }
    rec_total_ms = now-began;
    rec_state_ms = now-entered;
    if (rec_state == PLAN || ((rec_state == RETRACT || rec_state == HOLD) && sw == REC_UP))
    {
        if (!RecoveryPath_Start(rec_state == PLAN ? RETRACT : PARK_RELEASE,now,m))
        { RecoveryFail(BAD_PLAN); return 0; }
        return 1;
    }
    switch (rec_state)
    {
    case RETRACT:
    case HOLD:
        RecoveryPath_Advance(now,m);
        break;
    case PARK_RELEASE:
        if (RecoveryPath_Advance(now,m))
        {
            Enter(sw == REC_UP ? PARKED : WAIT_ARM,now);
            return 0;
        }
        break;
    default: RecoveryFail(BAD_PLAN); return 0;
    }
    return 1;
}
