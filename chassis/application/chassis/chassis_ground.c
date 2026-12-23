#include "chassis_ground.h"
#include "chassis.h"
#include "chassis_friction.h"
#include "chassis_gas_spring.h"
#include "chassis_recovery.h"
#include "controller.h"
#include "VMC.h"
#include "user_lib.h"
#include <float.h>
#include <math.h>

RecoveryLeg rec_actual[2];

int GroundJointCommands(const RecoveryRef old[2], int reanchor, float command[4])
{
    float force[2], torque[2], speed[4]={0};
    static PIDInstance axial[2], swing[2];
    for (unsigned i=0; i<2; ++i)
    {
        RecoveryLeg m = rec_actual[i];
        RecoveryRef r = rec_target[i];
        LegFrictionPlan_s plan = {0};
        if (!reanchor)
        {
            plan.length_step = r.l-old[i].l;
            plan.theta_speed = (r.a-old[i].a)/REC_DT;
        }
        JointReferenceSpeed(plan,r.l,i?R_LEG_A:L_LEG_A,i?R_LEG_B:L_LEG_B,i?1:-1,&speed[i?0:2]);
        axial[i].Kp=leg_kp_pos;
        axial[i].Kd=leg_kv_vel;
        axial[i].MaxOut=FLT_MAX; // 仅在 VMC 与补偿合成后限制电机力矩
        swing[i].Kp=rec_pd_kp;
        swing[i].Kd=rec_pd_kd;
        swing[i].MaxOut=FLT_MAX;
        float feedback = PIDCalculateWithRate(&axial[i],m.l,r.l,m.v,0);
        torque[i] = PIDCalculateWithRate(&swing[i],m.a,r.a,m.w,0);
        if (!gas_dbg[i].valid) return 0;
        force[i] = GasSpring_Command(i,feedback,gas_model_enable);
    }
    four_control_data effort={.l_Tleg=force[0],.r_Tleg=force[1],.l_Tp=torque[0],.r_Tp=torque[1]};
    four_control_datas = effort;
    l_leg_motor_torque left;
    r_leg_motor_torque right;
    l_VMC_Calc(&effort,&left,&l_leg);
    VMC_Calc(&effort,&right,&r_leg);
    float base[4]={right.r_Tf,right.r_Tb,left.l_Tf,left.l_Tb};
    for (unsigned j=0; j<4; ++j)
    {
        if (!isfinite(speed[j]) || !isfinite(base[j])) return 0;
        chassis_dbg.joint_ref_speed[j]=speed[j];
        command[j]=MotorTorqueWithFriction(base[j],speed[j],joint_friction_nm[j],
            FRICTION_TANH_W0,REC_TORQUE_LIMIT,0,&chassis_dbg.joint_T_base[j],&chassis_dbg.fric_ff[j]);
        if (!isfinite(command[j])) return 0;
    }
    return 1;
}

int GroundMotion(RecoveryState phase, int start, uint32_t now, float vl, float vr, float command[4])
{
    const ten_balance_observation *o = &ten_balance_observe;
    RecoveryLeg measured[2] = {
        {o->l_leg_length,o->l_theta,vl,o->l_dtheta},
        {o->r_leg_length,o->r_theta,vr,o->r_dtheta}
    };
    RecoveryRef old[2] = {rec_target[0],rec_target[1]};
    for (unsigned i=0; i<2; ++i)
    {
        RecoveryLeg x = measured[i];
        if (!isfinite(x.a) || !isfinite(x.w) || !isfinite(x.v) || !isfinite(x.l) ||
            x.l <= 0.05f || x.l >= 0.46f) return -1;
        x.a = start ? WrapAngleFrom(x.a,-4.71238898f)
                    : rec_actual[i].a + WrapPi(x.a-rec_actual[i].a);
        rec_actual[i] = x;
    }
    rec_ground_gap_l = REC_HEIGHT-rec_actual[0].l*cosf(rec_actual[0].a);
    rec_ground_gap_r = REC_HEIGHT-rec_actual[1].l*cosf(rec_actual[1].a);
    if (start)
    {
        if (!RecoveryPath_Start(phase,now,rec_actual)) return -1;
    }
    else if (RecoveryPath_Advance(now,rec_actual) && phase == PARK_RELEASE) return 0;
    ten_targets.l_leg_length_target = rec_target[0].l;
    ten_targets.r_leg_length_target = rec_target[1].l;
    ten_targets.l_theta_target = rec_target[0].a;
    ten_targets.r_theta_target = rec_target[1].a;
    return GroundJointCommands(old,start,command) ? 1 : -1;
}
