"""Run after building all seven variants."""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[1]
variants = {
    "gimbal/build/bench-recovery": "RobotCMDTask",
    "chassis/build/bench-recovery": "ChassisActuatorsInit RecoveryTestUpdate RecoveryStep",
    "gimbal/build": "RobotCMDTask GimbalPitchInit StartPitchTask GimbalImuTxInit GimbalImuTxSend",
    "chassis/build": "ChassisInit ChassisActuatorsInit ChassisTask GimbalYawInit StartYawTask GroundMotion GimbalImuRxInit GimbalImuRxUpdate",
    "gimbal/build/bench-gimbal": "RobotCMDTask GimbalPitchInit StartPitchTask PitchTestUpdate PitchInertia PitchRamp GimbalImuTxInit GimbalImuTxSend",
    "chassis/build/bench-gimbal": "GimbalYawInit StartYawTask YawTestUpdate YawIdentify GimbalImuRxInit GimbalImuRxUpdate",
    "chassis/build/bench-debug": "ChassisActuatorsInit FrictionTestUpdate",
}
all_symbols = set(" ".join(variants.values()).split())
for folder, required in variants.items():
    elf = root / folder / "basic_framework.elf"
    syms = {line.split()[-1] for line in subprocess.check_output(
        ["arm-none-eabi-nm", "--defined-only", elf], text=True).splitlines() if line.strip()}
    if folder in ("chassis/build","gimbal/build"):
        axis = "yaw" if folder.startswith("chassis") else "pitch"
        table = subprocess.check_output(["arm-none-eabi-nm","--defined-only",elf],text=True)
        writable = {v[-1] for l in table.splitlines() if len(v:=l.split())==3 and v[1] in "BD"}
        for suffix in ("angle_kp","speed_kp","speed_ki","speed_kd","sign","zero_angle",
                       "torque_max","ff_friction","ff_velocity","ff_inertia"):
            assert axis+"_"+suffix not in writable, (folder,suffix)
    assert all_symbols & syms == set(required.split()), (folder, (all_symbols & syms) ^ set(required.split()))
    if folder == "chassis/build":
        assert {"RecoveryPath_Start", "RecoveryPath_Advance", "GroundJointCommands", "LQR_calc",
                "LQR_SelectInitialBand", "lqr_k_band", "ChassisPark_Update"} <= syms
        assert not {"RecoveryStep","RecoveryTestUpdate","rec_link"} & syms
    if "bench-recovery" in folder:
        assert not syms.intersection({"LQR_calc", "GimbalPitchControl", "GimbalYawControl", "rec_estop"})
        if folder.startswith("chassis"):
            assert set(("StartINSTASK INS_Task rec_target rec_actual rec_fault rec_state rec_link "
                        "rec_can_online rec_output_enabled rec_joint_status rec_joint_online "
                        "rec_cut_angle rec_path_phase rec_ground_gap rec_progress "
                        "ChassisCommandReceive chassis_dbg GasSpring_Command").split()) <= syms
        else:
            assert "RemoteControlInit" in syms
            assert not {"DMMotorInit", "MotorControlTask", "DMMotorTask"} & syms
    if "bench-gimbal" in folder:
        assert not syms.intersection({"PowerControlInit", "DJIMotorInit", "MotorControlTask", "ChassisInit"})
        axis = "pitch" if folder.startswith("gimbal") else "yaw"
        for suffix in ("wave_enable wave_type wave_loop wave_angle_amp wave_speed_amp wave_period "
                       "wave_duty wave_phase wave_offset wave_value wave_running actual_angle actual_torque actual_speed "
                       "ff_enable ff_accel_enable ff_inertia ff_velocity ff_friction reverse_torque brake_gain "
                       "zero_damping debug_ff pid_torque angle_i_max speed_i_max angle_d_tau speed_d_tau").split():
            assert axis+"_"+suffix in syms, (folder, suffix)
        assert axis+"_pid_enable" not in syms
        if axis == "pitch":
            assert "bench_enable" not in syms
            assert {"BenchOutputAllowed", "BenchVisionAllowed", "VisionTargetUpdate", "pitch_home_auto_enable", "pitch_home_state"} <= syms
        else:
            assert {"VisionBenchEnabled", "vision_yaw_rx"} <= syms
        assert axis+"_vision_enable" not in syms and axis+"_bench_run" not in syms
        if axis == "pitch":
            assert {"INS_Init", "INS_Task", "StartINSTASK"} <= syms
            assert "VisionSend" not in syms
            assert set(("PitchImuPublish PitchImuUpdate PitchAlignmentUpdate pitch_imu_online "
                        "pitch_imu_raw_deg pitch_imu_raw_speed pitch_feedback_angle_deg "
                        "pitch_feedback_speed_deg pitch_encoder_raw_rad "
                        "pitch_align_valid pitch_plot_sensor_err_deg").split()) <= syms
        else:
            assert set(("yaw_imu_angle yaw_imu_angle_deg yaw_imu_speed yaw_imu_speed_deg "
                        "pitch_imu_angle_deg gimbal_imu_online gimbal_imu_age_ms gimbal_imu_rx_count "
                        "gimbal_imu_lost_count gimbal_imu_seq").split()) <= syms
    if "bench-gimbal" not in folder:
        if folder == "gimbal/build":
            assert {"PitchImuUpdate","PitchImuPublish","PitchComp","VisionSend"} <= syms
            assert "PitchFeedforward" not in syms
        else:
            assert "PitchImuUpdate" not in syms
        if folder == "chassis/build":
            assert {"YawRateFFUpdate","YawComp","YawLesoUpdate","YawAngleFeedforward"} <= syms
        assert not {"pitch_bench_run","yaw_bench_run","bench_enable","sp_aim_request","PitchTestUpdate","YawTestUpdate",
                    "MouseBenchUpdate","MouseBenchPitchStep","MouseYawRxInit","MouseYawRxStep",
                    "YawHomeInit","YawHomeStep","ImuYawZeroRxInit","ImuYawZeroRxStep",
                    "MouseBenchPitchActive","MouseYawLinkActive","pitch_home_auto_enable",
                    "YawIdentify","PitchRamp","PitchInertia","PitchAlignmentUpdate","YawAlignmentUpdate"} & syms
        assert not {"yaw_angle_source", "yaw_speed_source", "pitch_angle_source", "pitch_speed_source"} & syms
        assert "WaveNext" not in syms and not any("_wave_enable" in s for s in syms)
        assert not any(s.endswith(("_pid_enable", "_ramp_test", "_speed_test", "_inertia_test",
                                   "_sine_test", "_step_test")) for s in syms)
    print(folder, "OK")
