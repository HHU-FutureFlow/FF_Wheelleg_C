"""Run after building all five variants."""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[1]
variants = {
    "gimbal/build": "RobotCMDTask GimbalPitchInit StartPitchTask",
    "chassis/build": "ChassisInit ChassisActuatorsInit ChassisTask GimbalYawInit StartYawTask",
    "gimbal/build/bench-gimbal": "RobotCMDTask GimbalPitchInit StartPitchTask PitchTestUpdate PitchInertia PitchRamp",
    "chassis/build/bench-gimbal": "GimbalYawInit StartYawTask YawTestUpdate YawIdentify",
    "chassis/build/bench-debug": "ChassisActuatorsInit FrictionTestUpdate",
}
all_symbols = set(" ".join(variants.values()).split())
for folder, required in variants.items():
    elf = root / folder / "basic_framework.elf"
    syms = {line.split()[-1] for line in subprocess.check_output(
        ["arm-none-eabi-nm", "--defined-only", elf], text=True).splitlines() if line.strip()}
    assert all_symbols & syms == set(required.split()), (folder, (all_symbols & syms) ^ set(required.split()))
    if "bench-gimbal" in folder:
        assert not syms.intersection({"PowerControlInit", "DJIMotorInit", "MotorControlTask", "ChassisInit"})
        axis = "pitch" if folder.startswith("gimbal") else "yaw"
        for suffix in ("wave_enable wave_type wave_loop wave_angle_amp wave_speed_amp wave_period "
                       "wave_duty wave_phase wave_offset wave_value wave_running actual_angle actual_torque actual_speed "
                       "ff_enable ff_accel_enable ff_inertia ff_velocity ff_friction reverse_torque brake_gain "
                       "zero_damping debug_ff pid_torque angle_i_max speed_i_max angle_d_tau speed_d_tau").split():
            assert axis+"_"+suffix in syms, (folder, suffix)
        assert axis+"_pid_enable" not in syms
    if "bench-gimbal" not in folder:
        assert "WaveNext" not in syms and not any("_wave_enable" in s for s in syms)
        assert not any(s.endswith(("_pid_enable", "_ramp_test", "_speed_test", "_inertia_test",
                                   "_sine_test", "_step_test")) for s in syms)
    print(folder, "OK")
