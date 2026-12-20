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
    if "bench-gimbal" not in folder:
        assert not any(s.endswith(("_pid_enable", "_ramp_test", "_speed_test", "_inertia_test",
                                   "_sine_test", "_step_test")) for s in syms)
    print(folder, "OK")
