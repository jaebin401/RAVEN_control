"""Same application assembly, simulation parser and a real PTY, never SocketCAN."""
import math
import os
import pathlib
import shutil
import time
import p1_cli_test as harness

original_require=harness.require
def concise_require(condition,message):
    if not condition and len(message)>6000:
        message=message[:300]+" ... "+message[-5500:]
    original_require(condition,message)
harness.require=concise_require
root = harness.CASE_ROOT
pose = root / "fake-pose.txt"
pose.write_text("0 0 0\n")
os.environ["RAVEN_P34_POSE"] = str(pose)
names = ("shoulder_Joint", "upperArm_Joint", "foreArm_Joint")
motor = root / "p34-motors.fixture"
motor.write_text("""runtime:
  control_period_ms: 20
  feedback_timeout_ms: 250
  position_request_period_ms: 100
position_control: {enabled: true}
gravity_compensation:
  urdf_path: """ + '"' + os.environ["RAVEN_P34_URDF"] + '"\n' + """  enabled: true
  dry_run: false
  scale: 1.0
  ramp_duration_ms: 3000
  max_joint_torque_nm: {shoulder_Joint: 0.2, upperArm_Joint: 2.2, foreArm_Joint: 0.2}
joints:
""" + "".join(f"""  {name}:
    motor_id: {i+1}
    calibration: {{position_sign: 1, joint_zero_at_motor_rad: 0.0, joint_to_motor_ratio: 1.0}}
    position_control: {{kp: {kp}, kd: {kd}, max_slew_rate_rad_s: 0.35}}
""" for i, (name, kp, kd) in enumerate(zip(names, (40,60,30), (3,3,2.5)))))
limits = root / "p34-limits.fixture"
limits.write_text("joints:\n" + "".join(f"""  {name}:
    confirmed: true
    hard_min_rad: {lo}
    hard_max_rad: {hi}
    soft_margin_rad: {margin}
    soft_wall_enabled: false
    soft_wall_stiffness_nm_per_rad: 0.0
    soft_wall_max_torque_nm: 0.0
""" for name, lo, hi, margin in zip(names, (-3.14,-3.4,-.1), (3.14,.1,3.4), (.174533,.03,.03))))
config = root / "p34-main.fixture"
config.write_text(f"""float_enabled: true
hand_limits_confirmed: true
voltage_warning_v: 32
temperature_warning_c: 60
overspeed_rad_s: 1.5
log_directory: "{root / 'logs'}"
joints:
  shoulder_Joint: &wall
    wall_min_rad: -0.02
    wall_max_rad: 0.02
    wall_k_nm_rad: 20
    wall_max_torque_nm: 0.5
    wall_kd_nm_s_rad: 1.8
  upperArm_Joint: *wall
  foreArm_Joint: *wall
position:
  enabled: true
  enable_sequence_confirmed: true
  zero_pose_confirmed: true
  travel_limits_confirmed: true
  gravity_confirmed: true
  power_confirmed: true
  motion_enabled: true
  script_enabled: true
  teach_enabled: true
stand:
  geometry_confirmed: true
  home_corridor_confirmed: true
  geometry_source: simulation
  measurement_record: tests-only
  table_z_m: 0
  required_clearance_m: 0.035
  access_j1_rad: {-math.pi/6}
  boxes:
    - {{center_m: [-0.18, 0, 0.0405], size_m: [0.06, 0.08, 0.081], yaw_rad: 0}}
  link_envelopes:
    upperArm_link:
      capsules:
        - {{a_m: [0, -0.027, 0], b_m: [-0.235, -0.027, 0], radius_m: 0.050}}
    foreArm_link:
      capsules:
        - {{a_m: [0, -0.027, 0.020], b_m: [0.180, -0.027, 0.040], radius_m: 0.070}}
""")
(root / "demos").mkdir()
shutil.copyfile(os.environ["RAVEN_P34_DEMO"], root / "demos" / "exhibit_showcase.yaml")

def drain(run, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        run.poll_output()

def send(run, data):
    drain(run, .1)
    run.output.clear()
    os.write(run.master, data)

def confirm(run, label, timeout=6):
    run.await_output(label.encode(), timeout=timeout)
    drain(run, 2.6)  # fresh Y after the existing repeat-suppression interval
    send(run, b"y")

with harness.trial("p34", limits=str(limits), motors=str(motor), main_config=str(config)) as run:
    run.arm()
    if os.environ["RAVEN_P34_PINOCCHIO"] != "1":
        send(run, b"3")
        run.await_output(b"Pinocchio")
        harness.require(not any(line.startswith(("1 ", "3 ")) for line in run.frames()), "OFF build must stay locked")
        send(run, b"q")
        run.finish(0, harness.CONFIRMED)
    else:
        send(run, b"2")
        confirm(run, "세 모터를 켭니다.")
        run.await_output("RAVEN FLOAT ·".encode(), timeout=4)
        drain(run, .4)
        send(run, b"t")
        run.await_output("녹화 중".encode())
        pose.write_text("0.15 -0.7 0.3\n")
        drain(run, .55)
        send(run, b"\r")
        run.await_output("1포인트".encode())
        pose.write_text("-0.15 -0.7 0.3\n")
        drain(run, .7)
        send(run, b"\r")
        run.await_output("2포인트".encode())
        send(run, b"v")
        run.await_output("저장 완료".encode(), timeout=6)
        pose.write_text("0 0 0\n")
        drain(run, .5)
        send(run, b"3")
        confirm(run, "POSITION 전환: 작업 구역에서")
        run.await_output("POSITION · HOLD".encode(), timeout=4)
        send(run, b"5")
        confirm(run, "작업 구역을 비웠는지")
        run.await_output("경로 검사 통과".encode())
        drain(run, .6)
        send(run, b" ")
        drain(run, .5)
        harness.require(run.child.poll() is None, "STOP maintains HOLD")
        send(run, b"6")
        confirm(run, "작업 구역을 비웠는지")
        drain(run, 7)
        send(run, b"w")
        drain(run, .5)
        send(run, b"4")
        confirm(run, "작업 구역을 비웠는지")
        run.await_output("경로 검사 통과".encode())
        drain(run, .5)
        send(run, b" ")
        drain(run, .5)
        send(run, b"q")
        confirm(run, "팔을 받침대 위에 둔 뒤", timeout=16)
        run.await_output(harness.CONFIRMED, timeout=6)
        run.finish(0, harness.CONFIRMED, timeout=6)
        frames = run.frames()
        harness.require(sum(line.startswith("3 ") for line in frames) == 3, "one enable handshake only")
        harness.require(all(line.split()[0] in {"1", "3", "4", "17"} for line in frames), "no forbidden CAN types")
        harness.require(len(list((root / "logs" / "teach").glob("clip-*.yaml"))) == 1, "one saved clip")
print(f"P3/P4 PTY PASS; artifacts={root}")
