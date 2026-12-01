"""Run the production main with fake CAN over a real pseudoterminal."""
import csv
import contextlib
import errno
import fcntl
import itertools
import os
import pathlib
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import termios
import time


EXE, LIMITS, MOTORS = sys.argv[1:]
CASE_ROOT = pathlib.Path(tempfile.mkdtemp(prefix="raven-p1-pty-"))
CASE_IDS = itertools.count()
START = "확인 후 Y를 새로 누르세요.".encode()
CONFIRMED = "정지 확인됨".encode()
UNCONFIRMED = "정지 미확인: 팔을 받친 채 E-Stop을 누르세요.".encode()


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def device_name(prefix="ok"):
    unique = f"{CASE_ROOT.name[-7:]}{next(CASE_IDS):02x}"
    return f"{prefix}{unique}"


@contextlib.contextmanager
def owned_lock(device):
    path = pathlib.Path("/tmp") / f"raven_main.{device}.lock"
    fd = os.open(path, os.O_RDONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    try:
        yield
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            identity = os.fstat(fd)
            actual = path.lstat()
            require((identity.st_dev, identity.st_ino) == (actual.st_dev, actual.st_ino),
                    "test lock was replaced; leave that path alone")
            path.unlink()
        finally:
            os.close(fd)


class ShellJob:
    """Keep a shell-like session leader alive outside the application's job group."""

    def __init__(self, command, master, slave, env, *, foreground):
        read_report, write_report = os.pipe()
        release_leader, self.release = os.pipe()
        self.leader = os.fork()
        if self.leader == 0:
            os.close(read_report)
            os.close(self.release)
            try:
                os.close(master)
                os.setsid()
                fcntl.ioctl(slave, termios.TIOCSCTTY, 0)
                signal.signal(signal.SIGHUP, signal.SIG_IGN)
                signal.signal(signal.SIGTTOU, signal.SIG_IGN)
                wait_start, start = os.pipe()
                child = os.fork()
                if child == 0:
                    os.close(write_report)
                    os.close(release_leader)
                    os.close(start)
                    os.setpgid(0, 0)
                    for signo in (signal.SIGHUP, signal.SIGTTOU):
                        signal.signal(signo, signal.SIG_DFL)
                    if os.read(wait_start, 1) != b"1":
                        os._exit(125)
                    os.close(wait_start)
                    for stdio in range(3):
                        os.dup2(slave, stdio)
                    if slave > 2:
                        os.close(slave)
                    os.execve(command[0], command, env)

                os.close(wait_start)
                os.setpgid(child, child)
                if foreground:
                    os.tcsetpgrp(slave, child)
                os.write(write_report, struct.pack("ii", 0, child))
                os.write(start, b"1")
                os.close(start)
                while True:
                    _, status = os.waitpid(child, os.WUNTRACED)
                    if os.WIFSTOPPED(status):
                        os.write(write_report, struct.pack("ii", 1, os.WSTOPSIG(status)))
                    else:
                        os.write(write_report, struct.pack("ii", 2, os.waitstatus_to_exitcode(status)))
                        # Darwin revokes the controlling PTY when its session
                        # leader leaves. Keep it alive during restoration checks.
                        os.read(release_leader, 1)
                        os._exit(0)
            except BaseException:
                os.write(write_report, struct.pack("ii", 2, 125))
                os._exit(125)

        os.close(write_report)
        os.close(release_leader)
        self.report = read_report
        self.stops = []
        self.returncode = None
        try:
            kind, self.pid = self.read_status(2)
            require(kind == 0, "shell-like PTY setup failed")
        except BaseException:
            os.close(self.report)
            os.close(self.release)
            os.waitpid(self.leader, 0)
            raise

    def read_status(self, timeout):
        if not select.select([self.report], [], [], max(0, timeout))[0]:
            raise subprocess.TimeoutExpired("mock CAN PTY job", timeout)
        report = os.read(self.report, 8)
        require(len(report) == 8, "incomplete shell job status")
        return struct.unpack("ii", report)

    def wait(self, timeout):
        until = time.monotonic() + timeout
        while self.returncode is None:
            kind, value = self.read_status(until - time.monotonic())
            if kind == 1:
                self.stops.append(value)
            else:
                require(kind == 2, "invalid shell job exit status")
                self.returncode = value
        return self.returncode

    def poll(self):
        try:
            return self.wait(0)
        except subprocess.TimeoutExpired:
            return None

    def kill(self):
        try:
            os.kill(self.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def close(self):
        try:
            if self.poll() is None:
                self.kill()
                self.wait(2)
        finally:
            os.close(self.report)
            os.close(self.release)
            os.waitpid(self.leader, 0)


class Trial:
    def __init__(self, device, *, preloaded=b"", limits=LIMITS, foreground=True,
                 motors=MOTORS, main_config=None):
        self.trace = CASE_ROOT / f"trace-{next(CASE_IDS)}"
        self.master, self.slave = pty.openpty()
        self.original = termios.tcgetattr(self.slave)
        self.original_flags = fcntl.fcntl(self.slave, fcntl.F_GETFL)
        self.output = bytearray()
        if preloaded:
            os.write(self.master, preloaded)
        try:
            command = [EXE, device, limits, motors]
            if main_config is not None:
                command.append(main_config)
            self.child = ShellJob(
                command, self.master, self.slave,
                {**os.environ, "RAVEN_P1_TEST_TRACE": str(self.trace)}, foreground=foreground,
            )
        except BaseException:
            os.close(self.master)
            os.close(self.slave)
            raise

    def poll_output(self):
        if self.master is None:
            return
        ready, _, _ = select.select([self.master], [], [], 0.02)
        if ready:
            try:
                self.output.extend(os.read(self.master, 8192))
            except OSError as error:
                if error.errno != errno.EIO:
                    raise

    def await_output(self, fragment, timeout=3):
        until = time.monotonic() + timeout
        while fragment not in self.output and time.monotonic() < until:
            self.poll_output()
        require(fragment in self.output, f"missing {fragment!r} in {bytes(self.output)!r}")

    def await_status(self, *fragments, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            screens = self.output.split(b"\x1b[H\x1b[2J")
            if any(all(part in screen for part in fragments) for screen in screens[1:]):
                return
            self.poll_output()
        raise AssertionError(f"status never contained {fragments!r} together")

    def frames(self):
        if not self.trace.exists():
            return []
        lines = self.trace.read_text().splitlines()
        require("FORBIDDEN" not in lines, f"forbidden frame: {lines}")
        return lines

    def arm(self, *, status=True):
        self.await_output(START)
        # Wait for the application to drain bytes predating the displayed warning.
        time.sleep(0.045)
        require(not self.frames(), "CAN opened before fresh startup confirmation")
        os.write(self.master, b"y")
        if status:
            self.await_output(CONFIRMED)

    def finish(self, code, confirmation=None, *, restored=True, timeout=3):
        result = self.child.wait(timeout=timeout)
        for _ in range(4):
            self.poll_output()
        require(result == code, f"exit {result}, expected {code}, output={bytes(self.output)!r}")
        if restored:
            restored_settings = termios.tcgetattr(self.slave)
            # Darwin marks pending input for retyping when leaving noncanonical
            # mode. PENDIN is driver state, not a changed input configuration.
            saved_settings = self.original.copy()
            pendin = getattr(termios, "PENDIN", 0)
            restored_settings[3] &= ~pendin
            saved_settings[3] &= ~pendin
            require(restored_settings == saved_settings, "original termios restored")
            # Darwin marks the shared file description after a normal write.
            # Compare the public mode/flags and specifically the O_NONBLOCK bit.
            flags = fcntl.fcntl(self.slave, fcntl.F_GETFL)
            public_flags = os.O_ACCMODE | os.O_NONBLOCK | os.O_APPEND | getattr(os, "O_ASYNC", 0)
            require(flags & public_flags == self.original_flags & public_flags,
                    "original file flags restored")
        if confirmation is not None:
            require(confirmation in self.output, f"missing {confirmation!r} in terminal")
        return self.frames()

    def close(self):
        try:
            self.child.close()
        finally:
            if self.master is not None:
                os.close(self.master)
            os.close(self.slave)


@contextlib.contextmanager
def trial(prefix="ok", **kwargs):
    existing_device = kwargs.pop("device", None)
    device = existing_device or device_name(prefix)
    with contextlib.nullcontext() if existing_device else owned_lock(device):
        run = Trial(device, **kwargs)
        try:
            yield run
        finally:
            run.close()


def test_x1_exit_paths():
    for cause in ("Q", signal.SIGINT, signal.SIGTERM, signal.SIGHUP, "eof"):
        with trial() as run:
            run.arm()
            if cause == "Q":
                os.write(run.master, b"q")
            elif cause == "eof":
                # No real CAN exists in this process. A closed master exercises
                # the input hangup path; this endpoint can no longer be restored.
                os.close(run.master)
                run.master = None
            else:
                os.kill(run.child.pid, cause)
            trace = run.finish(
                0, CONFIRMED if cause != "eof" else None, restored=cause != "eof"
            )
            stops = [line for line in trace if line.startswith("STOP ")]
            require(len(stops) == 6, f"startup and exit both stop all three axes ({cause}): {trace}")
            require(sorted(stops[-3:]) == ["STOP 1", "STOP 2", "STOP 3"], str(trace))

    with trial("crash") as run:
        run.arm(status=False)
        trace = run.finish(1, "정지 확인됨 · 오류 종료".encode())
        stops = [line for line in trace if line.startswith("STOP ")]
        require(len(stops) == 9, f"exception must stop immediately and request a new Reset confirmation: {trace}")
        require(b"Mock loop exception" in run.output, "exception reason missing")


def test_x2_unconfirmed_exit_deadline():
    with trial("silent") as run:
        run.arm(status=False)
        run.await_output(UNCONFIRMED)
        start = time.monotonic()
        os.write(run.master, b"q")
        trace = run.finish(3, UNCONFIRMED, timeout=2)
        require(time.monotonic() - start < 1.4, "exit exceeded bound plus test tolerance")
        stops = [line for line in trace if line.startswith("STOP ")]
        require(3 <= len(stops) <= 30 and len(stops) % 3 == 0,
                f"startup and exit each have a bounded retry budget: {trace}")


def test_x3_startup_never_opens_early():
    with trial(preloaded=b"Y\n") as run:
        run.await_output(START)
        time.sleep(0.08)
        require(not run.frames(), "preloaded Y opened CAN")
        os.write(run.master, b"q")
        require(not run.finish(0), "cancel opened CAN")

    bogus = CASE_ROOT / "no-joint-limits.yaml"
    with trial(limits=str(bogus)) as run:
        require(not run.finish(1), "invalid YAML opened CAN")

    trace = CASE_ROOT / "pipe-trace"
    device = device_name()
    with owned_lock(device):
        result = subprocess.run(
            [EXE, device, LIMITS, MOTORS], stdin=subprocess.DEVNULL,
            capture_output=True, timeout=2,
            env={**os.environ, "RAVEN_P1_TEST_TRACE": str(trace)},
        )
    require(result.returncode == 1 and not trace.exists(), "non-TTY opened CAN")

    with trial("fail") as run:
        run.arm(status=False)
        trace = run.finish(1)
        require(len(trace) == 1 and trace[0].startswith("OPEN "), "mock open failed then sent frames")
        require(b"Mock CAN open failed" in run.output, "CAN open error context missing")


def test_k5_pty_paste_cannot_quit():
    with trial() as run:
        run.arm()
        os.write(run.master, b"C" * 90 + b"QY")
        until = time.monotonic() + 0.33
        while time.monotonic() < until:
            run.poll_output()
        require(run.child.poll() is None, "tail of a pasted burst executed Q")
        trace = run.frames()
        stop_count = sum(line.startswith("STOP ") for line in trace)
        require(6 <= stop_count <= 12 and stop_count % 3 == 0,
                "each active overflow requests STOP, with bounded wire spacing")
        os.write(run.master, b"q")
        run.finish(0, CONFIRMED)


def test_m2_c1_pty_requires_displayed_reset_prompt():
    with trial("fault") as run:
        run.arm(status=False)
        run.await_status(b"fault: CAN receive failure", CONFIRMED)
        before = len([line for line in run.frames() if line.startswith("STOP ")])
        os.write(run.master, b"cY")
        run.await_output("원인을 해결했고 팔을 받쳤는지 확인하세요.".encode())
        until = time.monotonic() + 2.55
        while time.monotonic() < until:
            run.poll_output()
        require(len([line for line in run.frames() if line.startswith("STOP ")]) == before,
                "buffered Y confirmed a reset without a new press")
        os.write(run.master, b"y")
        run.await_output("프로그램 fault 초기화 완료 · OFF 유지".encode())
        os.write(run.master, b"q")
        run.finish(0, CONFIRMED)


def test_l1_second_cli_does_not_open():
    device = device_name()
    with owned_lock(device):
        with trial(device=device) as first:
            first.await_output(START)
            with trial(device=device) as second:
                require(not second.finish(1), "duplicate application opened CAN")
            os.write(first.master, b"q")
            require(not first.finish(0), "first application cancelled at prompt")
    require(not pathlib.Path(f"/tmp/raven_main.{device}.lock").exists(), "test lock cleanup")


def test_r6_job_control():
    with trial() as run:
        run.arm()
        for stimulus in (b"\x1a", b"\x1c", signal.SIGTSTP, signal.SIGTTIN, signal.SIGTTOU):
            before = sum(line.startswith("READ ") for line in run.frames())
            if isinstance(stimulus, bytes):
                os.write(run.master, stimulus)
            else:
                os.kill(run.child.pid, stimulus)
            until = time.monotonic() + 0.30
            while time.monotonic() < until:
                run.poll_output()
            after = sum(line.startswith("READ ") for line in run.frames())
            require(run.child.poll() is None and not run.child.stops and after > before,
                    f"job stopped or CAN reads halted after {stimulus!r}")
        os.kill(run.child.pid, signal.SIGQUIT)
        trace = run.finish(0, CONFIRMED)
        require(sum(line.startswith("STOP ") for line in trace) == 6, "SIGQUIT stops on exit")

    with trial(foreground=False) as run:
        trace = run.finish(1, "포그라운드".encode())
        require(not trace and not run.child.stops, "background job must refuse before opening CAN")


def test_r7_final_notice_is_last():
    with trial("silent") as run:
        run.arm(status=False)
        # Fill terminal output while the control loop keeps using fake CAN.
        time.sleep(1.1)
        start = time.monotonic()
        os.write(run.master, b"q")
        while run.child.poll() is None and time.monotonic() - start < 2:
            run.poll_output()
        run.finish(3, UNCONFIRMED)
        require(time.monotonic() - start < 1.4, "congested screen delayed exit")
        require(bytes(run.output).rstrip().endswith(UNCONFIRMED),
                "a late screen redraw overwrote the last warning")

    with trial("silent") as run:
        run.arm(status=False)
        time.sleep(1.1)
        start = time.monotonic()
        os.write(run.master, b"q")
        require(run.child.wait(2) == 3 and time.monotonic() - start < 1.4,
                "an unread terminal delayed physical stop processing or process exit")
        require(sum(line.startswith("STOP ") for line in run.frames()) >= 18,
                "terminal congestion prevented the exit stop procedure")
        run.finish(3)


def test_p2_mock_cli():
    config = CASE_ROOT / "p2-float.fixture"
    config.write_text(pathlib.Path(os.environ["RAVEN_P2_EXAMPLE"]).read_text()
                      .replace("float_enabled: false", "float_enabled: true")
                      .replace("hand_limits_confirmed: false", "hand_limits_confirmed: true")
                      .replace('log_directory: "logs"',f'log_directory: "{CASE_ROOT}/logs"'))
    motor_example = pathlib.Path(MOTORS).read_text().splitlines()
    edited = []
    gravity = False
    for line in motor_example:
        if line and not line.startswith((" ","#")):
            gravity = line.startswith("gravity_compensation:")
        if gravity and line.startswith("  urdf_path:"):
            line = f'  urdf_path: "{os.environ["RAVEN_P2_URDF"]}"'
        elif gravity and line.startswith("  enabled:"):
            line = "  enabled: true"
        elif gravity and line.startswith("  dry_run:"):
            line = "  dry_run: false"
        elif gravity and line.startswith("  scale:"):
            line = "  scale: 1.0"
        elif gravity and line.startswith("    ") and line.rstrip().endswith(": 0.0"):
            line = line[:-3] + "1.2" if "upperArm" not in line else line[:-3] + "3.0"
        edited.append(line)
    motor = CASE_ROOT / "p2-motors.fixture"
    motor.write_text("\n".join(edited)+"\n")
    limits = CASE_ROOT / "p2-limits.fixture"
    limits.write_text("joints:\n"+ "".join(
        f"  {name}:\n    confirmed: true\n    hard_min_rad: -0.65\n"
        "    hard_max_rad: 0.65\n    soft_margin_rad: 0.05\n"
        "    soft_wall_enabled: false\n    soft_wall_stiffness_nm_per_rad: 0.0\n"
        "    soft_wall_max_torque_nm: 0.0\n"
        for name in ("shoulder_Joint","upperArm_Joint","foreArm_Joint")
    ))

    def drain(run, delay):
        until = time.monotonic() + delay
        while time.monotonic() < until:
            run.poll_output()

    with trial("p2", limits=str(limits), motors=str(motor), main_config=str(config)) as run:
        run.arm()
        os.write(run.master,b"2")
        if os.environ["RAVEN_P2_PINOCCHIO"] != "1":
            run.await_output(b"Pinocchio is disabled")
            require(not any(x.startswith(("ENABLE ","MIT ","ZERO ")) for x in run.frames()),
                    "Pinocchio OFF must lock FLOAT")
            os.write(run.master,b"q")
            run.finish(0,CONFIRMED)
            return
        run.await_output("세 모터를 켭니다.".encode(), timeout=6)
        drain(run,2.55)
        require(not any(x.startswith("ENABLE ") for x in run.frames()),
                "startup Y cannot authorize FLOAT")
        os.write(run.master,b"y")
        run.await_output("RAVEN FLOAT ·".encode(),timeout=4)
        trace=run.frames()
        index=next(i for i,x in enumerate(trace) if x.startswith("ENABLE "))
        require(sorted(trace[index:index+3])==["ENABLE 1","ENABLE 2","ENABLE 3"] and
                trace[index+3:index+6]==["ZERO 1","ZERO 2","ZERO 3"],"first wire commands")
        os.write(run.master,b"q")
        run.await_output("종료 요청 대기".encode())
        os.write(run.master,b"1")
        run.await_output("새 Y로 받침 검사를 시작합니다.".encode())
        drain(run,2.6)
        os.write(run.master,b"y")
        run.finish(0,CONFIRMED,timeout=5)
        logs = list((CASE_ROOT / "logs").glob("raven_float_*"))
        require(len(logs) == 1, "one FLOAT log")
        with logs[0].open(newline="") as log:
            rows = list(csv.DictReader(log))
        require(rows and rows[-1]["stop_confirmed"] == "1",
                "final confirmed stop is saved before process exit")

if __name__ == "__main__" and os.environ.get("RAVEN_RUN_P2_ONLY") == "1":
    test_p2_mock_cli()
    print("P2 PTY PASS")
elif __name__ == "__main__":
    for test in (
        test_x1_exit_paths,
        test_x2_unconfirmed_exit_deadline,
        test_x3_startup_never_opens_early,
        test_k5_pty_paste_cannot_quit,
        test_m2_c1_pty_requires_displayed_reset_prompt,
        test_l1_second_cli_does_not_open,
        test_r6_job_control,
        test_r7_final_notice_is_last,
    ):
        test()
        print(f"{test.__name__} PASS")
