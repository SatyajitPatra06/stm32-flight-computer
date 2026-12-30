"""Checks a flight computer over CAN. Keep the board still on the bench."""
import math

import pytest

NEUTRAL = 1500


@pytest.fixture(scope="module")
def traffic(board):
    return board.collect(5)


@pytest.mark.parametrize("name,hz", [
    ("FC_HEARTBEAT", 10), ("FC_IMU_ACCEL", 100), ("FC_IMU_GYRO", 100), ("FC_BARO", 25), ("FC_ALT", 25),
    ("FC_GPS_STATUS", 5), ("FC_SERVO_STATUS", 10), ("FC_LOG_STATUS", 1)])
def test_message_rate(traffic, name, hz):
    t = [x[0] for x in traffic.get(name, [])]
    assert len(t) >= 2, f"{name} missing"
    assert (len(t) - 1) / (t[-1] - t[0]) == pytest.approx(hz, rel=0.1)


def test_no_lost_heartbeats(traffic):
    c = [s["counter"] for _, s in traffic["FC_HEARTBEAT"]]
    assert all((b - a) % 256 == 1 for a, b in zip(c, c[1:]))


def test_healthy(traffic):
    s = traffic["FC_HEARTBEAT"][-1][1]
    assert str(s["mode"]) == "NOMINAL"
    assert s["task_ok_mask"] == 0b11111
    assert s["cpu_load"] < 70


def test_imu_samples_at_1khz(traffic):
    g = traffic["FC_IMU_GYRO"]
    n = (g[-1][1]["sample_ctr"] - g[0][1]["sample_ctr"]) % 65536
    assert n / (g[-1][0] - g[0][0]) == pytest.approx(1000, rel=0.05)


def test_imu_at_rest(traffic):
    a = [math.sqrt(s["ax"] ** 2 + s["ay"] ** 2 + s["az"] ** 2) for _, s in traffic["FC_IMU_ACCEL"]]
    assert sum(a) / len(a) == pytest.approx(1.0, abs=0.05)
    for axis in ("gx", "gy", "gz"):
        v = [s[axis] for _, s in traffic["FC_IMU_GYRO"]]
        assert abs(sum(v) / len(v)) < 2


def test_barometer(traffic):
    p = [s["pressure"] for _, s in traffic["FC_BARO"]]
    assert all(60000 < x < 108000 for x in p)
    assert max(p) - min(p) < 60


def test_stack_margin(traffic):
    for _, s in traffic["FC_TASK_STATS"]:
        assert s["stack_free"] >= 40, f"task {s['task_index']} is close to overflowing its stack"


def test_commands(board):
    assert board.command(1) == "OK"
    assert board.command(99) == "UNKNOWN_CMD"
    assert board.command(4, arg=1) == "BAD_ARG"  # reboot without the magic number


def test_servo_outputs_and_failsafe(board):
    for _ in range(4):
        board.send("FC_SERVO_CMD", s1=1200, s2=1800, s3=500, s4=3000)
        s = board.wait("FC_SERVO_STATUS")
    assert (s["s1"], s["s2"], s["s3"], s["s4"], s["failsafe"]) == (1200, 1800, 1000, 2000, 0)
    s = board.wait("FC_SERVO_STATUS", 1.5, lambda s: s["failsafe"] == 1)
    assert [s[f"s{i}"] for i in range(1, 5)] == [NEUTRAL] * 4


def test_logging_stop_and_start(board):
    if str(board.wait("FC_LOG_STATUS")["state"]) == "NO_CARD":
        pytest.skip("no SD card in the board")
    assert board.command(3) == "OK"
    board.wait("FC_LOG_STATUS", 4, lambda s: str(s["state"]) == "IDLE")
    assert board.command(2) == "OK"
    board.wait("FC_LOG_STATUS", 6, lambda s: str(s["state"]) == "LOGGING")


def test_reboot(board):
    assert board.command(4, arg=0xB007B007) == "OK"
    s = board.wait("FC_BOOT", 5)
    assert str(s["reset_cause"]) == "SOFTWARE" and s["fault_valid"] == 0


# ---- deliberate crashes: only with --faults, only on the 'test' firmware ----

def crash(board, code, cause, fault):
    assert board.command(6, arg=code) == "OK"
    boot = board.wait("FC_BOOT", 5)
    record = board.wait("FC_FAULT_B", 2)
    board.command(5)  # clear, so repeated tests do not end in SAFE mode
    assert (str(boot["reset_cause"]), boot["fault_valid"], str(record["fault_type"])) == (cause, 1, fault)
    return record


def test_hung_task_triggers_watchdog(board, faults):
    assert crash(board, 1, "IWDG", "WATCHDOG")["task_index"] == 1  # names the IMU task


@pytest.mark.parametrize("code,fault", [(2, "BUSFAULT"), (3, "STACK_OVERFLOW"), (4, "ASSERT"), (5, "USAGEFAULT")])
def test_crash_is_recorded(board, faults, code, fault):
    crash(board, code, "SOFTWARE", fault)


def test_hung_logger_does_not_reset(board, faults):
    before = board.wait("FC_HEARTBEAT")["uptime_ms"]
    assert board.command(6, arg=6) == "OK"
    s = board.wait("FC_HEARTBEAT", 8, lambda s: str(s["mode"]) == "DEGRADED")
    assert s["uptime_ms"] > before
    assert board.command(4, arg=0xB007B007) == "OK"
    board.wait("FC_BOOT", 5)


def test_three_crashes_enter_safe_mode(board, faults):
    board.command(5)
    for _ in range(3):
        assert board.command(6, arg=4) == "OK"
        boot = board.wait("FC_BOOT", 5)
    assert str(boot["mode"]) == "SAFE"
    assert board.command(3) == "REFUSED"
    board.command(5)
    assert board.command(4, arg=0xB007B007) == "OK"
    assert str(board.wait("FC_BOOT", 5)["mode"]) == "NOMINAL"
