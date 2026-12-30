import time
import uuid
from pathlib import Path

import can
import cantools
import pytest

ROOT = Path(__file__).resolve().parents[2]


def pytest_addoption(parser):
    g = parser.getgroup("flight computer")
    g.addoption("--can", help="python-can interface of a real adapter, e.g. slcan, gs_usb, pcan")
    g.addoption("--channel", help="adapter channel, e.g. /dev/tty.usbmodem1101")
    g.addoption("--sim", action="store_true", help="use the simulated board (checks the scripts, not the firmware)")
    g.addoption("--faults", action="store_true", help="also crash the board on purpose; needs the 'test' firmware")


def pytest_report_header(config):
    if config.getoption("--sim"):
        return "BOARD: SIMULATED - these results say nothing about real hardware"
    return f"BOARD: {config.getoption('--can') or 'none, board tests are skipped'}"


class Board:
    def __init__(self, bus, db):
        self.bus, self.db, self.seq = bus, db, 0

    def flush(self):
        while self.bus.recv(0):
            pass

    def collect(self, seconds):
        """Every decoded frame in the next `seconds`, as {name: [(time, signals)]}."""
        self.flush()
        out, end = {}, time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            m = self.bus.recv(left)
            if m and not m.is_error_frame:
                msg = self.db.get_message_by_frame_id(m.arbitration_id)
                out.setdefault(msg.name, []).append((m.timestamp, msg.decode(m.data)))
        return out

    def wait(self, name, timeout=3, where=lambda s: True):
        frame_id, end = self.db.get_message_by_name(name).frame_id, time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            m = self.bus.recv(left)
            if m and m.arbitration_id == frame_id:
                s = self.db.decode_message(frame_id, m.data)
                if where(s):
                    return s
        pytest.fail(f"no matching {name} within {timeout} s")

    def send(self, name, **signals):
        msg = self.db.get_message_by_name(name)
        self.bus.send(can.Message(arbitration_id=msg.frame_id, data=msg.encode(signals), is_extended_id=False))

    def command(self, cmd, arg=0):
        self.seq = (self.seq + 1) % 256
        self.send("FC_CMD", cmd=cmd, seq=self.seq, arg=arg)
        return str(self.wait("FC_CMD_ACK", 1, lambda s: s["seq"] == self.seq)["status"])


@pytest.fixture(scope="session")
def db():
    return cantools.database.load_file(ROOT / "protocol" / "fc_bus.dbc")


@pytest.fixture(scope="session")
def board(request, db):
    opt = request.config.getoption
    sim = None
    if opt("--sim"):
        from simboard import SimBoard
        channel = str(uuid.uuid4())
        bus = can.Bus(interface="virtual", channel=channel)
        sim = SimBoard(db, channel)
    elif opt("--can"):
        bus = can.Bus(interface=opt("--can"), channel=opt("--channel"), bitrate=500000)
    else:
        pytest.skip("no board: pass --can and --channel, or --sim")
    yield Board(bus, db)
    if sim:
        sim.stop()
    bus.shutdown()


@pytest.fixture
def faults(request):
    if not request.config.getoption("--faults"):
        pytest.skip("crashes the board on purpose: pass --faults")
