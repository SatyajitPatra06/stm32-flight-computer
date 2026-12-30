"""Checks that need no board: files that must agree with each other."""
import ctypes
import re
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))


def strip_date(path):
    return re.sub(r"cantools version .*", "", path.read_text())


def test_generated_can_code_matches_dbc(tmp_path):
    subprocess.run([sys.executable, "-m", "cantools", "generate_c_source", "--use-float", "--use-round",
                    "-o", str(tmp_path), str(ROOT / "protocol" / "fc_bus.dbc")], check=True, capture_output=True)
    for f in ("fc_bus.c", "fc_bus.h"):
        assert strip_date(tmp_path / f) == strip_date(ROOT / "firmware/common/generated" / f), "run protocol/generate.sh"


def test_python_reads_logs_written_by_c(tmp_path):
    from decode_log import frames
    lib = tmp_path / "liblog.so"
    c = ROOT / "firmware" / "common"
    subprocess.run(["cc", "-shared", "-fPIC", "-DFC_HOST_TEST", f"-I{c}/include", "-o", str(lib),
                    str(c / "src/logfmt.c"), str(c / "src/crc.c")], check=True)
    encode = ctypes.CDLL(str(lib)).logfmt_encode
    encode.restype = ctypes.c_size_t
    data = b""
    for i in range(20):
        payload = struct.pack("<7h", i, -i, 2048, 0, 0, 0, 0)
        buf = ctypes.create_string_buffer(74)
        n = encode(1, ctypes.c_uint32(i * 10), payload, len(payload), buf)
        data += buf.raw[:n]
    assert [t for _, t, _ in frames(data)] == [i * 10 for i in range(20)]
    damaged = bytearray(data)
    damaged[30] ^= 0xFF  # inside the second record
    assert [t for _, t, _ in frames(damaged)] == [0] + [i * 10 for i in range(2, 20)]
