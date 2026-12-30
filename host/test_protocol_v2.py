
import math
import pytest
from protocol_v2 import (
    crc8,
    build_read_command,
    dew_point_c,
    abs_humidity_g_m3,
    vpd_kpa,
    parse_reply_v2,
)


def frame(payload: str) -> str:
    return f"{payload}*{crc8(payload.encode('ascii')):02X}"


def test_build_read_command():
    cmd = build_read_command(7)
    assert cmd.startswith(b"READ,7*") and cmd.endswith(b"\n")
    body, crc_hex = cmd.strip().split(b"*")
    assert int(crc_hex, 16) == crc8(body)


def test_valid_frame_and_psychrometrics():
    raw = frame("DATA,7,4,25.00,50.00,120,10,1,0,41232,120")
    res = parse_reply_v2(raw, 7)
    assert res["sample_seq"] == 4
    assert res["temperature_c"] == 25.0
    assert res["humidity_pct"] == 50.0
    assert res["dew_point_c"] == pytest.approx(13.86, abs=0.05)
    assert res["abs_humidity_g_m3"] == pytest.approx(11.49, abs=0.1)
    assert res["vpd_kpa"] == pytest.approx(1.581, abs=0.01)
    assert res["dht_err_rate_pct"] == pytest.approx(9.091, abs=0.01)


def test_ignore_boot_noise():
    assert parse_reply_v2("ets Jan  8 2013,rst cause:2", 7) is None


def test_ignore_old_id():
    raw = frame("DATA,6,4,25.00,50.00,120,10,1,0,41232,120")
    assert parse_reply_v2(raw, 7) is None


def test_incomplete_data_ignored():
    raw = frame("DATA,7,4,25.00")
    assert parse_reply_v2(raw, 7) is None


def test_bad_crc_rejected():
    payload = "DATA,7,4,25.00,50.00,120,10,1,0,41232,120"
    bad_crc = crc8(payload.encode("ascii")) ^ 0xFF
    with pytest.raises(ValueError, match="CRC_MISMATCH"):
        parse_reply_v2(f"{payload}*{bad_crc:02X}", 7)


@pytest.mark.parametrize(
    "line",
    [
        "DATA,7,4,25.00,50.00,120,10,1,0,41232,120",  # missing CRC
        frame("DATA,7,4,nan,50.00,120,10,1,0,41232,120"),
        frame("DATA,7,4,25.00,105.00,120,10,1,0,41232,120"),
        frame("DATA,7,4,25.00,50.00,6000,10,1,0,41232,120"),  # stale
        frame("ERROR,7,SENSOR_INVALID,2,0,120"),
    ],
)
def test_invalid_frames(line):
    with pytest.raises(ValueError):
        parse_reply_v2(line, 7)


def test_math_edge_cases():
    assert math.isnan(dew_point_c(25.0, 0.0))
    assert math.isnan(abs_humidity_g_m3(-300.0, 50.0))
    assert vpd_kpa(25.0, 100.0) == 0.0

