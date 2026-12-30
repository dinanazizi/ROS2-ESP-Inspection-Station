import math


def crc8(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build_read_command(request_id: int) -> bytes:
    if request_id < 0 or request_id > 999999999999:
        raise ValueError("request_id out of range")
    payload = f"READ,{request_id}".encode("ascii")
    return payload + f"*{crc8(payload):02X}\n".encode("ascii")


def saturation_vapor_pressure_kpa(temp_c: float) -> float:
    return 0.61094 * math.exp((17.625 * temp_c) / (temp_c + 243.04))


def dew_point_c(temp_c: float, humidity_pct: float) -> float:
    if not (math.isfinite(temp_c) and math.isfinite(humidity_pct)):
        return float("nan")
    if humidity_pct <= 0.0 or temp_c <= -243.04:
        return float("nan")
    a, b = 17.625, 243.04
    alpha = math.log(humidity_pct / 100.0) + (a * temp_c) / (b + temp_c)
    return (b * alpha) / (a - alpha)


def abs_humidity_g_m3(temp_c: float, humidity_pct: float) -> float:
    if not (math.isfinite(temp_c) and math.isfinite(humidity_pct)):
        return float("nan")
    if temp_c <= -273.15 or humidity_pct < 0.0:
        return float("nan")
    ea_kpa = saturation_vapor_pressure_kpa(temp_c) * (humidity_pct / 100.0)
    return (2166.74 * ea_kpa) / (temp_c + 273.15)


def vpd_kpa(temp_c: float, humidity_pct: float) -> float:
    if not (math.isfinite(temp_c) and math.isfinite(humidity_pct)):
        return float("nan")
    if temp_c <= -243.04:
        return float("nan")
    es_kpa = saturation_vapor_pressure_kpa(temp_c)
    return max(0.0, es_kpa * (1.0 - humidity_pct / 100.0))


def parse_reply_v2(raw_line: str, expected_id: int) -> dict | None:
    line = raw_line.strip()
    if not line:
        return None

    is_proto_prefix = line.startswith("DATA,") or line.startswith("ERROR,")
    if "*" not in line:
        if is_proto_prefix:
            raise ValueError(f"Missing CRC delimiter: {line}")
        return None

    payload_str, crc_hex = line.rsplit("*", 1)
    if len(crc_hex) != 2:
        if is_proto_prefix:
            raise ValueError(f"Malformed CRC field: {line}")
        return None
    try:
        rx_crc = int(crc_hex, 16)
        calc_crc = crc8(payload_str.encode("ascii", errors="strict"))
    except (ValueError, UnicodeEncodeError) as exc:
        if is_proto_prefix:
            raise ValueError(f"Invalid CRC or encoding: {line}") from exc
        return None

    if rx_crc != calc_crc:
        raise ValueError(f"CRC_MISMATCH (got {rx_crc:02X}, expected {calc_crc:02X})")

    fields = payload_str.split(",")
    if len(fields) < 2 or fields[1] != str(expected_id):
        return None

    if fields[0] == "ERROR":
        if len(fields) != 6:
            raise ValueError(f"Malformed ERROR frame: {line}")
        raise ValueError(
            f"MCU_ERROR:{fields[2]} "
            f"(dht_err={fields[3]}, crc_err={fields[4]}, uptime_s={fields[5]})"
        )

    if fields[0] != "DATA" or len(fields) != 11:
        return None

    try:
        sample_seq = int(fields[2])
        temp_c = float(fields[3])
        humidity_pct = float(fields[4])
        sample_age_ms = int(fields[5])
        dht_ok = int(fields[6])
        dht_err = int(fields[7])
        crc_err = int(fields[8])
        free_heap_b = int(fields[9])
        uptime_s = int(fields[10])
    except ValueError as exc:
        raise ValueError(f"Malformed numeric payload: {line}") from exc

    if not (
        math.isfinite(temp_c)
        and math.isfinite(humidity_pct)
        and -40.0 <= temp_c <= 80.0
        and 0.0 <= humidity_pct <= 100.0
        and 0 <= sample_age_ms <= 5000
        and sample_seq >= 0
        and dht_ok >= 0
        and dht_err >= 0
        and crc_err >= 0
        and free_heap_b >= 0
        and uptime_s >= 0
    ):
        raise ValueError(f"Plausibility check failed: {line}")

    total_reads = dht_ok + dht_err
    dht_err_rate_pct = (100.0 * dht_err / total_reads) if total_reads > 0 else 0.0

    return {
        "request_id": expected_id,
        "sample_seq": sample_seq,
        "temperature_c": round(temp_c, 2),
        "humidity_pct": round(humidity_pct, 2),
        "dew_point_c": round(dew_point_c(temp_c, humidity_pct), 2),
        "abs_humidity_g_m3": round(abs_humidity_g_m3(temp_c, humidity_pct), 2),
        "vpd_kpa": round(vpd_kpa(temp_c, humidity_pct), 3),
        "sample_age_ms": sample_age_ms,
        "dht_ok": dht_ok,
        "dht_err": dht_err,
        "dht_err_rate_pct": round(dht_err_rate_pct, 3),
        "crc_err": crc_err,
        "free_heap_b": free_heap_b,
        "uptime_s": uptime_s,
    }
