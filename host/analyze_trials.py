import csv
import math
import statistics
from collections import Counter
from pathlib import Path


def pct(vals: list[float], p: float) -> float:
    s = sorted(vals)
    k = (len(s) - 1) * (p / 100.0)
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] if lo == hi else s[lo] + (s[hi] - s[lo]) * (k - lo)


def fmt(vals: list[float], unit: str) -> str:
    if not vals:
        return "n=0"
    sd = statistics.pstdev(vals) if len(vals) > 1 else 0.0
    return (
        f"n={len(vals)} | p50={pct(vals, 50):.2f} {unit} | "
        f"p95={pct(vals, 95):.2f} {unit} | max={max(vals):.2f} {unit} | "
        f"mean±sd={statistics.mean(vals):.2f}±{sd:.2f} {unit}"
    )


def floats(rows: list[dict], key: str) -> list[float]:
    out = []
    for r in rows:
        v = r.get(key, "")
        if v not in ("", None, "None"):
            try:
                f = float(v)
                if math.isfinite(f):
                    out.append(f)
            except ValueError:
                pass
    return out


def main():
    res = Path(__file__).resolve().parents[1] / "results"
    load = lambda p: list(csv.DictReader(p.open())) if p.exists() else []
    meas = load(res / "measurements.csv")
    miss = load(res / "missions.csv")
    faults = load(res / "fault_events.csv")

    lines = ["# ROS 2 + ESP8266 DHT22 Portfolio Summary", ""]
    if miss:
        c = Counter(r.get("outcome", "UNKNOWN") for r in miss)
        lines += [
            "## Missions",
            f"- Total: **{len(miss)}** ({100.0 * c.get('COMPLETE', 0) / len(miss):.1f}% COMPLETE)",
            "- Outcomes: " + ", ".join(f"{k}={v}" for k, v in sorted(c.items())),
            f"- Whole mission duration: {fmt(floats(miss, 'mission_duration_s'), 's')}",
            f"- Outbound travel: {fmt(floats(miss, 'travel_out_s'), 's')}",
            f"- Dwell / measure phase: {fmt(floats(miss, 'measure_s'), 's')}",
            f"- Final position error: {fmt(floats(miss, 'final_pos_error'), 'units')}",
            f"- Path efficiency: {fmt(floats(miss, 'path_efficiency'), 'ratio')}",
            "",
        ]
    if meas:
        cached = sum(1 for r in meas if str(r.get("is_cached_repeat", "")).lower() == "true")
        retries = sum(int(r.get("crc_retries") or 0) for r in meas)
        uptimes = floats(meas, "uptime_s")
        heaps = floats(meas, "free_heap_b")
        resets = sum(1 for a, b in zip(uptimes, uptimes[1:]) if b < a)
        lines += [
            "## Serial & DHT22 Telemetry",
            f"- Serial RTT (UART): {fmt(floats(meas, 'serial_rtt_ms'), 'ms')}",
            f"- Sample age (MCU): {fmt(floats(meas, 'sample_age_ms'), 'ms')}",
            f"- Temperature: {fmt(floats(meas, 'temp_c'), 'C')}",
            f"- Humidity: {fmt(floats(meas, 'humidity_pct'), '%')}",
            f"- Dew point: {fmt(floats(meas, 'dew_point_c'), 'C')}",
            f"- Abs humidity: {fmt(floats(meas, 'abs_humidity_g_m3'), 'g/m3')}",
            f"- VPD: {fmt(floats(meas, 'vpd_kpa'), 'kPa')}",
            f"- Cached repeats: **{cached}/{len(meas)}**",
            f"- Total CRC retries: **{retries}**",
            f"- ESP8266 resets (uptime drops): **{resets}**",
            f"- Free heap range: **{min(heaps):.0f}–{max(heaps):.0f} B**" if heaps else "- Free heap: n=0",
            "",
        ]
    if faults:
        fc = Counter(r.get("fault_type", "UNKNOWN") for r in faults)
        lines += [
            "## Faults & Cancellations",
            "- Events: " + ", ".join(f"{k}={v}" for k, v in sorted(fc.items())),
            "",
        ]

    report = "\n".join(lines) + "\n"
    (res / "portfolio_summary.md").write_text(report, encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()
