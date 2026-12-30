
import csv
from pathlib import Path
import matplotlib.pyplot as plt


def col_floats(rows: list[dict], key: str) -> list[float]:
    out = []
    for r in rows:
        v = r.get(key, "")
        if v not in ("", None, "None"):
            try:
                out.append(float(v))
            except ValueError:
                pass
    return out


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    res_dir = root / "results"
    out_dir = root / "docs" / "plots"
    out_dir.mkdir(parents=True, exist_ok=True)

    meas = list(csv.DictReader((res_dir / "measurements.csv").open()))
    miss = list(csv.DictReader((res_dir / "missions.csv").open()))

    plt.style.use("seaborn-v0_8-whitegrid")

    # 1. Latency decomposition (log scale so 7 ms RTT and ~1.2 s age are both clear)
    rtt = col_floats(meas, "serial_rtt_ms")
    age = col_floats(meas, "sample_age_ms")
    dur_ms = [v * 1000.0 for v in col_floats(miss, "mission_duration_s")]

    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    ax.boxplot(
        [rtt, age, dur_ms],
        labels=[
            f"Serial RTT\n(UART+CRC8, n={len(rtt)})",
            f"DHT22 Sample Age\n(MCU, n={len(age)})",
            f"Whole Mission\n(Turtlesim, n={len(dur_ms)})",
        ],
        showmeans=True,
    )
    ax.set_yscale("log")
    ax.set_ylabel("Duration (ms, log scale)")
    ax.set_title("Latency Decomposition: Transport vs. Sensor Age vs. Mission")
    fig.tight_layout()
    fig.savefig(out_dir / "latency_decomposition.png", dpi=150)
    plt.close(fig)

    # 2. Environmental & psychrometric series (captures the breath step-response)
    x = list(range(1, len(meas) + 1))
    rh = col_floats(meas, "humidity_pct")
    td = col_floats(meas, "dew_point_c")
    ah = col_floats(meas, "abs_humidity_g_m3")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
    ax1.plot(x[:len(rh)], rh, marker="o", markersize=3, color="#1f77b4", label="Relative Humidity (%)")
    ax1.set_ylabel("RH (%)")
    ax1.legend(loc="upper left")
    ax1.set_title("DHT22 Measurements & Derived Psychrometrics Across Logged Reads")

    ax2.plot(x[:len(td)], td, marker="o", markersize=3, color="#d62728", label="Dew Point (°C)")
    ax2.plot(x[:len(ah)], ah, marker="s", markersize=3, color="#2ca02c", label="Abs. Humidity (g/m³)")
    ax2.set_xlabel("Measurement Index")
    ax2.set_ylabel("Value")
    ax2.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(out_dir / "dht22_step_response.png", dpi=150)
    plt.close(fig)

    # 3. ESP8266 free heap stability & uptime
    heap = col_floats(meas, "free_heap_b")
    uptime = col_floats(meas, "uptime_s")

    fig, ax1 = plt.subplots(figsize=(7.5, 4.0))
    ax1.plot(x[:len(heap)], heap, marker="o", markersize=3, color="#2ca02c", label="Free Heap (bytes)")
    ax1.set_xlabel("Measurement Index")
    ax1.set_ylabel("Free Heap (B)", color="#2ca02c")
    ax1.tick_params(axis="y", labelcolor="#2ca02c")
    ax1.set_title("ESP8266 Firmware Stability (Fixed-Buffer v2)")
    if heap:
        pad = max(500.0, (max(heap) - min(heap)) * 0.2)
        ax1.set_ylim(min(heap) - pad, max(heap) + pad)

    ax2 = ax1.twinx()
    ax2.plot(x[:len(uptime)], uptime, linestyle="--", color="#ff7f0e", label="Uptime (s)")
    ax2.set_ylabel("Uptime (s)", color="#ff7f0e")
    ax2.tick_params(axis="y", labelcolor="#ff7f0e")
    fig.tight_layout()
    fig.savefig(out_dir / "firmware_stability.png", dpi=150)
    plt.close(fig)

    print(f"Saved 3 PNG charts to {out_dir}")


if __name__ == "__main__":
    main()
