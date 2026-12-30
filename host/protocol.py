import math

def parse_reply(line, request_id):
    fields = line.strip().split(",")
    if len(fields) < 2 or fields[1] != str(request_id):
        return None
    if fields[0] == "ERROR":
        raise ValueError(line.strip())
    if fields[0] != "DATA" or len(fields) != 5:
        return None
    try:
        t, h, age = float(fields[2]), float(fields[3]), int(fields[4])
    except ValueError as exc:
        raise ValueError("Malformed numeric data") from exc
    if not (math.isfinite(t) and math.isfinite(h)
            and -40 <= t <= 80 and 0 <= h <= 100
            and 0 <= age <= 5000):
        raise ValueError("Invalid or stale measurement")
    return dict(request_id=request_id, temperature_c=t,
                humidity_pct=h, sample_age_ms=age)
