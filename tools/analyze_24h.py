#!/usr/bin/env python3
"""
analyze_24h.py - metrics for the 24 h field test (standard library only, no pip install needed).

Input : CSV exported from the ThingsBoard dashboard (Timeseries table / chart -> download icon),
        wide format: one timestamp column and one column per telemetry key.
        Useful keys: link_frames, link_lost, link_bad, dust, ai_pred_dust, uptime_s,
        node_online, mqtt_reconnects, wifi_drops, buffered
Output: a table on screen and metrics_summary.csv (mean / min / max over the 1-hour rounds)

Usage : python analyze_24h.py export.csv
        python analyze_24h.py export.csv --start "2026-12-08 09:00" --end "2026-12-09 09:00" --window 60
        python analyze_24h.py export.csv --map dust="PM2.5" --map ai_pred_dust="AI forecast"
        (--start/--end are in the same time zone as the CSV; --map when your column names differ from the keys)

Metrics
  1  packet delivery rate node -> gateway   = frames / (frames + lost)   (link_frames, link_lost)
  2  data completeness gateway -> cloud     = received samples / expected samples (10 s period)
  3  AI forecast error of dust (15 min)     = |ai_pred_dust(t) - dust(t + 15 min)|, vs. the naive "no change" forecast
  4  uptime                                 = restarts (uptime_s going down) and availability (time without a gap > 60 s)
  Latency is not measured by the current firmware (it would need a timestamp in the node frame).
"""
import argparse, csv, math, statistics, sys
from datetime import datetime, timedelta, timezone

PERIOD_S = 10          # gateway publishes every 10 s
GAP_S = 60             # a hole longer than this counts as downtime
HORIZON_S = 15 * 60    # AI forecast horizon

FORMATS = ["%Y-%m-%d %H:%M:%S", "%Y-%m-%dT%H:%M:%S", "%Y-%m-%d %H:%M:%S.%f", "%d/%m/%Y %H:%M:%S",
           "%m/%d/%Y %H:%M:%S", "%Y-%m-%d %H:%M", "%d/%m/%Y %H:%M", "%Y/%m/%d %H:%M:%S"]


def parse_time(s):
    s = s.strip().strip('"')
    try:
        v = float(s)
        if v > 1e11:
            v /= 1000.0
        return datetime.fromtimestamp(v, tz=timezone.utc).replace(tzinfo=None)
    except ValueError:
        pass
    for f in FORMATS:
        try:
            return datetime.strptime(s, f)
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(s.replace("Z", "+00:00")).replace(tzinfo=None)
    except ValueError:
        return None


def to_float(s):
    try:
        v = float(s.strip().strip('"').replace(",", "."))
        return None if math.isnan(v) else v
    except (ValueError, AttributeError):
        return None


def load(path, mapping):
    with open(path, newline="", encoding="utf-8-sig") as f:
        text = f.read()
    try:
        dialect = csv.Sniffer().sniff(text[:4096], delimiters=",;\t")
    except csv.Error:
        dialect = csv.excel
    rows = list(csv.reader(text.splitlines(), dialect))
    header = [h.strip().strip('"') for h in rows[0]]
    lower = [h.lower() for h in header]

    def find(key):
        want = mapping.get(key, key).lower()
        for i, h in enumerate(lower):
            if h == want:
                return i
        for i, h in enumerate(lower):
            if want in h:
                return i
        return None

    tcol = next((i for i, h in enumerate(lower) if "time" in h or "date" in h or h == "ts"), 0)
    cols = {k: find(k) for k in ["link_frames", "link_lost", "link_bad", "dust", "ai_pred_dust", "uptime_s",
                                 "node_online", "mqtt_reconnects", "wifi_drops", "buffered"]}
    recs = []
    for r in rows[1:]:
        if len(r) <= tcol:
            continue
        t = parse_time(r[tcol])
        if t is None:
            continue
        d = {"t": t}
        for k, i in cols.items():
            d[k] = to_float(r[i]) if i is not None and i < len(r) else None
        recs.append(d)
    recs.sort(key=lambda d: d["t"])
    return recs, header, cols


def series(recs, key):
    return [(d["t"], d[key]) for d in recs if d.get(key) is not None]


def windows(recs, minutes):
    if not recs:
        return []
    start = recs[0]["t"].replace(second=0, microsecond=0)
    step = timedelta(minutes=minutes)
    out, t0, i = [], start, 0
    end = recs[-1]["t"]
    while t0 <= end:
        t1 = t0 + step
        chunk = []
        while i < len(recs) and recs[i]["t"] < t1:
            chunk.append(recs[i])
            i += 1
        out.append((t0, t1, chunk))
        t0 = t1
    return out


def delta_counter(vals):
    """sum of increases of a cumulative counter; a decrease means the device restarted (counter restarts at 0)"""
    total, prev = 0.0, None
    for v in vals:
        if prev is not None:
            total += (v - prev) if v >= prev else v
        prev = v
    return total


def stats(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None
    return statistics.mean(xs), min(xs), max(xs)


def fmt(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--window", type=int, default=60, help="round length in minutes (default 60)")
    ap.add_argument("--start", help='only use data from this time, e.g. "2026-12-08 09:00"')
    ap.add_argument("--end", help="only use data until this time")
    ap.add_argument("--map", action="append", default=[], metavar="key=column")
    ap.add_argument("--out", default="metrics_summary.csv")
    a = ap.parse_args()
    mapping = dict(m.split("=", 1) for m in a.map)

    recs, header, cols = load(a.csv, mapping)
    if a.start:
        recs = [d for d in recs if d["t"] >= parse_time(a.start)]
    if a.end:
        recs = [d for d in recs if d["t"] <= parse_time(a.end)]
    if len(recs) < 10:
        sys.exit("Too few rows after reading/filtering. Columns found: " + ", ".join(header))
    missing = [k for k, i in cols.items() if i is None]
    span = (recs[-1]["t"] - recs[0]["t"]).total_seconds()
    print(f"{len(recs)} rows, {recs[0]['t']} -> {recs[-1]['t']} ({span / 3600:.1f} h)")
    if missing:
        print("columns not found (those metrics are skipped):", ", ".join(missing))
    print()

    wins = windows(recs, a.window)
    summary = []   # (name, unit, mean, min, max, note)

    # 1. packet delivery rate node -> gateway
    pdr = []
    if cols["link_frames"] is not None:
        for t0, t1, ch in wins:
            fr = delta_counter([d["link_frames"] for d in ch if d["link_frames"] is not None])
            lo = delta_counter([d["link_lost"] for d in ch if d["link_lost"] is not None]) if cols["link_lost"] is not None else None
            if lo is not None and fr + lo > 0:
                pdr.append(100.0 * fr / (fr + lo))
            elif lo is None and fr > 0:
                pdr.append(min(100.0, 100.0 * fr / (a.window * 60 / PERIOD_S)))   # fallback: frames vs. expected
        s = stats(pdr)
        note = "frames/(frames+lost)" if cols["link_lost"] is not None else "frames vs. expected (link_lost missing)"
        if s:
            summary.append(("Packet delivery rate node->gateway", "%", *s, note))

    # 2. data completeness gateway -> cloud
    comp = []
    for t0, t1, ch in wins:
        if (t1 - t0).total_seconds() > (recs[-1]["t"] - t0).total_seconds() + PERIOD_S * 3:
            continue   # last, incomplete round
        comp.append(min(100.0, 100.0 * len(ch) / (a.window * 60 / PERIOD_S)))
    s = stats(comp)
    if s:
        summary.append(("Data completeness gateway->cloud", "%", *s, f"samples / expected ({PERIOD_S} s period)"))

    # 3. AI forecast error (dust, 15 min)
    pred = series(recs, "ai_pred_dust")
    real = series(recs, "dust")
    ai_win, naive_win, all_err, all_naive = [], [], [], []
    if pred and real:
        rt = [t for t, _ in real]
        import bisect
        pairs = []
        for t, p in pred:
            target = t + timedelta(seconds=HORIZON_S)
            k = bisect.bisect_left(rt, target)
            best = None
            for j in (k - 1, k):
                if 0 <= j < len(rt) and abs((rt[j] - target).total_seconds()) <= 60:
                    if best is None or abs((rt[j] - target).total_seconds()) < abs((rt[best] - target).total_seconds()):
                        best = j
            if best is not None:
                now_dust = next((v for tt, v in reversed(real) if tt <= t), None)
                pairs.append((t, p, real[best][1], now_dust))
        for t0, t1, _ in wins:
            e = [abs(p - r) for t, p, r, n in pairs if t0 <= t < t1]
            nv = [abs(n - r) for t, p, r, n in pairs if t0 <= t < t1 and n is not None]
            if len(e) >= 30:
                ai_win.append(statistics.mean(e))
                if nv:
                    naive_win.append(statistics.mean(nv))
        all_err = [p - r for _, p, r, _ in pairs]
        all_naive = [n - r for _, _, r, n in pairs if n is not None]
        s = stats(ai_win)
        if s:
            summary.append(("AI dust forecast error, MAE (15 min)", "ug/m3", *s, f"{len(pairs)} forecast/actual pairs"))
        s = stats(naive_win)
        if s:
            summary.append(("Naive 'no change' forecast, MAE", "ug/m3", *s, "baseline to compare with the AI"))

    # 4. uptime
    up = series(recs, "uptime_s")
    restarts = sum(1 for (t0, v0), (t1, v1) in zip(up, up[1:]) if v1 < v0) if up else None
    gaps = []
    for d0, d1 in zip(recs, recs[1:]):
        g = (d1["t"] - d0["t"]).total_seconds()
        if g > GAP_S:
            gaps.append(g)
    avail = 100.0 * (1 - sum(gaps) / span) if span > 0 else None
    av_win = []
    for t0, t1, ch in wins:
        if len(ch) > 1:
            gs = sum(max(0, (b["t"] - c["t"]).total_seconds()) for c, b in zip(ch, ch[1:]) if (b["t"] - c["t"]).total_seconds() > GAP_S)
            av_win.append(100.0 * (1 - gs / a.window / 60))
        elif not ch:
            av_win.append(0.0)
    s = stats(av_win)
    if s:
        summary.append(("Availability (no gap > 60 s)", "%", *s, f"overall {avail:.2f} %, {len(gaps)} gaps, longest {max(gaps) / 60 if gaps else 0:.1f} min"))

    # print
    print(f"{'Metric':42s} {'unit':6s} {'mean':>9s} {'min':>9s} {'max':>9s}   note")
    for name, unit, m, lo, hi, note in summary:
        print(f"{name:42s} {unit:6s} {fmt(m):>9s} {fmt(lo):>9s} {fmt(hi):>9s}   {note}")
    print()
    if all_err:
        print(f"AI bias (forecast - actual): {statistics.mean(all_err):+.2f} ug/m3, "
              f"RMSE {math.sqrt(statistics.mean(e * e for e in all_err)):.2f}"
              + (f"  | naive RMSE {math.sqrt(statistics.mean(e * e for e in all_naive)):.2f}" if all_naive else ""))
    if restarts is not None:
        print(f"Restarts seen in uptime_s: {restarts}")
    for k in ("mqtt_reconnects", "wifi_drops"):
        v = series(recs, k)
        if v:
            print(f"{k}: {v[-1][1]:.0f} at the end of the data")
    print(f"Rounds used: {len(wins)} x {a.window} min")

    with open(a.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["metric", "unit", "mean", "min", "max", "note"])
        for name, unit, m, lo, hi, note in summary:
            w.writerow([name, unit, f"{m:.3f}", f"{lo:.3f}", f"{hi:.3f}", note])
    print(f"\nWritten: {a.out}")


if __name__ == "__main__":
    main()
