#!/usr/bin/env python3
"""Check a sim run from its WPILOG: tracking error, setpoint feasibility, saturation, move times.

Usage: wpilog2json read LOG -e "NT:/Telemetry/Elevator/*" -x "NT:/Telemetry/Elevator/mechanism/*" > run.jsonl
       python3 tools/analyze_log.py run.jsonl
"""
import json, sys, bisect, collections
rows = [json.loads(l) for l in open(sys.argv[1])]
ser = collections.defaultdict(list)
for r in rows: ser[r["name"].removeprefix("NT:/Telemetry/Elevator/")].append((r["t"], r["value"]))
def at(name, t):  # last value at or before t
    s = ser[name]; i = bisect.bisect_right([x[0] for x in s], t) - 1
    return s[i][1] if i >= 0 else None
start = min(t for t, _ in ser["clprofile/move/plannedDuration"]) - 1e-6
end = max(t for t, _ in ser["clprofile/error/position"])
limitA = ser["limits/statorCurrent"][0][1]; budget = ser["limits/profileVolts"][0][1]
print(f"preset {ser['preset'][0][1]}  stator limit {limitA:.1f} A  profile volts {budget}  enabled {end-start:.1f} s")
for ch in ("clprofile", "trapezoid"):
    pl = ser[f"{ch}/move/plannedDuration"]; ac = ser[f"{ch}/move/actualDuration"]
    grid = [start + 0.005 * k for k in range(int((end - start) / 0.005))]
    errs = [abs(at(f"{ch}/error/position", t) or 0) for t in grid]
    viol = 0; worst = 0; n = 0; sat_i = sat_v = 0
    for t in grid:
        a = at(f"{ch}/setpoint/acceleration", t); hi = at(f"{ch}/limits/accelMax", t); lo = at(f"{ch}/limits/accelMin", t)
        if None in (a, hi, lo): continue
        n += 1; over = max(a - hi, lo - a, 0); worst = max(worst, over); viol += over > 1e-6
        i = abs(at(f"{ch}/current/stator", t)); v = abs(at(f"{ch}/volts/applied", t))
        sat_i += i > limitA - 0.5; sat_v += v > 11.95
    print(f"\n{ch}: worst |position error| {1000*max(errs):.2f} mm, mean {1000*sum(errs)/len(errs):.2f} mm")
    print(f"  setpoint accel outside the mechanism's limits: {viol}/{n} loops (worst by {worst:.2f} m/s^2)")
    print(f"  loops at stator limit: {sat_i}, loops with applied volts at the 12 V bus: {sat_v}")
    pairs = []
    for k, (tp, p) in enumerate(pl):
        nxt = pl[k + 1][0] if k + 1 < len(pl) else float("inf")
        hit = [a for ta, a in ac if tp < ta < nxt]
        pairs.append(f"{p:.3f}->{hit[0]:.3f}" if hit else f"{p:.3f}->(retargeted)")
    print("  moves, planned -> actual settle (s):", ", ".join(pairs[:7]))
phases = collections.Counter(v for _, v in ser["clprofile/phase"])
print("\nclprofile phases seen:", dict(phases))
