#!/usr/bin/env python3
"""Reads the RESULT line of every speed-sweep log, writes summary.csv and graphs."""
import csv, glob, os, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.expanduser("~/kiwi-gps-denied/results/speed_sweep")
FIELDS = {"time_s": r"\btime ([\d.]+) s", "path_m": r"\bpath ([\d.]+) m",
          "clearance_m": r"min clearance (-?[\d.]+) m", "error_m": r"final error ([\d.]+) m",
          "compute_mean_ms": r"compute ([\d.]+)/", "compute_max_ms": r"compute [\d.]+/([\d.]+) ms"}

rows = []
for log in sorted(glob.glob(os.path.join(OUT, "v*.log"))):
    name = os.path.basename(log)
    text = open(log, errors="replace").read()
    line = next((l for l in text.splitlines() if "RESULT:" in l), "")
    row = {"speed": float(name[1:].split("_")[0]), "log": name,
           "result": line.split("RESULT:")[1].split()[0] if line else "NO_RESULT"}
    for key, pattern in FIELDS.items():
        m = re.search(pattern, line)
        row[key] = float(m.group(1)) if m else None
    row["avg_speed"] = (round(row["path_m"] / row["time_s"], 2)
                        if row["path_m"] and row["time_s"] else None)
    rows.append(row)

if not rows:
    raise SystemExit("No logs found in " + OUT)
rows.sort(key=lambda r: (r["speed"], r["log"]))
with open(os.path.join(OUT, "summary.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=rows[0].keys())
    w.writeheader()
    w.writerows(rows)

plots = [("time_s", "Time taken (s)"), ("avg_speed", "Average speed (m/s)"),
         ("clearance_m", "Minimum clearance (m)"), ("path_m", "Path length (m)"),
         ("error_m", "Final error (m)"), ("compute_max_ms", "Max compute time (ms)")]
fig, axes = plt.subplots(3, 2, figsize=(11, 11))
for ax, (key, label) in zip(axes.flat, plots):
    for passed, colour, marker in ((True, "tab:green", "o"), (False, "tab:red", "x")):
        pts = [(r["speed"], r[key]) for r in rows
               if (r["result"] == "PASS") == passed and r[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), color=colour, marker=marker,
                       label="PASS" if passed else "not passed")
    ax.set_xlabel("Commanded speed (m/s)")
    ax.set_ylabel(label)
    ax.grid(True, alpha=0.3)
    if ax.has_data():
        ax.legend()
fig.tight_layout()
fig.savefig(os.path.join(OUT, "speed_sweep.png"), dpi=150)
for r in rows:
    print(f'{r["speed"]:>4} m/s  {r["result"]:<9} time {r["time_s"]} s  clearance {r["clearance_m"]} m')
print("saved summary.csv and speed_sweep.png in", OUT)
