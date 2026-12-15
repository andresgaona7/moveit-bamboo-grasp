#!/usr/bin/env python3
"""Plot a reachability CSV (x, y, z, success, failed_stage) as a 3D map.

    python3 plot_reachability.py reachability.csv [-o map.png]

Green: the full pick-and-place planned at that bamboo position. Red: it didn't.
Also prints the box that contains every success and a count of failures by stage.
Needs only matplotlib.
"""
import argparse
import csv
from collections import Counter


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return [
        (float(r["x"]), float(r["y"]), float(r["z"]), r["success"] == "1", r.get("failed_stage", ""))
        for r in rows
    ]


def summarize(cells):
    ok = [c for c in cells if c[3]]
    print(f"{len(ok)} of {len(cells)} positions planned the full task")
    if ok:
        for i, axis in enumerate("xyz"):
            vals = [c[i] for c in ok]
            print(f"  successes span {axis} = {min(vals):.2f}..{max(vals):.2f} m")
    stages = Counter(c[4] or "(no stage reported)" for c in cells if not c[3])
    for stage, n in stages.most_common():
        print(f"  failed at {stage}: {n}")


def plot(cells, out):
    import matplotlib

    if out:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(projection="3d")
    for success, color, label, alpha in ((False, "tab:red", "failed", 0.15), (True, "tab:green", "planned", 0.8)):
        pts = [c for c in cells if c[3] == success]
        if pts:
            ax.scatter([p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts],
                       c=color, s=40, alpha=alpha, label=label, depthshade=False)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title("Task-level reachability: full pick-and-place")
    ax.legend(loc="upper left")
    if out:
        fig.savefig(out, dpi=150, bbox_inches="tight")
        print(f"saved {out}")
    else:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("-o", "--output", help="save to an image instead of opening a window")
    ap.add_argument("--no-plot", action="store_true", help="print the summary only")
    args = ap.parse_args()
    cells = load(args.csv)
    summarize(cells)
    if not args.no_plot:
        plot(cells, args.output)


if __name__ == "__main__":
    main()
