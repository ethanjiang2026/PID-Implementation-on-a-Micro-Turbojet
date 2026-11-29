import argparse
import csv
import os
import platform
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "sim.exe" if platform.system() == "Windows" else "sim")


def find_compiler():
    for cc in ("gcc", "clang", "cc"):
        if shutil.which(cc):
            return [cc]
    try:
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "cc"]
    except ImportError:
        sys.exit("No C compiler found. Run:  pip install ziglang   then try again.")


def compile_sim():
    cmd = find_compiler() + ["-O2", "-Wall", "-o", EXE, os.path.join(HERE, "sim.c")]
    if platform.system() != "Windows":
        cmd.append("-lm")
    print("Compiling:", " ".join(cmd))
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stderr)
        sys.exit("Compile failed. The error above points to the file and line.")
    if result.stderr.strip():
        print(result.stderr)  # warnings


def run_sim(gain):
    out = subprocess.run([EXE, str(gain)], capture_output=True, text=True, check=True).stdout
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(out.splitlines())]
    with open(os.path.join(HERE, "results.csv"), "w") as f:
        f.write(out)
    return rows


def settle_time(rows, key, t0, t1, band=200):
    """Seconds after t0 until the RPM stays within +/- band of the target (None if never)."""
    last_out = None
    for r in rows:
        if t0 <= r["t"] < t1 and abs(r[key] - r["target"]) > band:
            last_out = r["t"]
    if last_out is None:
        return 0.0
    return None if last_out > t1 - 0.5 else round(last_out - t0, 2)


def report(rows):
    step_t = next(r["t"] for r in rows if r["target"] != rows[0]["target"])
    dist_t = 25.0
    end_t = rows[-1]["t"]
    print(f"\n{'':22}{'Step settle':>14}{'Overshoot':>12}{'Peak pump':>12}{'Dist. dip':>12}")
    for name, rk, pk in (("Current controller", "rpm_old", "pump_old"), ("New PID", "rpm_pid", "pump_pid")):
        seg = [r for r in rows if step_t <= r["t"] < dist_t]
        st = settle_time(rows, rk, step_t, dist_t)
        over = max(r[rk] - r["target"] for r in seg)
        peak = max(r[pk] for r in seg) / 24
        dip = max(r["target"] - r[rk] for r in rows if r["t"] >= dist_t) if end_t > dist_t else 0
        st_txt = f"{st} s" if st is not None else "not settled"
        print(f"{name:22}{st_txt:>14}{max(over, 0):>10.0f} RPM{peak:>8.0f} us{dip:>8.0f} RPM")


def plot(rows, gain):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r["t"] for r in rows]
    OLD, PID, SEC, GRID = "#f47230", "#257de0", "#666666", "#e6e6e6"
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True, gridspec_kw={"height_ratios": [3, 2]})
    for a in (a1, a2):
        a.grid(axis="y", color=GRID, lw=0.8)
        a.set_axisbelow(True)
        for s in ("top", "right"):
            a.spines[s].set_visible(False)
    a1.plot(t, [r["target"] for r in rows], color=SEC, lw=1.2, ls=(0, (4, 3)), label="Target RPM")
    a1.plot(t, [r["rpm_old"] for r in rows], color=OLD, lw=2, label="Current controller")
    a1.plot(t, [r["rpm_pid"] for r in rows], color=PID, lw=2, label="New PID")
    a1.set_ylabel("Engine speed (RPM)")
    a1.legend(loc="lower right", frameon=False)
    a2.plot(t, [r["pump_old"] / 24 for r in rows], color=OLD, lw=2)
    a2.plot(t, [r["pump_pid"] / 24 for r in rows], color=PID, lw=2)
    a2.set_ylabel("Pump pulse (µs)")
    a2.set_xlabel("Time (s)")
    fig.suptitle(f"Current controller vs. new PID (engine gain {gain}x, illustrative model)", x=0.02, ha="left")
    fig.tight_layout()
    path = os.path.join(HERE, "result.png")
    fig.savefig(path, dpi=150, facecolor="white")
    print(f"\nGraph saved: {path}")
    return path


def open_file(path):
    try:
        if platform.system() == "Windows":
            os.startfile(path)  # type: ignore[attr-defined]
        elif platform.system() == "Darwin":
            subprocess.run(["open", path])
        else:
            subprocess.run(["xdg-open", path])
    except Exception:
        pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gain", type=float, default=1.0, help="engine fuel-to-RPM gain multiplier")
    ap.add_argument("--no-open", action="store_true", help="don't open the graph window")
    args = ap.parse_args()
    compile_sim()
    rows = run_sim(args.gain)
    report(rows)
    png = plot(rows, args.gain)
    if not args.no_open:
        open_file(png)