"""Summarize the closed-loop SDK bridge trace, using the Python replay as a reference."""
import argparse
import json
from pathlib import Path
import numpy as np


def report(bundle, folder):
    t = np.loadtxt(folder / "nominal.csv", skiprows=1, delimiter=",")
    if t.shape != (13000, 45) or not np.isfinite(t).all():
        raise ValueError("Incomplete or non-finite trace")
    if not (np.allclose(t[:, 0], np.arange(len(t)) / 500) and np.all(t[:, 4] == 25)):
        raise ValueError("Wrong timing or unexpected controller takeover")
    if np.any(np.diff(t[:, 3]) < 0) or np.any(np.diff(t[:, 2]) != 2):
        raise ValueError("Non-monotonic counters")
    with np.load(bundle / "results/trace.npz", allow_pickle=False) as z:
        ref = z["records"]
    if not np.allclose(t[:, 6:9], np.repeat(ref[:, 1:4], 10, axis=0), atol=1e-6):
        raise ValueError("Reference commands differ")
    phases = []
    for p in json.loads((bundle / "results/sim2sim.json").read_text())["phases"]:
        start, end = p["start"], p["end"]
        measured = t[(start + 25) * 10 : end * 10, 9:12].mean(axis=0)
        baseline = ref[start + 25 : end, 4:7].mean(axis=0)
        phases.append(dict(name=p["name"], start=start, end=end, command=p["command"],
                           mean=measured.tolist(), python=baseline.tolist(),
                           difference=(measured - baseline).tolist()))
    # These are sampled target changes and receiver inter-arrival ages. Neither
    # is a measurement of the physical actuator delay or the sender's exact rate.
    stats = dict(
        steps=1300, physics_steps=len(t), duration_s=26, wall_seconds=t[-1, 1] - t[0, 1] + .002,
        max_tilt_deg=t[:, 13].max(), min_height_m=t[:, 12].min(),
        nonidentical_targets=1 + int(np.any(np.diff(t[:, -12:], axis=0), axis=1).sum()),
        command_receive_hz=(t[-1, 3] - t[0, 3]) / (t[-1, 1] - t[0, 1]),
        command_age_ms_p99=np.percentile(t[:, 5], 99), command_age_ms_max=t[:, 5].max(),
        stop_speed_m_s=np.linalg.norm(t[-500:, 9:11], axis=1).mean(),
        first_target=t[0, -12:].tolist(), phases=phases)
    (folder / "sim2sim.json").write_text(json.dumps(stats, indent=2, allow_nan=False), encoding="utf8")
    sampled = t[9::10]
    records = np.column_stack([sampled[:, 0] + .002, sampled[:, 6:14]])
    np.savez_compressed(folder / "trace.npz", qpos=sampled[:, 14:33], records=records)
    print(json.dumps({k: v for k, v in stats.items() if k not in ("first_target", "phases")}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("folder", type=Path)
    report(**vars(parser.parse_args()))
