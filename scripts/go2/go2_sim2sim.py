"""Closed-loop MuJoCo test for the E1 deployment bundle. No network or hardware I/O."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from time import perf_counter
import mujoco as mj
import numpy as np
import onnxruntime as ort
import yaml

# Name, seconds, body forward / left / yaw rates. One run with no resets.
PLAN = [
    ("stand", 2, 0, 0, 0),
    ("forward", 3, 0.45, 0, 0),
    ("left", 3, 0, 0.25, 0),
    ("turn_left", 3, 0, 0, 0.60),
    ("curve", 3, 0.40, 0, -0.45),
    ("right", 3, 0, -0.25, 0),
    ("turn_right", 3, 0, 0, -0.6),
    ("back", 3, -0.30, 0, 0),
    ("stop", 3, 0, 0, 0),
]
ORDER = [
    "base_ang_vel",
    "projected_gravity",
    "velocity_commands",
    "joint_pos_rel",
    "joint_vel_rel",
    "last_action",
]
SDK = [leg + "_" + part for leg in ("FR", "FL", "RR", "RL") for part in ("hip", "thigh", "calf")]


def load(out):
    parity = json.loads((out / "results/parity.json").read_text())
    cfg = out / "params/deploy.yaml"
    model = out / "exported/policy.onnx"
    for path, field in ((cfg, "deploy_sha256"), (model, "onnx_sha256")):
        if hashlib.sha256(path.read_bytes()).hexdigest() != parity[field]:
            raise ValueError("File differs from export validation: " + str(path))
    c = yaml.safe_load(cfg.read_text())
    spec = c["observations"]
    if list(spec) != ORDER or any(s["history_length"] != 1 for s in spec.values()):
        raise ValueError("Unexpected observation layout")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model), opts, providers=["CPUExecutionProvider"])
    if (
        session.get_inputs()[0].name != "obs"
        or session.get_inputs()[0].shape != [1, 45]
        or session.get_outputs()[0].shape != [1, 12]
    ):
        raise ValueError("Expected obs[1,45] -> actions[1,12]")
    return c, session


def run(out, variant="stock"):
    c, session = load(out)
    m = mj.MjModel.from_xml_path(str(out / "sim/flat.xml"))
    # Diagnostic interventions only, never written to the robot XML or deployment config.
    if variant == "joint_drag":
        m.dof_frictionloss[6:] = 0.01
    elif variant == "joint_damping":
        m.dof_damping[6:] = 0.0
    elif variant == "rotor":
        m.dof_armature[6:] = 0.0
    elif variant == "foot_rolling":
        for leg in ("FR", "FL", "RR", "RL"):
            m.geom(leg).friction[2] = 0.0
    elif variant == "foot_torsion":
        for leg in ("FR", "FL", "RR", "RL"):
            m.geom(leg).friction[1] = 0.0
    elif variant == "point_contact":
        for leg in ("FR", "FL", "RR", "RL"):
            m.geom(leg).condim[0] = 3
    elif variant == "foot_slide":
        for leg in ("FR", "FL", "RR", "RL"):
            m.geom(leg).friction[0] = 1.0
    elif variant != "stock":
        raise ValueError(variant)
    d = mj.MjData(m)
    step = c["step_dt"]
    sub = round(step / m.opt.timestep)
    if not np.isclose(sub * m.opt.timestep, step) or step != 0.02:
        raise ValueError("Policy and physics time steps are not aligned")
    ids = np.array(c["joint_ids_map"], int)
    if [m.actuator(i).name for i in range(m.nu)] != SDK:
        raise ValueError("Unexpected motor names")
    joints = m.actuator_trnid[:, 0]
    names = [m.joint(i).name for i in joints[ids]]
    if names != [
        leg + "_" + part + "_joint"
        for part in ("hip", "thigh", "calf")
        for leg in ("FL", "FR", "RL", "RR")
    ]:
        raise ValueError("Wrong joint mapping")
    # MuJoCo qpos order, SDK actuator order and policy order are distinct.
    qi = m.jnt_qposadr[joints]
    vi = m.jnt_dofadr[joints]
    body = m.body("base_link").id
    neutral = np.array(c["default_joint_pos"])
    act = c["actions"]["JointPositionAction"]
    gain = np.array(act["scale"])
    low, high = np.array(act["clip"]).T
    spec = list(c["observations"].values())
    scale = np.concatenate([t["scale"] for t in spec])
    obs_lo, obs_hi = np.vstack([np.tile(t["clip"], (len(t["scale"]), 1)) for t in spec]).T
    ranges = c["commands"]["base_velocity"]["ranges"]
    bound = np.array([ranges[key] for key in ("lin_vel_x", "lin_vel_y", "ang_vel_z")])

    def advance(qdes, kp, kd):
        d.ctrl[:] = kp * (qdes - d.qpos[qi]) - kd * d.qvel[vi]
        mj.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or d.time <= 0:
            raise RuntimeError("Invalid dynamics")

    # Begin at the end of the repository's FixStand pose. Do not simulate getting up.
    stand = yaml.safe_load((out / "source/fsm.yaml").read_text())["FSM"]["FixStand"]
    d.qpos[qi] = stand["qs"][-1]
    d.qpos[2] = 0.32
    for _ in range(round(1 / m.opt.timestep)):
        advance(np.array(stand["qs"][-1]), np.array(stand["kp"]), np.array(stand["kd"]))
    t0 = d.time
    kp, kd = np.array(c["stiffness"]), np.array(c["damping"])
    prev = np.zeros(12, dtype=np.float32)
    des = np.empty(12)
    phases = []
    frames = []
    records = []
    inputs = []
    actions = []
    timings = []
    sensors = []
    contacts = 0
    floor = m.geom("floor").id
    for name, seconds, *ref in PLAN:
        cmd = np.array(ref, float)
        if (cmd < bound[:, 0]).any() or (cmd > bound[:, 1]).any():
            raise ValueError("Out-of-range command")
        start = len(frames)
        for _ in range(round(seconds / step)):
            mj.mj_forward(m, d)
            mat = d.xmat[body].reshape(3, 3)
            if variant == "stock":
                sensors.append(
                    np.concatenate(
                        [d.sensor("imu_quat").data, d.sensor("imu_gyro").data, d.qpos[qi], d.qvel[vi]]
                    )
                )
            raw = np.concatenate(
                [
                    d.sensor("imu_gyro").data,
                    -mat[2],
                    cmd,
                    d.qpos[qi[ids]] - neutral,
                    d.qvel[vi[ids]],
                    prev,
                ]
            )
            obs = (raw.clip(obs_lo, obs_hi) * scale).astype(np.float32)
            tic = perf_counter()
            prev = session.run(None, {"obs": obs[None]})[0][0]
            timings.append((perf_counter() - tic) * 1e3)
            if not np.isfinite(prev).all():
                raise RuntimeError("Invalid action")
            des[ids] = (gain * prev + act["offset"]).clip(low, high)
            inputs.append(obs)
            actions.append(prev.copy())
            for _ in range(sub):
                advance(des, kp, kd)
                for con in d.contact:
                    if floor in con.geom and body in m.geom_bodyid[con.geom]:
                        contacts += 1
            mj.mj_forward(m, d)
            R = d.xmat[body].reshape(3, 3)
            vel = R.T @ d.qvel[:3]
            tilt = float(np.degrees(np.arccos(R[2, 2].clip(-1, 1))))
            frames.append(d.qpos.copy())
            records.append([d.time - t0, *cmd, *vel[:2], d.qvel[5], d.qpos[2], tilt])
            if (
                contacts
                or tilt > 57.3
                or d.qpos[2] < 0.14
                or abs(d.time - t0 - len(frames) * step) > 1e-6
            ):
                raise RuntimeError(f"Instability at {name} {d.time - t0:.2f}s; run aborted")
        # Ignore only the initial 0.5 s of each segment for steady tracking.
        values = np.asarray(records[start + 25 :])[:, 4:7]
        phases.append(
            dict(
                name=name,
                start=start,
                end=len(frames),
                command=ref,
                mean=values.mean(0).tolist(),
                mae=np.abs(values - cmd).mean(0).tolist(),
            )
        )
    rows = np.asarray(records)
    res = out / "results"
    stats = dict(
        mujoco=mj.__version__,
        onnxruntime=ort.__version__,
        substeps=sub,
        policy_hz=50,
        seconds=round(rows[-1, 0], 4),
        steps=len(rows),
        base_contacts=contacts,
        peak_tilt_deg=float(rows[:, -1].max()),
        min_height_m=float(rows[:, -2].min()),
        stop_speed_final_second_mps=float(np.linalg.norm(rows[-50:, 4:6], axis=1).mean()),
        idle_yaw_rate_final_second_rad_s=float(np.abs(rows[-50:, 6]).mean()),
        inference_p99_ms=float(np.percentile(timings[10:], 99)),
        phases=phases,
    )
    if variant != "stock":
        return stats
    (res / "sim2sim.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf8")
    with (res / "trace.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow("time cmd_vx cmd_vy cmd_wz vx vy wz base_z tilt_deg".split())
        w.writerows(records)
    np.savez_compressed(
        res / "trace.npz", qpos=frames, records=rows, observations=inputs, actions=actions
    )
    np.savez_compressed(
        res / "sdk_fixture.npz",
        sensors=sensors,
        commands=rows[:, 1:4],
        observations=inputs,
        actions=actions,
    )
    print({k: v for k, v in stats.items() if k != "phases"})
    for p in phases:
        print(p["name"], p["command"], np.round(p["mean"], 3))

    return stats


def diagnose(out, stock):
    study = {"stock": stock}
    for var in (
        "joint_drag",
        "joint_damping",
        "rotor",
        "foot_rolling",
        "foot_torsion",
        "point_contact",
        "foot_slide",
    ):
        try:
            study[var] = run(out, var)
        except RuntimeError as err:
            study[var] = {"aborted": str(err)}
    (out / "results/sensitivity.json").write_text(json.dumps(study, indent=2) + "\n", encoding="utf8")
    for var, stats in study.items():
        print(
            var,
            stats.get("aborted")
            or [round(p["mean"][j], 3) for p, j in zip(stats["phases"][1:-1], [0, 1, 2, 0, 1, 2, 0])],
        )


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("out", type=Path)
    a.add_argument("--diagnose", action="store_true", help="Compare physics assumptions in memory only")
    args = a.parse_args()
    stock = run(args.out)
    if args.diagnose:
        diagnose(args.out, stock)
