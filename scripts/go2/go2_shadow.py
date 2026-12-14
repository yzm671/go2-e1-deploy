"""Go2 E1 offline replay or read-only LowState inference. Contains no command publisher."""

import argparse
import hashlib
import json
from pathlib import Path
import threading
import time
import numpy as np
import onnxruntime as ort
import yaml


class Observer:
    def __init__(self, root):
        conf = root / "params/deploy.yaml"
        policy = root / "exported/policy.onnx"
        refs = json.loads((root / "results/parity.json").read_text())
        for path, k in [(conf, "deploy_sha256"), (policy, "onnx_sha256")]:
            if hashlib.sha256(path.read_bytes()).hexdigest() != refs[k]:
                raise ValueError("File does not match export: " + str(path))
        c = yaml.safe_load(conf.read_text())
        self.order = np.array(c["joint_ids_map"], dtype=int)
        self.neutral = np.array(c["default_joint_pos"])
        self.dt = c["step_dt"]
        if self.order.tolist() != [3, 0, 9, 6, 4, 1, 10, 7, 5, 2, 11, 8] or self.dt != 0.02:
            raise ValueError("Unexpected motor map or timing")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.policy = ort.InferenceSession(str(policy), opts, providers=["CPUExecutionProvider"])

    def evaluate(self, packet, command, previous):
        if packet.shape != (31,) or not np.isfinite(packet).all():
            raise ValueError("Invalid IMU / joint packet")
        norm = np.linalg.norm(packet[:4])
        if not 0.98 < norm < 1.02:
            raise ValueError("Invalid IMU quaternion norm")
        w, x, y, z = packet[:4] / norm
        gravity = np.array([2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1])
        q = packet[7:19][self.order]
        dq = packet[19:31][self.order]
        # Independent reconstruction in SDK order, wxyz quaternion and body axes.
        obs = np.r_[packet[4:7], gravity, command, q - self.neutral, dq, previous].clip(-100, 100)
        obs[:3] *= 0.2
        obs[21:33] *= 0.05
        obs = obs.astype(np.float32)
        t0 = time.perf_counter()
        act = self.policy.run(None, {"obs": obs[None]})[0][0]
        elapsed = (time.perf_counter() - t0) * 1000
        if not np.isfinite(act).all():
            raise ValueError("Non-finite ONNX output")
        return obs, act, elapsed


def check(model, root):
    times = []
    with np.load(root / "results/sdk_fixture.npz", allow_pickle=False) as z:
        data, commands, ref, actions = [z[k] for k in ("sensors", "commands", "observations", "actions")]
    if not len(data) == len(commands) == len(ref) == len(actions) == 1300:
        raise ValueError("Truncated replay")
    max_obs = max_act = 0.0
    previous = np.zeros(12)
    for packet, cmd, expected, target in zip(data, commands, ref, actions):
        obs, act, ms = model.evaluate(packet, cmd, previous)
        # Teacher-force the recorded action history across inference runtimes.
        previous = target
        max_obs = max(max_obs, float(np.max(np.abs(obs - expected))))
        max_act = max(max_act, float(np.max(np.abs(act - target))))
        times.append(ms)
    if max_obs > 1e-5 or max_act > 1e-4:
        raise ValueError(f"Offline parity failed: {max_obs}, {max_act}")
    print(
        json.dumps(
            dict(
                mode="offline",
                steps=len(times),
                max_obs=max_obs,
                max_action=max_act,
                p99_ms=float(np.percentile(times[10:], 99)),
            )
        )
    )


def listen(model, iface, duration, destination):
    # Imported only for explicit opt-in read-only DDS operation.
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

    lock = threading.Lock()
    newest = None
    callback_times = []
    counters = []
    data_error = None
    progress = None

    def receive(msg):
        nonlocal newest, data_error, progress
        stamp = time.monotonic()
        tick = int(msg.tick)
        sample = np.asarray(
            [
                *msg.imu_state.quaternion,
                *msg.imu_state.gyroscope,
                *(m.q for m in msg.motor_state[:12]),
                *(m.dq for m in msg.motor_state[:12]),
            ],
            dtype=np.float64,
        )
        with lock:
            if sample.shape != (31,) or not np.isfinite(sample).all() or not 0.98 < np.linalg.norm(sample[:4]) < 1.02:
                data_error = "Invalid sensor sample"
                return
            if progress is not None:
                delta = (tick - counters[-1]) & 0xFFFFFFFF
                if stamp - progress > 0.1:
                    data_error = "LowState tick stalled or sample gap exceeded 100 ms"
                elif delta >= 0x80000000:
                    data_error = "LowState tick went backwards"
                elif delta:
                    progress = stamp
            else:
                progress = stamp
            callback_times.append(stamp)
            counters.append(tick)
            newest = (stamp, tick, sample)

    ChannelFactoryInitialize(0, iface)
    subscriber = ChannelSubscriber("rt/lowstate", LowState_)
    subscriber.Init(receive, 1)
    prev = np.zeros(12)
    observed = 0
    old_tick = None
    times = []
    ages = []
    gyro = []
    t0 = time.monotonic()
    next_read = t0
    try:
        with destination.open("x", encoding="utf8") as f:
            while time.monotonic() - t0 < duration:
                time.sleep(max(0, next_read - time.monotonic()))
                with lock:
                    state = newest
                    now = time.monotonic()
                    if data_error:
                        raise RuntimeError(data_error)
                    if progress is not None and now - progress > 0.1:
                        raise RuntimeError("LowState tick stalled")
                next_read = max(next_read + model.dt, now + model.dt / 2)
                if state is None:
                    if now - t0 > 3:
                        raise RuntimeError("No LowState received")
                    continue
                stamp, tick, packet = state
                if now - stamp > 0.1:
                    raise RuntimeError("LowState reception stalled")
                if old_tick == tick:
                    continue
                obs, prev, ms = model.evaluate(packet, np.zeros(3), prev)
                times.append(ms)
                ages.append(max(0, (now - stamp) * 1000))
                gyro.append(packet[4:7])
                line = dict(
                    time=now - t0,
                    tick=tick,
                    age_ms=max(0, (now - stamp) * 1000),
                    inference_ms=ms,
                    sensors=packet.tolist(),
                    observation=obs.tolist(),
                    predicted_action=prev.tolist(),
                )
                f.write(json.dumps(line, allow_nan=False) + "\n")
                old_tick = tick
                observed += 1
    finally:
        subscriber.Close()
    if data_error:
        raise RuntimeError(data_error)
    if observed < 2:
        raise RuntimeError("No changing samples")
    gaps = np.diff(callback_times) * 1000
    ticks = np.diff(np.array(counters, dtype=np.uint32))
    summary = dict(
        mode="read_only", samples=observed, callbacks=len(counters),
        callback_gap_ms_p50_p99_max=np.percentile(gaps, [50, 99, 100]).tolist(),
        duplicate_ticks=int(np.sum(ticks == 0)), max_tick_increment=int(ticks.max()),
        sampled_age_ms_p99=float(np.percentile(ages, 99)),
        inference_ms_p99=float(np.percentile(times, 99)),
        gyro_mean_rad_s=np.mean(gyro, axis=0).tolist(),
        gyro_std_rad_s=np.std(gyro, axis=0).tolist(),
    )
    with destination.with_suffix(".summary.json").open("x", encoding="utf8") as f:
        json.dump(summary, f, indent=2, allow_nan=False)
    print(json.dumps(summary, allow_nan=False))
    print(f"Recorded {observed} samples to {destination}. Read-only, no motor commands.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bundle", type=Path)
    p.add_argument("--interface", help="Opt in to receive LowState on this network interface")
    p.add_argument("--seconds", type=int, default=15, choices=range(5, 61), metavar="5..60")
    p.add_argument("--log", type=Path, default=Path("go2_read_only.jsonl"))
    args = p.parse_args()
    observer = Observer(args.bundle)
    check(observer, args.bundle)
    if args.interface:
        if args.log.exists() or args.log.with_suffix(".summary.json").exists():
            p.error("Use a new --log name to preserve previous results")
        listen(observer, args.interface, args.seconds, args.log)
