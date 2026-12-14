"""No DDS network connection. Use mock messages to exercise the actual listener."""
from pathlib import Path
import contextlib
import io
import json
import sys
import tempfile
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import numpy as np
import go2_shadow as shadow


def run(bundle):
    obs = shadow.Observer(bundle)
    shadow.check(obs, bundle)
    with np.load(bundle / "results/sdk_fixture.npz", allow_pickle=False) as z:
        state = z["sensors"][0]

    def sample(tick):
        return SimpleNamespace(
            tick=tick, imu_state=SimpleNamespace(quaternion=state[:4].copy(), gyroscope=state[4:7]),
            motor_state=[SimpleNamespace(q=a, dq=b) for a, b in zip(state[7:19], state[19:31])],
        )

    modules = {}
    for path in ("unitree_sdk2py.core.channel", "unitree_sdk2py.idl.unitree_go.msg.dds_"):
        parts = path.split(".")
        for i in range(1, len(parts)+1):
            name = ".".join(parts[:i])
            modules[name] = ModuleType(name)
    modules["unitree_sdk2py.idl.unitree_go.msg.dds_"].LowState_ = object
    channel = modules["unitree_sdk2py.core.channel"]
    channel.ChannelFactoryInitialize = lambda *_: None

    class Subscriber:
        def __init__(self, topic, kind):
            assert topic == "rt/lowstate"

        def Init(self, callback, queue):
            self.callback = callback
            clock.sub = self

        def Close(self):
            self.closed = True

    class Clock:
        now = 0.0
        count = 0
        perf_counter = staticmethod(shadow.time.perf_counter)

        def monotonic(self):
            return self.now

        def sleep(self, sec):
            self.now += max(.00001,sec)
            self.count += 1
            k = self.count
            if mode == "lost" and k > 5:
                return
            tick = dict(frozen=min(2,k), wrap=(0xFFFFFFF0+k)&0xFFFFFFFF, backwards=k if k<9 else 2).get(mode,k)
            packet = sample(tick)
            if mode == "invalid" and k == 8:
                packet.imu_state.quaternion[:] = 0
            self.sub.callback(packet)

    channel.ChannelSubscriber = Subscriber
    for mode, expected in [("normal","ok"), ("wrap","ok"), ("lost","stalled"), ("frozen","stalled"),
                           ("backwards","backwards"), ("invalid","Invalid sensor")]:
        clock = Clock()
        with patch.dict(sys.modules,modules), patch.object(shadow,"time",clock), tempfile.TemporaryDirectory() as d:
            dest = Path(d)/"mock.jsonl"
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    shadow.listen(obs,"mock",5,dest)
                status = "ok"
            except RuntimeError as exc:
                status = str(exc)
            assert clock.sub.closed and expected in status, (expected,status)
            summary = dest.with_suffix(".summary.json")
            assert summary.exists() == (expected == "ok")
            if summary.exists():
                report = json.loads(summary.read_text())
                assert report["samples"] >= 240 and report["max_tick_increment"] == 1
            print(mode,status)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
