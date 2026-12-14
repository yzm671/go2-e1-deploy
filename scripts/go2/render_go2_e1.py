"""Render the recorded MuJoCo trajectory at real-time speed. Requires a CJK font."""

import argparse
import json
import os
import subprocess
from functools import lru_cache
from pathlib import Path
import imageio_ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, VIEW, FPS = 1280, 720, 540, 25
NAVY = "#0e2032"
LIGHT = "#edf5ff"
TEXT = "#afc6d6"
MINT = "#58e7bf"
GOLD = "#ffce86"
LABELS = {
    "stand": "站立",
    "forward": "向前行走",
    "left": "向左横移",
    "turn_left": "原地左转",
    "curve": "前进并右转",
    "right": "向右横移",
    "turn_right": "原地右转",
    "back": "后退",
    "stop": "停车",
}


@lru_cache(None)
def font(size, bold):
    path = os.environ.get(
        "GO2_CJK_FONT", "C:/Windows/Fonts/msyhbd.ttc" if bold else "C:/Windows/Fonts/msyh.ttc"
    )
    return ImageFont.truetype(path, size)


def draw_frame(im, idx, phases, records, track, yaw, caption="MuJoCo 平地仿真    ·    50 Hz"):
    dr = ImageDraw.Draw(im)

    def text(x, y, s, size, color=LIGHT, bold=False, anchor="lm"):
        dr.text((x, y), str(s), font=font(size, bold), fill=color, anchor=anchor)

    def signed(v):
        return f"{v:+.2f}" if abs(v) >= 0.005 else "0.00"

    num, p = next((i, p) for i, p in enumerate(phases) if p["start"] <= idx < p["end"])
    dr.rectangle((0, 0, W, 65), fill=NAVY)
    text(28, 31, "Go2", 32, MINT, True)
    text(122, 33, "E1   /   26,700", 22, LIGHT, True)
    text(351, 33, caption, 20, TEXT)
    text(W - 28, 33, f"{records[idx, 0]:05.2f}   /   {len(records) / 50:.0f} s", 21, LIGHT, True, "rm")
    dr.rounded_rectangle((24, 88, 251, 144), 12, fill=NAVY)
    text(42, 115, f"{num + 1:02d}", 21, MINT, True)
    text(97, 115, LABELS[p["name"]], 24, LIGHT, True)
    # Fixed world frame. Only the past trajectory is shown.
    x0, y0 = 1052, 87
    dr.rounded_rectangle((x0, y0, 1255, 245), 12, fill=NAVY)
    text(x0 + 15, y0 + 22, "俯视轨迹", 17, TEXT)
    for u in range(4):
        dr.line((x0 + 25 + u * 50, y0 + 45, x0 + 25 + u * 50, y0 + 143), fill="#223b52")
    for u in range(3):
        dr.line((x0 + 16, y0 + 45 + u * 49, x0 + 186, y0 + 45 + u * 49), fill="#223b52")
    dr.line(track[: idx + 1], fill=MINT, width=3)
    x, y = track[idx]
    a = yaw[idx]
    pts = [
        (x + r * np.cos(a + t), y - r * np.sin(a + t))
        for r, t in ((12, 0), (8, 2.35), (5, np.pi), (8, -2.35))
    ]
    dr.polygon(pts, fill=GOLD)
    dr.rectangle((0, 605, W, H), fill=NAVY)
    dr.rectangle((0, 601, W, 606), fill="#466177")
    dr.rectangle((0, 601, W * (idx + 1) / len(records), 606), fill=MINT)
    for phase in phases[1:]:
        k = phase["start"] * W / len(records)
        dr.rectangle((k - 1, 601, k + 1, 606), fill=NAVY)
    text(28, 638, "目标", 18, GOLD, True)
    text(28, 681, "实测  0.2 s 均值", 18, MINT, True)
    mean = records[max(0, idx - 9) : idx + 1, 4:7].mean(0)
    for i, (title, unit) in enumerate([("前向", "m/s"), ("横向", "m/s"), ("转向", "rad/s")]):
        x = 200 + 357 * i
        dr.line((x, 626, x, 702), fill="#37526c", width=2)
        text(x + 24, 644, title, 24, LIGHT, True)
        text(x + 24, 682, unit, 18, TEXT)
        text(x + 300, 635, signed(records[idx, 1 + i]), 21, GOLD, True, "rm")
        text(x + 300, 680, signed(mean[i]), 34, MINT, True, "rm")
    return im


def render(out, preview, loopback=None):
    folder = loopback if loopback is not None else out / "results"
    title = "C++  /  DDS  /  MuJoCo    ·    回环仿真" if loopback else "MuJoCo 平地仿真    ·    50 Hz"
    info = json.loads((folder / "sim2sim.json").read_text())
    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        poses, records = z["qpos"], z["records"]
    assert len(poses) == info["steps"] and len(poses) % 2 == 0
    m = mj.MjModel.from_xml_path(str(out / "sim/flat.xml"))
    d = mj.MjData(m)
    m.vis.headlight.diffuse[:] = 0.36
    m.vis.headlight.specular[:] = 0.08
    m.mat_specular[:] = 0.13
    m.mat_rgba[m.mat("metal").id, :3] = (0.68, 0.73, 0.77)
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    cam = mj.MjvCamera()
    cam.distance = 1.83
    cam.elevation = -20
    w, x, y, z = poses[:, 3:7].T
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    xy = poses[:, :2]
    mid = 0.5 * (xy.min(0) + xy.max(0))
    track = list(map(tuple, ((xy - mid) * [89, -89] + [1154, 181]).round().astype(int)))
    proc = None
    if not preview:
        args = [
            imageio_ffmpeg.get_ffmpeg_exe(),
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{W}x{H}",
            "-r",
            str(FPS),
            "-i",
            "-",
            "-an",
            "-vcodec",
            "libx264",
            "-threads",
            "4",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "17",
            "-preset",
            "fast",
            "-movflags",
            "+faststart",
            str(folder / ("Go2_E1_CPP_DDS.mp4" if loopback else "Go2_E1_MuJoCo.mp4")),
        ]
        proc = subprocess.Popen(args, stdin=subprocess.PIPE)
    try:
        with mj.Renderer(m, height=VIEW, width=W) as renderer:
            for idx in [183, 489, 1201] if preview else range(1, len(poses), 2):
                d.qpos[:] = poses[idx]
                mj.mj_forward(m, d)
                sl = slice(max(0, idx - 9), idx + 10)
                cam.lookat[:] = [*xy[sl].mean(0), 0.19]
                cam.azimuth = 121 + np.rad2deg(yaw[sl].mean()) * 0.63
                renderer.update_scene(d, camera=cam, scene_option=opt)
                im = Image.new("RGB", (W, H), NAVY)
                im.paste(Image.fromarray(renderer.render()), (0, 65))
                draw_frame(im, idx, info["phases"], records, track, yaw, title)
                if preview:
                    im.save(folder / f"frame_{idx}.png")
                else:
                    proc.stdin.write(im.tobytes())
                    if idx % 200 == 1:
                        print("step", idx, flush=True)
    finally:
        if proc is not None:
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError("Video encoder failed")


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("out", type=Path)
    a.add_argument("--preview", action="store_true")
    a.add_argument("--loopback", type=Path, help="Directory of the C++ loopback report and trace")
    render(**vars(a.parse_args()))
