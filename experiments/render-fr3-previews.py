"""Render the guide's silent previews with the course MJCF and position servos.

Run from the repository root with mujoco, numpy, and ffmpeg installed.
Set MUJOCO_GL=egl on a headless Linux host.
"""

import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
PUBLIC = ROOT / "browser-check" / "public"
OUTPUT = PUBLIC / "previews"
WIDTH, HEIGHT, FPS = 960, 540, 25


def load_render_model():
    xml = (PUBLIC / "fr3-browser.xml").read_text()
    # The preview floor is visual only and introduces no contact forces.
    floor = '<geom type="plane" size="0 0 .01" rgba=".22 .27 .32 1" contype="0" conaffinity="0"/>'
    xml = xml.replace("<worldbody>", f'<worldbody>{floor}<light pos="1 -2 4" dir="-1 2 -4"/>')
    assets = {path.name: path.read_bytes() for path in (PUBLIC / "assets").iterdir()}
    model = mujoco.MjModel.from_xml_string(xml, assets)
    model.vis.global_.offwidth = WIDTH
    model.vis.global_.offheight = HEIGHT
    return model


def fourier_controls(home, timestep):
    # Use the exact trajectory generator imported by the browser.
    script = """
import { FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC, fr3FourierReferenceAt } from './experiments/fr3-fourier-excitation.mjs';
const home = JSON.parse(process.argv[1]);
const step = Number(process.argv[2]);
const controls = Array.from({ length: Math.round(2 * Math.PI / (FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC * step)) },
  (_, index) => Array.from(fr3FourierReferenceAt(step * index, home).q));
process.stdout.write(JSON.stringify(controls));
"""
    result = subprocess.check_output(
        ["node", "--input-type=module", "-e", script, json.dumps(home.tolist()), str(timestep)],
        cwd=ROOT,
    )
    return np.array(json.loads(result))


def model_controls(home, timestep):
    times = np.arange(0, 8, timestep)
    phase = 2 * np.pi * times / 8
    # Slowly vary several joint position targets, as in the joint-slider demo.
    directions = [0.66, -0.20, 0.38, 0.17, -0.32, 0.09, 0.36]
    return home + (1 - np.cos(phase[:, None])) / 2 * directions


def render_clip(model, name, controls, speed, show_trace):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.1, 0, 0.49]
    camera.distance = 1.92
    camera.azimuth = 128
    camera.elevation = -25
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    steps_per_frame = round(speed / (FPS * model.opt.timestep))
    trace = [data.site("attachment_site").xpos.copy()]
    zero = np.zeros(3)
    rotation = np.eye(3).ravel()
    white = np.ones(4, dtype=np.float32)
    video = OUTPUT / f"{name}.mp4"
    encode = [
        "ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
        "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(video),
    ]
    with mujoco.Renderer(model, HEIGHT, WIDTH) as renderer, subprocess.Popen(encode, stdin=subprocess.PIPE) as process:
        for index, control in enumerate(controls, start=1):
            data.ctrl[:] = control
            mujoco.mj_step(model, data)
            if index % steps_per_frame:
                continue
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera, scene_option=options)
            if show_trace:
                trace.append(data.site("attachment_site").xpos.copy())
                scene = renderer.scene
                for start, end in zip(trace[:-1], trace[1:]):
                    geom = scene.geoms[scene.ngeom]
                    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_LINE, zero, zero, rotation, white)
                    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, 2, start, end)
                    scene.ngeom += 1
            process.stdin.write(renderer.render().tobytes())
        process.stdin.close()
        if process.wait() != 0:
            raise RuntimeError(f"Failed to encode {video}")
    subprocess.run([
        "ffmpeg", "-loglevel", "error", "-y", "-ss", "2", "-i", str(video),
        "-frames:v", "1", "-q:v", "3", str(video.with_suffix(".jpg")),
    ], check=True)


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    model = load_render_model()
    home = model.key("home").qpos.copy()
    render_clip(model, "fr3-excitation", fourier_controls(home, model.opt.timestep), 2, True)
    render_clip(model, "fr3-joints", model_controls(home, model.opt.timestep), 1, False)


if __name__ == "__main__":
    main()
