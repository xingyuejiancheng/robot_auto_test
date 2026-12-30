"""Render a measured A12 mission with EGL and FFmpeg. Body transforms come from Gazebo."""

import argparse
import subprocess
import time
from math import radians, tan
from pathlib import Path

import moderngl as gl
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .field_scene import (
    SHOTS,
    Mesh,
    camera,
    movie_time,
    read_mission,
    sample,
    scenery,
    transforms,
    vertices,
)

SHADERS = Path(__file__).with_name("field")


def unit(a):
    return a / np.linalg.norm(a)


def aim(eye, center):
    forward = unit(center - eye)
    right = unit(np.cross(forward, (0, 0, 1)))
    rot = np.array([right, np.cross(right, forward), -forward])
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = -rot @ eye
    return m


def view(eye, center, fov, aspect):
    near = 0.16 if np.linalg.norm(eye - center) < 15 else 1.9
    far = 1500.0
    f = 1 / tan(radians(fov) / 2)
    return np.array(
        [
            [f / aspect, 0, 0, 0],
            [0, f, 0, 0],
            [0, 0, (near + far) / (near - far), 2 * near * far / (near - far)],
            [0, 0, -1, 0],
        ]
    ) @ aim(eye, center)


def shadow(center, sun, radius, res):
    # Stabilise world-space shadow texels as the follow camera moves.
    light = aim(sun, np.zeros(3))
    target = light[:3, :3] @ center
    target[:2] = np.round(target[:2] * res / (2 * radius)) * (2 * radius) / res
    light[:3, 3] = -target
    return np.diag([1 / radius, 1 / radius, -1 / 140, 1]) @ light


def matrix(u, m):
    u.write(m.T.astype("f4").tobytes())


class Stage:
    def __init__(self, run, detail, width, height, res=2048, aa=1):
        self.run = run
        self.ctx = ctx = gl.create_standalone_context(backend="egl")
        self.size = (width * aa, height * aa)
        self.width, self.height = width, height
        self.res = res
        self.sun = unit(np.array([-0.53, -0.78, 1.0]))
        self.program = p = ctx.program(
            vertex_shader="#version 330\n" + (SHADERS / "scene.vert").read_text(),
            fragment_shader="#version 330\n" + (SHADERS / "scene.frag").read_text(),
        )
        self.depth = d = ctx.program(
            vertex_shader="""#version 330
          in vec3 position; uniform mat4 model; uniform mat4 light;
          void main(){gl_Position=light*model*vec4(position,1.);}""",
            fragment_shader="#version 330\nvoid main(){}",
        )
        self.geometry = {}
        meshes = scenery(run, detail)
        dome = Mesh()
        dome.box("888888", 0, 0, 0, 1350, 1350, 1350)
        meshes["sky"] = vertices(dome)
        meshes["sky"][:, 9] = 6
        for name, arr in meshes.items():
            buf = ctx.buffer(arr.tobytes())
            casting = buf
            if name == "apron":
                tris = arr.reshape((-1, 3, 10))
                casting = ctx.buffer(
                    tris[np.max(tris[:, :, 2], axis=1) > 0.075].tobytes()
                )
            self.geometry[name] = (
                ctx.vertex_array(
                    p,
                    [(buf, "3f 3f 3f 1f", "position", "normal", "albedo", "material")],
                ),
                ctx.vertex_array(d, [(casting, "3f 28x", "position")]),
            )
        self.texture = ctx.depth_texture((res, res))
        self.texture.repeat_x = self.texture.repeat_y = False
        self.texture.compare_func = "<="
        self.shadow = ctx.framebuffer(depth_attachment=self.texture)
        self.image = ctx.simple_framebuffer(self.size, components=3)
        self.noise = ctx.texture(
            (256, 256),
            1,
            np.random.default_rng(1212).integers(0, 256, 65536, dtype="u1").tobytes(),
        )
        self.noise.filter = (gl.LINEAR, gl.LINEAR)
        p["sun"].value = tuple(self.sun)
        p["depthMap"].value = 0
        p["noiseTex"].value = 1
        ctx.enable(gl.DEPTH_TEST)

    def render(self, f, index):
        eye, center, fov = camera(f, index)
        scene = list(transforms(f, self.run, index in (6, 9)))
        light = shadow(
            center, self.sun, 33 if np.linalg.norm(eye - center) < 19 else 82, self.res
        )
        self.shadow.use()
        self.shadow.clear(depth=1.0)
        matrix(self.depth["light"], light)
        for name, m in scene:
            if not name.startswith("plan"):
                matrix(self.depth["model"], m)
                self.geometry[name][1].render()
        self.image.use()
        self.image.clear(0.6, 0.76, 0.88)
        self.texture.use(0)
        self.noise.use(1)
        p = self.program
        matrix(p["light"], light)
        matrix(p["viewProjection"], view(eye, center, fov, self.width / self.height))
        p["eye"].value = tuple(eye)
        p["tug"].value = tuple(f["state"][:3])
        p["jet"].value = tuple(f["state"][6:])
        for name, m in scene + [("sky", np.eye(4))]:
            matrix(p["model"], m)
            self.geometry[name][0].render()
        frame = Image.frombytes(
            "RGB", self.size, self.image.read(components=3), "raw", "RGB", 0, -1
        )
        if frame.size != (self.width, self.height):
            frame = frame.resize((self.width, self.height), Image.Resampling.LANCZOS)
        return frame


class Display:
    """Small bilingual readout. Labels follow the measured state transitions."""

    def __init__(self, width, height, cn):
        self.w, self.h = width, height
        self.k = width / 1440
        self.text = {}
        for size in (17, 19, 20, 23, 25, 31):
            self.text[size] = ImageFont.truetype(str(cn), round(size * self.k), index=2)
        self.mono = ImageFont.truetype(
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", round(19 * self.k)
        )
        self.base = Image.new("RGBA", (width, height))
        draw = ImageDraw.Draw(self.base)
        for y in range(round(158 * self.k)):
            a = round(211 * (1 - y / (158 * self.k)) ** 1.38)
            draw.line((0, height - 1 - y, width, height - 1 - y), fill=(5, 16, 27, a))
        self.ink = "#ffffff"
        self.teal = "#7df2d7"
        self.yellow = "#ffd075"

        def px(v):
            return round(v * self.k)

        draw.rounded_rectangle(
            (px(34), px(28), px(432), px(78)), radius=px(8), fill=(9, 24, 42, 207)
        )
        draw.ellipse((px(51), px(47), px(61), px(57)), fill=self.teal)
        draw.text(
            (px(74), px(51)),
            "A12   →   B15      /      Gazebo  机坪仿真",
            font=self.text[20],
            anchor="lm",
            fill=self.ink,
        )
        draw.rounded_rectangle(
            (width - px(242), px(28), width - px(34), px(78)),
            radius=px(8),
            fill=(9, 24, 42, 207),
        )

    def apply(self, pic, f, index, end):
        def px(v):
            return round(v * self.k)

        draw = ImageDraw.Draw(pic)
        pic.paste(self.base, (0, 0), self.base)

        def text(x, y, label, font=19, color=None, anchor="lm"):
            draw.text(
                (px(x), px(y)),
                label,
                font=self.text[font] if font else self.mono,
                anchor=anchor,
                fill=color or self.ink,
            )

        t = f["t"]
        text(1302, 52, f"SIM  {t:05.1f} s", 0, self.teal, "mm")
        titles = {
            "APPROACH": "视觉接近",
            "CLAMP": "双侧夹爪合拢",
            "LIFT": "前轮举升",
            "PUSH": "转弯推出",
            "LOWER": "前轮落地",
            "OPEN": "释放前轮",
            "RETREAT": "自主撤离",
        }
        title = titles[f["phase"]]
        cue = "航空器地面保障  /  无杆牵引"
        if index == 4 or index == 5:
            title = (
                "等待地勤人员通过"
                if f["hold"] and t > 27
                else "恢复原路径"
                if t > 50
                else "监测机尾通道"
            )
            cue = "尾部相机与激光联合检测"
        if index == 6 or index == 9:
            title = (
                "道路封闭，停车重规划"
                if f["replan"]
                else ("换向绕行" if t >= 59.9 else "原路径")
            )
            cue = "后轴规划线    红色虚线为原路径" + (
                "    青色为新路径" if t >= 59.9 else ""
            )
        if index == 7:
            title = (
                "停稳换向"
                if abs(f["speed"]) < 0.1
                else ("前行调整" if f["speed"] > 0 else "倒车推出")
            )
        if index == 11:
            cue = "目标后轴位姿   (−95, −35) m   ·   45°"
            title = "目标机位对准"
        if index == 12:
            cue = "双轮接地后才允许释放"
        if index == 14:
            cue = "牵引车与飞机前轮分离"
        if t > end - 0.78:
            title = "作业完成"
        text(42, 716, title, 31)
        text(42, 756, cue, 19, "#e1e9ee")
        for x, label, value in [
            (971, "车速", f"{abs(f['speed']):.2f} m/s"),
            (1158, "前轮离地", f"{max(0, f['height']) * 1000:.0f} mm"),
            (1344, "铰接角", f"{f['angle']:+.1f}°"),
        ]:
            text(x, 715, label, 17, "#deebf1", "mm")
            text(x, 750, value, 25, self.ink, "mm")
        draw.line((px(42), px(788), px(1398), px(788)), fill="#8f9faa", width=px(3))
        draw.line(
            (px(42), px(788), px(42 + 1356 * t / end), px(788)),
            fill=self.teal,
            width=px(4),
        )
        return pic


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--detail", type=Path, help="Companion assets/airliner folder for LOD0"
    )
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--fps", type=int, default=24)
    parser.add_argument(
        "--samples",
        action="store_true",
        help="Render a contact sheet instead of a movie",
    )
    parser.add_argument(
        "--font",
        type=Path,
        default=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    )
    args = parser.parse_args()
    run = read_mission(args.folder)
    w, h = args.width, args.width * 9 // 16
    if w % 32 or w < 640:
        parser.error("Width must be a multiple of 32, at least 640 px.")
    stage = Stage(run, args.detail, w, h)
    hud = Display(w, h, args.font)
    frames = run["frames"]
    end = frames[-1]["t"]
    if abs(end - SHOTS[-1][0]) > 0.6:
        raise ValueError("Review shot timing for this mission")
    if args.samples:
        sheet = Image.new("RGB", (1440, 1350))
        for i, (stop, *_) in enumerate(SHOTS):
            f = sample(frames, (stop + (SHOTS[i - 1][0] if i else 0.5)) / 2)
            im = hud.apply(stage.render(f, i), f, i, end)
            sheet.paste(im.resize((480, 270)), (480 * (i % 3), 270 * (i // 3)))
        sheet.save(args.output)
        return
    total = sum(s[1] for s in SHOTS)
    n = round(total * args.fps)
    command = [
        "ffmpeg",
        "-v",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-s",
        f"{w}x{h}",
        "-r",
        str(args.fps),
        "-pix_fmt",
        "rgb24",
        "-i",
        "-",
        "-an",
        "-vcodec",
        "libx264",
        "-threads",
        "2",
        "-crf",
        "17",
        "-preset",
        "veryfast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(args.output),
    ]
    start = time.monotonic()
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for k in range(n):
            index, t = movie_time(total * k / (n - 1))
            if k == n - 1:
                t = end
            f = sample(frames, t)
            im = hud.apply(stage.render(f, index), f, index, end)
            encoder.stdin.write(im.tobytes())
            if k % 100 == 0:
                print(
                    f"{k}/{n}  t={t:.1f}  elapsed={time.monotonic() - start:.1f}s",
                    flush=True,
                )
    if encoder.returncode:
        raise RuntimeError("FFmpeg export failed")


if __name__ == "__main__":
    main()
