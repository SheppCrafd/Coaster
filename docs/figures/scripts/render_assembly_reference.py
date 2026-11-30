"""Render the documentation assembly reference from RANGE 3D's robot.glb."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[3]
MODEL = ROOT / "src" / "robot" / "range3d" / "robot.glb"
DEFAULT_OUTPUT = ROOT / "docs" / "figures" / "robot_assembly.png"
PANEL_WIDTH, PANEL_HEIGHT = 1050, 760
BASE_GROUPS = {"chassis", "kit", "wheel_l", "wheel_r"}


def _unit(vector: np.ndarray) -> np.ndarray:
    return vector / np.linalg.norm(vector)


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    name = "consolab.ttf" if bold else "consola.ttf"
    path = Path(r"C:\Windows\Fonts") / name
    return ImageFont.truetype(path, size) if path.exists() else ImageFont.load_default()


def _basis() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    camera_direction = _unit(np.array([1.0, -1.0, 1.0]))
    screen_right = _unit(np.cross(camera_direction, np.array([0.0, 0.0, 1.0])))
    screen_up = np.cross(screen_right, camera_direction)
    return camera_direction, screen_right, screen_up


def _panel(scene: trimesh.Scene, active_groups: set[str], title: str, subtitle: str) -> Image.Image:
    camera_direction, screen_right, screen_up = _basis()
    vertices, faces, colors = [], [], []
    offset = 0
    for node in scene.graph.nodes_geometry:
        group = node.split("/", 1)[0]
        if group not in active_groups:
            continue
        transform, geometry_name = scene.graph[node]
        mesh = scene.geometry[geometry_name].copy()
        mesh.apply_transform(transform)
        vertices.append(mesh.vertices)
        faces.append(mesh.faces + offset)
        offset += len(mesh.vertices)
        base = np.asarray(mesh.visual.material.baseColorFactor[:3], dtype=float)
        shade = np.clip(0.45 + 0.55 * np.abs(mesh.face_normals @ _unit(np.array([-1.0, -1.0, 2.0]))), 0.45, 1.0)
        colors.extend([tuple((base * level).astype(int)) for level in shade])

    vertices = np.vstack(vertices)
    faces = np.vstack(faces)
    target = np.array([0.026, 0.0, 0.070])
    relative = vertices - target
    projected = np.column_stack((relative @ screen_right, relative @ screen_up))
    depth = relative @ camera_direction
    low, high = projected.min(axis=0), projected.max(axis=0)
    margin_x, margin_y = 70, 125
    scale = min((PANEL_WIDTH - margin_x * 2) / (high[0] - low[0]),
                (PANEL_HEIGHT - margin_y - 70) / (high[1] - low[1]))
    screen = np.empty_like(projected)
    screen[:, 0] = margin_x + (projected[:, 0] - low[0]) * scale
    screen[:, 1] = margin_y + (high[1] - projected[:, 1]) * scale

    image = Image.new("RGB", (PANEL_WIDTH, PANEL_HEIGHT), "#f7f7f5")
    draw = ImageDraw.Draw(image)
    draw.text((70, 36), title, font=_font(28, bold=True), fill="#171717")
    draw.text((70, 75), subtitle, font=_font(15), fill="#5f5f5b")
    face_depth = depth[faces].mean(axis=1)
    for index in np.argsort(face_depth):
        draw.polygon([tuple(point) for point in screen[faces[index]]], fill=colors[index])

    # Match the eye locations in RANGE 3D: 10 mm eyes, 6.5 mm pupils.
    eye_centres = np.array([[0.132, -0.027, 0.070], [0.132, 0.027, 0.070]])
    eye_relative = eye_centres - target
    eye_projected = np.column_stack((eye_relative @ screen_right, eye_relative @ screen_up))
    eye_screen = np.empty_like(eye_projected)
    eye_screen[:, 0] = margin_x + (eye_projected[:, 0] - low[0]) * scale
    eye_screen[:, 1] = margin_y + (high[1] - eye_projected[:, 1]) * scale
    for x, y in eye_screen:
        r, pupil = 0.005 * scale, 0.00325 * scale
        draw.ellipse((x - r, y - r, x + r, y + r), fill="white", outline="#111111", width=2)
        draw.ellipse((x - pupil + 1, y - pupil - 1, x + pupil + 1, y + pupil - 1), fill="#111111")
    return image


def render(output: Path) -> None:
    scene = trimesh.load(MODEL)
    lidar = _panel(scene, BASE_GROUPS | {"lidar"}, "LiDAR configuration", "LD19 on the shared Coaster chassis")
    ultrasonic = _panel(scene, BASE_GROUPS | {"ultrasonic", "us_spin"}, "Ultrasonic configuration", "HC-SR04 on the rotating module")
    canvas = Image.new("RGB", (PANEL_WIDTH * 2, PANEL_HEIGHT), "#f7f7f5")
    canvas.paste(lidar, (0, 0))
    canvas.paste(ultrasonic, (PANEL_WIDTH, 0))
    ImageDraw.Draw(canvas).line((PANEL_WIDTH, 30, PANEL_WIDTH, PANEL_HEIGHT - 30), fill="#d5d5d0", width=2)
    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    render(args.out)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
