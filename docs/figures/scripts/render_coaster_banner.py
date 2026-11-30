"""Render the Coaster banner from the same GLB used by the RANGE 3D viewer.

The result is deliberately a flat, orthographic 45/45/45 silhouette so the
repository identity stays tied to the real robot model rather than a separate
illustration.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[3]
MODEL = ROOT / "src" / "robot" / "range3d" / "robot.glb"
DEFAULT_OUTPUT = ROOT / "docs" / "coaster-banner.png"
BLACK = "#000000"
WHITE = "#ffffff"


def _unit(vector: np.ndarray) -> np.ndarray:
    return vector / np.linalg.norm(vector)


def _font(size: int) -> ImageFont.FreeTypeFont:
    candidates = [
        Path(r"C:\Windows\Fonts\consola.ttf"),
        Path(r"C:\Windows\Fonts\CascadiaMono.ttf"),
    ]
    for candidate in candidates:
        if candidate.exists():
            return ImageFont.truetype(candidate, size)
    return ImageFont.load_default()


def _project(vertices: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return equal-axis isometric screen coordinates and camera depth."""
    camera_direction = _unit(np.array([1.0, -1.0, 1.0]))
    screen_right = _unit(np.cross(camera_direction, np.array([0.0, 0.0, 1.0])))
    screen_up = np.cross(screen_right, camera_direction)
    relative = vertices - target
    return np.column_stack((relative @ screen_right, relative @ screen_up)), relative @ camera_direction


def render(output: Path) -> None:
    scene = trimesh.load(MODEL)
    meshes = scene.dump(concatenate=False)
    vertices = np.vstack([mesh.vertices for mesh in meshes])
    faces: list[np.ndarray] = []
    offset = 0
    for mesh in meshes:
        faces.append(mesh.faces + offset)
        offset += len(mesh.vertices)
    triangles = np.vstack(faces)

    target = np.array([0.026, 0.0, 0.070])
    projected, depth = _project(vertices, target)
    low, high = projected.min(axis=0), projected.max(axis=0)
    logo_width, logo_height = 700, 540
    margin = 54
    scale = min((logo_width - 2 * margin) / (high[0] - low[0]),
                (logo_height - 2 * margin) / (high[1] - low[1]))

    def screen(points: np.ndarray) -> np.ndarray:
        out = np.empty_like(points)
        out[:, 0] = margin + (points[:, 0] - low[0]) * scale
        out[:, 1] = margin + (high[1] - points[:, 1]) * scale
        return out

    image = Image.new("RGB", (1700, 620), WHITE)
    draw = ImageDraw.Draw(image)
    screen_vertices = screen(projected)
    triangle_depth = depth[triangles].mean(axis=1)
    for triangle in triangles[np.argsort(triangle_depth)]:
        draw.polygon([tuple(point) for point in screen_vertices[triangle]], fill=BLACK)

    # These are the physical eye centres used by RANGE 3D, in metres. They are
    # mounted on the front clip at y = +/-27 mm and z = 70 mm.
    eye_centres = np.array([[0.132, -0.027, 0.070], [0.132, 0.027, 0.070]])
    eye_projected, _ = _project(eye_centres, target)
    eye_pixels = screen(eye_projected)
    eye_radius = 0.005 * scale
    pupil_radius = 0.00325 * scale
    for x, y in eye_pixels:
        draw.ellipse((x - eye_radius, y - eye_radius, x + eye_radius, y + eye_radius), fill=WHITE, outline=BLACK, width=2)
        draw.ellipse((x - pupil_radius + 1, y - pupil_radius - 1,
                      x + pupil_radius + 1, y + pupil_radius - 1), fill=BLACK)

    ascii_logo = (
        "  ####    ####    ###    ####  #####  #####  ####\n"
        " ##  ##  ##  ##  ## ##  ##       ##   ##     ##  ##\n"
        " ##      ##  ## ##   ##  ####    ##   #####  #####\n"
        " ##  ##  ##  ## #######     ##   ##   ##     ##  ##\n"
        "  ####    ####  ##   ##  ####    ##   #####  ##  ##"
    )
    title_font = _font(27)
    label_font = _font(17)
    draw.multiline_text((790, 172), ascii_logo, font=title_font, fill=BLACK, spacing=6)
    draw.text((794, 412), "AUTONOMOUS MOBILE ROBOT PLATFORM", font=label_font, fill=BLACK)
    draw.line((794, 452, 1590, 452), fill=BLACK, width=3)
    draw.text((794, 470), "RANGE 3D  /  SIMULATION  /  HARDWARE", font=label_font, fill=BLACK)

    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    render(args.out)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
