"""Finish a mesh held in NumPy arrays. A sphere and a drawn picture stand in for a model's output."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import meshfinish as mf


def sphere(nu=96, nv=48, r=0.5):
    t, p = np.meshgrid(np.linspace(0, np.pi, nv + 1), np.linspace(0, 2 * np.pi, nu, endpoint=False), indexing="ij")
    v = np.stack([r * np.sin(t) * np.cos(p), r * np.cos(t), r * np.sin(t) * np.sin(p)], -1).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(nv), np.arange(nu), indexing="ij")
    a, b = i * nu + j, i * nu + (j + 1) % nu
    f = np.concatenate([np.stack([a, b, a + nu], -1).reshape(-1, 3), np.stack([b, b + nu, a + nu], -1).reshape(-1, 3)])
    return v, f


def picture(size=400, radius=150):
    y, x = np.mgrid[0:size, 0:size] + 0.5 - size / 2
    im = np.zeros((size, size, 4), np.uint8)
    inside = x * x + y * y < radius * radius
    im[inside & (y < 0)] = (200, 60, 40, 255)
    im[inside & (y >= 0)] = (40, 70, 190, 255)
    return im


if __name__ == "__main__":
    vertices, faces = sphere()
    faces = np.delete(faces, slice(3000, 3006), axis=0)  # a hole to repair
    model = mf.finish(vertices, faces, [mf.View(picture(), azimuth=270)], repair_options={"resolution": 128}, triangles=4000, texture_size=512)
    print("watertight:", bool(model.report.watertight), "triangles:", len(model.faces), "IoU:", round(model.cameras[0].iou_camera, 3))
    if len(sys.argv) > 1:
        model.save(sys.argv[1])
