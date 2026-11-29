"""Synthetic head-camera frames of a textured floor, through the duck's real camera model (duck_kin.DuckKin: U20CAM
fisheye intrinsics, mount, joints): what the camera would see with the trunk at world (x, y, yaw) and the joints q.

The floor texture is procedural (multi-octave noise, wood-grain bands, scattered dark specks) at TEX_RES m per pixel,
optionally with patches cut from real robot frames pasted once each (no repeats, so no false matches from tiling).
Used by test_home_vision.py and test_fetch_home_cam.py; nothing here runs on the robot.
"""
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAC = os.path.dirname(HERE)
sys.path.insert(0, MAC)
import home_vision as hv  # noqa: E402

TEX_RES = 0.002
TEX_HALF = 3.0   # texture spans world -3..3 m


def floor_texture(seed=0, half=TEX_HALF, res=TEX_RES, real_frames=(), grain=True):
    import cv2
    rng = np.random.default_rng(seed)
    n = int(2 * half / res)
    tex = np.zeros((n, n), np.float32)
    for k, amp in ((8, 40), (32, 30), (128, 25), (512, 18)):
        g = rng.normal(0, 1, (k, k)).astype(np.float32)
        tex += amp * cv2.resize(g, (n, n), interpolation=cv2.INTER_CUBIC)
    if grain:
        yy = np.arange(n, dtype=np.float32)[:, None]
        tex += 12 * np.sin(yy * res / 0.09 * 2 * math.pi + 3 * cv2.resize(rng.normal(0, 1, (16, 16)).astype(np.float32), (n, n)))
    specks = rng.integers(0, n, (int(n * n * 2e-4), 2))
    for (i, j) in specks:
        cv2.circle(tex, (int(j), int(i)), int(rng.integers(1, 4)), float(-rng.uniform(40, 90)), -1)
    for f in real_frames:
        im = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if im is None:
            continue
        patch = im[im.shape[0] // 2:, :].astype(np.float32)
        patch = cv2.resize(patch, (patch.shape[1] // 2, patch.shape[0] // 2)) - patch.mean()
        i, j = rng.integers(0, n - patch.shape[0]), rng.integers(0, n - patch.shape[1])
        tex[i:i + patch.shape[0], j:j + patch.shape[1]] = 0.5 * tex[i:i + patch.shape[0], j:j + patch.shape[1]] + 0.8 * patch
    tex = np.clip(128 + tex, 0, 255).astype(np.uint8)
    return tex


class FloorCamera:
    """render(x, y, yaw, q, gb) -> 640 x 360 BGR frame of the floor texture (sky above the horizon is flat grey)."""

    def __init__(self, kin, tex, half=TEX_HALF, res=TEX_RES, w=640, h=360, blur=0.0, noise=2.0, seed=1):
        self.kin, self.tex, self.half, self.res, self.w, self.h = kin, tex, half, res, w, h
        self.K = kin.K.scaled(w, h)
        self.blur, self.noise = blur, noise
        self.rng = np.random.default_rng(seed)
        jj, ii = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        self.d, self.ok = hv.rays_many(self.K, jj.ravel(), ii.ravel())

    def render(self, x, y, yaw, q, gb):
        import cv2
        pos, R = self.kin.camera_pose(q, gb)
        d = self.d @ R.T
        down = (d[:, 2] < -1e-6) & self.ok
        t = np.where(down, -pos[2] / np.where(down, d[:, 2], -1.0), 0.0)
        fx, fy = pos[0] + t * d[:, 0], pos[1] + t * d[:, 1]
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = x + c * fx - s * fy, y + s * fx + c * fy
        # texture row = (half - wy) / res (y left = up the texture), col = (wx + half) / res
        mx = ((wx + self.half) / self.res).astype(np.float32).reshape(self.h, self.w)
        my = ((self.half - wy) / self.res).astype(np.float32).reshape(self.h, self.w)
        far = (~down | (t > 6.0)).reshape(self.h, self.w)
        img = cv2.remap(self.tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=128)
        img[far] = 150
        img = img.astype(np.float32)
        if self.blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), self.blur)
        if self.noise > 0:
            img += self.rng.normal(0, self.noise, img.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def real_floor_frames(n=12):
    root = os.path.abspath(os.path.join(MAC, "..", "..", "..", "extensions", "vision-detector-20261128", "data",
                                        "robot-frames", "yw-scratch", "frames1112"))
    fs = sorted(glob.glob(os.path.join(root, "*", "*.jpg")))
    return fs[:: max(1, len(fs) // n)][:n]
