"""Render test images using the same shape definitions as the Panda path generator."""
import math

import cv2
import numpy as np

from ur5_pattern_vision.geometry import plane_to_pixel


def _rot(points, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [(c * x - s * y, s * x + c * y) for x, y in points]


def outline(label, size, rotation=0.0):
    h = size / 2.0
    if label == 'CIRCLE':
        pts = [(h * math.cos(2 * math.pi * i / 90), h * math.sin(2 * math.pi * i / 90)) for i in range(91)]
    elif label == 'SQUARE':
        pts = [(-h, -h), (h, -h), (h, h), (-h, h), (-h, -h)]
    elif label == 'TRIANGLE':
        r = size / math.sqrt(3.0)
        pts = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in (90, 210, 330, 90)]
    elif label == 'STAR':
        pts = []
        for i in range(11):
            rad = h if i % 2 == 0 else h * 0.382
            a = math.radians(90 + 36 * i)
            pts.append((rad * math.cos(a), rad * math.sin(a)))
    elif label == 'ZIGZAG':
        amp = size / 6.0
        pts = [(-h + i * size / 6.0, -amp if i % 2 == 0 else amp) for i in range(7)]
    else:
        raise ValueError(label)
    return _rot(pts, rotation)


def resample(pts, spacing):
    out = [pts[0]]
    carry = 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        seg = math.dist(a, b)
        if seg < 1e-12:
            continue
        d = spacing - carry
        while d <= seg + 1e-12:
            t = d / seg
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            d += spacing
        carry = seg - (d - spacing)
    if math.dist(out[-1], pts[-1]) > 1e-9:
        out.append(pts[-1])
    return out


def camera_pose_over_table(height=0.55, yaw=0.0):
    """4x4 pose of a downward-looking optical frame, expressed in the table frame."""
    # optical z -> table -z, optical x -> table (cos yaw, sin yaw, 0), optical y = z cross x
    c, s = math.cos(yaw), math.sin(yaw)
    x = np.array([c, s, 0.0])
    z = np.array([0.0, 0.0, -1.0])
    y = np.cross(z, x)
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = x, y, z, [0.0, 0.0, height]
    return t


def default_k(width=640, height=480, hfov=1.047):
    fx = (width / 2.0) / math.tan(hfov / 2.0)
    return np.array([[fx, 0, width / 2.0], [0, fx, height / 2.0], [0, 0, 1.0]])


def render(label, size, center, rotation, k=None, t_table_cam=None, width=640, height=480,
           spacing=0.008, disc_radius=0.005, noise_sigma=0.0, brightness=1.0, rng=None):
    """Render the marker trail of one pattern as the wrist camera would see it."""
    k = default_k(width, height) if k is None else k
    t_table_cam = camera_pose_over_table() if t_table_cam is None else t_table_cam
    rng = rng or np.random.default_rng(0)
    img = np.full((height, width, 3), 200, np.uint8)       # light-grey table (BGR)
    pts = resample(outline(label, size, rotation), spacing)
    scale = k[0, 0] / max(t_table_cam[2, 3], 1e-6)
    for x, y in pts:
        pix = plane_to_pixel(x + center[0], y + center[1], k, t_table_cam)
        if pix is not None:
            cv2.circle(img, (int(round(pix[0])), int(round(pix[1]))), max(1, int(round(disc_radius * scale))),
                       (0, 0, 255), -1)
    img = np.clip(img.astype(np.float32) * brightness, 0, 255)
    if noise_sigma > 0:
        img += rng.normal(0.0, noise_sigma, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)