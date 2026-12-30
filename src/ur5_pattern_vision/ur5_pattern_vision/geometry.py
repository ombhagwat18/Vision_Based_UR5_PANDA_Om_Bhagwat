"""Convert between image pixels and points on the table plane."""
import numpy as np


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1 - (xx + yy)],
    ])


def transform_to_matrix(tf_msg):
    """geometry_msgs/Transform -> 4x4 numpy matrix."""
    t, q = tf_msg.translation, tf_msg.rotation
    m = np.eye(4)
    m[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def pixel_to_plane(u, v, k, t_plane_cam):
    """Intersect the viewing ray of pixel (u, v) with the plane z = 0 of the target frame.

    k            : 3x3 camera matrix (fx, fy, cx, cy)
    t_plane_cam  : 4x4 pose of the camera optical frame expressed in the plane frame
    Returns (x, y) in the plane frame, or None if the ray does not hit the plane in front of the camera.
    """
    ray_cam = np.array([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], 1.0])
    origin = t_plane_cam[:3, 3]
    direction = t_plane_cam[:3, :3] @ ray_cam
    if abs(direction[2]) < 1e-9:
        return None
    s = -origin[2] / direction[2]
    if s <= 0:
        return None
    p = origin + s * direction
    return float(p[0]), float(p[1])


def plane_to_pixel(x, y, k, t_plane_cam):
    """Inverse of pixel_to_plane for a point (x, y, 0) of the plane."""
    t_cam_plane = np.linalg.inv(t_plane_cam)
    p = t_cam_plane @ np.array([x, y, 0.0, 1.0])
    if p[2] <= 1e-6:
        return None
    return k[0, 0] * p[0] / p[2] + k[0, 2], k[1, 1] * p[1] / p[2] + k[1, 2]


def camera_matrix_from_info(k_flat):
    return np.array(k_flat, dtype=float).reshape(3, 3)