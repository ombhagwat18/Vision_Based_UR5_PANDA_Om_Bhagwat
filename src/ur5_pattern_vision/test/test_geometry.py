import numpy as np

from ur5_pattern_vision import pattern_synth as synth
from ur5_pattern_vision.geometry import pixel_to_plane, plane_to_pixel, quat_to_matrix


def test_pixel_plane_round_trip():
    k = synth.default_k()
    t_cam = synth.camera_pose_over_table(0.55, 0.7)
    u, v = plane_to_pixel(0.05, -0.03, k, t_cam)
    x, y = pixel_to_plane(u, v, k, t_cam)
    assert abs(x - 0.05) < 1e-6 and abs(y + 0.03) < 1e-6


def test_image_centre_hits_point_below_camera():
    k = synth.default_k()
    t_cam = synth.camera_pose_over_table(0.55)
    x, y = pixel_to_plane(k[0, 2], k[1, 2], k, t_cam)
    assert abs(x) < 1e-9 and abs(y) < 1e-9


def test_identity_quaternion():
    assert np.allclose(quat_to_matrix(0, 0, 0, 1), np.eye(3))