"""Check the 95% accuracy threshold on synthetic images and handle empty frames."""
import math

import numpy as np

from ur5_pattern_vision import pattern_synth as synth
from ur5_pattern_vision.geometry import pixel_to_plane
from ur5_pattern_vision.pattern_classifier import LABELS, classify


def run_rounds(n, noise_sigma, seed):
    rng = np.random.default_rng(seed)
    k = synth.default_k()
    correct, errors, misses = 0, [], []
    for i in range(n):
        label = LABELS[i % len(LABELS)]
        size = rng.uniform(0.10, 0.18)
        centre = (rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05))
        rotation = rng.uniform(0, 2 * math.pi)
        t_cam = synth.camera_pose_over_table(0.55, rng.uniform(0, 2 * math.pi))
        img = synth.render(label, size, centre, rotation, k, t_cam, noise_sigma=noise_sigma,
                           brightness=rng.uniform(0.75, 1.1), rng=rng)
        det = classify(img)
        if det.label == label:
            correct += 1
            xy = pixel_to_plane(det.center_px[0], det.center_px[1], k, t_cam)
            errors.append(math.dist(xy, centre) * 1000.0)
        else:
            misses.append((label, det.label, round(size, 3), det.scores, det.features))
    return correct / n, errors, misses


def test_accuracy_with_noise_and_lighting():
    acc, errors, misses = run_rounds(100, noise_sigma=6.0, seed=1)
    assert acc >= 0.95, misses[:3]
    assert float(np.max(errors)) < 20.0          # position error stays below 2 cm


def test_each_label_is_recognised_clean():
    k = synth.default_k()
    for label in LABELS:
        img = synth.render(label, 0.14, (0.0, 0.0), 0.3, k)
        assert classify(img).label == label


def test_empty_image_is_unknown():
    blank = np.full((480, 640, 3), 200, np.uint8)
    det = classify(blank)
    assert det.label == 'UNKNOWN' and det.confidence == 0.0