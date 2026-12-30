"""Identify the largest red outline in a BGR image.

A hole in the mask helps distinguish closed shapes from the zigzag.
The strongest shape rule supplies the label and confidence."""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

LABELS = ('CIRCLE', 'SQUARE', 'TRIANGLE', 'STAR', 'ZIGZAG')


@dataclass
class ClassifierParams:
    blur_kernel: int = 5
    sat_min: int = 120
    val_min: int = 60
    close_kernel: int = 5
    min_area_px: float = 300.0
    min_hole_ratio: float = 0.02      # hole area / outer area needed to call a shape "closed"
    unknown_below: float = 0.35


@dataclass
class Detection:
    label: str = 'UNKNOWN'
    confidence: float = 0.0
    center_px: tuple = (0.0, 0.0)
    contour: np.ndarray = None
    features: dict = field(default_factory=dict)
    scores: dict = field(default_factory=dict)
    mask: np.ndarray = None


def soft_range(x, lo, hi, tol):
    """1.0 inside [lo, hi], falling linearly to 0 over `tol` outside."""
    if lo <= x <= hi:
        return 1.0
    dist = lo - x if x < lo else x - hi
    return max(0.0, 1.0 - dist / tol)


def red_mask(bgr, p):
    k = p.blur_kernel | 1
    blurred = cv2.GaussianBlur(bgr, (k, k), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, (0, p.sat_min, p.val_min), (10, 255, 255))
    high = cv2.inRange(hsv, (170, p.sat_min, p.val_min), (180, 255, 255))
    mask = cv2.bitwise_or(low, high)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.close_kernel, p.close_kernel))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    return mask


def _hull_vertices(hull_pts):
    peri = cv2.arcLength(hull_pts, True)
    approx = cv2.approxPolyDP(hull_pts, 0.04 * peri, True)
    return len(approx)


def shape_features(outer, has_hole):
    area = cv2.contourArea(outer)
    # Pixel staircases inflate arcLength; a 2 px polygon approximation gives a stable perimeter.
    peri = cv2.arcLength(cv2.approxPolyDP(outer, 2.0, True), True)
    hull = cv2.convexHull(outer)
    hull_area = max(cv2.contourArea(hull), 1.0)
    (_, _), (rw, rh), _ = cv2.minAreaRect(outer)
    rect_area = max(rw * rh, 1.0)
    tri_area, _ = cv2.minEnclosingTriangle(outer.astype(np.float32))   # OpenCV 4.5 needs float32 points
    tri_area = max(float(tri_area), 1.0)

    n_defects = 0
    hull_idx = cv2.convexHull(outer, returnPoints=False)
    if hull_idx is not None and len(hull_idx) > 3 and len(outer) > 3:
        try:
            defects = cv2.convexityDefects(outer, hull_idx)
        except cv2.error:
            defects = None
        if defects is not None:
            depth_min = 0.05 * math.sqrt(area) * 256.0   # defect depths are fixed point (x256)
            n_defects = int(sum(1 for d in defects.reshape(-1, 4) if d[3] > depth_min))

    return {
        'area': float(area),
        'perimeter': float(peri),
        'circularity': float(4.0 * math.pi * area / (peri * peri)) if peri > 0 else 0.0,
        'solidity': float(area / hull_area),
        'extent': float(area / rect_area),
        'tri_fill': float(area / tri_area),
        'vertices': _hull_vertices(hull),
        'defects': n_defects,
        'has_hole': bool(has_hole),
    }


def score_patterns(f):
    """Fuzzy-AND (min) of simple rules, one per pattern. Returns {label: score in 0..1}."""
    closed = 1.0 if f['has_hole'] else 0.0
    open_ = 1.0 - closed
    return {
        'CIRCLE': min(closed,
                      soft_range(f['circularity'], 0.86, 1.10, 0.10),
                      soft_range(f['solidity'], 0.94, 1.0, 0.06),
                      soft_range(f['extent'], 0.72, 0.84, 0.07)),
        'SQUARE': min(closed,
                      soft_range(f['solidity'], 0.94, 1.0, 0.06),
                      soft_range(f['extent'], 0.90, 1.05, 0.08),
                      soft_range(f['vertices'], 4, 4, 1.0)),
        'TRIANGLE': min(closed,
                        soft_range(f['solidity'], 0.94, 1.0, 0.06),
                        soft_range(f['tri_fill'], 0.72, 1.05, 0.12),
                        soft_range(f['extent'], 0.44, 0.60, 0.08),
                        soft_range(f['vertices'], 3, 3, 1.0)),
        'STAR': min(closed,
                    soft_range(f['solidity'], 0.0, 0.70, 0.12),
                    soft_range(f['defects'], 5, 5, 1.5)),
        'ZIGZAG': min(open_,
                      soft_range(f['solidity'], 0.0, 0.60, 0.15)),
    }


def classify(bgr, params=None):
    """Return a Detection for the largest red drawing in a BGR image."""
    p = params or ClassifierParams()
    mask = red_mask(bgr, p)
    result = Detection(mask=mask)
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hierarchy is None:
        return result
    hierarchy = hierarchy[0]

    # Largest outer contour (parent == -1) above the area threshold.
    best_i, best_area = -1, 0.0
    for i, h in enumerate(hierarchy):
        if h[3] == -1:
            a = cv2.contourArea(contours[i])
            if a > best_area:
                best_i, best_area = i, a
    if best_i < 0 or best_area < p.min_area_px:
        return result

    outer = contours[best_i]
    # A closed outline has a child contour (the hole) of reasonable size.
    has_hole = False
    child = hierarchy[best_i][2]
    while child != -1:
        if cv2.contourArea(contours[child]) > p.min_hole_ratio * best_area:
            has_hole = True
            break
        child = hierarchy[child][0]

    feats = shape_features(outer, has_hole)
    feats['contours'] = int(sum(1 for h in hierarchy if h[3] == -1))   # outer contours in the mask
    scores = score_patterns(feats)
    label = max(scores, key=scores.get)
    conf = float(scores[label])
    if conf < p.unknown_below:
        label = 'UNKNOWN'

    # Centre: filled-contour centroid for closed shapes, bounding-box centre for open polylines.
    if has_hole:
        m = cv2.moments(outer)
        cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
    else:
        x, y, w, h = cv2.boundingRect(outer)
        cx, cy = x + w / 2.0, y + h / 2.0

    result.label, result.confidence = label, conf
    result.center_px, result.contour = (float(cx), float(cy)), outer
    result.features, result.scores = feats, scores
    return result


def annotate(bgr, det):
    """Return a copy of the image with the contour, label, confidence and centre drawn on it."""
    out = bgr.copy()
    if det.contour is not None:
        cv2.drawContours(out, [det.contour], -1, (0, 255, 0), 2)
        cx, cy = int(det.center_px[0]), int(det.center_px[1])
        cv2.drawMarker(out, (cx, cy), (255, 0, 0), cv2.MARKER_CROSS, 16, 2)
        text = '%s %.2f' % (det.label, det.confidence)
        cv2.putText(out, text, (max(cx - 60, 5), max(cy - 20, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 3)
        cv2.putText(out, text, (max(cx - 60, 5), max(cy - 20, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 1)
    else:
        cv2.putText(out, 'no pattern', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return out