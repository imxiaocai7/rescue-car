"""Refine a safety-zone proposal against straight RGB edges."""

from itertools import combinations

import cv2
import numpy as np


def quad_from_hull(hull):
    """Approximate a clipped or fragmented mask hull by four ordered vertices."""
    perimeter = cv2.arcLength(hull, True)
    for fraction in (0.004, 0.008, 0.016, 0.025, 0.04):
        points = cv2.approxPolyDP(hull, perimeter * fraction, True).reshape(-1, 2)
        if 4 <= len(points) <= 12:
            return max(
                (points[list(ids)] for ids in combinations(range(len(points)), 4)),
                key=cv2.contourArea,
            )
        if len(points) < 4:
            break
    return None


def purple_strength(image):
    hue, saturation, value = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    hue = hue.astype(np.float32)
    hue_weight = np.clip(np.minimum((hue - 107) / 13, (166 - hue) / 14), 0, 1)
    return hue_weight * np.clip((saturation.astype(np.float32) - 48) / 72, 0, 1) * (value > 27)


def _fit_edge(lab, start, end, inward, band, purple):
    length = float(np.linalg.norm(end - start))
    if length < 12:
        return None
    distance = np.linspace(2, length - 2, max(12, int(length / 2)))
    direction = (end - start) / length
    centers = start + distance[:, None] * direction
    offsets = np.arange(-band, band + 1)
    samples = centers[None] + offsets[:, None, None] * inward

    def sample(source, delta):
        p = (samples + delta * inward).astype(np.float32)
        return cv2.remap(source, p[..., 0], p[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    inner, outer = sample(lab, 1.6), sample(lab, -1.6)
    delta = inner - outer
    # The zone frame is usually more colorful than the surrounding floor.
    chroma_gain = np.linalg.norm(inner[..., 1:] - 128, axis=2) - np.linalg.norm(outer[..., 1:] - 128, axis=2)
    evidence = np.clip((np.linalg.norm(delta[..., 1:], axis=2) + .35 * abs(delta[..., 0])
                        + .45 * np.maximum(chroma_gain, 0)) / 34, 0, 1)
    if purple is not None:
        # Accept the floor-to-purple transition, not the inner purple-to-zone edge.
        inside = sample(purple, 2.5)
        outside = sample(purple, -2.5)
        evidence = np.clip((inside - outside) * 1.6, 0, 1) * (.5 + .5 * evidence)
    h, w = lab.shape[:2]
    evidence[(samples[..., 0] < 2) | (samples[..., 0] > w - 3)
             | (samples[..., 1] < 2) | (samples[..., 1] > h - 3)] = 0

    # Vote for whole lines. An occluding object can remove a run of samples
    # without moving the fit to its own edge.
    shifts = np.arange(-band, band + 1, 2)
    first, last = np.meshgrid(shifts, shifts)
    keep = abs(first - last) <= max(4, .28 * length)
    fraction = distance / length
    trails = first[keep, None] * (1 - fraction) + last[keep, None] * fraction
    columns = np.arange(len(distance))
    votes = evidence[np.rint(trails).astype(np.int32) + band, columns]
    scores = votes.mean(axis=1) - .14 * abs(trails).mean(axis=1) / band
    line = trails[np.argmax(scores)]
    neighborhood = np.clip(np.rint(line).astype(np.int32) + band + np.arange(-1, 2)[:, None],
                           0, 2 * band)
    local = evidence[neighborhood, columns]
    peak = local.argmax(axis=0)
    selected = neighborhood[peak, columns]
    strength = local[peak, columns]
    visible = strength >= .36
    if (visible.sum() < max(6, .32 * len(distance))
            or np.ptp(distance[visible]) < .45 * length
            or strength.mean() < .24):
        return None

    points = samples[selected[visible], columns[visible]].astype(np.float32)
    vx, vy, x, y = cv2.fitLine(points, cv2.DIST_HUBER, 0, .01, .01).ravel()
    normal = np.asarray([-vy, vx], dtype=float)
    return normal, float(normal @ [x, y]), points


def refine_zone_quad(lab, seed, *, purple=None):
    """Return a refined convex quad and indices of corners inferred from edges.

    `lab` is a float32 OpenCV Lab image in 8-bit Lab units. `seed` is a
    cyclic quadrilateral in original RGB pixels. When the RGB evidence is
    weak, retain the seed for the affected corners.
    """
    seed = np.asarray(seed, dtype=np.float32)
    area = abs(cv2.contourArea(seed)) if seed.shape == (4, 2) else 0
    if area < 64 or not cv2.isContourConvex(seed):
        return seed.astype(int).tolist(), []
    h, w = lab.shape[:2]
    band = int(np.clip(round(.28 * np.sqrt(area)), 4, 46 if purple is not None else 13))
    center = seed.mean(axis=0)
    lines = []
    for start, end in zip(seed, np.roll(seed, -1, axis=0)):
        delta = end - start
        inward = np.array([-delta[1], delta[0]]) / np.linalg.norm(delta)
        if inward @ (center - start) < 0:
            inward = -inward
        border = next(((axis, limit) for axis, size in enumerate((w, h))
                       for limit in (0, size - 1) if max(abs(start[axis] - limit), abs(end[axis] - limit)) <= 1), None)
        if border is None:
            lines.append(_fit_edge(lab, start, end, inward, band, purple))
        else:
            axis, limit = border
            lines.append((np.eye(2)[axis], float(limit), np.stack((start, end))))

    corners = seed.copy()
    inferred = []
    for i in range(4):
        before, after = lines[i - 1], lines[i]
        if before is None or after is None:
            continue
        normals = np.stack((before[0], after[0]))
        if abs(np.linalg.det(normals)) < .23:
            continue
        corner = np.linalg.solve(normals, [before[1], after[1]])
        on_border = (seed[i] <= 1) | (seed[i] >= [w - 2, h - 2])
        if np.any(on_border & (abs(corner - seed[i]) > 2) &
                  ((corner > 1) & (corner < [w - 2, h - 2]))):
            continue
        gaps = [float(np.linalg.norm(points - corner, axis=1).min()) for _, _, points in (before, after)]
        lengths = [np.linalg.norm(seed[i] - seed[i - 1]), np.linalg.norm(seed[(i + 1) % 4] - seed[i])]
        if (np.any(corner < 0) or np.any(corner > [w - 1, h - 1])
                or np.linalg.norm(corner - seed[i]) > 1.8 * band
                or any(gap > max(8, .45 * length) for gap, length in zip(gaps, lengths))):
            continue
        corners[i] = corner
        if max(gaps) > 7 and not on_border.any():
            inferred.append(i)

    # A nearby straight edge can belong to the divider or another object.
    # Reject shape changes beyond the scale of refinement.
    ratio = abs(cv2.contourArea(corners)) / area
    if not .68 <= ratio <= 1.38 or not cv2.isContourConvex(corners):
        return np.rint(seed).astype(int).tolist(), []
    return np.rint(corners).astype(int).tolist(), inferred
