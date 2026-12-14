"""Detect field walls in registered RGB-D frames and annotate measured candidates."""

import math
from itertools import combinations

import cv2
import numpy as np

from field_rgbd_pose import PoseUnavailable
from field_wall_edges import detect_wall_edges, detect_wall_tops


def line_samples(image, line, offsets):
    """Sample both sides of a line, excluding cross sections cut by the image."""
    a, b = np.asarray(line, dtype=float)
    axis = b - a
    normal = np.array([-axis[1], axis[0]]) / np.linalg.norm(axis)
    centers = a + np.linspace(.08, .92, 24)[:, None] * axis
    points = np.rint(centers[:, None] + np.asarray(offsets)[None, :, None] * normal).astype(int)
    height, width = image.shape[:2]
    visible = ((points >= 0) & (points < [width, height])).all(axis=(1, 2))
    x, y = points[visible].transpose(2, 0, 1)
    return image[y, x]


def marked_wall_foot(gray, hsv, line):
    """Recognize a thin red seam at the wall foot so it cannot become a top."""
    offsets = [-10, -7, -3, -2, -1, 0, 1, 2, 3, 7, 10]
    stripe = line_samples(hsv, line, offsets)
    if len(stripe) < 12:
        return False
    hue, saturation, _ = stripe.transpose(2, 0, 1)
    red = ((hue < 14) | (hue >= 165)) & (saturation >= 45)
    intensity = line_samples(gray, line, offsets).astype(float)
    shoulders = np.minimum(intensity[:, :2].mean(axis=1), intensity[:, -2:].mean(axis=1))
    dark_seam = intensity[:, 2:-2].min(axis=1) + 14 < shoulders
    red_seam = red[:, 2:-2].any(axis=1) & ~red[:, :2].any(axis=1) & ~red[:, -2:].any(axis=1)
    return np.mean(red_seam & dark_seam) >= .30


def pale_wall_between(gray, hsv, x, upper, lower):
    """Require a pale face between a proposed front rim and the wall foot."""
    x = np.linspace(x[0], x[1], 24)
    upper_y = np.interp(x, upper[:, 0], upper[:, 1])
    lower_y = np.interp(x, lower[:, 0], lower[:, 1])
    y = upper_y[:, None] + (lower_y - upper_y)[:, None] * np.array([.20, .40, .60, .80])
    rows = np.rint(y).astype(int)
    columns = np.rint(x).astype(int)[:, None]
    pale = (gray[rows, columns] >= 100) & (hsv[rows, columns, 1] < 80)
    return np.mean(np.count_nonzero(pale, axis=1) >= 3) >= .75


def recover_perimeter_edges(gray, hsv, feet, min_support):
    """Recover cropped tops and pale rims backed by an observed wall foot."""
    height, width = gray.shape
    blurred = cv2.GaussianBlur(gray, (3, 3), .7)
    edges = cv2.Canny(blurred, 14, 48)
    lines = cv2.HoughLinesP(edges.copy(), 1, np.pi / 360,
                           max(18, width // 30), minLineLength=max(22, width // 16),
                           maxLineGap=max(8, width // 24))
    segments = [] if lines is None else list(lines.reshape(-1, 2, 2))
    if feet:
        # Recover a long, shallow-contrast rim that the short-line pass fragmented.
        long_lines = cv2.HoughLinesP(edges, 1, np.pi / 360, max(14, width // 36),
                                    minLineLength=max(22, round(.45 * width)),
                                    maxLineGap=max(8, width // 20))
        if long_lines is not None:
            segments.extend(long_lines.reshape(-1, 2, 2))
    recovered = []
    for segment in segments:
        line = segment[np.argsort(segment[:, 0])]
        (x0, y0), (x1, y1) = line
        span = x1 - x0
        if span < max(22, .085 * width):
            continue
        cropped = min(y0, y1) <= 3 and max(y0, y1) <= .12 * height and (
            (x0 >= .76 * width and x1 >= .96 * width and y1 - y0 >= .018 * height) or
            (x1 <= .24 * width and x0 <= .04 * width and y0 - y1 >= .018 * height))
        lip = bool(feet) and span >= .45 * width and max(y0, y1) <= .38 * height
        if not (cropped or lip):
            continue
        offsets = [-7, -4, 3, 6, 9]
        intensity = line_samples(blurred, line, offsets).astype(float)
        color = line_samples(hsv, line, offsets)
        if len(intensity) < 12:
            continue
        below = intensity[:, 2:]
        surface = ((below >= 100) & (color[:, 2:, 1] < 80)).mean(axis=1) >= 2 / 3
        contrast = np.median(below, axis=1) - np.mean(intensity[:, :2], axis=1)
        support = np.mean(surface & (contrast >= 17))
        if cropped and support >= max(.72, min_support):
            recovered.append((span * support, {"pixels": line.tolist(), "bottom_pixels": None,
                                                "support": round(float(support), 3)}))
            continue
        support = np.mean(surface & (contrast <= -12) & (color[:, :2, 1].max(axis=1) < 80))
        if not lip or support < max(.72, min_support):
            continue
        for foot in feet:
            (a, ya), (b, yb) = foot["pixels"]
            start, end = max(x0, a), min(x1, b)
            if end - start < .30 * span:
                continue
            overlap = np.array([start, end])
            lower = np.interp(overlap, [a, b], [ya, yb])
            gap = lower - np.interp(overlap, [x0, x1], [y0, y1])
            if gap.min() < .04 * height or gap.max() > .38 * height or np.ptp(gap) > .06 * height:
                continue
            bottom = np.column_stack((overlap, np.rint(lower).astype(int)))
            if not pale_wall_between(blurred, hsv, overlap, line, bottom):
                continue
            recovered.append(((end - start + .15 * span) * support,
                              {"pixels": line.tolist(), "bottom_pixels": bottom.tolist(),
                               "support": round(float(support), 3)}))
    return [edge for _, edge in sorted(recovered, key=lambda item: item[0], reverse=True)]


def traces_back_rim(gray, hsv, edge, front_rim):
    """An edge just behind a paired front rim can be the same wall's back rim."""
    back = np.asarray(edge["pixels"], dtype=float)
    front = np.asarray(front_rim["pixels"], dtype=float)
    start = max(back[0, 0], front[0, 0])
    end = min(back[1, 0], front[1, 0])
    if end - start < .65 * (back[1, 0] - back[0, 0]):
        return False
    x = [start, end]
    gap = np.interp(x, front[:, 0], front[:, 1]) - np.interp(x, back[:, 0], back[:, 1])
    height = gray.shape[0]
    return (gap.min() >= 2 and gap.max() <= .20 * height and np.ptp(gap) <= .06 * height
            and pale_wall_between(gray, hsv, x, back, front))


def track_red_foot(gray, hsv, x, y, high):
    """Find the measured red seam a few pixels either side of the Hough line."""
    height, width = gray.shape
    radius = max(4, min(7, round(.015 * width)))
    rows = y[:, None] + np.arange(-radius, radius + 1)
    rows = np.clip(rows, 5, height - 19)
    hue, saturation, _ = hsv[rows, x[:, None]].transpose(2, 0, 1)
    shade = gray[rows, x[:, None]].astype(float)
    above = gray[rows - 4, x[:, None]]
    below = gray[rows + 4, x[:, None]]
    dip = np.minimum(above, below) - shade
    red = ((hue < 14) | (hue >= 165)) & (saturation >= 45)
    valid = red & (dip >= 8) & (rows >= high[:, None] + 4)
    strength = np.where(valid, dip - abs(rows - y[:, None]), -np.inf)
    best = np.argmax(strength, axis=1)
    found = valid.any(axis=1)
    return np.where(found, rows[np.arange(len(y)), best], y), found


def observed_foot_parts(gray, hsv, lab, floor, edges, upper, lower, *, marked, extend_marked=False):
    """Keep only spans backed by an image edge, pale face and visible floor."""
    height, width = gray.shape
    start = int(max(upper[0, 0], lower[0, 0]))
    end = int(min(upper[1, 0], lower[1, 0]))
    if end - start < max(22, .12 * (upper[1, 0] - upper[0, 0])):
        return []
    x = np.arange(start, end + 1)
    high = np.interp(x, upper[:, 0], upper[:, 1])
    low = np.interp(x, lower[:, 0], lower[:, 1])
    gap = low - high
    if gap.min() < 5 or gap.max() > .38 * height or np.ptp(gap) > max(9, .60 * np.median(gap)):
        return []
    upper_slope = (upper[1, 1] - upper[0, 1]) / (upper[1, 0] - upper[0, 0])
    if not marked and (abs(upper_slope) > .40 or np.ptp(gap) > .15 * (end - start)):
        return []
    if extend_marked:
        # Probe farther along the same wall. Outside the Hough segment, only
        # actual seam pixels can support output.
        x = np.arange(upper[0, 0], upper[1, 0] + 1)
        high = np.interp(x, upper[:, 0], upper[:, 1])
        slope = (lower[1, 1] - lower[0, 1]) / (lower[1, 0] - lower[0, 0])
        low = lower[0, 1] + slope * (x - lower[0, 0])
    y = np.rint(low).astype(int)
    inside = (y + 18 < height) & (low - high >= 5) & (low - high <= .38 * height)
    x, y, high, low = x[inside], y[inside], high[inside], low[inside]
    if len(x) < 22:
        return []
    red_observed = np.zeros(len(x), dtype=bool)
    if marked:
        y, red_observed = track_red_foot(gray, hsv, x, y, high)
        low = np.where(red_observed, y, low)
    fractions = [.42, .62, .82] if marked else [.48, .74]
    face_y = np.rint(high[:, None] + (low - high)[:, None] * fractions).astype(int)
    pale = (gray[face_y, x[:, None]] >= 98) & (hsv[face_y, x[:, None], 1] <= 80)
    pale_face = np.count_nonzero(pale, axis=1) >= 2
    if marked:
        # Printed text can cover the middle of the wall. When the colored
        # seam is visible, check the clear strip immediately above it too.
        near = np.maximum(0, y[:, None] - [4, 7, 10])
        strip = ((near >= high[:, None] + 2) & (gray[near, x[:, None]] >= 98) &
                 (hsv[near, x[:, None], 1] <= 80))
        pale_face |= red_observed & (np.count_nonzero(strip, axis=1) >= 2)
    below = lab[y[:, None] + [5, 10, 18], x[:, None]]
    difference = abs(below - floor)
    floor_chroma = np.linalg.norm(difference[:, :, 1:], axis=2)
    if marked:
        floor_visible = ((difference[:, :, 0] <= 72) & (floor_chroma <= 18)).all(axis=1)
    else:
        stable_floor = np.ptp(below[:, :, 0], axis=1) <= 15
        wall_light = abs(lab[y - 5, x, 0] - floor[0])
        clearer_floor = difference[:, 2, 0] + 4 <= wall_light
        floor_visible = (stable_floor & clearer_floor &
                         ((difference[:, :, 0] <= 42) & (floor_chroma <= 18)).all(axis=1))
    strength = abs(gray[y + 4, x].astype(float) - gray[y - 4, x])
    dark_edge = gray[y[:, None] + [-2, 0, 2], x[:, None]].min(axis=1).astype(float)
    seam = np.minimum(gray[y + 5, x], gray[y - 5, x]) - dark_edge
    edge_visible = edges[y[:, None] + [-2, -1, 0, 1, 2], x[:, None]].any(axis=1)
    within_segment = (x >= start) & (x <= end)
    observed = red_observed | (within_segment & edge_visible & ((strength >= 8) | (seam >= 9)))
    supported = pale_face & floor_visible & observed
    if supported.mean() < (.43 if marked else .58):
        return []
    indices = np.flatnonzero(supported)
    step = max(3, round(.008 * width))
    breaks = np.flatnonzero(np.diff(indices) > step)
    if marked:
        # Texture and print can interrupt the edge for a few pixels. An
        # interruption with no visible floor can be an occluder, so keep it.
        max_break = max(step, min(16, round(.045 * width)))
        breaks = [i for i in breaks if indices[i + 1] - indices[i] > max_break or
                  not floor_visible[indices[i] + 1:indices[i + 1]].all()]
    parts = []
    for group in np.split(indices, np.asarray(breaks, dtype=int) + 1):
        if len(group) < max(14 if marked else 24, round(.04 * width)):
            continue
        first, last = group[0], group[-1]
        if len(group) >= .70 * (x[last] - x[first] + 1):
            endpoints = [x[first], x[last]]
            rows = y[[first, last]]
            if red_observed[group].any():
                slope, intercept = np.polyfit(x[group], y[group], 1)
                rows = np.rint(slope * np.asarray(endpoints) + intercept).astype(int)
            parts.append(np.column_stack((endpoints, rows)).tolist())
    return parts


def same_foot_axis(axis, line, height):
    """Associate disjoint observations without drawing a line between them."""
    slope = (axis[1, 1] - axis[0, 1]) / (axis[1, 0] - axis[0, 0])
    delta = line[:, 1] - (axis[0, 1] + slope * (line[:, 0] - axis[0, 0]))
    return abs(delta).max() <= max(4, .015 * height)


def wall_bottom_segments(wall):
    segments = wall.get("bottom_segments")
    if segments is not None:
        return segments
    segment = wall.get("bottom_pixels")
    return [] if segment is None else [segment]


def attach_visible_wall_feet(gray, hsv, lab, floor, candidates, feet):
    if not candidates:
        return []
    height, width = gray.shape
    edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), .7), 12, 42)
    raw = cv2.HoughLinesP(edges.copy(), 1, np.pi / 360, max(17, width // 30),
                          minLineLength=max(24, width // 16), maxLineGap=max(5, width // 60))
    lines = [] if raw is None else list(raw.reshape(-1, 2, 2))
    lines = [(line, False) for line in lines]
    lines.extend((np.asarray(foot["pixels"]), True) for foot in feet)
    for candidate in candidates:
        upper = np.asarray(candidate["pixels"])
        seed = candidate.get("bottom_pixels")
        seed = None if seed is None else np.asarray(seed)
        options = []
        for line, marked in ([(seed, True)] if seed is not None else []) + lines:
            lower = line[np.argsort(line[:, 0])]
            if lower[1, 0] - lower[0, 0] < 22:
                continue
            if seed is not None and not same_foot_axis(seed, lower, height):
                continue
            parts = observed_foot_parts(gray, hsv, lab, floor, edges, upper, lower,
                                        marked=marked or seed is not None)
            if line is seed:
                extended = observed_foot_parts(gray, hsv, lab, floor, edges, upper, lower,
                                               marked=True, extend_marked=True)
                if extended:
                    options.append((sum(part[1][0] - part[0][0] for part in extended),
                                    lower, extended))
            if parts:
                length = sum(part[1][0] - part[0][0] for part in parts)
                options.append((length, lower, parts))
        chosen = []
        if options:
            options.sort(key=lambda item: item[0], reverse=True)
            axis = seed if seed is not None else options[0][1]
            for _, lower, parts in options:
                if not same_foot_axis(axis, lower, height):
                    continue
                for part in parts:
                    if any(min(part[1][0], other[1][0]) > max(part[0][0], other[0][0])
                           for other in chosen):
                        continue
                    chosen.append(part)
        if chosen:
            candidate["bottom_segments"] = sorted(chosen, key=lambda part: part[0][0])
            candidate["bottom_pixels"] = max(chosen, key=lambda part: part[1][0] - part[0][0])
        else:
            candidate["bottom_pixels"] = None
    return [candidate for candidate in candidates
            if not any(other is not candidate and
                       any(matching_rgb_top(candidate["pixels"], {"pixels": part}) and
                           same_foot_axis(np.asarray(candidate["pixels"]), np.asarray(part), height)
                           for part in wall_bottom_segments(other))
                       for other in candidates)]


def rgb_perimeter_candidates(image, min_support=.48):
    """Keep long outer edges and short edges that meet them at a corner."""
    height, width = image.shape[:2]
    tops = detect_wall_tops(image, min_support, metric=True)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    feet = []
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(float)
    floor = np.median(lab[int(height * .58):int(height * .8),
                          int(width * .38):int(width * .65)], axis=(0, 1))
    anchors, short = [], []
    for line in tops:
        if marked_wall_foot(gray, hsv, line["pixels"]):
            feet.append(line)
            continue
        span = np.asarray(line["pixels"], dtype=float)
        direction = span[1] - span[0]
        length = np.linalg.norm(direction)
        if length < 1:
            continue
        normal = np.array([-direction[1], direction[0]]) / length
        along = span[0] + np.linspace(.15, .85, 20)[:, None] * direction
        probes = np.rint(along[:, None] + normal * height * np.array([.035, .060, .095])[None, :, None]).astype(int)
        visible = ((probes >= [0, 0]) & (probes < [width, height])).all(axis=-1)
        if visible.sum() >= 20:
            x, y = probes[visible].T
            difference = abs(lab[y, x] - floor)
            floor_support = np.mean((difference[:, 0] < 52) &
                                    (np.linalg.norm(difference[:, 1:], axis=1) < 22))
            if floor_support < .45:
                continue
        center = span.mean(axis=0)
        touches_frame_side = span[:, 0].min() < .12 * width or span[:, 0].max() > .88 * width
        if length >= .30 * width and (touches_frame_side or center[1] < .24 * height):
            anchors.append(line)
        elif .13 * width <= length < .30 * width:
            short.append(line)
    accepted = []
    for line in anchors:
        if not any(matching_rgb_top(edge["pixels"], line) for edge in accepted):
            accepted.append(line)
    for line in short:
        span = np.asarray(line["pixels"], dtype=float)
        direction = span[1] - span[0]
        length = np.linalg.norm(direction)
        joins_corner = False
        for anchor in accepted:
            other = np.asarray(anchor["pixels"], dtype=float)
            axis = other[1] - other[0]
            angle = abs(float(direction @ axis / (length * np.linalg.norm(axis))))
            if angle >= .98:
                continue
            t, s = np.linalg.solve(np.column_stack((direction, -axis)), other[0] - span[0])
            gap = max(min(abs(t), abs(t - 1)) * length,
                      min(abs(s), abs(s - 1)) * np.linalg.norm(axis))
            joins_corner |= gap < .045 * width
        if joins_corner and not any(matching_rgb_top(edge["pixels"], line) for edge in accepted):
            accepted.append(line)
    recovered = []
    for line in recover_perimeter_edges(gray, hsv, feet, min_support):
        if any(matching_rgb_top(edge["pixels"], line) for edge in recovered):
            continue
        if line["bottom_pixels"] is not None:
            accepted = [edge for edge in accepted
                        if not (traces_back_rim(gray, hsv, edge, line) or
                                matching_rgb_top(edge["pixels"], line))]
        elif any(matching_rgb_top(edge["pixels"], line) for edge in accepted):
            continue
        recovered.append(line)
    candidates = attach_visible_wall_feet(gray, hsv, lab, floor, recovered + accepted, feet)
    return [{"bottom_pixels": None, **line, "height_verified": False} for line in candidates[:4]]


def axis_frame(up):
    forward = np.array([0., 0., 1.]) - up[2] * up
    length = np.linalg.norm(forward)
    if length < .2:
        raise PoseUnavailable("camera looks too steeply down for wall geometry")
    forward /= length
    return np.column_stack((np.cross(forward, up), forward))


def matching_rgb_top(projected, candidate):
    """Associate a short RGB observation without extending unseen wall spans."""
    a, b = np.asarray(projected, dtype=float)
    delta = b - a
    length = np.linalg.norm(delta)
    if length < 8:
        return False
    tangent = delta / length
    normal = np.array([-tangent[1], tangent[0]])
    offsets = np.asarray(candidate["pixels"]) - a
    along = offsets @ tangent
    overlap = min(length, along.max()) - max(0, along.min())
    return overlap >= min(25, length * .5) and np.max(abs(offsets @ normal)) < 12


def runs(indices, max_gap):
    return np.split(indices, np.flatnonzero(np.diff(indices) > max_gap) + 1)


def metric_segments(points, up, offset, axes, height):
    """Fit upright strips in ground coordinates using low and high depth returns."""
    heights = points @ up + offset
    low_height = max(.004, min(.012, .25 * height))
    mask = (heights >= low_height) & (heights <= height + .020)
    xy, heights = points[mask] @ axes, heights[mask]
    resolution = .012
    origin = np.array([-3.6, -3.6])
    pixels = np.rint((xy - origin) / resolution).astype(int)
    raster = np.zeros((601, 601), np.uint8)
    inside = ((pixels >= 0) & (pixels < 601)).all(axis=1)
    pixels = pixels[inside]
    raster[pixels[:, 1], pixels[:, 0]] = 255
    raw = cv2.HoughLinesP(raster, 1, np.pi / 360, 15,
                          minLineLength=18, maxLineGap=7)
    if raw is None:
        return []
    segments = []
    for line in raw.reshape(-1, 4):
        a, b = line.reshape(2, 2) * resolution + origin
        tangent = (b - a) / np.linalg.norm(b - a)
        normal = np.array([-tangent[1], tangent[0]])
        along = (xy - a) @ tangent
        mask = (abs((xy - a) @ normal) < .018) & (along >= -.06) & (
            along <= np.linalg.norm(b - a) + .06)
        if mask.sum() < 20:
            continue
        cloud, h = xy[mask], heights[mask]
        center = cloud.mean(axis=0)
        _, _, vectors = np.linalg.svd(cloud - center, full_matrices=False)
        direction = vectors[0]
        coordinate = (cloud - center) @ direction
        bins = np.floor(coordinate / .05).astype(int)
        supported = []
        for index in np.unique(bins):
            samples = h[bins == index]
            if len(samples) >= 4 and samples.min() <= height * .48 and samples.max() >= height * .73:
                supported.append(index)
        for cluster in runs(np.asarray(supported), 2):
            if len(cluster) < 4 or cluster[-1] - cluster[0] < 4:
                continue
            span = coordinate[np.isin(bins, cluster)]
            endpoints = center + span[[np.argmin(span), np.argmax(span)], None] * direction
            segments.append((len(cluster), endpoints))
    accepted = []
    for _, segment in sorted(segments, key=lambda entry: entry[0], reverse=True):
        direction = segment[1] - segment[0]
        direction /= np.linalg.norm(direction)
        normal = np.array([-direction[1], direction[0]])
        if any(np.max(abs((other - segment[0]) @ normal)) < .04 and
               np.max((other - segment[0]) @ direction) > -.03 and
               np.min((other - segment[1]) @ direction) < .03 for other in accepted):
            continue
        accepted.append(segment)
    return accepted


def field_constraints(segments, size=3.0):
    corners, opposite = [], []
    for (i, a), (j, b) in combinations(enumerate(segments), 2):
        u, v = a[1] - a[0], b[1] - b[0]
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        cosine = abs(float(u @ v / (nu * nv)))
        if cosine < math.sin(math.radians(12)):
            t, s = np.linalg.solve(np.column_stack((u, -v)), b[0] - a[0])
            endpoint_error = max(min(abs(t), abs(t - 1)) * nu,
                                 min(abs(s), abs(s - 1)) * nv)
            if endpoint_error < .25:
                corners.append({"walls": [i, j], "point_m": (a[0] + t * u).tolist()})
        if cosine > math.cos(math.radians(10)):
            separation = abs(float((b.mean(axis=0) - a[0]) @ np.array([-u[1], u[0]]) / nu))
            if abs(separation - size) < .20:
                opposite.append({"walls": [i, j], "separation_m": separation})
    return corners, opposite


def detect_field(image, depth=None, calibration=None, height=.015, size=3., camera_height=.30):
    """Return measured walls, RGB-only proposals, and compatible field constraints."""
    if depth is None:
        return {"walls": [], "rgb_candidates": rgb_perimeter_candidates(image), "corners": [], "opposite": [],
                "depth_status": "unavailable"}
    if calibration is None:
        raise ValueError("paired depth requires camera calibration")
    rgb = detect_wall_edges(image, .48)
    depth_cal, rgb_cal, rotation, translation = calibration
    if image.shape[:2] != (rgb_cal.height, rgb_cal.width):
        raise ValueError("RGB dimensions do not match calibration")
    try:
        from field_wall_height import WallHeightCheck
        geometry = WallHeightCheck(depth, depth_cal, rgb_cal, rotation, translation,
                                   camera_height_m=camera_height)
        axes = axis_frame(geometry.up)
    except PoseUnavailable as failure:
        return {"walls": [], "rgb_candidates": rgb, "corners": [], "opposite": [],
                "depth_status": str(failure)}
    segments = metric_segments(geometry.points, geometry.up, geometry.offset, axes, height)
    walls = []
    matched = set()
    for segment in segments:
        foot = segment @ axes.T - geometry.offset * geometry.up
        pixels = []
        for level in (height, 0):
            uv, _ = cv2.projectPoints(foot + level * geometry.up, np.zeros(3), np.zeros(3),
                                      rgb_cal.matrix, rgb_cal.distortion)
            pixels.append(np.rint(uv.reshape(2, 2)).astype(int).tolist())
        supporting = {i for i, line in enumerate(rgb) if matching_rgb_top(pixels[0], line)}
        matched.update(supporting)
        walls.append({"pixels": pixels[0], "bottom_pixels": pixels[1], "height_verified": True,
                      "rgb_supported": bool(supporting),
                      "ground_m": segment.tolist()})
    corners, opposite = field_constraints(segments, size)
    return {"walls": walls, "rgb_candidates": [line for i, line in enumerate(rgb) if i not in matched],
            "corners": corners, "opposite": opposite,
            "depth_status": "paired"}


class FieldHistory:
    """Count repeat observations at a stationary camera pose without retaining old lines."""

    def __init__(self):
        self.previous = []

    def update(self, result):
        current = []
        for wall in result["walls"]:
            segment = np.asarray(wall["ground_m"])
            count = 1
            for previous, hits in self.previous:
                distance = min(np.linalg.norm(previous - segment, axis=1).max(),
                               np.linalg.norm(previous[::-1] - segment, axis=1).max())
                if distance < .12:
                    count = max(count, hits + 1)
            wall["consecutive_frames"] = count
            current.append((segment, count))
        self.previous = current
        return result


def draw_field(image, result):
    canvas = image.copy()
    for depth_verified, candidates in ((False, result["rgb_candidates"]), (True, result["walls"])):
        for candidate in candidates:
            edges = [(candidate["pixels"], (35, 220, 255))]
            edges.extend((part, (255, 210, 80)) for part in wall_bottom_segments(candidate))
            for points, color in edges:
                a, b = np.asarray(points)
                if depth_verified:
                    cv2.line(canvas, tuple(a), tuple(b), (70, 245, 80), 2, cv2.LINE_AA)
                else:
                    length = np.linalg.norm(b - a)
                    if length < 1:
                        continue
                    for start in np.arange(0, length, 18):
                        p = a + (b - a) * start / length
                        q = a + (b - a) * min(start + 10, length) / length
                        cv2.line(canvas, tuple(p.astype(int)), tuple(q.astype(int)), color, 2, cv2.LINE_AA)
    label = f"DEPTH WALLS: {len(result['walls'])} | RGB CANDIDATES: {len(result['rgb_candidates'])}"
    for thickness, color in ((3, (15, 15, 15)), (1, (245, 245, 245))):
        cv2.putText(canvas, label, (8, canvas.shape[0] - 9), cv2.FONT_HERSHEY_SIMPLEX,
                    .43, color, thickness, cv2.LINE_AA)
    return canvas
