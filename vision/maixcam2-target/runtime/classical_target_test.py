"""Immediate no-model target test for MaixCAM2; also useful before data capture."""

from maix import app, camera, display, image, time
import cv2
import numpy as np


# MaixCAM2 GC4653/SC850SL high-frame-rate modes top out at 60 fps.
cam = camera.Camera(320, 240, image.Format.FMT_RGB888, fps=60, buff_num=1)
disp = display.Display()
smooth = None
search_prior = None
search_size = 0.0
lost_frames = 0
roi_enabled = False
frame_seq = 0
loop_ms_ema = 16.7
paper_quad_smooth = None
paper_quad_age = 999
quick_fail_streak = 0
TRACK_ROI_W = 208
TRACK_ROI_H = 208
SMALL_ROI_W = 144
SMALL_ROI_H = 120
FAST_TRACK_SIZE = 130
FAST_ROI_SIZE = 144
FAST_MASK_SIZE = 128
VALIDATE_PERIOD = 12
GLOBAL_VALIDATE_PERIOD = 48
KERNEL3 = np.ones((3, 3), np.uint8)


def make_red_mask(rgb, close=True):
    """Return a glare-tolerant red mask without HSV conversion."""
    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    red_delta = cv2.subtract(r, cv2.addWeighted(g, 0.5, b, 0.5, 0))
    red_green = cv2.subtract(r, g)
    red_blue = cv2.subtract(r, b)
    pale = cv2.bitwise_and(cv2.inRange(red_delta, 5, 255),
                           cv2.inRange(red_green, 3, 255))
    pale = cv2.bitwise_and(pale, cv2.inRange(r, 55, 255))
    strong = cv2.bitwise_and(cv2.inRange(red_delta, 16, 255),
                             cv2.inRange(red_green, 8, 255))
    strong = cv2.bitwise_and(strong, cv2.inRange(red_blue, 8, 255))
    frame_area = rgb.shape[0] * rgb.shape[1]
    red_pixels = cv2.countNonZero(pale)
    strong_pixels = cv2.countNonZero(strong)
    if strong_pixels > frame_area * 0.12:
        mask = np.zeros_like(strong)
    elif red_pixels > frame_area * 0.30:
        mask = strong
    else:
        mask = pale
    if close:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL3)
    return mask, red_pixels


def ellipse_candidates(binary, min_points, min_area, min_axis, max_diameter):
    contours, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    result = []
    for contour in contours:
        if len(contour) < min_points or cv2.contourArea(contour) < min_area:
            continue
        (cx, cy), (a, b), angle = cv2.fitEllipse(contour)
        if min(a, b) < min_axis or max(a, b) > max_diameter:
            continue
        axis_ratio = max(a, b) / max(1.0, min(a, b))
        if axis_ratio <= 8.0:
            major_angle = (angle + (90.0 if a > b else 0.0)) % 180.0
            result.append((cx, cy, max(a, b), axis_ratio, major_angle))
    return result


def fit_radius_line(points, radius2):
    mean_r = float(np.mean(radius2))
    mean_p = np.mean(points, axis=0)
    centered_r = radius2 - mean_r
    denom = float(np.dot(centered_r, centered_r))
    if denom < 1e-6:
        return mean_p, np.linalg.norm(points - mean_p, axis=1)
    slope = np.sum(centered_r[:, None] * (points - mean_p), axis=0) / denom
    center = mean_p - slope * mean_r
    residual = np.linalg.norm(points - (center + radius2[:, None] * slope), axis=1)
    return center, residual


def projective_center(group):
    points = np.asarray([(e[0], e[1]) for e in group], dtype=np.float32)
    radius2 = np.square(np.asarray([e[2] for e in group], dtype=np.float32))
    radius2 /= max(1.0, float(radius2.max()))
    return fit_radius_line(points, radius2)[0]


def diagonal_center(corners):
    points = corners.reshape(4, 2).astype(np.float32)
    sums = points[:, 0] + points[:, 1]
    diffs = points[:, 0] - points[:, 1]
    tl, br = points[np.argmin(sums)], points[np.argmax(sums)]
    tr, bl = points[np.argmax(diffs)], points[np.argmin(diffs)]
    a = br - tl
    b = bl - tr
    cross = a[0] * b[1] - a[1] * b[0]
    if abs(float(cross)) < 1e-5:
        return np.mean(points, axis=0)
    delta = tr - tl
    t = (delta[0] * b[1] - delta[1] * b[0]) / cross
    return tl + t * a


def square_candidate(gray, red_mask, prior=None):
    mean_gray = int(np.mean(gray))
    bright = cv2.inRange(gray, max(75, min(210, mean_gray + 18)), 255)
    dark = cv2.inRange(gray, 0, max(25, mean_gray - 28))
    contours = []
    for binary in (bright, dark):
        found, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)
        contours.extend(found)
    frame_area = gray.shape[0] * gray.shape[1]
    best_center, best_span, best_corners, best_score = None, 0.0, None, -1.0
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < max(180.0, frame_area * 0.006) or area > frame_area * 0.94:
            continue
        perimeter = cv2.arcLength(contour, True)
        quad = cv2.approxPolyDP(contour, 0.035 * perimeter, True)
        if len(quad) != 4 or not cv2.isContourConvex(quad):
            continue
        x, y, w, h = cv2.boundingRect(quad)
        ratio = w / max(1.0, float(h))
        if ratio < 0.42 or ratio > 2.10:
            continue
        red_inside = cv2.countNonZero(red_mask[y:y + h, x:x + w])
        if red_inside < max(4, int(area * 0.0007)):
            continue
        center = diagonal_center(quad)
        if prior is not None:
            distance = float(np.hypot(center[0] - prior[0], center[1] - prior[1]))
            if distance > max(38.0, 0.70 * max(w, h)):
                continue
        else:
            distance = 0.0
        score = red_inside + 0.002 * area - 0.10 * distance
        if score > best_score:
            best_center = center
            best_span = float(max(w, h))
            best_corners = quad.reshape(4, 2).astype(np.float32)
            best_score = score
    return best_center, best_span, best_corners


def center_dot(red_mask, predicted, target_span):
    if predicted is None or target_span < 12:
        return None
    half = max(3, min(11, int(target_span * 0.065)))
    cx, cy = int(round(float(predicted[0]))), int(round(float(predicted[1])))
    x0, x1 = max(0, cx - half), min(red_mask.shape[1], cx + half + 1)
    y0, y1 = max(0, cy - half), min(red_mask.shape[0], cy + half + 1)
    patch = red_mask[y0:y1, x0:x1]
    count = cv2.countNonZero(patch)
    if count < 1 or count > max(7, int(patch.size * 0.28)):
        return None
    moments = cv2.moments(patch, binaryImage=True)
    if moments['m00'] <= 0:
        return None
    px = x0 + moments['m10'] / moments['m00']
    py = y0 + moments['m01'] / moments['m00']
    if np.hypot(px - predicted[0], py - predicted[1]) > half * 0.72:
        return None
    return np.asarray((px, py), dtype=np.float32)


def red_near_count(red_mask, center, diameter):
    half = max(8, int(diameter * 0.60))
    cx, cy = int(center[0]), int(center[1])
    x0, x1 = max(0, cx - half), min(red_mask.shape[1], cx + half + 1)
    y0, y1 = max(0, cy - half), min(red_mask.shape[0], cy + half + 1)
    return cv2.countNonZero(red_mask[y0:y1, x0:x1])


def edge_family_quality(group, strict=False):
    if len(group) < 3:
        return False
    angled = [e for e in group if e[3] > 1.28]
    angle_consistent = False
    if len(angled) >= 3:
        reference = angled[0][4]
        angle_error = [abs(((e[4] - reference + 90.0) % 180.0) - 90.0)
                       for e in angled]
        allowed = 12.0 if strict else 32.0
        if sum(error <= allowed for error in angle_error) < len(angled) * 0.72:
            return False
        angle_consistent = True
    ordered = sorted(e[2] for e in group)
    sizes = [ordered[0]]
    for value in ordered[1:]:
        if value - sizes[-1] > max(1.35, sizes[-1] * 0.075):
            sizes.append(value)
    gaps = [sizes[i + 1] - sizes[i] for i in range(len(sizes) - 1)]
    if len(gaps) >= 2 and max(gaps) > (2.25 if strict else 3.2) * min(gaps):
        return False
    if len(group) == 3:
        return angle_consistent and len(sizes) == 3
    points = np.asarray([(e[0], e[1]) for e in group], dtype=np.float32)
    radius2 = np.square(np.asarray([e[2] for e in group], dtype=np.float32))
    radius2 /= max(1.0, float(radius2.max()))
    _, residual = fit_radius_line(points, radius2)
    limit = max(3.0, 0.10 * sizes[-1])
    return int(np.count_nonzero(residual <= limit)) >= max(3, int(len(group) * 0.70))


def edge_ring_candidate(gray, red_mask, anchor, use_roi):
    attempts = []
    if use_roi:
        attempts.append((gray, 1.0, 3))
    else:
        small = cv2.resize(gray, (160, 120), interpolation=cv2.INTER_AREA)
        attempts.append((small, 2.0, 4))
        if cv2.countNonZero(red_mask) >= 80:
            attempts.append((gray, 1.0, 3))
    for work, scale, required in attempts:
        edges = cv2.Canny(cv2.blur(work, (3, 3)), 8, 24)
        if cv2.countNonZero(edges) > work.shape[0] * work.shape[1] * 0.20:
            continue
        local_anchor = None if anchor is None else np.asarray(anchor) / scale
        ellipses = ellipse_candidates(
            edges, 8, 5, 2.5, max(work.shape[:2]) * 1.10)
        group, levels = largest_concentric(
            ellipses, local_anchor, allow_two=(local_anchor is not None))
        if levels < required:
            continue
        center = projective_center(group) * scale
        diameter = max(e[2] for e in group) * scale
        red_near = red_near_count(red_mask, center, diameter)
        if scale == 2.0:
            if levels < (4 if anchor is not None else 6) or red_near < 8:
                continue
            if anchor is None and cv2.countNonZero(red_mask) < diameter * 1.10:
                continue
        elif anchor is None and levels <= 4:
            if diameter > 90 or not edge_family_quality(group, strict=True):
                continue
        elif anchor is None and levels == 5:
            continue
        elif (anchor is None and
              cv2.countNonZero(red_mask) < diameter * 1.10):
            continue
        elif anchor is None and red_near < 8:
            continue
        elif anchor is not None and red_near < 4:
            if not edge_family_quality(group, strict=False):
                continue
        return center, levels, diameter
    return None, 0, 0.0


def largest_concentric(ellipses, prior=None, allow_two=False):
    """Find a projected concentric family whose centers drift along one axis."""
    best, best_levels, best_score = [], 0, -1.0
    working = ellipses
    if prior is not None:
        working = [e for e in ellipses if
                   np.hypot(e[0] - prior[0], e[1] - prior[1]) <= max(40.0, 0.55 * e[2])]
        working = sorted(working, key=lambda e:
                         np.hypot(e[0] - prior[0], e[1] - prior[1]))[:24]
    for outer in working:
        outer_size = outer[2]
        if outer_size < 7:
            continue
        broad = []
        for item in working:
            if item[2] > outer_size * 1.08:
                continue
            distance = np.hypot(item[0] - outer[0], item[1] - outer[1])
            # A projective transform moves the apparent ellipse centers.  The
            # drift can be much larger than in the frontal/affine case.
            if distance <= max(7.0, 0.38 * outer_size):
                broad.append(item)
        required = 2 if allow_two and prior is not None and outer_size <= 44 else 3
        if len(broad) < required:
            continue

        group = broad
        if len(group) < required:
            continue

        # Inner/outer edges of one printed ring have nearly the same size. Count
        # radius levels rather than raw contours; the real target has five levels.
        ordered = sorted(e[2] for e in group)
        levels = [ordered[0]]
        for value in ordered[1:]:
            if value - levels[-1] > max(1.35, levels[-1] * 0.075):
                levels.append(value)
        span = ordered[-1] / max(1.0, ordered[0])
        min_levels = 2 if required == 2 else 3
        min_span = 1.22 if min_levels == 2 else (1.30 if outer_size <= 32 else 1.42)
        if len(levels) < min_levels or span < min_span:
            continue
        if len(levels) >= 3:
            gaps = [levels[i + 1] - levels[i] for i in range(len(levels) - 1)]
            if max(gaps) > 4.5 * max(1.0, min(gaps)):
                continue
        inner = min(group, key=lambda e: e[2])
        candidate_center = (inner[0], inner[1])
        drift = sum(np.hypot(e[0] - outer[0], e[1] - outer[1])
                    for e in group) / max(1.0, len(group) * outer_size)
        score = len(levels) * 10.0 + len(group) - drift
        if prior is not None:
            prior_distance = np.hypot(candidate_center[0] - prior[0], candidate_center[1] - prior[1])
            if min_levels == 2 and prior_distance > max(24.0, 0.85 * outer_size):
                continue
            # Temporal gating keeps the selected family on the same physical
            # target while the camera/gimbal viewpoint changes continuously.
            score += max(-20.0, 24.0 - 0.22 * prior_distance)
        if score > best_score:
            best, best_levels, best_score = group, len(levels), score
    return best, best_levels


def find_center_v7(img, prior=None, use_roi=False, prior_size=0.0):
    full_rgb = image.image2cv(img, ensure_bgr=False, copy=False)
    rgb = full_rgb
    offset_x, offset_y = 0, 0
    coord_scale = 1.0
    if prior is not None and use_roi:
        height, width = full_rgb.shape[:2]
        roi_w = TRACK_ROI_W if prior_size >= FAST_TRACK_SIZE else SMALL_ROI_W
        roi_h = TRACK_ROI_H if prior_size >= FAST_TRACK_SIZE else SMALL_ROI_H
        offset_x = max(0, min(width - roi_w,
                             int(round(float(prior[0]))) - roi_w // 2))
        offset_y = max(0, min(height - roi_h,
                             int(round(float(prior[1]))) - roi_h // 2))
        rgb = full_rgb[offset_y:offset_y + roi_h,
                       offset_x:offset_x + roi_w]
        prior = np.asarray((prior[0] - offset_x, prior[1] - offset_y),
                           dtype=np.float32)
        if prior_size >= FAST_TRACK_SIZE:
            coord_scale = roi_w / float(FAST_ROI_SIZE)
            rgb = cv2.resize(rgb, (FAST_ROI_SIZE, FAST_ROI_SIZE),
                             interpolation=cv2.INTER_AREA)
            prior /= coord_scale

    # One shared, allocation-light red segmentation for rings and center dot.
    red_mask, red_pixels = make_red_mask(rgb, close=True)

    # The white paper / square gives a projectively correct center through its
    # diagonal intersection. It is accepted only when red evidence is inside.
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    # A cropped tracking ROI usually cannot contain the complete A4 sheet.
    # Searching its paper contour there wastes most of the frame time and can
    # accidentally select a partial edge, so paper detection is global only.
    if use_roi:
        square_center, square_span, paper_quad = None, 0.0, None
    else:
        square_center, square_span, paper_quad = square_candidate(
            gray, red_mask, prior)
    anchor = prior if prior is not None else square_center

    max_diameter = max(rgb.shape[0], rgb.shape[1]) * 1.10
    ellipses = ellipse_candidates(red_mask, 7, 4, 2.2, max_diameter)
    best, levels = largest_concentric(
        ellipses, anchor, allow_two=(anchor is not None))
    if levels < 2 and square_center is not None and prior is not None:
        best, levels = largest_concentric(
            ellipses, square_center, allow_two=True)
    target_size = max((e[2] for e in best), default=0.0)
    ring_center = projective_center(best) if levels >= 2 else None
    # Reject a monitor/window contour that merely surrounds the target.  A real
    # portrait A4 sheet is about 1.05D by 1.485D for this 200 mm outer ring.
    if paper_quad is not None and target_size > 0:
        edge_lengths = [float(np.linalg.norm(
            paper_quad[(i + 1) % 4] - paper_quad[i])) for i in range(4)]
        edge_lengths.sort()
        short_side = 0.5 * (edge_lengths[0] + edge_lengths[1])
        long_side = 0.5 * (edge_lengths[2] + edge_lengths[3])
        if not (0.72 * target_size <= short_side <= 1.75 * target_size and
                0.95 * target_size <= long_side <= 2.25 * target_size):
            square_center, square_span, paper_quad = None, 0.0, None
    square_ok = square_center is not None
    ring_ok = ring_center is not None
    # If glare merges the paper edge into the background, a strong 4+ ring
    # family still defines the target's outer square bounding region reliably.
    if not square_ok and ring_ok and levels >= 4:
        square_center = ring_center.copy()
        square_span = target_size * 1.08
        square_ok = True

    # Acquisition needs four radius levels, or three levels confirmed by the
    # paper. Tracking may retain a two-level far target only with both prior and
    # paper confirmation. This removes cabinet/background false positives.
    accepted = False
    edge_used = False
    if ring_ok and levels >= 4:
        accepted = True
    elif ring_ok and levels >= 3 and (square_ok or prior is not None):
        accepted = True
    elif ring_ok and levels >= 2 and square_ok and prior is not None:
        accepted = True
    elif ring_ok and levels >= 2 and prior is not None and use_roi:
        accepted = True
    if not accepted:
        edge_center, edge_levels, edge_size = edge_ring_candidate(
            gray, red_mask, prior, use_roi)
        if edge_center is not None:
            ring_center = edge_center
            ring_ok = True
            target_size = edge_size
            levels = edge_levels
            accepted = True
            edge_used = True

    if not square_ok and ring_ok and levels >= 4:
        square_center = ring_center.copy()
        square_span = target_size * 1.08
        square_ok = True

    flags = ('S' if square_ok else '-') + ('C' if ring_ok else '-') + '-'
    paper_quad_full = None
    if paper_quad is not None:
        paper_quad_full = paper_quad * coord_scale
        paper_quad_full += np.asarray((offset_x, offset_y), dtype=np.float32)
    if not accepted:
        shown_size = target_size if target_size > 0 else square_span
        return None, (red_pixels, len(ellipses), len(best), levels,
                      flags, shown_size * coord_scale), paper_quad_full

    center = ring_center
    if square_ok:
        tolerance = max(9.0, 0.22 * max(target_size, square_span * 0.70))
        separation = float(np.hypot(center[0] - square_center[0],
                                    center[1] - square_center[1]))
        if target_size < 28:
            center = square_center
        elif separation <= tolerance:
            center = 0.78 * center + 0.22 * square_center
        elif edge_used:
            square_ok = False
            flags = '-C-'
        elif levels < 4:
            return None, (red_pixels, len(ellipses), len(best), levels,
                          flags, target_size * coord_scale), paper_quad_full
        else:
            square_ok = False
            flags = '-C-'

    span = max(target_size, square_span * 0.70)
    dot = center_dot(red_mask, center, span)
    if dot is not None:
        center = 0.72 * center + 0.28 * dot
        flags = flags[:2] + 'P'

    if 0 <= center[0] < rgb.shape[1] and 0 <= center[1] < rgb.shape[0]:
        center = center * coord_scale
        center = center + np.asarray((offset_x, offset_y), dtype=np.float32)
        return center, (red_pixels, len(ellipses), len(best), levels,
                        flags, target_size * coord_scale), paper_quad_full
    return None, (red_pixels, len(ellipses), len(best), levels,
                  flags, target_size * coord_scale), paper_quad_full


def find_center_fast(img, prior, prior_size):
    """Cheap inter-frame tracker; full geometry is revalidated periodically."""
    if prior is None or prior_size < 8:
        return None, (0, 0, 0, 0, 'T--', prior_size)
    full_rgb = image.image2cv(img, ensure_bgr=False, copy=False)
    height, width = full_rgb.shape[:2]
    # Keep only a narrow margin outside the outer ring.  A wide crop lets red
    # objects in the background pull the mask centroid away from the target.
    side = int(max(56, min(176, prior_size * 1.18)))
    x0 = max(0, min(width - side, int(round(float(prior[0]))) - side // 2))
    y0 = max(0, min(height - side, int(round(float(prior[1]))) - side // 2))
    rgb = full_rgb[y0:y0 + side, x0:x0 + side]
    scale = 1.0
    if side > FAST_MASK_SIZE:
        scale = side / float(FAST_MASK_SIZE)
        rgb = cv2.resize(rgb, (FAST_MASK_SIZE, FAST_MASK_SIZE),
                         interpolation=cv2.INTER_AREA)
    mask, red_pixels = make_red_mask(rgb, close=False)

    local_prior = ((np.asarray(prior, dtype=np.float32) -
                    np.asarray((x0, y0), dtype=np.float32)) / scale)
    dot = center_dot(mask, local_prior, prior_size / scale)
    if dot is not None:
        center = dot * scale + np.asarray((x0, y0), dtype=np.float32)
        return center, (red_pixels, 0, 0, 0, 'TDP', prior_size)

    def moment_center(binary, minimum):
        count = cv2.countNonZero(binary)
        if count < minimum:
            return None
        moments = cv2.moments(binary, binaryImage=True)
        if moments['m00'] <= 0:
            return None
        local = np.asarray((moments['m10'] / moments['m00'],
                            moments['m01'] / moments['m00']), dtype=np.float32)
        candidate = local * scale + np.asarray((x0, y0), dtype=np.float32)
        jump = float(np.hypot(candidate[0] - prior[0],
                              candidate[1] - prior[1]))
        gate = max(10.0, min(prior_size * 0.22, side * scale * 0.18))
        return candidate if jump <= gate else None

    center = moment_center(mask, max(6, int(prior_size / scale * 0.12)))
    method = 'TCP'
    if center is None:
        # LCD colour shifts and long-distance blur can erase the red hue while
        # the five ring edges remain.  Edge moments are still very cheap in the
        # small crop and preserve the frame-by-frame control update.
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        edges = cv2.Canny(cv2.blur(gray, (3, 3)), 8, 24)
        edges[:2, :] = 0
        edges[-2:, :] = 0
        edges[:, :2] = 0
        edges[:, -2:] = 0
        if cv2.countNonZero(edges) <= edges.size * 0.24:
            center = moment_center(edges, max(16, int(prior_size / scale)))
        method = 'TEP'
    if center is None:
        return None, (red_pixels, 0, 0, 0, 'T--', prior_size)
    return center, (red_pixels, 0, 0, 0, method, prior_size)


def inferred_a4_quad(center, circle_diameter):
    """The supplied target is centered on portrait A4: 210/200 by 297/200."""
    half_w = max(6.0, circle_diameter * 0.525)
    half_h = max(9.0, circle_diameter * 0.7425)
    cx, cy = float(center[0]), float(center[1])
    return np.asarray(((cx - half_w, cy - half_h),
                       (cx + half_w, cy - half_h),
                       (cx + half_w, cy + half_h),
                       (cx - half_w, cy + half_h)), dtype=np.float32)


def draw_quad(frame, corners, color, thickness=2):
    points = np.rint(corners).astype(np.int32)
    for index in range(4):
        p1 = points[index]
        p2 = points[(index + 1) % 4]
        x1, y1 = max(0, min(319, int(p1[0]))), max(0, min(239, int(p1[1])))
        x2, y2 = max(0, min(319, int(p2[0]))), max(0, min(239, int(p2[1])))
        frame.draw_line(x1, y1, x2, y2, color, thickness=thickness)


while not app.need_exit():
    start = time.ticks_ms()
    frame = cam.read()
    frame_seq += 1
    global_check = (search_prior is None or
                    frame_seq % GLOBAL_VALIDATE_PERIOD == 0)
    geometry_check = (global_check or not roi_enabled or
                      frame_seq % VALIDATE_PERIOD == 0)
    paper_quad_candidate = None
    if geometry_check:
        center, stats, paper_quad_candidate = find_center_v7(
            frame, search_prior, roi_enabled and not global_check, search_size)
        stage = 'G' if global_check else 'V'
        quick_fail_streak = 0 if center is not None else quick_fail_streak
    else:
        center, stats = find_center_fast(frame, search_prior, search_size)
        stage = 'T'
        if center is None:
            quick_fail_streak += 1
            # One or two doubtful frames are held at the last validated center.
            # This avoids both a bad jump and an expensive full fit caused by a
            # single glare/blur frame. Persistent loss still triggers recovery.
            if quick_fail_streak <= 2:
                center = search_prior.copy()
                stats = (0, 0, 0, 0, 'TH-', search_size)
                stage = 'H'
            else:
                center, stats, paper_quad_candidate = find_center_v7(
                    frame, search_prior, roi_enabled, search_size)
                stage = 'R'
                if center is not None:
                    quick_fail_streak = 0
        else:
            quick_fail_streak = 0
    red_pixels, ellipse_count, group_count, level_count, flags, target_size = stats
    if center is not None:
        was_lost = lost_frames
        lost_frames = 0
        previous_smooth = None if smooth is None else smooth.copy()
        alpha = 0.55 if target_size < 34 else 0.72
        smooth = (center if smooth is None or was_lost > 5 else
                  alpha * center + (1.0 - alpha) * smooth)
        movement = (np.zeros(2, dtype=np.float32) if previous_smooth is None else
                    smooth - previous_smooth)
        search_prior = smooth.copy()
        search_size = (target_size if search_size <= 0 or was_lost > 5 else
                       0.80 * search_size + 0.20 * target_size)
        roi_enabled = (search_size > 8 and
                       search_size < min(TRACK_ROI_W, TRACK_ROI_H) * 0.82)

        if paper_quad_candidate is not None:
            paper_quad_smooth = paper_quad_candidate.copy()
            paper_quad_age = 0
        elif paper_quad_smooth is not None and paper_quad_age < 96:
            paper_quad_smooth += movement
            paper_quad_age += 1
        else:
            paper_quad_age += 1

        cx, cy = int(round(smooth[0])), int(round(smooth[1]))
        radius = max(4, min(150, int(round(search_size * 0.5))))
        if paper_quad_smooth is not None and paper_quad_age < 96:
            border = paper_quad_smooth
            border_source = 'Q'
        else:
            border = inferred_a4_quad(smooth, search_size)
            border_source = 'A4'
        draw_quad(frame, border, image.COLOR_BLUE, thickness=2)
        frame.draw_circle(cx, cy, radius, image.COLOR_GREEN, thickness=2)
        frame.draw_cross(cx, cy, image.COLOR_YELLOW, size=12, thickness=2)
        frame.draw_string(3, 28, f"dx={cx-160} dy={cy-120}", image.COLOR_YELLOW)
    else:
        border_source = '--'
        lost_frames += 1
        if smooth is not None and lost_frames <= 5:
            cx, cy = int(round(smooth[0])), int(round(smooth[1]))
            frame.draw_cross(cx, cy, image.COLOR_ORANGE, size=10, thickness=2)
            frame.draw_string(3, 28, f"HOLD {lost_frames}/5", image.COLOR_ORANGE)
        else:
            frame.draw_string(3, 28, "NO TARGET", image.COLOR_RED)
        # Retain a search-only prior longer than the five-frame output hold.
        if lost_frames > 18:
            smooth = None
            search_prior = None
            search_size = 0.0
            roi_enabled = False
            paper_quad_smooth = None
            paper_quad_age = 999
    frame.draw_string(3, 52,
                      f"{stage}/{flags} L={level_count} D={int(target_size)} "
                      f"R={int(roi_enabled)} B={border_source}", image.COLOR_GREEN)
    work_ms = max(1, time.ticks_ms() - start)
    shown_fps = 1000.0 / max(1.0, loop_ms_ema)
    frame.draw_string(3, 3,
                      f"V8_RT {stage} W={work_ms}ms AVG={shown_fps:.1f}FPS",
                      image.COLOR_GREEN)
    disp.show(frame)
    total_ms = max(1, time.ticks_ms() - start)
    loop_ms_ema = 0.90 * loop_ms_ema + 0.10 * total_ms
