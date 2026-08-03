"""Fail-safe tracker shared by deployment and host regression."""

from math import log


class TargetTracker:
    def __init__(self, control_conf=0.64, confirm_frames=4,
                 hold_conf=0.52, max_missed_frames=2,
                 position_alpha=0.45, size_alpha=0.35):
        self.control_conf = control_conf
        self.confirm_frames = confirm_frames
        self.hold_conf = min(float(hold_conf), float(control_conf))
        self.max_missed_frames = max(0, int(max_missed_frames))
        self.position_alpha = float(position_alpha)
        self.size_alpha = float(size_alpha)
        self.reset()

    def reset(self):
        self.candidate = None
        self.candidate_diameter = 0.0
        self.candidate_hits = 0
        self.locked = False
        self.smooth = None
        self.last_diameter = 0.0
        self.missed_frames = 0

    @staticmethod
    def center(obj):
        return (float(obj.x) + float(obj.w) / 2,
                float(obj.y) + float(obj.h) / 2)

    @staticmethod
    def diameter(obj):
        return max(1.0, float(max(obj.w, obj.h)))

    @staticmethod
    def plausible(obj, width, height):
        w, h = float(obj.w), float(obj.h)
        aspect = w / max(1.0, h)
        return (w >= 5 and h >= 5 and
                1 / 1.62 <= aspect <= 1.62 and
                w * h <= 0.78 * width * height and
                max(w, h) <= 0.92 * max(width, height))

    @staticmethod
    def same_track(center, diameter, reference, reference_diameter):
        if reference is None or reference_diameter <= 0:
            return False
        dx, dy = center[0] - reference[0], center[1] - reference[1]
        distance = (dx * dx + dy * dy) ** 0.5
        scale = max(diameter, reference_diameter) / max(
            1.0, min(diameter, reference_diameter))
        return (distance <= 0.60 * max(diameter, reference_diameter) + 8
                and scale <= 1.65)

    def select(self, objects, reference, reference_diameter, fallback=True):
        if not objects:
            return None
        matches = []
        if reference is not None:
            for obj in objects:
                center, diameter = self.center(obj), self.diameter(obj)
                if self.same_track(center, diameter, reference,
                                   reference_diameter):
                    dx, dy = center[0] - reference[0], center[1] - reference[1]
                    distance = (dx * dx + dy * dy) ** 0.5
                    scale = max(diameter, reference_diameter) / max(
                        1.0, min(diameter, reference_diameter))
                    matches.append((distance / max(diameter,
                                    reference_diameter) +
                                    0.35 * abs(log(scale)), obj))
        if matches:
            return min(matches, key=lambda item: item[0])[1]
        return (max(objects, key=lambda obj: float(obj.score))
                if fallback else None)

    def update(self, objects, width, height):
        plausible = [o for o in objects if self.plausible(o, width, height)]
        strong = [o for o in plausible
                  if float(o.score) >= self.control_conf]
        if self.locked:
            # Confidence hysteresis: a target must be strong to acquire, but a
            # spatially consistent target may use a lower score to stay locked.
            hold = [o for o in plausible
                    if float(o.score) >= self.hold_conf]
            target = self.select(hold, self.smooth, self.last_diameter,
                                 fallback=False)
        else:
            target = self.select(strong, self.candidate,
                                 self.candidate_diameter)
        verified = False
        if target is None:
            if self.locked:
                # Preserve only the internal track memory. The current frame
                # remains unverified, so deployment sends no valid control.
                self.missed_frames += 1
                if self.missed_frames > self.max_missed_frames:
                    self.reset()
            else:
                self.reset()
        else:
            self.missed_frames = 0
            measured, diameter = self.center(target), self.diameter(target)
            if self.locked:
                if self.same_track(measured, diameter, self.smooth,
                                   self.last_diameter):
                    verified = True
                else:
                    self.locked, self.smooth = False, None
                    self.candidate, self.candidate_diameter = measured, diameter
                    self.candidate_hits = 1
            else:
                self.candidate_hits = (
                    self.candidate_hits + 1
                    if self.same_track(measured, diameter, self.candidate,
                                       self.candidate_diameter) else 1)
                self.candidate, self.candidate_diameter = measured, diameter
                if self.candidate_hits >= self.confirm_frames:
                    self.locked, verified = True, True
                    self.smooth, self.last_diameter = measured, diameter
            if verified:
                alpha = self.position_alpha
                self.smooth = (alpha * measured[0] +
                               (1.0 - alpha) * self.smooth[0],
                               alpha * measured[1] +
                               (1.0 - alpha) * self.smooth[1])
                size_alpha = self.size_alpha
                self.last_diameter = (size_alpha * diameter +
                                      (1.0 - size_alpha) *
                                      self.last_diameter)
        return target, verified, self.smooth, self.last_diameter, len(strong)


class MultiBallTracker:
    """Small display-only tracker that suppresses one-frame box flicker."""

    def __init__(self, display_conf=0.55, confirm_hits=2,
                 max_missed_frames=1, alpha=0.55, max_tracks=64):
        self.display_conf = float(display_conf)
        self.confirm_hits = max(1, int(confirm_hits))
        self.max_missed_frames = max(0, int(max_missed_frames))
        self.alpha = float(alpha)
        self.max_tracks = max(1, int(max_tracks))
        self.tracks = []

    @staticmethod
    def _center(track):
        return (track["x"] + track["w"] / 2,
                track["y"] + track["h"] / 2)

    def update(self, objects, width, height):
        detections = [obj for obj in objects
                      if TargetTracker.plausible(obj, width, height)
                      and float(obj.score) >= self.display_conf]
        detections.sort(key=lambda obj: float(obj.score), reverse=True)
        detections = detections[:self.max_tracks]
        used = set()

        for track in self.tracks:
            reference = self._center(track)
            reference_diameter = max(track["w"], track["h"])
            best_index, best_distance = None, None
            for index, obj in enumerate(detections):
                if index in used:
                    continue
                center = TargetTracker.center(obj)
                diameter = TargetTracker.diameter(obj)
                if not TargetTracker.same_track(
                        center, diameter, reference, reference_diameter):
                    continue
                dx, dy = center[0] - reference[0], center[1] - reference[1]
                distance = (dx * dx + dy * dy) ** 0.5
                if best_distance is None or distance < best_distance:
                    best_index, best_distance = index, distance

            if best_index is None:
                track["missed"] += 1
                continue

            obj = detections[best_index]
            used.add(best_index)
            alpha = self.alpha
            track["x"] = alpha * float(obj.x) + (1.0 - alpha) * track["x"]
            track["y"] = alpha * float(obj.y) + (1.0 - alpha) * track["y"]
            track["w"] = alpha * float(obj.w) + (1.0 - alpha) * track["w"]
            track["h"] = alpha * float(obj.h) + (1.0 - alpha) * track["h"]
            track["score"] = float(obj.score)
            track["hits"] = min(self.confirm_hits, track["hits"] + 1)
            track["missed"] = 0

        self.tracks = [track for track in self.tracks
                       if track["missed"] <= self.max_missed_frames]
        for index, obj in enumerate(detections):
            if index in used:
                continue
            self.tracks.append({
                "x": float(obj.x), "y": float(obj.y),
                "w": float(obj.w), "h": float(obj.h),
                "score": float(obj.score), "hits": 1, "missed": 0,
            })

        return [track for track in self.tracks
                if track["hits"] >= self.confirm_hits]
