"""Turns detections into 3D points and remembers the objects seen so far."""
from dataclasses import dataclass

import numpy as np


def box_distance(depth_m, box, min_depth, max_depth):
    """Distance in metres to the object in the box, or None without enough depth.

    Uses the middle half of the box, and a low percentile rather than the median so
    that background seen through or around the object (chair legs, for example) does
    not win.
    """
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) // 4, (y2 - y1) // 4
    patch = depth_m[y1 + dy:max(y2 - dy, y1 + dy + 1), x1 + dx:max(x2 - dx, x1 + dx + 1)]
    valid = patch[(patch > min_depth) & (patch < max_depth)]
    if patch.size == 0 or valid.size < max(10, 0.1 * patch.size):
        return None
    return float(np.percentile(valid, 30))


def pixel_to_point(u, v, z, k):
    """Pixel and distance to x, y, z in the camera's optical frame."""
    return (u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z


@dataclass
class FoundObject:
    id: int
    label: str
    position: np.ndarray
    score: float
    sightings: int = 1


class ObjectMemory:
    """Merges repeated sightings of the same object into one entry."""

    def __init__(self, merge_distance=0.5, min_sightings=3):
        self.merge_distance = merge_distance
        self.min_sightings = min_sightings
        self.objects = []
        self.next_id = 0

    def add(self, label, position, score):
        position = np.asarray(position, dtype=float)
        near = [(np.linalg.norm(o.position[:2] - position[:2]), o)
                for o in self.objects if o.label == label]
        distance, match = min(near, key=lambda item: item[0], default=(None, None))
        if match is None or distance > self.merge_distance:
            match = FoundObject(self.next_id, label, position, score)
            self.next_id += 1
            self.objects.append(match)
            return match
        match.sightings += 1
        # Average, but keep following slow changes such as a map correction.
        match.position += (position - match.position) / min(match.sightings, 10)
        match.score = max(match.score, score)
        return match

    def confirmed(self):
        return [o for o in self.objects if o.sightings >= self.min_sightings]

    def clear(self):
        self.objects.clear()
