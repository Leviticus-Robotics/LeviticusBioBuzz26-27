"""Circle detector for the Limelight Python pipeline.

Follows the plain Canny, top-down arc fitting, geometric and HSV verification
path from testing3.ipynb. All circle coordinates inside Processor are at the
downsampled working resolution.
"""

from abc import ABC, abstractmethod
from collections import defaultdict
from dataclasses import dataclass, field
from enum import Enum, auto

import cv2
import numpy as np


class ColorSpace(Enum):
    RGB = auto()
    LAB = auto()
    YCRCB = auto()
    HSV = auto()

    def from_bgr(self) -> int:
        return {
            ColorSpace.RGB: cv2.COLOR_BGR2RGB,
            ColorSpace.LAB: cv2.COLOR_BGR2LAB,
            ColorSpace.YCRCB: cv2.COLOR_BGR2YCrCb,
            ColorSpace.HSV: cv2.COLOR_BGR2HSV,
        }[self]

    def to_bgr(self) -> int:
        return {
            ColorSpace.RGB: cv2.COLOR_RGB2BGR,
            ColorSpace.LAB: cv2.COLOR_LAB2BGR,
            ColorSpace.YCRCB: cv2.COLOR_YCrCb2BGR,
            ColorSpace.HSV: cv2.COLOR_HSV2BGR,
        }[self]


class ColorVerifier(ABC):
    required_space: ColorSpace

    def score(self, image, image_space, candidates):
        if image_space != self.required_space:
            bgr = cv2.cvtColor(image, image_space.to_bgr())
            image = cv2.cvtColor(bgr, self.required_space.from_bgr())
        return self._score(image, candidates)

    @abstractmethod
    def _score(self, image, candidates):
        ...


class HSVPaletteVerifier(ColorVerifier):
    required_space = ColorSpace.HSV

    def __init__(self, ranges=None, min_fraction=0.70):
        self.min_fraction = min_fraction
        # OpenCV uint8 HSV: hue 0..179, saturation/value 0..255.
        self.ranges = ranges if ranges is not None else {
            "red": [((0, 70, 45), (12, 255, 255)),
                    ((170, 70, 45), (179, 255, 255))],
            "yellow": [((19, 140, 120), (43, 255, 255))],
            "blue": [((90, 70, 35), (135, 255, 255))],
        }

    def _score(self, hsv, candidates):
        scored = []
        for candidate in candidates:
            points = candidate["support_points"]
            cx, cy, radius = candidate["circle"]
            center = np.array([cx, cy])
            # Sample the ball side of observed edges only. Several depths make
            # holes and small highlights less decisive than the shell color.
            fractions = np.array([0.15, 0.30, 0.45])
            samples = points[None, :, :] + fractions[:, None, None] * (
                center - points[None, :, :]
            )
            xy = np.rint(samples).astype(int)
            x = np.clip(xy[..., 0], 0, hsv.shape[1] - 1)
            y = np.clip(xy[..., 1], 0, hsv.shape[0] - 1)
            pixels = hsv[y, x]
            scores = {}
            for name, intervals in self.ranges.items():
                matches = np.zeros(pixels.shape[:2], dtype=bool)
                for lower, upper in intervals:
                    matches |= cv2.inRange(pixels, lower, upper) > 0
                scores[name] = float(matches.mean())
            label = max(scores, key=scores.get)
            scored.append({**candidate, "color": label, "color_score": scores[label]})
        return scored


@dataclass
class ProcessorConfig:
    work_size: int = 480
    min_radius_fraction: float = 0.015
    max_radius_fraction: float = 0.16
    min_arc_coverage: float = 0.15
    arc_fit_inlier_fraction: float = 0.98
    arc_fit_tolerance_fraction: float = 0.03
    max_candidates: int = 128
    canny_low: int = 50
    canny_high: int = 100
    color_verifier: ColorVerifier = field(default_factory=HSVPaletteVerifier)
    check_arc_continuation: bool = True
    open_arc_min_coverage: float = 0.30


class Processor:
    def __init__(self, config=None):
        self.config = config or ProcessorConfig()

    def preprocess(self, image: np.ndarray):
        scale = min(1.0, self.config.work_size / max(image.shape[:2]))
        working = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        working = cv2.GaussianBlur(working, (5, 5), 1.15)
        converted = cv2.cvtColor(working, ColorSpace.HSV.from_bgr())
        edges = cv2.Canny(
            working, self.config.canny_low, self.config.canny_high, L2gradient=True
        ) > 0
        return converted, edges, scale, working

    def trace_edge_chains(self, edges):
        """Trace the same graph using per-pixel neighbor and visited bit masks."""
        height, width = edges.shape
        # Clockwise directions: the reverse of bit i is bit (i + 4) % 8.
        directions = ((-1, 0), (-1, 1), (0, 1), (1, 1),
                      (1, 0), (1, -1), (0, -1), (-1, -1))

        def shifted(dy, dx):
            result = np.zeros_like(edges)
            y0, y1 = max(0, -dy), min(height, height - dy)
            x0, x1 = max(0, -dx), min(width, width - dx)
            result[y0:y1, x0:x1] = edges[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
            return result

        shifted_edges = {direction: shifted(*direction) for direction in directions}
        neighbor_mask = np.zeros(edges.shape, dtype=np.uint8)
        for bit, (dy, dx) in enumerate(directions):
            connected = shifted_edges[(dy, dx)] & edges
            if dy and dx:
                connected &= ~(shifted_edges[(dy, 0)] | shifted_edges[(0, dx)])
            neighbor_mask |= connected.astype(np.uint8) << bit

        masks = neighbor_mask.ravel().tobytes()
        visited = bytearray(height * width)
        degree = bytes(i.bit_count() for i in range(256))
        bit_index = {1 << bit: bit for bit in range(8)}
        offsets = [dy * width + dx for dy, dx in directions]
        chains = []

        def walk(start, bit):
            chain = [start]
            current = start
            while True:
                next_point = current + offsets[bit]
                visited[current] |= 1 << bit
                visited[next_point] |= 1 << ((bit + 4) % 8)
                chain.append(next_point)
                if degree[masks[next_point]] != 2:
                    break
                back = 1 << ((bit + 4) % 8)
                next_bit = bit_index[masks[next_point] & ~back]
                if visited[next_point] & (1 << next_bit):
                    break
                current, bit = next_point, next_bit

            if len(chain) >= 12:
                indices = np.asarray(chain)
                chains.append(np.column_stack((indices % width, indices // width)).astype(np.float64))

        active = np.flatnonzero(neighbor_mask).tolist()
        for point in active:
            if degree[masks[point]] == 2:
                continue
            available = masks[point] & ~visited[point]
            while available:
                bit = bit_index[available & -available]
                walk(point, bit)
                available = masks[point] & ~visited[point]
        for point in active:
            available = masks[point] & ~visited[point]
            while available:
                bit = bit_index[available & -available]
                walk(point, bit)
                available = masks[point] & ~visited[point]
        return chains

    @staticmethod
    def fit_circle(points):
        """Algebraic least-squares circle fit from centered coordinate moments."""
        origin = points.mean(axis=0)
        x = points[:, 0] - origin[0]
        y = points[:, 1] - origin[1]
        q = x * x + y * y
        sxx = np.dot(x, x)
        syy = np.dot(y, y)
        sxy = np.dot(x, y)
        determinant = sxx * syy - sxy * sxy
        if determinant <= 1e-12 * (sxx + syy) ** 2:
            return None
        bx = np.dot(x, q)
        by = np.dot(y, q)
        local_x = (bx * syy - by * sxy) / (2 * determinant)
        local_y = (by * sxx - bx * sxy) / (2 * determinant)
        radius = np.sqrt(max(0.0, q.mean() + local_x**2 + local_y**2))
        center = origin + (local_x, local_y)
        residuals = np.abs(np.hypot(x - local_x, y - local_y) - radius)
        return center, radius, residuals

    @staticmethod
    def coverage_mask(points, center):
        """Angular interval supported by one ordered arc, as 720 half-degree bins."""
        angles = np.unwrap(np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0]))
        span = min(float(np.ptp(angles)), 2 * np.pi)
        start = float(np.min(angles))
        bins = np.zeros(720, dtype=bool)
        indices = np.arange(int(np.ceil(span * 720 / (2 * np.pi))) + 1)
        bins[(int(start * 720 / (2 * np.pi)) + indices) % 720] = True
        return bins

    def fit_arcs_top_down(self, chain, min_radius, max_radius):
        """Fit chain segments using cached coordinate moments."""
        if len(chain) < 24:
            if len(chain) < 12:
                return []
            fitted = self.fit_circle(chain)
            if fitted is None:
                return []
            center, radius, errors = fitted
            tolerance = max(1.0, self.config.arc_fit_tolerance_fraction * radius)
            good = (min_radius <= radius <= max_radius
                    and np.count_nonzero(errors <= tolerance)
                    >= self.config.arc_fit_inlier_fraction * len(chain))
            if good:
                support = self.coverage_mask(chain, center)
                if support.mean() >= 0.12:
                    return [(chain, center, radius, support, float(np.mean(errors)))]
            return []

        x = chain[:, 0].astype(np.int64)
        y = chain[:, 1].astype(np.int64)
        terms = np.column_stack(
            (x, y, x * x, y * y, x * y, x * x * x, y * y * y, x * x * y, x * y * y)
        )
        prefix = np.vstack(
            (np.zeros((1, 9), dtype=np.int64), np.cumsum(terms, axis=0))
        )

        def fit(start, end):
            n = end - start
            sx, sy, sx2, sy2, sxy, sx3, sy3, sx2y, sxy2 = prefix[end] - prefix[start]
            mx, my = sx / n, sy / n
            xx = sx2 - sx * sx / n
            yy = sy2 - sy * sy / n
            xy = sxy - sx * sy / n
            determinant = xx * yy - xy * xy
            if determinant <= 1e-12 * (xx + yy) ** 2:
                return None
            bx = (sx3 + sxy2) - mx * (sx2 + sy2) - 2 * mx * xx - 2 * my * xy
            by = (sx2y + sy3) - my * (sx2 + sy2) - 2 * mx * xy - 2 * my * yy
            local_x = (bx * yy - by * xy) / (2 * determinant)
            local_y = (by * xx - bx * xy) / (2 * determinant)
            radius = np.sqrt(max(0.0, (xx + yy) / n + local_x**2 + local_y**2))
            center = np.array((mx + local_x, my + local_y))
            points = chain[start:end]
            residuals = np.abs(
                np.hypot(points[:, 0] - center[0], points[:, 1] - center[1]) - radius
            )
            return center, radius, residuals

        arcs = []
        stack = [(0, len(chain))]
        while stack:
            start, end = stack.pop()
            if end - start < 12:
                continue
            result = fit(start, end)
            if result is None:
                continue
            center, radius, errors = result
            tolerance = max(1.0, self.config.arc_fit_tolerance_fraction * radius)
            good = (min_radius <= radius <= max_radius
                    and np.count_nonzero(errors <= tolerance)
                    >= self.config.arc_fit_inlier_fraction * (end - start))
            if good:
                points = chain[start:end]
                support = self.coverage_mask(points, center)
                if support.mean() >= 0.12:
                    arcs.append((points, center, radius, support, float(np.mean(errors))))
            elif end - start >= 24:
                split = int(np.clip(np.argmax(errors), 11, end - start - 12))
                stack.extend(((start, start + split + 1), (start + split, end)))
        return arcs

    def merge_arcs(self, arcs):
        """Merge compatible arcs; a grid limits searches to nearby groups."""
        cell_size = 24
        buckets = defaultdict(set)
        groups = []

        def cell(center):
            return (int(np.floor(center[0] / cell_size)),
                    int(np.floor(center[1] / cell_size)))

        for arc in arcs:
            points, center, radius, support, error = arc
            cx, cy = cell(center)
            reach = int(np.ceil(max(2, 0.15 * radius) / cell_size))
            nearby = {index
                      for dy in range(-reach, reach + 1)
                      for dx in range(-reach, reach + 1)
                      for index in buckets.get((cx + dx, cy + dy), ())}
            indices = sorted(nearby)

            for index in indices:
                other_points, other_center, other_radius, other_support, _ = groups[index]
                if (np.linalg.norm(center - other_center) > max(2, 0.15 * radius)
                    or abs(radius - other_radius) > max(2, 0.15 * radius)):
                    continue
                joined = np.concatenate((other_points, points))
                fit = self.fit_circle(joined)
                if fit is None:
                    continue
                new_center, new_radius, residuals = fit
                tolerance = max(1.0, self.config.arc_fit_tolerance_fraction * new_radius)
                if (np.count_nonzero(residuals <= tolerance)
                    >= self.config.arc_fit_inlier_fraction * len(residuals)):
                    if cell(new_center) != cell(other_center):
                        buckets[cell(other_center)].remove(index)
                        buckets[cell(new_center)].add(index)
                    groups[index] = (joined, new_center, new_radius,
                                     other_support | support, float(np.mean(residuals)))
                    break
            else:
                index = len(groups)
                groups.append(arc)
                buckets[cell(center)].add(index)
        return groups

    def _arc_continuation_allowed(self, chain, arc, shape):
        """Reject a short arc only when its own edge smoothly leaves the circle."""
        points, center, radius, support, _ = arc
        if support.mean() >= self.config.open_arc_min_coverage:
            return True

        # Fitted points are a slice of the original chain, so locate their ends
        # without searching the chain or following a neighboring edge branch.
        start = (points.ctypes.data - chain.ctypes.data) // chain.strides[0]
        end = start + len(points)
        if start < 0 or end > len(chain):
            return True

        height, width = shape
        tolerance = max(1.0, self.config.arc_fit_tolerance_fraction * radius)

        def contradicts(endpoint, inner, outside):
            x, y = endpoint
            if (len(outside) < 6 or x <= 1 or y <= 1
                or x >= width - 2 or y >= height - 2):
                return False
            inward = inner - endpoint
            outward = outside[3] - endpoint
            lengths = np.linalg.norm(inward) * np.linalg.norm(outward)
            if lengths == 0 or np.dot(inward, outward) / lengths > -0.82:
                return False
            errors = np.abs(np.linalg.norm(outside - center, axis=1) - radius)
            return (np.median(errors[-4:]) > max(2.0, 2 * tolerance)
                    and errors[-1] > errors[0] + tolerance)

        left = chain[max(0, start - 8):start][::-1]
        right = chain[end:min(len(chain), end + 8)]
        return not (contradicts(points[0], points[3], left)
                    or contradicts(points[-1], points[-4], right))

    def find_candidates(self, edges):
        height, width = edges.shape
        min_radius = max(5, round(min(height, width) * self.config.min_radius_fraction))
        max_radius = max(min_radius + 2, round(min(height, width) * self.config.max_radius_fraction))
        chains = self.trace_edge_chains(edges)
        arcs = []
        for chain in chains:
            for arc in self.fit_arcs_top_down(chain, min_radius, max_radius):
                if (not self.config.check_arc_continuation
                    or self._arc_continuation_allowed(chain, arc, edges.shape)):
                    arcs.append(arc)
        arcs.sort(key=lambda arc: arc[3].mean(), reverse=True)
        groups = self.merge_arcs(arcs)

        accepted = [g for g in groups if g[3].mean() >= self.config.min_arc_coverage]
        accepted.sort(key=lambda g: (g[3].mean(), -g[4]), reverse=True)
        return [(float(g[1][0]), float(g[1][1]), float(g[2]))
                for g in accepted[:self.config.max_candidates]]


    def verify_candidate(self, circle, edge_points, converted):
        """Check measured circular-edge support; missing angles are ignored."""
        cx, cy, radius = circle
        radial_tolerance = max(1.5, 0.055 * radius)
        dx = edge_points[:, 0] - cx
        dy = edge_points[:, 1] - cy
        distance = np.hypot(dx, dy)
        nearby = np.abs(distance - radius) <= radial_tolerance
        points = edge_points[nearby]
        if len(points) < 8:
            return None

        distance = distance[nearby]

        # Keep the best-matching edge pixel in each angular bin.
        bins = 90
        angles = np.arctan2(points[:, 1] - cy, points[:, 0] - cx)
        angular_bin = np.floor((angles + np.pi) * bins / (2 * np.pi)).astype(int) % bins
        quality = np.abs(distance - radius)
        order = np.lexsort((np.arange(len(points)), quality, angular_bin))
        bin_numbers, first_sorted = np.unique(angular_bin[order], return_index=True)
        winners = order[first_sorted]
        _, first_seen = np.unique(angular_bin, return_index=True)
        winners = winners[np.argsort(first_seen)]
        support_points = points[winners].astype(np.float64)

        # One edge pixel represents about one pixel of circumference, not one bin.
        supported = np.zeros(bins, dtype=bool)
        spread = max(1, round(bins * 0.65 / (2 * np.pi * radius)))
        offsets = np.arange(-spread, spread + 1)
        supported[(bin_numbers[:, None] + offsets) % bins] = True
        coverage = float(supported.mean())
        if coverage < self.config.min_arc_coverage:
            return None

        # Compare both sides of the observed boundary, without assuming a color.
        step = max(2.0, 0.08 * radius)
        unit = (support_points - (cx, cy)) / np.maximum(
            np.linalg.norm(support_points - (cx, cy), axis=1, keepdims=True), 1e-6
        )
        inner = np.rint(support_points - step * unit).astype(int)
        outer = np.rint(support_points + step * unit).astype(int)
        inner[:, 0] = np.clip(inner[:, 0], 0, converted.shape[1] - 1)
        inner[:, 1] = np.clip(inner[:, 1], 0, converted.shape[0] - 1)
        outer[:, 0] = np.clip(outer[:, 0], 0, converted.shape[1] - 1)
        outer[:, 1] = np.clip(outer[:, 1], 0, converted.shape[0] - 1)
        contrast = np.linalg.norm(
            converted[inner[:, 1], inner[:, 0]].astype(float)
            - converted[outer[:, 1], outer[:, 0]].astype(float), axis=1
        )
        if np.median(contrast) < 6.0:
            return None

        fitted = self.fit_circle(support_points)
        if fitted is None:
            return None
        center, fitted_radius, errors = fitted
        fit_error = float(np.percentile(errors, 90))
        fit_tolerance = max(1.25, 0.04 * radius)
        if (fit_error > fit_tolerance
            or np.linalg.norm(center - (cx, cy)) > max(2, 0.1 * radius)
            or abs(fitted_radius - radius) > max(2, 0.1 * radius)):
            return None

        verified = (float(center[0]), float(center[1]), float(fitted_radius))
        return {"circle": verified, "coverage": coverage, "fit_error": fit_error,
                "support_points": support_points, "contrast": float(np.median(contrast))}

    def verify_candidates(self, candidates, edges, working_bgr):
        height, width = edges.shape
        verified = []
        for circle in candidates:
            cx, cy, radius = circle
            extent = radius + max(1.5, 0.055 * radius)
            left = max(0, int(np.floor(cx - extent)))
            right = min(width, int(np.ceil(cx + extent)) + 1)
            top = max(0, int(np.floor(cy - extent)))
            bottom = min(height, int(np.ceil(cy + extent)) + 1)
            y, x = np.nonzero(edges[top:bottom, left:right])
            edge_points = np.column_stack((x + left, y + top))
            result = self.verify_candidate(circle, edge_points, working_bgr)
            if result is not None:
                verified.append(result)
        verified.sort(key=lambda result: (result["coverage"], -result["fit_error"]),
                      reverse=True)
        unique = []
        for result in verified:
            cx, cy, radius = result["circle"]
            duplicate = any(
                np.hypot(cx - other["circle"][0], cy - other["circle"][1]) < 0.25 * radius
                and abs(radius - other["circle"][2]) < 0.2 * radius
                for other in unique
            )
            if not duplicate:
                unique.append(result)
        return unique


def suppress_nested(candidates, min_overlap=0.5, extra_area=0.1):
    """Suppress a same-color circle when it adds little area to a larger one."""
    kept = []
    for candidate in sorted(candidates, key=lambda item: item["circle"][2], reverse=True):
        x, y, radius = candidate["circle"]
        duplicate = False
        for larger in kept:
            if candidate["color"] != larger["color"]:
                continue
            lx, ly, large_radius = larger["circle"]
            distance = float(np.hypot(x - lx, y - ly))
            if distance >= radius + large_radius:
                continue
            if distance <= large_radius - radius:
                overlap_fraction = 1.0
            else:
                small_angle = np.arccos(np.clip(
                    (distance**2 + radius**2 - large_radius**2)
                    / (2 * distance * radius), -1.0, 1.0
                ))
                large_angle = np.arccos(np.clip(
                    (distance**2 + large_radius**2 - radius**2)
                    / (2 * distance * large_radius), -1.0, 1.0
                ))
                triangle = np.sqrt(max(0.0,
                    (-distance + radius + large_radius)
                    * (distance + radius - large_radius)
                    * (distance - radius + large_radius)
                    * (distance + radius + large_radius)
                )) / 2
                intersection = (radius**2 * small_angle
                                + large_radius**2 * large_angle - triangle)
                overlap_fraction = intersection / (np.pi * radius**2)
            ratio = radius / large_radius
            threshold = max(min_overlap, 1.0 - extra_area / ratio**2)
            if overlap_fraction >= threshold:
                duplicate = True
                break
        if not duplicate:
            kept.append(candidate)
    return kept


DEFAULT_PROCESSOR = Processor()


def runPipeline(image, llrobot):
    """Return the primary circle contour, annotated BGR frame, and LL data."""
    empty = np.empty((0, 1, 2), dtype=np.int32)
    data = [0.0] * 8
    if image is None or image.size == 0 or image.ndim != 3:
        return empty, image, data

    processor = DEFAULT_PROCESSOR
    hsv, edges, scale, working = processor.preprocess(image)
    candidates = processor.find_candidates(edges)
    verified = processor.verify_candidates(candidates, edges, working)
    scored = processor.config.color_verifier.score(hsv, ColorSpace.HSV, verified)
    matches = [item for item in scored
               if item["color_score"] >= processor.config.color_verifier.min_fraction]
    detections = suppress_nested(matches)
    if not detections:
        return empty, image, data

    primary = max(detections, key=lambda item: (item["circle"][2], item["color_score"]))
    for detection in detections:
        cx, cy, radius = (value / scale for value in detection["circle"])
        color = (0, 255, 0) if detection is primary else (0, 190, 255)
        cv2.circle(image, (round(cx), round(cy)), round(radius), color, 3 if detection is primary else 2)
        cv2.putText(image, detection["color"], (round(cx), round(cy)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

    cx, cy, radius = (value / scale for value in primary["circle"])
    contour = cv2.ellipse2Poly(
        (round(cx), round(cy)), (round(radius), round(radius)), 0, 0, 360, 8
    ).reshape(-1, 1, 2)
    # [valid, center_x, center_y, radius, color_score, count, coverage, reserved]
    data = [1.0, cx, cy, radius, primary["color_score"],
            float(len(detections)), primary["coverage"], 0.0]
    return contour, image, data
