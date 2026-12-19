"""Versioned field geometry, conservative circular sweep and path authorization.

Pure software, simulation scope only. Does not infer unknown free space or produce
wheel speeds. The existing project GridMap is reused without modifying legacy code.
"""

from dataclasses import asdict, dataclass
import hashlib
import importlib.util
import json
import math
from pathlib import Path

from .mission import Health, fresh
from .protocol import uint

Point = tuple[float, float]
EPS = 1e-9


def number(value, name: str, *, positive=False) -> float:
    if type(value) not in (float, int) or not math.isfinite(value) or value < 0 or (positive and value <= 0):
        raise ValueError(f"{name} must be an explicit finite {'positive' if positive else 'nonnegative'} measurement")
    return float(value)


def point(value) -> Point:
    if len(value) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError("expected finite x/y point")
    return float(value[0]), float(value[1])


def fingerprint(value) -> str:
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class Rect:
    x0: float
    y0: float
    x1: float
    y1: float

    def __post_init__(self):
        point((self.x0, self.y0))
        point((self.x1, self.y1))
        if self.x0 >= self.x1 or self.y0 >= self.y1:
            raise ValueError("rectangle bounds must be ordered")

    def contains(self, xy: Point, margin=0.0) -> bool:
        x, y = xy
        return (self.x0 + margin + EPS < x < self.x1 - margin - EPS
                and self.y0 + margin + EPS < y < self.y1 - margin - EPS)

    def contains_rect(self, other: 'Rect') -> bool:
        return self.contains((other.x0, other.y0)) and self.contains((other.x1, other.y1))

    def expanded(self, amount: float) -> 'Rect':
        return Rect(self.x0 - amount, self.y0 - amount, self.x1 + amount, self.y1 + amount)


def segment_hits_rect(a: Point, b: Point, rect: Rect) -> bool:
    """Closed rectangle intersection, including tangency and zero-length segments."""
    low, high = 0.0, 1.0
    for origin, delta, lower, upper in ((a[0], b[0] - a[0], rect.x0, rect.x1),
                                         (a[1], b[1] - a[1], rect.y0, rect.y1)):
        if abs(delta) <= EPS:
            if origin < lower - EPS or origin > upper + EPS:
                return False
        else:
            first, last = sorted(((lower - origin) / delta, (upper - origin) / delta))
            low, high = max(low, first), min(high, last)
            if low > high + EPS:
                return False
    return True


def segment_distance(a: Point, b: Point, xy: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    norm = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / norm)) if norm else 0.0
    return math.hypot(xy[0] - a[0] - t * dx, xy[1] - a[1] - t * dy)


@dataclass(frozen=True)
class Envelope:
    radius_m: float
    tracking_error_m: float
    pushing: bool
    profile_sha256: str

    @classmethod
    def from_config(cls, data: dict, *, pushing: bool) -> 'Envelope':
        if data.get("schema_version") != 1 or data.get("units") != "metres" or data.get("status") != "synthetic_only":
            raise ValueError("only explicit synthetic geometry is supported in this offline version")
        body = data["body"]
        front, rear, left, right = [number(body[k], k, positive=True) for k in ("front_m", "rear_m", "left_m", "right_m")]
        bounds = [Rect(-rear, -right, front, left)]
        if pushing:
            raw = data.get("pushed_object_bounds")
            if not isinstance(raw, list) or len(raw) != 4:
                raise ValueError("pushing requires an explicit object envelope")
            bounds.append(Rect(*raw))
        radius = max(math.hypot(x, y) for r in bounds for x in (r.x0, r.x1) for y in (r.y0, r.y1))
        uncertainty, tracking, stopping = [number(data[k], k) for k in ("position_uncertainty_m", "tracking_error_m", "stopping_margin_m")]
        return cls(radius + uncertainty + tracking + stopping, tracking, pushing, fingerprint(data))

    def __post_init__(self):
        number(self.radius_m, "envelope radius", positive=True)
        number(self.tracking_error_m, "tracking error")
        if type(self.pushing) is not bool or not self.profile_sha256:
            raise ValueError("envelope needs explicit mode/provenance")


@dataclass(frozen=True)
class SafeArea:
    outer: Rect
    inner: Rect
    material: Rect
    casualty: Rect
    approach_side: str


@dataclass(frozen=True)
class FieldMap:
    bounds: Rect
    resolution_m: float
    safe_areas: dict[str, SafeArea]
    starts: dict[str, Rect]
    static_obstacles: tuple[Rect, ...]
    terrain_reservations: tuple[Rect, ...]
    config_sha256: str

    @classmethod
    def from_config(cls, data: dict) -> 'FieldMap':
        if (data.get("schema_version") != 1 or data.get("units") != "metres"
                or data.get("status") != "rule_drawing_candidate"
                or data.get("coordinate_frame") != "map_origin_bottom_left_x_right_y_up"):
            raise ValueError("unsupported field schema, units or verification status")
        dimensions = data["dimensions"]
        width, height, resolution = [number(dimensions[k], k, positive=True) for k in ("width_m", "height_m", "resolution_m")]
        if any(not math.isclose(v / resolution, round(v / resolution), abs_tol=1e-8) for v in (width, height)):
            raise ValueError("grid must tile field exactly")
        if width / resolution * height / resolution > 100000:
            raise ValueError("grid exceeds offline cell budget")
        bounds = Rect(0.0, 0.0, width, height)
        areas = {}
        if set(data["safe_areas"]) != {"red", "blue"}:
            raise ValueError("both teams required")
        for team, item in data["safe_areas"].items():
            area = SafeArea(*(Rect(*item[k]) for k in ("outer", "inner", "material", "casualty")), item["approach_side"])
            if not area.outer.contains_rect(area.inner) or not _nested(area.inner, area.material):
                raise ValueError("invalid safety area nesting")
            if not _nested(area.inner, area.casualty) or _overlap(area.material, area.casualty):
                raise ValueError("safe halves overlap or exceed interior")
            if area.approach_side not in ("north", "south"):
                raise ValueError("unsupported approach side")
            areas[team] = area
        starts = {key: Rect(*raw) for key, raw in data["starts"].items()}
        if set(starts) != {"1", "2", "3", "4"}:
            raise ValueError("four start regions required")
        static = tuple(Rect(*r) for r in data["static_obstacles"])
        terrain = tuple(Rect(*r) for r in data["unverified_terrain_regions"])
        if any(not _nested(bounds, r) for r in (*starts.values(), *static, *terrain, *(a.outer for a in areas.values()))):
            raise ValueError("map region outside field")
        if _overlap(areas["red"].outer, areas["blue"].outer):
            raise ValueError("opposing safety areas overlap")
        return cls(bounds, resolution, areas, starts, static, terrain, fingerprint(data))

    def delivery_contains(self, team: str, kind: str, object_world_bounds: Rect) -> bool:
        if kind not in ("material", "casualty") or team not in self.safe_areas:
            raise ValueError("invalid destination")
        return getattr(self.safe_areas[team], kind).contains_rect(object_world_bounds)


def _nested(outer: Rect, inner: Rect) -> bool:
    return (outer.x0 <= inner.x0 < inner.x1 <= outer.x1 and outer.y0 <= inner.y0 < inner.y1 <= outer.y1)


def _overlap(a: Rect, b: Rect) -> bool:
    return not (a.x1 < b.x0 or b.x1 < a.x0 or a.y1 < b.y0 or b.y1 < a.y0)


@dataclass(frozen=True)
class Obstacle:
    object_id: str
    kind: str
    x: float
    y: float
    radius_m: float

    def __post_init__(self):
        point((self.x, self.y))
        number(self.radius_m, "obstacle radius", positive=True)
        if not self.object_id or self.kind not in ("danger", "opponent", "unknown", "unselected_object"):
            raise ValueError("invalid obstacle identity/kind")


@dataclass(frozen=True)
class ObstacleSnapshot:
    observed_ms: int
    covered_region: Rect  # all route footprint must fit inside this observed/known region
    obstacles: tuple[Obstacle, ...]

    def __post_init__(self):
        uint(self.observed_ms, 64, "obstacle observation time")
        if len({o.object_id for o in self.obstacles}) != len(self.obstacles):
            raise ValueError("duplicate obstacle IDs")


@dataclass(frozen=True)
class Permission:
    permitted: bool
    reason: str
    waypoints: tuple[Point, ...]
    context_sha256: str
    issued_ms: int
    scope: str = "simulation_only"


def _grid_class():
    path = Path(__file__).resolve().parents[2] / "pc" / "grid_planner.py"
    spec = importlib.util.spec_from_file_location("_x5_shared_grid", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.GridMap


class FieldPlanner:
    def __init__(self, field: FieldMap, envelope: Envelope, team: str, snapshot: ObstacleSnapshot):
        if team not in ("red", "blue"):
            raise ValueError("team must be red or blue")
        self.field, self.envelope, self.team, self.snapshot = field, envelope, team, snapshot
        # Whole safe areas remain blocked, including own fence/interior.
        self.rectangles = (*field.static_obstacles, *field.terrain_reservations,
                           *(area.outer for area in field.safe_areas.values()))
        self.context = fingerprint({"map": field.config_sha256, "envelope": asdict(envelope),
                                    "team": team, "snapshot": asdict(snapshot)})

    def staging_goal(self, kind: str) -> Point:
        if kind not in ("material", "casualty"):
            raise ValueError("invalid goal kind")
        area = self.field.safe_areas[self.team]
        region = getattr(area, kind)
        offset = self.envelope.radius_m + self.field.resolution_m * math.sqrt(2) + .01
        return (region.x0 + region.x1) / 2, area.outer.y1 + offset if area.approach_side == "north" else area.outer.y0 - offset

    def check_path(self, waypoints, now_ms: int) -> str | None:
        uint(now_ms, 64, "path check time")
        if not fresh(now_ms, self.snapshot.observed_ms, 200):
            return "obstacle_snapshot_stale"
        if not waypoints:
            return "empty_path"
        points = tuple(point(p) for p in waypoints)
        radius = self.envelope.radius_m
        for xy in points:
            if not self.field.bounds.contains(xy, radius):
                return "field_boundary_or_clearance"
            if not self.snapshot.covered_region.contains(xy, radius):
                return "unobserved_space"
        for a, b in zip(points, points[1:] or points):
            if any(segment_hits_rect(a, b, r.expanded(radius)) for r in self.rectangles):
                return "static_forbidden_or_terrain"
            if any(segment_distance(a, b, (o.x, o.y)) <= radius + o.radius_m + EPS for o in self.snapshot.obstacles):
                return "dynamic_obstacle"
        return None

    def plan(self, start: Point, goal: Point, now_ms: int) -> Permission:
        start, goal = point(start), point(goal)
        reason = self.check_path((start,), now_ms) or self.check_path((goal,), now_ms)
        if reason:
            return Permission(False, reason, (), self.context, now_ms)
        if math.dist(start, goal) <= EPS:
            return Permission(True, "already_at_goal", (start,), self.context, now_ms)
        field, radius = self.field, self.envelope.radius_m
        grid = _grid_class()(field.bounds.x1, field.bounds.y1, field.resolution_m)
        grid.block_boundary_margin(radius)
        for rect in self.rectangles:
            grid.add_rect_obstacle(rect.x0, rect.y0, rect.x1, rect.y1, inflation_m=radius)
        for obstacle in self.snapshot.obstacles:
            grid.add_circle_obstacle(obstacle.x, obstacle.y, obstacle.radius_m, inflation_m=radius)
        coverage = self.snapshot.covered_region
        for y in range(grid.rows):
            for x in range(grid.columns):
                if not coverage.contains(grid.cell_to_world((x, y)), radius + field.resolution_m * math.sqrt(2) / 2):
                    grid.set_blocked((x, y))
        centers = grid.find_world_path(start, goal)
        if centers is None:
            return Permission(False, "no_grid_path", (), self.context, now_ms)
        # Preserve real endpoints and verify connectors; never silently snap through a wall.
        points = []
        for xy in (start, *centers, goal):
            if not points or math.dist(points[-1], xy) > EPS:
                points.append(xy)
        reason = self.check_path(points, now_ms)
        return Permission(reason is None, reason or "path_checked", tuple(points) if reason is None else (), self.context, now_ms)

    def health(self, permission: Permission, now_ms: int, current_xy: Point, *,
               telemetry_received_ms: int, localization_valid: bool, emergency_stop=False) -> Health:
        """Simulation adapter: fresh/current geometric permission, independent pose validity."""
        current_xy = point(current_xy)
        valid = (permission.scope == "simulation_only" and permission.permitted
                 and permission.context_sha256 == self.context and fresh(now_ms, permission.issued_ms, 100)
                 and self.check_path(permission.waypoints, now_ms) is None
                 and self.check_path((current_xy,), now_ms) is None)
        if valid:
            segments = list(zip(permission.waypoints, permission.waypoints[1:]))
            distance = min((segment_distance(a, b, current_xy) for a, b in segments),
                           default=math.dist(current_xy, permission.waypoints[0]))
            valid = distance <= self.envelope.tracking_error_m + EPS
        expires = min(permission.issued_ms + 100, self.snapshot.observed_ms + 200)
        return Health(telemetry_received_ms, localization_valid, bool(valid), bool(valid), emergency_stop, expires)
