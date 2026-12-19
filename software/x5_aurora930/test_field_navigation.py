"""Continuous collision, rule-map provenance and mission gate integration tests."""

from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from offline_core.field_map import (Envelope, FieldMap, FieldPlanner, Obstacle, ObstacleSnapshot,
                                     Rect, segment_distance, segment_hits_rect)
from offline_core.mission import Mission, Phase, Target, WheelCandidate, command_frame
from offline_core.protocol import Kind
from offline_demo import scene

CONFIG = Path(__file__).parent / "config"


def configs():
    return (json.loads((CONFIG / "field_rule_candidate.json").read_text(encoding="utf-8")),
            json.loads((CONFIG / "robot_geometry_synthetic.json").read_text(encoding="utf-8")))


def planner(*, pushing=False, obstacles=(), stamp=1000, coverage=None, team="blue", field=None):
    raw, robot = configs()
    field = field or FieldMap.from_config(raw)
    return FieldPlanner(field, Envelope.from_config(robot, pushing=pushing), team,
                        ObstacleSnapshot(stamp, coverage or field.bounds, tuple(obstacles)))


class GeometryTests(unittest.TestCase):
    def test_segment_checks_middle_not_only_endpoints(self):
        wall = Rect(1, 1, 2, 2)
        self.assertTrue(segment_hits_rect((0, 1.5), (3, 1.5), wall))
        self.assertTrue(segment_hits_rect((0, 1), (3, 1), wall))
        self.assertFalse(segment_hits_rect((0, .9), (3, .9), wall))
        self.assertTrue(segment_hits_rect((1.5, 1.5), (1.5, 1.5), wall))
        self.assertFalse(segment_hits_rect((0, 0), (0, 0), wall))

    def test_distance_to_segment_clamps_both_ends(self):
        self.assertAlmostEqual(segment_distance((0, 0), (2, 0), (1, 1)), 1)
        self.assertAlmostEqual(segment_distance((0, 0), (2, 0), (3, 0)), 1)
        self.assertAlmostEqual(segment_distance((0, 0), (2, 0), (-1, 0)), 1)
        self.assertAlmostEqual(segment_distance((0, 0), (0, 0), (3, 4)), 5)

    def test_full_rotation_radius_includes_body_object_and_all_margins(self):
        _, raw = configs()
        empty = Envelope.from_config(raw, pushing=False)
        pushing = Envelope.from_config(raw, pushing=True)
        self.assertAlmostEqual(empty.radius_m, math.hypot(.075, .06) + .04)
        self.assertAlmostEqual(pushing.radius_m, math.hypot(.155, .025) + .04)
        self.assertGreater(pushing.radius_m, empty.radius_m)

    def test_missing_measurements_nan_boolean_units_or_push_envelope_rejected(self):
        _, raw = configs()
        template = json.loads((CONFIG / "robot_geometry_measurement_template.json").read_text(encoding="utf-8"))
        with self.assertRaises(ValueError):
            Envelope.from_config(template, pushing=False)
        for key, value in (("position_uncertainty_m", None), ("tracking_error_m", float("nan")),
                           ("stopping_margin_m", True), ("units", "mm"), ("pushed_object_bounds", None)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                Envelope.from_config({**raw, key: value}, pushing=True)


class MapTests(unittest.TestCase):
    def test_red_blue_halves_are_reversed_and_starts_are_distinct(self):
        raw, _ = configs()
        field = FieldMap.from_config(raw)
        self.assertGreater(field.safe_areas["blue"].material.x0, 1.5)
        self.assertLess(field.safe_areas["red"].material.x1, 1.5)
        self.assertEqual(set(field.starts), {"1", "2", "3", "4"})
        self.assertTrue(field.starts["1"].contains((.15, 2.85)))
        self.assertTrue(field.starts["4"].contains((2.85, .15)))

    def test_map_dimensions_nesting_team_and_resource_budget_validated(self):
        for mutation in (lambda x: x["dimensions"].update(resolution_m=.07),
                         lambda x: x["dimensions"].update(resolution_m=.001),
                         lambda x: x["safe_areas"]["blue"].update(material=[1, 0, 3, 1]),
                         lambda x: x["safe_areas"]["blue"].update(casualty=[1.4, .03, 1.7, .33]),
                         lambda x: x.update(units="millimetres")):
            raw, _ = configs()
            mutation(raw)
            with self.assertRaises(ValueError):
                FieldMap.from_config(raw)
        with self.assertRaises(ValueError):
            FieldPlanner(planner().field, planner().envelope, "unknown", planner().snapshot)

    def test_delivery_whole_object_correct_half_not_on_fence_or_divider(self):
        field = planner().field
        self.assertTrue(field.delivery_contains("blue", "material", Rect(1.6, .1, 1.64, .14)))
        self.assertFalse(field.delivery_contains("red", "material", Rect(1.6, .1, 1.64, .14)))
        self.assertFalse(field.delivery_contains("blue", "casualty", Rect(1.6, .1, 1.64, .14)))
        self.assertFalse(field.delivery_contains("blue", "material", Rect(1.51, .1, 1.55, .14)))
        self.assertFalse(field.delivery_contains("blue", "material", Rect(1.49, .1, 1.53, .14)))
        self.assertFalse(field.delivery_contains("blue", "material", Rect(1.6, .31, 1.64, .35)))

    def test_goals_are_outside_own_fence_with_matching_team_half(self):
        for team in ("red", "blue"):
            current = planner(team=team, pushing=True)
            for kind in ("material", "casualty"):
                goal = current.staging_goal(kind)
                self.assertIsNone(current.check_path((goal,), 1000))
                self.assertIsNotNone(current.check_path(((goal[0], .2 if team == "blue" else 2.8),), 1000))


class PathTests(unittest.TestCase):
    def test_already_at_goal_never_adds_a_cell_center_motion_loop(self):
        result = planner().plan((1.01, 1.01), (1.01, 1.01), 1000)
        self.assertEqual((result.permitted, result.waypoints), (True, ((1.01, 1.01),)))

    def test_routes_around_danger_with_exact_real_endpoints(self):
        current = planner(obstacles=[Obstacle("d1", "danger", 1.5, 1.5, .1)])
        start, goal = (.61, 1.5), (2.39, 1.5)
        self.assertEqual(current.check_path((start, goal), 1000), "dynamic_obstacle")
        result = current.plan(start, goal, 1000)
        self.assertTrue(result.permitted, result.reason)
        self.assertEqual((result.waypoints[0], result.waypoints[-1]), (start, goal))
        self.assertIsNone(current.check_path(result.waypoints, 1000))
        for a, b in zip(result.waypoints, result.waypoints[1:]):
            self.assertGreater(segment_distance(a, b, (1.5, 1.5)), .1 + current.envelope.radius_m)

    def test_long_segment_crossing_opponent_zone_and_corner_terrain_rejected(self):
        current = planner()
        self.assertEqual(current.check_path(((.8, 2.8), (2.2, 2.8)), 1000), "static_forbidden_or_terrain")
        self.assertEqual(current.check_path(((.8, .5), (.5, .8)), 1000), "static_forbidden_or_terrain")
        self.assertFalse(current.plan((.15, .15), (1, 1), 1000).permitted)

    def test_robot_corner_and_pushed_object_clearance_cannot_use_center_only(self):
        empty = planner()
        push = planner(pushing=True)
        # Centerline misses safe-area fence; larger pushed sweep intersects it.
        path = ((1, .53), (2, .53))
        self.assertIsNone(empty.check_path(path, 1000))
        self.assertIsNotNone(push.check_path(path, 1000))
        self.assertIsNotNone(empty.check_path(((.1, 1.5), (.1, 2)), 1000))

    def test_corridor_open_empty_closed_with_pushed_object(self):
        raw, _ = configs()
        raw["static_obstacles"] = [[1.3, 0, 1.7, 1.31], [1.3, 1.69, 1.7, 3]]
        field = FieldMap.from_config(raw)
        empty = planner(field=field)
        push = planner(field=field, pushing=True)
        self.assertTrue(empty.plan((.9, 1.5), (2.1, 1.5), 1000).permitted)
        self.assertFalse(push.plan((.9, 1.5), (2.1, 1.5), 1000).permitted)

    def test_no_route_through_complete_barrier(self):
        raw, _ = configs()
        raw["static_obstacles"] = [[1.4, 0, 1.6, 3]]
        current = planner(field=FieldMap.from_config(raw))
        result = current.plan((.8, 1.5), (2.2, 1.5), 1000)
        self.assertEqual((result.permitted, result.waypoints), (False, ()))

    def test_diagonal_corner_and_endpoint_connector_are_checked(self):
        raw, _ = configs()
        raw["static_obstacles"] = [[1.0, 1.0, 1.1, 1.1]]
        current = planner(field=FieldMap.from_config(raw))
        radius = current.envelope.radius_m
        # Legal points at either side of an expanded corner; connecting chord intersects.
        a, b = (1 - radius - .01, 1.05), (1.05, 1 - radius - .01)
        self.assertIsNone(current.check_path((a,), 1000))
        self.assertIsNone(current.check_path((b,), 1000))
        self.assertIsNotNone(current.check_path((a, b), 1000))
        result = current.plan(a, b, 1000)
        if result.permitted:
            self.assertIsNone(current.check_path(result.waypoints, 1000))

    def test_no_unobserved_space_or_old_snapshot_implicit_free(self):
        current = planner(coverage=Rect(.5, .5, 1.8, 2.5))
        self.assertFalse(current.plan((1, 1), (2, 1), 1000).permitted)
        self.assertFalse(current.plan((1, 1), (1, 2), 1200).permitted)
        self.assertFalse(current.plan((1, 1), (1, 2), 999).permitted)

    def test_invalid_points_and_empty_path_fail_closed(self):
        current = planner()
        self.assertEqual(current.check_path((), 1000), "empty_path")
        with self.assertRaises(ValueError):
            current.plan((float("nan"), 1), (2, 2), 1000)


class PermissionTests(unittest.TestCase):
    def test_path_expiry_reaches_wire_lease_and_reusing_old_health_cannot_extend_it(self):
        current = planner()
        permission = current.plan((1, 1), (2, 1), 1000)
        health = current.health(permission, 1080, (1, 1), telemetry_received_ms=1080, localization_valid=True)
        mission = Mission()
        observed = scene(1080, 0, [Target("o1", 0, .9)])
        decision = mission.step(1080, health, scene=observed, start_event="button")
        packet, _ = command_frame(1, 1, 1080, decision, WheelCandidate(1080, 50, 50), health, observed)
        self.assertEqual((packet.kind, packet.sent_ms + packet.lease_ms), (Kind.WHEELS, 1100))
        packet, reason = command_frame(1, 2, 1100, decision, WheelCandidate(1100, 50, 50), health, observed)
        self.assertEqual((packet.kind, reason), (Kind.STOP, "path_permission_stale"))

    def test_permission_age_and_tracking_departure_block_health(self):
        current = planner()
        result = current.plan((1, 1), (2, 1), 1000)
        self.assertTrue(result.permitted)
        self.assertTrue(current.health(result, 1000, (1, 1), telemetry_received_ms=1000, localization_valid=True).path_permitted)
        self.assertFalse(current.health(result, 1100, (1, 1), telemetry_received_ms=1100, localization_valid=True).path_permitted)
        self.assertFalse(current.health(result, 1000, (1, 1.2), telemetry_received_ms=1000, localization_valid=True).path_permitted)

    def test_changed_obstacles_map_geometry_or_team_invalidates_permission(self):
        current = planner()
        result = current.plan((1, 1), (2, 1), 1000)
        raw, _ = configs()
        raw["static_obstacles"] = [[1.4, .9, 1.6, 1.1]]
        others = (planner(obstacles=[Obstacle("r1", "opponent", 1.5, 1, .1)]), planner(pushing=True),
                  planner(team="red"), planner(field=FieldMap.from_config(raw)), planner(stamp=1001))
        for other in others:
            self.assertFalse(other.health(result, 1001, (1, 1), telemetry_received_ms=1001, localization_valid=True).path_permitted)

    def test_geometric_permission_does_not_claim_valid_localization_or_production_scope(self):
        current = planner()
        result = current.plan((1, 1), (2, 1), 1000)
        health = current.health(result, 1000, (1, 1), telemetry_received_ms=1000, localization_valid=False)
        self.assertEqual(health.reason(1000), "localization_invalid")
        self.assertFalse(current.health(replace(result, scope="robot"), 1000, (1, 1),
                                       telemetry_received_ms=1000, localization_valid=True).path_permitted)

    def test_obstacle_appearing_in_permitted_path_stops_mission_and_protocol(self):
        current = planner()
        result = current.plan((1, 1), (2, 1), 1000)
        mission = Mission()
        observed = scene(1000, 0, [Target("o1", 0, .9)])
        decision = mission.step(1000, current.health(result, 1000, (1, 1), telemetry_received_ms=1000,
                                                    localization_valid=True), scene=observed, start_event="simulated_button")
        self.assertEqual(decision.phase, Phase.APPROACH)
        changed = planner(obstacles=[Obstacle("d1", "danger", 1.5, 1, .1)], stamp=1020)
        health = changed.health(result, 1020, (1, 1), telemetry_received_ms=1020, localization_valid=True)
        decision = mission.step(1020, health, scene=scene(1020, 1, observed.targets))
        wire, reason = command_frame(1, 1, 1020, decision, WheelCandidate(1020, 50, 50), health, mission.scene)
        self.assertEqual((decision.phase, wire.kind, reason), (Phase.SAFE_STOP, Kind.STOP, "path_not_permitted"))


class ReplayIntegrationTests(unittest.TestCase):
    def test_saved_geometry_inputs_replay_and_detect_modified_permission(self):
        from field_navigation_demo import scenarios, verify_replay
        records = scenarios()
        self.assertTrue(all(record["passed"] for record in records))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "replay.jsonl"
            path.write_text(''.join(json.dumps(r) + '\n' for r in records), encoding="utf-8")
            self.assertEqual(verify_replay(path), 10)
            records[0]["output"]["permission"]["permitted"] = False
            path.write_text(''.join(json.dumps(r) + '\n' for r in records), encoding="utf-8")
            with self.assertRaises(ValueError):
                verify_replay(path)

    def test_geometry_revocation_reaches_simulated_mcu_zero_output(self):
        from field_navigation_demo import mission_integration
        result = mission_integration()
        self.assertTrue(result["passed"])
        self.assertEqual((result["before_outputs"], result["after_outputs"]), ([50, 50], [0, 0]))
        self.assertFalse(result["automatic_resume"])


if __name__ == "__main__":
    unittest.main()
