"""Reproducible field/path scenarios, SVG review and mission-stop integration."""

import argparse
from dataclasses import asdict
import hashlib
from html import escape
import json
import math
from pathlib import Path

from offline_core.field_map import Envelope, FieldMap, FieldPlanner, Obstacle, ObstacleSnapshot, Rect
from offline_core.mission import Mission, Phase, Target, WheelCandidate, command_frame
from offline_core.protocol import Kind
from offline_demo import Link, ROOT, RULES, scene

HERE = Path(__file__).resolve().parent


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def make_planner(inputs):
    snap = inputs["snapshot"]
    snapshot = ObstacleSnapshot(snap["observed_ms"], Rect(*snap["covered_region"]),
                                tuple(Obstacle(**o) for o in snap["obstacles"]))
    return FieldPlanner(FieldMap.from_config(inputs["field"]),
                        Envelope.from_config(inputs["robot"], pushing=inputs["pushing"]),
                        inputs["team"], snapshot)


def execute(inputs):
    planner = make_planner(inputs)
    permission = planner.plan(inputs["start"], inputs["goal"], inputs["now_ms"])
    length = sum(math.dist(a, b) for a, b in zip(permission.waypoints, permission.waypoints[1:]))
    return {"permission": asdict(permission), "path_length_m": length, "radius_m": planner.envelope.radius_m}


def scenarios():
    field = load(HERE / "config/field_rule_candidate.json")
    robot = load(HERE / "config/robot_geometry_synthetic.json")
    definitions = [
        ("danger_detour", "绕开危险物", True),
        ("opponent_zone", "拒绝对方安全区", False),
        ("boundary_clearance", "拒绝贴边行驶", False),
        ("blue_material_staging", "蓝方物资区外接近点", True),
        ("red_casualty_staging", "红方伤员区外接近点", True),
        ("empty_corridor", "空车通过合成窄道", True),
        ("pushing_corridor", "推送包络拒绝窄道", False),
        ("unknown_start_terrain", "未验证减速带区域封锁", False),
        ("stale_obstacles", "障碍数据过期", False),
        ("unobserved_space", "未观测区域拒绝放行", False),
    ]
    results = []
    for name, title, expected in definitions:
        inputs = {"field": json.loads(json.dumps(field)), "robot": robot, "pushing": False, "team": "blue",
                  "snapshot": {"observed_ms": 1000, "covered_region": [0, 0, 3, 3], "obstacles": []},
                  "start": [.85, 1.5], "goal": [2.15, 1.5], "now_ms": 1000}
        if name == "danger_detour":
            inputs["snapshot"]["obstacles"] = [asdict(Obstacle("d1", "danger", 1.5, 1.5, .1))]
        elif name == "opponent_zone":
            inputs["goal"] = [1.5, 2.8]
        elif name == "boundary_clearance":
            inputs["goal"] = [.1, 1.5]
        elif name in ("blue_material_staging", "red_casualty_staging"):
            inputs["pushing"] = True
            inputs["team"] = "blue" if name.startswith("blue") else "red"
            inputs["start"] = [2.1, 1.4] if inputs["team"] == "blue" else [.9, 1.6]
            inputs["goal"] = make_planner(inputs).staging_goal("material" if inputs["team"] == "blue" else "casualty")
        elif name in ("empty_corridor", "pushing_corridor"):
            inputs["field"]["static_obstacles"] = [[1.3, 0, 1.7, 1.31], [1.3, 1.69, 1.7, 3]]
            inputs["pushing"] = name == "pushing_corridor"
            inputs["start"], inputs["goal"] = [.9, 1.5], [2.1, 1.5]
        elif name == "unknown_start_terrain":
            inputs["start"] = [.15, .15]
        elif name == "stale_obstacles":
            inputs["now_ms"] = 1200
        elif name == "unobserved_space":
            inputs["snapshot"]["covered_region"] = [.5, .5, 1.8, 2.5]
        output = execute(inputs)
        results.append({"name": name, "title": title, "expected_permission": expected,
                        "passed": output["permission"]["permitted"] == expected, "inputs": inputs, "output": output})
    return results


def mission_integration():
    inputs = scenarios()[0]["inputs"]
    inputs["snapshot"] = {"observed_ms": 1020, "covered_region": [0, 0, 3, 3], "obstacles": []}
    inputs["now_ms"], inputs["start"], inputs["goal"] = 1020, [1, 1], [2, 1]
    initial = make_planner(inputs)
    permission = initial.plan(inputs["start"], inputs["goal"], 1020)
    mission, link = Mission(), Link()
    health = initial.health(permission, 1020, (1, 1), telemetry_received_ms=1020, localization_valid=True)
    observed = scene(1020, 0, [Target("o1", 0, .9)])
    decision = mission.step(1020, health, scene=observed, start_event="simulated_button")
    packet, _ = command_frame(link.session, link.sequence, 1020, decision, WheelCandidate(1020, 50, 50), health, observed)
    link.sequence += 1
    link.send(packet.kind, 1020, frame=packet)
    before = [link.mcu.left, link.mcu.right]
    inputs["snapshot"]["observed_ms"] = 1040
    inputs["snapshot"]["obstacles"] = [asdict(Obstacle("new_danger", "danger", 1.5, 1, .1))]
    changed = make_planner(inputs)
    revoked = changed.health(permission, 1040, (1, 1), telemetry_received_ms=1040, localization_valid=True)
    decision = mission.step(1040, revoked, scene=scene(1040, 1, observed.targets))
    packet, _ = command_frame(link.session, link.sequence, 1040, decision, WheelCandidate(1040, 50, 50), revoked, mission.scene)
    link.send(packet.kind, 1040, frame=packet)
    after = [link.mcu.left, link.mcu.right]
    replanned = changed.plan((1, 1), (2, 1), 1040)
    return {"passed": before == [50, 50] and after == [0, 0] and packet.kind == Kind.STOP
                       and decision.phase == Phase.SAFE_STOP and replanned.permitted,
            "simulation_only": True, "before_outputs": before, "after_outputs": after,
            "mission_phase": decision.phase.value, "protocol_kind": packet.kind.name,
            "replanned_path_exists": replanned.permitted, "automatic_resume": False, "wire_frames": link.frames}


def verify_replay(path):
    count = 0
    for line in path.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        computed = json.loads(json.dumps(execute(record["inputs"])))
        if computed != record["output"]:
            raise ValueError(f"path replay differs: {record['name']}")
        count += 1
    if not count:
        raise ValueError("empty replay")
    return count


def draw_svg(record):
    inputs, output = record["inputs"], record["output"]
    field, radius = inputs["field"], output["radius_m"]
    width = field["dimensions"]["width_m"]
    height = field["dimensions"]["height_m"]
    scale = 500 / max(width, height)
    def xy(p):
        return 50 + p[0] * scale, 70 + (height - p[1]) * scale
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 690" role="img">',
             '<rect width="640" height="690" fill="#f8fafc"/>',
             f'<text x="35" y="30" font-family="sans-serif" font-size="20">{escape(record["title"])}</text>',
             f'<text x="35" y="52" font-family="sans-serif" font-size="12">SIMULATION · radius {radius:.3f}m · {"body + push object" if inputs["pushing"] else "empty body"} + margins</text>']
    def rect(bounds, fill, opacity=1, stroke="#475569"):
        x0, y0, x1, y1 = bounds
        x, y = xy((x0, y1))
        parts.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{(x1-x0)*scale:.2f}" height="{(y1-y0)*scale:.2f}" fill="{fill}" fill-opacity="{opacity}" stroke="{stroke}"/>')
    rect([0, 0, width, height], "white")
    for bounds in field["unverified_terrain_regions"]:
        rect(bounds, "#fbbf24", .3)
    for start_id, bounds in field["starts"].items():
        rect(bounds, "#e879f9", .6)
        x, y = xy(((bounds[0]+bounds[2])/2, (bounds[1]+bounds[3])/2))
        parts.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="middle" font-family="sans-serif" font-size="12">{start_id}</text>')
    for bounds in field["static_obstacles"]:
        rect(bounds, "#64748b")
    for team, area in field["safe_areas"].items():
        rect(area["outer"], "#dc2626" if team == "red" else "#0284c7", .65)
        for kind, label in (("material", "物资"), ("casualty", "伤员")):
            r = area[kind]
            x, y = xy(((r[0]+r[2])/2, (r[1]+r[3])/2))
            parts.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="middle" font-family="sans-serif" font-size="11">{label}</text>')
    for raw in inputs["snapshot"]["obstacles"]:
        x, y = xy((raw["x"], raw["y"]))
        for size, fill, opacity in ((raw["radius_m"] + radius, "#fb7185", .2), (raw["radius_m"], "#e11d48", 1)):
            parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{size*scale:.2f}" fill="{fill}" fill-opacity="{opacity}"/>')
    coverage = inputs["snapshot"]["covered_region"]
    if coverage != [0, 0, width, height]:
        rect(coverage, "none", stroke="#2563eb")
    start, goal = inputs["start"], inputs["goal"]
    x, y = xy(start)
    gx, gy = xy(goal)
    parts.append(f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{gx:.2f}" y2="{gy:.2f}" stroke="#94a3b8" stroke-dasharray="5 5"/>')
    path = output["permission"]["waypoints"]
    if path:
        points = " ".join(f"{x:.2f},{y:.2f}" for x, y in map(xy, path))
        parts.append(f'<polyline points="{points}" fill="none" stroke="#0f766e" stroke-width="4"/>')
    for p, color, label in ((start, "#0f766e", "S"), (goal, "#7c3aed", "G")):
        x, y = xy(p)
        parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6" fill="{color}"/><text x="{x+8:.2f}" y="{y-8:.2f}" font-family="sans-serif" font-size="14">{label}</text>')
    parts.append(f'<text x="50" y="600" font-family="sans-serif" font-size="16">{"PERMITTED" if output["permission"]["permitted"] else "DENIED"}: {escape(output["permission"]["reason"])}</text>')
    parts.append('<text x="50" y="625" font-family="sans-serif" font-size="12">Amber: unknown terrain. Blue outline: observed region if partial.</text>')
    parts.append('<text x="50" y="645" font-family="sans-serif" font-size="12">Dashed: requested line. Green: checked path. S=start, G=goal.</text>')
    parts.append('<text x="50" y="665" font-family="sans-serif" font-size="12">Candidate rule map. No field measurement or physical motion validation.</text></svg>')
    return "".join(parts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--output", type=Path)
    action.add_argument("--verify-replay", type=Path)
    args = parser.parse_args()
    if args.verify_replay:
        print(json.dumps({"verified_path_replays": verify_replay(args.verify_replay)}))
        return 0
    args.output.mkdir(parents=True, exist_ok=False)
    records, integration = scenarios(), mission_integration()
    with (args.output / "replay.jsonl").open("w", encoding="utf-8") as stream:
        for record in records:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    rules = {name: hashlib.sha256((ROOT / "资料/比赛规则" / name).read_bytes()).hexdigest() for name in RULES}
    source_files = [Path(__file__), HERE / "offline_core/field_map.py", HERE / "offline_core/mission.py",
                    HERE / "offline_core/protocol.py", HERE / "offline_core/chassis.py", HERE / "offline_demo.py",
                    ROOT / "software/pc/grid_planner.py", *sorted((HERE / "config").glob("*.json"))]
    summary = {"scope": "simulation_only", "ready_for_robot": False, "physical_io": False,
               "all_passed": all(r["passed"] and r["inputs"]["field"]["source_pdf_sha256"] == RULES["命题与运行(1).pdf"]
                                 for r in records) and integration["passed"] and rules == RULES,
               "scenarios": len(records), "path_replays_verified": verify_replay(args.output / "replay.jsonl"),
               "rules_sha256": rules,
               "source_sha256": {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files},
               "results": [{"name": r["name"], "passed": r["passed"], "reason": r["output"]["permission"]["reason"]} for r in records],
               "mission_integration": integration}
    (args.output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    panels = []
    for index, record in enumerate(records):
        svg = draw_svg(record)
        (args.output / f'{record["name"]}.svg').write_text(svg, encoding="utf-8")
        panels.append(f'<section id="case{index}" {"" if index == 0 else "hidden"}>{svg}</section>')
    options = ''.join(f'<option value="case{i}">{escape(r["title"])}</option>' for i, r in enumerate(records))
    html = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>X5 离线路径检查</title>'
            '<style>body{font-family:system-ui;background:#e2e8f0;margin:24px auto;max-width:760px}svg{max-width:100%;max-height:78vh}select{font:inherit;padding:8px}p{line-height:1.6}</style>'
            '<h1>X5 离线路径检查</h1><p>规则候选地图 + 合成车辆尺寸。10 个场景；右侧/下方结果均为软件几何检查，不代表实车验收。</p>'
            '<select aria-label="选择场景" onchange="document.querySelectorAll(\'section\').forEach(s=>s.hidden=s.id!==this.value)">' + options + '</select>'
            + ''.join(panels) + '<p>动态障碍更新集成验证：旧路径许可作废 → 任务 SAFE_STOP → STOP 帧 → 模拟输出归零。已有新路径也不会自动恢复。</p></html>')
    (args.output / "index.html").write_text(html, encoding="utf-8")
    print(json.dumps({"output": str(args.output.resolve()), "all_passed": summary["all_passed"], "scenarios": len(records)}, ensure_ascii=False))
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
