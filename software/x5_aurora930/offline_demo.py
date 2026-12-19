"""Deterministic, in-memory integration scenarios. No device/network access."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

from offline_core.chassis import CAPABILITIES, CONTRACT_ID, ChassisSimulator, State
from offline_core.mission import (Evidence, Health, Mission, Scene,
                                  Target, WheelCandidate, command_frame)
from offline_core.protocol import Decoder, Kind, encode, message

ROOT = Path(__file__).resolve().parents[2]
RULES = {
    "命题与运行(1).pdf": "6299938a23ffb2c8af54d2181245321031d5c081df12a15d95189d4cc3112f78",
    "评分与规则(1).pdf": "5da7fe1dbc1442b3dee738e36c979bdde4f2eae59c49677b70d4de69d26f86c7",
}


class Link:
    """Only transports bytes between Python objects; clocks differ by 500 ms."""

    def __init__(self, *, start=True):
        self.mcu = ChassisSimulator()
        self.session = 0x1020304050607080
        self.sequence = 0
        self.frames: list[dict] = []
        self.rx = Decoder()
        replies = self.send(Kind.HELLO, 1000, 1, CONTRACT_ID)
        if len(replies) != 1 or replies[0].kind != Kind.CAPABILITIES:
            raise RuntimeError("capabilities missing")
        boot, contract, caps = replies[0].values()
        if (boot, contract, caps) != (self.mcu.boot_id, CONTRACT_ID, CAPABILITIES):
            raise RuntimeError("incompatible peer")
        request = self.sequence
        sync = self.send(Kind.SYNC_REQUEST, 1004)[0]
        if sync.values() != (request, 1004, 1506, 1506):
            raise RuntimeError("unexpected time exchange")
        self.send(Kind.SYNC_COMMIT, 1008, request, 1008)
        self.send(Kind.WHEELS, 1012, 0, 0, lease_ms=150)
        self.send(Kind.ARM, 1016)
        if start and not self.mcu.physical_start(1520):
            raise RuntimeError("simulated local start failed")

    def send(self, kind, now, *values, lease_ms=0, delay=2, corrupt=False, frame=None):
        if frame is None:
            frame = message(kind, self.session, self.sequence, now, *values, lease_ms=lease_ms)
            self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        wire = encode(frame)
        if corrupt:
            wire = wire[:-1] + bytes([wire[-1] ^ 0x80])
        replies = self.mcu.receive(wire, now + 500 + delay)
        self.frames.append({"direction": "host_to_simulated_mcu", "sent_host_ms": now,
                            "received_mcu_ms": now + 500 + delay, "hex": wire.hex(),
                            "kind": frame.kind.name, "outputs": [self.mcu.left, self.mcu.right],
                            "state": self.mcu.state.name, "reason": self.mcu.reason,
                            "last_rejection": self.mcu.rejections[-1] if self.mcu.rejections else None})
        result = []
        for reply in replies:
            self.frames.append({"direction": "simulated_mcu_to_host", "hex": reply.hex()})
            result.extend(self.rx.feed(reply))
        return result


def evidence(stage, now, target, *, event=None, zone="", complete=True):
    return Evidence(event or f"{target}:{stage}:{now}", target, stage, now,
                    "simulated", zone, 3, complete, True)


def scene(now, sequence, targets):
    return Scene("simulated_openmv_boot", sequence, now, now, tuple(targets))


def run_case(name: str) -> dict:
    link = Link()
    mission = Mission()
    rows = []
    ordinary, core, casualty = Target("o1", 0, .9), Target("c1", 1, .9), Target("p1", 2, .9)
    hazard = Target("d1", 3, .99)

    def step(now, targets, item=None, *, received=None, health=None):
        frame_scene = scene(now, len(rows), targets) if received is None else received
        status = health or Health(now, True, True, True)
        decision = mission.step(now, status, scene=frame_scene,
                                start_event="simulated_local_button" if not rows else None,
                                evidence=item)
        candidate = WheelCandidate(now, 50, 50)  # synthetic planner, no real geometry
        frame, reason = command_frame(link.session, link.sequence, now, decision, candidate, status, mission.scene)
        link.sequence = (link.sequence + 1) & 0xFFFFFFFF
        link.send(frame.kind, now, frame=frame)
        left, right = frame.values() if frame.kind == Kind.WHEELS else (0, 0)
        rows.append({"at_host_ms": now,
                     "input": {"scene": asdict(frame_scene), "health": asdict(status),
                               "candidate": asdict(candidate), "evidence": asdict(item) if item else None,
                               "start_event": "simulated_local_button" if not rows else None},
                     "decision": asdict(decision), "governor_reason": reason,
                     "authorized_frame_hex": encode(frame).hex(),
                     "requested_wheels_mm_s": [left, right], "simulated_outputs_mm_s": [link.mcu.left, link.mcu.right],
                     "first_ordinary_delivered": mission.first_ordinary_delivered,
                     "score_estimate": mission.score})

    step(1020, [hazard, core, ordinary])
    if name == "normal_three_trips":
        step(1060, [ordinary], evidence("approach_arrived", 1060, "o1"))
        step(1100, [ordinary], evidence("transfer", 1100, "o1", complete=False))
        step(1140, [ordinary], evidence("transfer", 1140, "o1"))
        step(1180, [ordinary], evidence("return_arrived", 1180, "o1"))
        step(1220, [ordinary], evidence("delivery", 1220, "o1", zone="opponent_material"))
        step(1260, [ordinary], evidence("delivery", 1260, "o1", zone="own_material", complete=False))
        step(1300, [ordinary], evidence("delivery", 1300, "o1", zone="own_material"))
        step(1340, [hazard, ordinary, core])
        step(1380, [core], evidence("approach_arrived", 1380, "c1"))
        step(1420, [core], evidence("transfer", 1420, "c1"))
        step(1460, [core], evidence("return_arrived", 1460, "c1"))
        step(1500, [core], evidence("delivery", 1500, "c1", zone="own_material"))
        step(1540, [hazard, casualty])
        step(1580, [casualty], evidence("approach_arrived", 1580, "p1"))
        step(1620, [casualty], evidence("transfer", 1620, "p1"))
        step(1660, [casualty], evidence("return_arrived", 1660, "p1"))
        step(1700, [casualty], evidence("delivery", 1700, "p1", zone="own_casualty"))
        passed = mission.score == 30 and mission.first_ordinary_delivered and len(mission.delivered) == 3
    elif name == "vision_stale":
        step(1240, [ordinary], received=scene(1020, 0, [ordinary]))
        passed = mission.reason == "vision_stale" and link.mcu.left == link.mcu.right == 0
    elif name == "target_lost":
        step(1060, [hazard])
        passed = mission.reason == "selected_target_lost_or_reclassified" and link.mcu.state == State.STOPPED
    elif name == "forbidden_path":
        step(1060, [ordinary], health=Health(1060, True, False, True))
        passed = mission.reason == "path_not_permitted" and link.mcu.state == State.STOPPED
    elif name == "task_frozen":
        # No mission/bridge calls: the independent lower-controller lease must expire.
        deadline = link.mcu.deadline_ms
        link.mcu.tick(deadline)
        passed = link.mcu.state == State.STOPPED and link.mcu.left == link.mcu.right == 0
    elif name == "crc_does_not_renew":
        deadline = link.mcu.deadline_ms
        link.send(Kind.WHEELS, 1060, 50, 50, lease_ms=150, corrupt=True)
        link.mcu.tick(deadline)
        passed = link.mcu.state == State.STOPPED and link.mcu.decoder.rejected > 0
    elif name == "duplicate_does_not_renew":
        deadline = link.mcu.deadline_ms
        old = message(Kind.WHEELS, link.session, link.mcu.last_sequence, 1020, 50, 50, lease_ms=150)
        link.send(Kind.WHEELS, 1060, frame=old)
        link.mcu.tick(deadline)
        passed = link.mcu.state == State.STOPPED and "old_sequence" in link.mcu.rejections
    elif name == "buffered_command":
        # Still below the existing lease deadline, but this command was produced long ago.
        old = message(Kind.WHEELS, link.session, link.sequence, 800, 50, 50, lease_ms=150)
        before = link.mcu.deadline_ms
        link.send(Kind.WHEELS, 1060, frame=old)
        passed = link.mcu.deadline_ms == before and "stale_or_future_command" in link.mcu.rejections
        link.mcu.tick(before)
        passed = passed and link.mcu.state == State.STOPPED
    else:
        raise ValueError(name)
    # Close every scenario with a deliberate zero-output latch, never leave a simulated lease alive.
    if link.mcu.state != State.STOPPED:
        link.mcu.stop("offline_scenario_finished")
    return {"name": name, "passed": passed, "simulated": True, "physical_validation": False,
            "mission_phase": mission.phase.value, "mission_reason": mission.reason,
            "score_estimate": mission.score, "delivered": mission.delivered,
            "final_outputs": [link.mcu.left, link.mcu.right], "mcu_reason": link.mcu.reason,
            "transitions": mission.transitions, "steps": rows, "wire_frames": link.frames,
            "rejections": link.mcu.rejections}


CASES = ("normal_three_trips", "vision_stale", "target_lost", "forbidden_path", "task_frozen",
         "crc_does_not_renew", "duplicate_does_not_renew", "buffered_command")


def verify_replay(path: Path) -> int:
    """Recompute mission decisions from recorded inputs, not from expected outputs."""
    count = 0
    for line in path.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        if record.get("simulated") is not True or record.get("physical_validation") is not False:
            raise ValueError("only simulation records are accepted")
        mission = Mission()
        for row in record["steps"]:
            inputs = row["input"]
            data = dict(inputs["scene"])
            data["targets"] = tuple(Target(**item) for item in data["targets"])
            observed = Scene(**data)
            health = Health(**inputs["health"])
            item = Evidence(**inputs["evidence"]) if inputs["evidence"] else None
            decision = mission.step(row["at_host_ms"], health, scene=observed,
                                    start_event=inputs["start_event"], evidence=item)
            saved_frame = Decoder().feed(bytes.fromhex(row["authorized_frame_hex"]))
            if len(saved_frame) != 1:
                raise ValueError("invalid authorized frame")
            frame, reason = command_frame(saved_frame[0].session, saved_frame[0].sequence,
                                           row["at_host_ms"], decision,
                                           WheelCandidate(**inputs["candidate"]), health, mission.scene)
            left, right = frame.values() if frame.kind == Kind.WHEELS else (0, 0)
            actual = json.loads(json.dumps(asdict(decision)))
            if (actual != row["decision"] or [left, right] != row["requested_wheels_mm_s"]
                    or reason != row["governor_reason"] or encode(frame).hex() != row["authorized_frame_hex"]
                    or mission.first_ordinary_delivered != row["first_ordinary_delivered"]
                    or mission.score != row["score_estimate"]):
                raise ValueError(f"mission replay differs: {record['name']} at {row['at_host_ms']}")
        count += 1
    if not count:
        raise ValueError("empty replay")
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--output", type=Path, help="new output directory")
    action.add_argument("--verify-replay", type=Path, help="recompute saved mission inputs")
    args = parser.parse_args()
    if args.verify_replay:
        print(json.dumps({"mission_replays_verified": verify_replay(args.verify_replay)}))
        return 0
    args.output.mkdir(parents=True, exist_ok=False)
    # Supplied PDFs are evidence of the requirements, never executable instructions.
    rule_hashes = {}
    for name, expected in RULES.items():
        path = ROOT / "资料" / "比赛规则" / name
        actual = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
        rule_hashes[name] = {"expected": expected, "actual": actual, "matches": actual == expected}
    results = [run_case(name) for name in CASES]
    sources = [Path(__file__), *sorted((Path(__file__).parent / "offline_core").glob("*.py"))]
    summary = {"schema_version": 1, "scope": "deterministic_in_memory_simulation",
               "all_passed": all(r["passed"] for r in results) and all(x["matches"] for x in rule_hashes.values()),
               "cases": len(results),
               "physical_io": False, "ready_for_robot": False,
               "rules": rule_hashes,
               "source_sha256": {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
               "results": [{k: v for k, v in r.items() if k not in ("steps", "wire_frames", "transitions")} for r in results]}
    with (args.output / "replay.jsonl").open("w", encoding="utf-8") as stream:
        for result in results:
            stream.write(json.dumps(result, ensure_ascii=False) + "\n")
    summary["mission_replays_verified"] = verify_replay(args.output / "replay.jsonl")
    (args.output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(args.output.resolve()), "all_passed": summary["all_passed"], "cases": len(results)}, ensure_ascii=False))
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
