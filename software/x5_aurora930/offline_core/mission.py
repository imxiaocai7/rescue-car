"""Conservative one-object mission core, driven by explicit evidence.

No geometry, image inference, physical collection, or delivery is inferred here.
Adapters must supply verified localization/path checks and confirmation evidence.
"""

from dataclasses import dataclass
from enum import Enum
import math

from .protocol import Frame, Kind, message, uint

MODEL_SHA256 = "2524cff0ddcb19adf9d2fb81d929d5ebd3a506ae8f99e9f7d7d0606edc583c56"
CLASS_NAMES = ("ordinary_material", "core_material", "casualty", "danger_object", "opponent_robot")


class Phase(str, Enum):
    BOOT = "boot"
    READY = "ready"
    SEARCH = "search"
    APPROACH = "approach"
    TRANSFER_CONFIRM = "transfer_confirm"
    RETURN = "return"
    DELIVERY_CONFIRM = "delivery_confirm"
    SAFE_STOP = "safe_stop"
    DONE = "done"


class Intent(str, Enum):
    STOP = "stop"
    OBSERVE = "observe"
    APPROACH = "approach_target"
    MATERIAL_ZONE = "return_own_material_zone"
    CASUALTY_ZONE = "return_own_casualty_zone"


@dataclass(frozen=True)
class Target:
    target_id: str
    class_id: int
    confidence: float

    def __post_init__(self) -> None:
        if not self.target_id or type(self.class_id) is not int or not 0 <= self.class_id < 5:
            raise ValueError("invalid target ID/class")
        if not math.isfinite(self.confidence) or not 0 <= self.confidence <= 1:
            raise ValueError("confidence must be finite in [0, 1]")


@dataclass(frozen=True)
class Scene:
    camera_boot: str
    sequence: int
    received_ms: int  # host camera-receive time, NOT exposure time or inference completion
    completed_ms: int
    targets: tuple[Target, ...]
    model_sha256: str = MODEL_SHA256

    def __post_init__(self) -> None:
        if not self.camera_boot or self.model_sha256 != MODEL_SHA256:
            raise ValueError("camera identity or model contract mismatch")
        for name in ("sequence", "received_ms", "completed_ms"):
            uint(getattr(self, name), 64, name)
        if self.completed_ms < self.received_ms or len({x.target_id for x in self.targets}) != len(self.targets):
            raise ValueError("invalid scene timing or duplicate target IDs")


@dataclass(frozen=True)
class Health:
    telemetry_received_ms: int
    localization_valid: bool = False
    path_permitted: bool = False  # includes swept robot + object envelope / forbidden regions
    obstacle_clear: bool = False
    emergency_stop: bool = False
    path_valid_until_ms: int | None = None  # None only for legacy synthetic boolean inputs

    def __post_init__(self) -> None:
        uint(self.telemetry_received_ms, 64, "telemetry receive time")
        if self.path_valid_until_ms is not None:
            uint(self.path_valid_until_ms, 64, "path permission expiry")
        if any(type(value) is not bool for value in (self.localization_valid, self.path_permitted,
                                                     self.obstacle_clear, self.emergency_stop)):
            raise ValueError("health validity fields must be explicit booleans")

    def reason(self, now: int) -> str | None:
        if self.emergency_stop:
            return "emergency_stop"
        if not fresh(now, self.telemetry_received_ms, 100):
            return "telemetry_stale"
        if not self.localization_valid:
            return "localization_invalid"
        if not self.path_permitted:
            return "path_not_permitted"
        if self.path_valid_until_ms is not None and now >= self.path_valid_until_ms:
            return "path_permission_stale"
        if not self.obstacle_clear:
            return "obstacle_or_unknown_space"
        return None


@dataclass(frozen=True)
class Evidence:
    event_id: str
    target_id: str
    stage: str  # approach_arrived / return_arrived / transfer / delivery
    observed_ms: int
    source: str  # simulated or verified_adapter; provenance, not a physical verification claim
    zone: str = ""
    support_frames: int = 0
    complete: bool = False  # full single-object transfer, or fully inside the destination
    stable: bool = False

    def __post_init__(self) -> None:
        uint(self.observed_ms, 64, "evidence time")
        if type(self.support_frames) is not int or self.support_frames < 0:
            raise ValueError("support_frames must be nonnegative integer")
        if type(self.complete) is not bool or type(self.stable) is not bool:
            raise ValueError("confirmation flags must be explicit booleans")


@dataclass(frozen=True)
class Decision:
    generated_ms: int
    phase: Phase
    intent: Intent
    target_id: str | None
    reason: str


def fresh(now: int, stamp: int, age: int) -> bool:
    return type(stamp) is int and 0 <= stamp <= now and now - stamp < age


class Mission:
    """No automatic recovery: a fault latches STOP for this offline MVP run."""

    def __init__(self) -> None:
        self.phase = Phase.BOOT
        self.scene: Scene | None = None
        self.target: Target | None = None
        self.transferring = False
        self.first_ordinary_delivered = False
        self.delivered: dict[str, int] = {}
        self.score = 0  # software-confirmed estimate, never referee scoring
        self.started_ms: int | None = None
        self.now_ms = 0
        self.reason = "awaiting_self_check"
        self.events: set[str] = set()
        self.rejected_evidence: list[str] = []
        self.transitions: list[dict] = []

    def _transition(self, phase: Phase, now: int, reason: str) -> None:
        if phase != self.phase:
            self.transitions.append({"at_ms": now, "from": self.phase.value, "to": phase.value, "reason": reason})
        self.phase, self.reason = phase, reason

    def _ingest(self, scene: Scene, now: int) -> None:
        if scene.completed_ms > now or scene.received_ms > now:
            return
        if self.scene is not None:
            if scene.camera_boot != self.scene.camera_boot:
                if self.started_ms is not None:
                    self._transition(Phase.SAFE_STOP, now, "camera_restarted")
                    return
            elif scene.sequence <= self.scene.sequence or scene.received_ms < self.scene.received_ms:
                return  # never restamp/rejuvenate an old frame
        self.scene = scene

    def step(self, now_ms: int, health: Health, *, scene: Scene | None = None,
             start_event: str | None = None, evidence: Evidence | None = None) -> Decision:
        uint(now_ms, 64, "host monotonic time")
        if now_ms < self.now_ms:
            raise ValueError("host monotonic clock moved backwards")
        self.now_ms = now_ms
        if self.phase in (Phase.SAFE_STOP, Phase.DONE):
            return self._decision(now_ms)
        if scene is not None:
            self._ingest(scene, now_ms)
        if self.phase == Phase.SAFE_STOP:
            return self._decision(now_ms)
        if self.started_ms is not None and now_ms - self.started_ms >= 180000:
            self._transition(Phase.DONE, now_ms, "match_time_elapsed")
            return self._decision(now_ms)
        problem = health.reason(now_ms)
        if not problem and (self.scene is None or not fresh(now_ms, self.scene.received_ms, 200)):
            problem = "vision_stale"
        if problem:
            if self.started_ms is not None:
                self._transition(Phase.SAFE_STOP, now_ms, problem)
            else:
                self._transition(Phase.BOOT, now_ms, problem)
            return self._decision(now_ms)
        if self.phase == Phase.BOOT:
            self._transition(Phase.READY, now_ms, "self_check_passed")
        if start_event:
            if self.started_ms is None and self.phase == Phase.READY:
                self.started_ms = now_ms
                self._transition(Phase.SEARCH, now_ms, "local_start")
            # Further button events never reset the match timer or mission progress.
        if self.phase == Phase.SEARCH:
            candidates = [t for t in self.scene.targets if t.confidence >= 0.60
                          and t.class_id in ((0, 1, 2) if self.first_ordinary_delivered else (0,))
                          and t.target_id not in self.delivered]
            if candidates:
                self.target = min(candidates, key=lambda t: t.target_id)
                self._transition(Phase.APPROACH, now_ms, "legal_target_selected")
        if self.phase in (Phase.APPROACH, Phase.TRANSFER_CONFIRM):
            visible = next((t for t in self.scene.targets if t.target_id == self.target.target_id
                            and t.class_id == self.target.class_id and t.confidence >= 0.60), None)
            if visible is None:
                self._transition(Phase.SAFE_STOP, now_ms, "selected_target_lost_or_reclassified")
                return self._decision(now_ms)
        if evidence is not None:
            self._evidence(evidence, now_ms)
        return self._decision(now_ms)

    def _evidence(self, item: Evidence, now: int) -> None:
        if item.event_id in self.events:
            return
        if (not item.event_id or self.target is None or item.target_id != self.target.target_id
                or item.source not in ("simulated", "verified_adapter") or not fresh(now, item.observed_ms, 200)):
            self.rejected_evidence.append("identity_source_or_age")
            return
        if self.phase == Phase.APPROACH and item.stage == "approach_arrived":
            next_phase = Phase.TRANSFER_CONFIRM
        elif (self.phase == Phase.TRANSFER_CONFIRM and item.stage == "transfer"
              and item.complete and item.stable and item.support_frames >= 3):
            self.transferring = True
            next_phase = Phase.RETURN
        elif self.phase == Phase.RETURN and item.stage == "return_arrived":
            next_phase = Phase.DELIVERY_CONFIRM
        elif (self.phase == Phase.DELIVERY_CONFIRM and item.stage == "delivery"
              and item.zone == ("own_casualty" if self.target.class_id == 2 else "own_material")
              and item.complete and item.stable and item.support_frames >= 3 and self.transferring):
            if not self.first_ordinary_delivered and self.target.class_id != 0:
                self._transition(Phase.SAFE_STOP, now, "first_trip_invariant")
                return
            self.delivered[self.target.target_id] = self.target.class_id
            self.score += (5, 10, 15)[self.target.class_id]
            self.first_ordinary_delivered = True
            self.transferring = False
            self.target = None
            next_phase = Phase.SEARCH
        else:
            self.rejected_evidence.append("stage_or_confirmation_incomplete")
            return
        self.events.add(item.event_id)
        self._transition(next_phase, now, item.stage)

    def _decision(self, now: int) -> Decision:
        intent = Intent.STOP
        if self.phase == Phase.SEARCH:
            intent = Intent.OBSERVE  # no blind search motion in this core
        elif self.phase == Phase.APPROACH:
            intent = Intent.APPROACH
        elif self.phase == Phase.RETURN:
            intent = Intent.CASUALTY_ZONE if self.target.class_id == 2 else Intent.MATERIAL_ZONE
        return Decision(now, self.phase, intent, self.target.target_id if self.target else None, self.reason)


@dataclass(frozen=True)
class WheelCandidate:
    generated_ms: int
    left_mm_s: int
    right_mm_s: int


def authorize(now: int, decision: Decision, candidate: WheelCandidate, health: Health,
              scene: Scene | None) -> tuple[int, int, str]:
    """Single final gate; an old task result/candidate cannot be kept alive."""
    if decision.intent not in (Intent.APPROACH, Intent.MATERIAL_ZONE, Intent.CASUALTY_ZONE):
        return 0, 0, "mission_stop_or_observe"
    problem = health.reason(now)
    if problem:
        return 0, 0, problem
    if not fresh(now, decision.generated_ms, 100) or not fresh(now, candidate.generated_ms, 100):
        return 0, 0, "decision_or_candidate_stale"
    if scene is None or scene.completed_ms > now or not fresh(now, scene.received_ms, 200):
        return 0, 0, "vision_stale"
    if any(type(v) is not int or abs(v) > 100 for v in (candidate.left_mm_s, candidate.right_mm_s)):
        return 0, 0, "simulation_speed_limit"
    return candidate.left_mm_s, candidate.right_mm_s, "authorized_simulation"


def command_frame(session: int, sequence: int, now: int, decision: Decision,
                  candidate: WheelCandidate, health: Health, scene: Scene | None) -> tuple[Frame, str]:
    """Final protocol gate. Preserve producer time and the earliest input expiry.

    A bridge must call this with the ORIGINAL task/planner timestamps. Repeated
    serial writes must never manufacture a newer decision/candidate timestamp.
    """
    reason = health.reason(now)
    if not reason and (not fresh(now, decision.generated_ms, 100)
                       or not fresh(now, candidate.generated_ms, 100)):
        reason = "decision_or_candidate_stale"
    if not reason and (scene is None or scene.completed_ms > now or not fresh(now, scene.received_ms, 200)):
        reason = "vision_stale"
    if decision.phase in (Phase.SAFE_STOP, Phase.DONE):
        reason = decision.reason
    if reason:
        return message(Kind.STOP, session, sequence, now, 1), reason
    left, right, reason = authorize(now, decision, candidate, health, scene)
    if reason not in ("authorized_simulation", "mission_stop_or_observe"):
        return message(Kind.STOP, session, sequence, now, 1), reason
    generated = min(decision.generated_ms, candidate.generated_ms)
    expires = min(decision.generated_ms + 100, candidate.generated_ms + 100,
                  health.telemetry_received_ms + 100, scene.received_ms + 200, generated + 150)
    if health.path_valid_until_ms is not None:
        expires = min(expires, health.path_valid_until_ms)
    return message(Kind.WHEELS, session, sequence, generated, left, right,
                   lease_ms=expires - generated), reason
