"""Reference lower-controller logic in memory; never accesses real hardware."""

from enum import IntEnum

from .protocol import Decoder, Frame, Kind, encode, message, newer, uint

CONTRACT_ID = 0x20261030   # draft interface revision, NOT a board/pin/geometry hash
CAPABILITIES = 0b111      # lease guard, one local start, time mapping (simulation only)


class State(IntEnum):
    DISARMED = 0
    ARMED = 1
    RUNNING = 2
    STOPPED = 3


class ChassisSimulator:
    def __init__(self, boot_id: int = 2, max_speed_mm_s: int = 100):
        uint(boot_id, 64, "MCU boot ID")
        if boot_id == 0 or type(max_speed_mm_s) is not int or not 1 <= max_speed_mm_s <= 32767:
            raise ValueError("invalid simulation configuration")
        self.boot_id = boot_id
        self.max_speed = max_speed_mm_s  # synthetic ceiling; not a real chassis limit
        self.decoder = Decoder()
        self.state = State.DISARMED
        self.session = None
        self.seen_sessions: set[int] = set()
        self.last_sequence = None
        self.reply_sequence = 0
        self.mapping = None
        self.pending_sync: dict[int, tuple[int, int, int]] = {}
        self.zero_confirmed = False
        self.start_consumed = False
        self.deadline_ms = 0
        self.left = self.right = 0
        self.reason = "power_on"
        self.rejections: list[str] = []
        self.now_ms = 0

    def tick(self, now_ms: int) -> None:
        uint(now_ms, 64, "MCU time")
        if now_ms < self.now_ms:
            raise ValueError("MCU monotonic clock moved backwards; create a new boot")
        self.now_ms = now_ms
        if self.state == State.RUNNING and now_ms >= self.deadline_ms:
            self.stop("lease_expired")

    def stop(self, reason: str) -> None:
        self.left = self.right = 0
        self.deadline_ms = 0
        self.state = State.STOPPED
        self.zero_confirmed = False
        self.reason = reason

    def physical_start(self, now_ms: int) -> bool:
        self.tick(now_ms)
        if self.state != State.ARMED or self.start_consumed or not self._sync_fresh(now_ms):
            return False
        self.start_consumed = True
        self.state = State.RUNNING
        self.deadline_ms = now_ms + 150  # initial command must arrive within one lease
        self.reason = "local_start"
        return True

    def _sync_fresh(self, now: int) -> bool:
        return self.mapping is not None and 0 <= now - self.mapping[2] < 5000

    def _reject(self, reason: str) -> list[bytes]:
        self.rejections.append(reason)
        return []

    def _reply(self, kind: Kind, now: int, *values: int) -> bytes:
        frame = message(kind, self.session, self.reply_sequence, now, *values)
        self.reply_sequence = (self.reply_sequence + 1) & 0xFFFFFFFF
        return encode(frame)

    def status(self, now_ms: int) -> bytes:
        self.tick(now_ms)
        if self.session is None:
            raise ValueError("no negotiated session")
        return self._reply(Kind.STATUS, now_ms, self.boot_id, self.state,
                           int(self.last_sequence is not None), self.last_sequence or 0,
                           self.left, self.right, self.deadline_ms)

    def receive(self, data: bytes, now_ms: int) -> list[bytes]:
        self.tick(now_ms)
        replies = []
        for frame in self.decoder.feed(data):
            replies.extend(self._accept(frame, now_ms))
        return replies

    def _accept(self, frame: Frame, now: int) -> list[bytes]:
        if frame.kind == Kind.HELLO:
            host_boot, contract = frame.values()
            if not host_boot or contract != CONTRACT_ID or frame.session in self.seen_sessions:
                return self._reject("hello_contract_or_replay")
            self.stop("new_session")
            self.state = State.DISARMED
            self.session = frame.session
            self.seen_sessions.add(frame.session)
            self.last_sequence = frame.sequence
            self.reply_sequence = 0
            self.mapping = None
            self.pending_sync.clear()
            return [self._reply(Kind.CAPABILITIES, now, self.boot_id, CONTRACT_ID, CAPABILITIES)]
        if frame.session != self.session:
            return self._reject("wrong_session")
        # Even an old STOP may stop, but it cannot authorize anything or renew a lease.
        if frame.kind == Kind.STOP:
            self.stop(f"host_stop_{frame.values()[0]}")
            return []
        if self.last_sequence is not None and not newer(frame.sequence, self.last_sequence):
            return self._reject("old_sequence")
        if frame.kind == Kind.SYNC_REQUEST:
            self.pending_sync[frame.sequence] = (frame.sent_ms, now, now)
            if len(self.pending_sync) > 8:
                del self.pending_sync[next(iter(self.pending_sync))]
            replies = [self._reply(Kind.SYNC_REPLY, now, frame.sequence, frame.sent_ms, now, now)]
        elif frame.kind == Kind.SYNC_COMMIT:
            request, t4 = frame.values()
            sample = self.pending_sync.pop(request, None)
            if sample is None:
                return self._reject("unknown_sync")
            t1, t2, t3 = sample
            rtt = (t4 - t1) - (t3 - t2)
            uncertainty = (rtt + 1) // 2 + 1
            if not 0 <= rtt <= 20 or uncertainty > 5 or now - t3 > 100 or frame.sent_ms < t4:
                return self._reject("sync_uncertainty")
            offset = ((t2 - t1) + (t3 - t4)) // 2  # MCU minus host clock
            if self.mapping is not None and abs(offset - self.mapping[0]) > 5:
                self.stop("clock_mapping_jump")
                self.mapping = None
                return self._reject("clock_mapping_jump")
            self.mapping = (offset, uncertainty, now)
            replies = []
        elif frame.kind == Kind.ARM:
            if self.state != State.DISARMED or self.start_consumed or not self.zero_confirmed or not self._sync_fresh(now):
                return self._reject("arm_preconditions")
            self.state = State.ARMED
            replies = []
        elif frame.kind == Kind.WHEELS:
            if not self._sync_fresh(now):
                return self._reject("sync_expired")
            offset, uncertainty, _ = self.mapping
            generated = frame.sent_ms + offset
            deadline = generated + frame.lease_ms - uncertainty
            if generated - uncertainty > now or deadline <= now:
                return self._reject("stale_or_future_command")
            left, right = frame.values()
            if abs(left) > self.max_speed or abs(right) > self.max_speed:
                return self._reject("speed_limit")
            if self.state in (State.DISARMED, State.ARMED) and left == right == 0:
                self.zero_confirmed = True
            elif self.state == State.RUNNING:
                self.left, self.right = left, right
                self.deadline_ms = min(deadline, now + frame.lease_ms)
            else:
                return self._reject("not_running")
            replies = []
        else:
            return self._reject("wrong_direction")
        self.last_sequence = frame.sequence
        return replies
