"""Meaningful failure and integration checks; all I/O is temporary files or memory."""

from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

from offline_core.chassis import CONTRACT_ID, ChassisSimulator, State
from offline_core.mission import (Health, Intent, Mission, Phase, Scene,
                                  Target, WheelCandidate, authorize, command_frame)
from offline_core.protocol import (HEADER, MAGIC, Decoder, Kind, crc16,
                                   encode, message, newer)
from offline_demo import CASES, Link, evidence, run_case, scene, verify_replay


class ProtocolTests(unittest.TestCase):
    def test_crc_known_answer_and_fixed_golden_frames(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)
        vectors = json.loads((Path(__file__).parent / "protocol_v2_vectors.json").read_text(encoding="utf-8"))
        for vector in vectors["vectors"]:
            with self.subTest(kind=vector["kind"]):
                frame = message(Kind[vector["kind"]], vector["session"], vector["sequence"],
                                vector["sent_ms"], *vector["values"], lease_ms=vector["lease_ms"])
                self.assertEqual(encode(frame).hex(), vector["hex"])
                self.assertEqual(Decoder().feed(bytes.fromhex(vector["hex"])), [frame])

    def test_fragmentation_noise_coalescence_and_resynchronization(self):
        frame = message(Kind.WHEELS, 7, 5, 100, -25, 50, lease_ms=150)
        wire = encode(frame)
        for split in range(len(wire) + 1):
            decoder = Decoder()
            self.assertEqual(decoder.feed(b"garbage" + wire[:split]) + decoder.feed(wire[split:]), [frame])
        bad = wire[:-1] + bytes([wire[-1] ^ 1])
        decoder = Decoder()
        self.assertEqual(decoder.feed(bad + wire + wire), [frame, frame])
        self.assertGreater(decoder.rejected, 0)
        self.assertLessEqual(len(decoder.buffer), 3)

    def test_invalid_header_lengths_versions_and_old_protocol_recover(self):
        good = encode(message(Kind.STOP, 7, 8, 100, 1))
        for version, kind, length in ((1, 7, 34), (2, 255, 34), (2, 7, 192), (2, 7, 0)):
            bad = HEADER.pack(MAGIC, version, kind, length, 7, 1, 100, 0)
            self.assertEqual(Decoder().feed(bad + b"RCM1" * 30 + good), Decoder().feed(good))
        decoder = Decoder()
        self.assertEqual(decoder.feed(b"noise" * 100000), [])
        self.assertLessEqual(len(decoder.buffer), 3)

    def test_reject_zero_session_wrong_lease_and_reserved_lease(self):
        for kwargs in ({"session": 0}, {"lease_ms": 0}, {"lease_ms": 151}, {"sent_ms": -1}):
            values = dict(session=1, lease_ms=150, sent_ms=100)
            values.update(kwargs)
            with self.assertRaises(ValueError):
                message(Kind.WHEELS, values["session"], 1, values["sent_ms"], 1, 1, lease_ms=values["lease_ms"])
        with self.assertRaises(ValueError):
            message(Kind.ARM, 1, 2, 100, lease_ms=1)

    def test_sequence_wrap_and_half_range(self):
        self.assertTrue(newer(0, 0xFFFFFFFF))
        self.assertFalse(newer(7, 7))
        self.assertFalse(newer(0xFFFFFFFF, 0))
        self.assertFalse(newer(0x80000000, 0))


class ChassisTests(unittest.TestCase):
    def test_power_on_and_arm_without_handshake_stay_zero(self):
        mcu = ChassisSimulator()
        mcu.receive(encode(message(Kind.ARM, 7, 0, 0)), 0)
        mcu.receive(encode(message(Kind.WHEELS, 7, 1, 0, 50, 50, lease_ms=150)), 0)
        self.assertFalse(mcu.physical_start(0))
        self.assertEqual((mcu.left, mcu.right, mcu.state), (0, 0, State.DISARMED))

    def test_arm_requires_sync_and_zero(self):
        mcu = ChassisSimulator()
        mcu.receive(encode(message(Kind.HELLO, 7, 0, 1000, 1, CONTRACT_ID)), 1500)
        mcu.receive(encode(message(Kind.ARM, 7, 1, 1001)), 1501)
        self.assertIn("arm_preconditions", mcu.rejections)
        self.assertEqual(mcu.state, State.DISARMED)

    def test_physical_start_once_and_no_nonzero_before_start(self):
        link = Link(start=False)
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150)
        self.assertEqual((link.mcu.left, link.mcu.right), (0, 0))
        self.assertTrue(link.mcu.physical_start(1524))
        self.assertFalse(link.mcu.physical_start(1524))
        link.send(Kind.WHEELS, 1024, 50, -50, lease_ms=150)
        self.assertEqual((link.mcu.left, link.mcu.right), (50, -50))

    def test_expiry_is_at_generation_deadline_not_receipt_plus_full_lease(self):
        link = Link()
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150, delay=90)
        self.assertEqual(link.mcu.deadline_ms, 1667)  # offset 500, uncertainty 3
        link.mcu.tick(1666)
        self.assertEqual(link.mcu.left, 50)
        link.mcu.tick(1667)
        self.assertEqual((link.mcu.left, link.mcu.right, link.mcu.state), (0, 0, State.STOPPED))
        link.send(Kind.WHEELS, 1170, 50, 50, lease_ms=150)
        self.assertEqual(link.mcu.left, 0)

    def test_future_and_old_commands_do_not_update_ack_or_deadline(self):
        link = Link()
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150)
        previous = link.mcu.last_sequence, link.mcu.deadline_ms
        for generated in (100, 5000):
            packet = message(Kind.WHEELS, link.session, link.sequence, generated, 100, 100, lease_ms=150)
            link.send(Kind.WHEELS, 1040, frame=packet)
            self.assertEqual((link.mcu.last_sequence, link.mcu.deadline_ms), previous)

    def test_wrong_session_replay_crc_and_capability_messages_cannot_renew(self):
        link = Link()
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150)
        deadline = link.mcu.deadline_ms
        for frame in (message(Kind.WHEELS, 999, 99, 1040, 80, 80, lease_ms=150),
                      message(Kind.CAPABILITIES, link.session, 100, 1040, 2, CONTRACT_ID, 7)):
            link.send(frame.kind, 1040, frame=frame)
            self.assertEqual(link.mcu.deadline_ms, deadline)
        link.send(Kind.WHEELS, 1060, 80, 80, lease_ms=150, corrupt=True)
        link.mcu.tick(deadline)
        self.assertEqual(link.mcu.state, State.STOPPED)

    def test_accepted_sync_and_status_traffic_cannot_renew_wheels(self):
        link = Link()
        wheels = message(Kind.WHEELS, link.session, link.sequence, 1020, 50, -50, lease_ms=150)
        link.send(Kind.WHEELS, 1020, 50, -50, lease_ms=150)
        deadline = link.mcu.deadline_ms

        request_seq = link.sequence
        replies = link.send(Kind.SYNC_REQUEST, 1140)
        self.assertEqual([reply.kind for reply in replies], [Kind.SYNC_REPLY])
        commit_seq = link.sequence
        link.send(Kind.SYNC_COMMIT, 1144, request_seq, 1144)
        self.assertEqual(link.mcu.last_sequence, commit_seq)
        self.assertEqual(link.mcu.deadline_ms, deadline)

        link.send(Kind.WHEELS, 1160, frame=wheels)
        self.assertEqual(link.mcu.rejections[-1], "old_sequence")
        before, = link.rx.feed(link.mcu.status(deadline - 1))
        self.assertEqual(before.values()[1:], (State.RUNNING, 1, commit_seq, 50, -50, deadline))
        link.mcu.tick(deadline)
        after, = link.rx.feed(link.mcu.status(deadline))
        self.assertEqual(after.values()[1:], (State.STOPPED, 1, commit_seq, 0, 0, 0))
        self.assertEqual(link.mcu.reason, "lease_expired")

    def test_new_session_invalidates_motion_and_old_frames(self):
        link = Link()
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150)
        link.mcu.receive(encode(message(Kind.HELLO, 99, 0, 1040, 11, CONTRACT_ID)), 1540)
        self.assertEqual((link.mcu.left, link.mcu.state, link.mcu.mapping), (0, State.DISARMED, None))
        link.send(Kind.WHEELS, 1060, 80, 80, lease_ms=150)
        self.assertEqual(link.mcu.left, 0)
        self.assertIn("wrong_session", link.mcu.rejections)
        self.assertFalse(link.mcu.physical_start(1563))

    def test_mcu_reboot_rejects_previous_session_and_speed_bound(self):
        link = Link()
        old = encode(message(Kind.WHEELS, link.session, link.sequence, 1020, 50, 50, lease_ms=150))
        rebooted = ChassisSimulator(boot_id=3)
        rebooted.receive(old, 0)
        self.assertEqual(rebooted.left, 0)
        link.send(Kind.WHEELS, 1020, 101, 0, lease_ms=150)
        self.assertIn("speed_limit", link.mcu.rejections)

    def test_old_stop_has_priority_but_cannot_restart(self):
        link = Link()
        link.send(Kind.WHEELS, 1020, 50, 50, lease_ms=150)
        stop = message(Kind.STOP, link.session, 0, 1, 9)
        link.send(Kind.STOP, 1040, frame=stop)
        link.send(Kind.WHEELS, 1060, 50, 50, lease_ms=150)
        self.assertEqual((link.mcu.state, link.mcu.left), (State.STOPPED, 0))

    def test_stale_sync_cannot_arm_or_accept_speed(self):
        link = Link(start=False)
        self.assertFalse(link.mcu.physical_start(6510))
        link.send(Kind.WHEELS, 6012, 50, 50, lease_ms=150)
        self.assertIn("sync_expired", link.mcu.rejections)

    def test_poor_sync_and_clock_jump_fail_closed(self):
        link = Link()
        request = link.sequence
        link.send(Kind.SYNC_REQUEST, 1020)
        link.send(Kind.SYNC_COMMIT, 1040, request, 1040)
        self.assertIn("sync_uncertainty", link.mcu.rejections)
        request = link.sequence
        packet = message(Kind.SYNC_REQUEST, link.session, request, 900)
        link.sequence += 1
        link.send(Kind.SYNC_REQUEST, 1060, frame=packet)
        link.send(Kind.SYNC_COMMIT, 1064, request, 904)
        self.assertEqual(link.mcu.reason, "clock_mapping_jump")
        self.assertEqual((link.mcu.left, link.mcu.mapping), (0, None))


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.mission = Mission()
        self.ordinary = Target("ordinary", 0, .9)
        self.seq = 0

    def step(self, now, targets=None, item=None, **kwargs):
        observed = scene(now, self.seq, [self.ordinary] if targets is None else targets)
        self.seq += 1
        return self.mission.step(now, Health(now, True, True, True), scene=observed, evidence=item, **kwargs)

    def start(self):
        return self.step(1000, start_event="button_1")

    def delivery_pending(self):
        self.start()
        self.step(1020, item=evidence("approach_arrived", 1020, "ordinary"))
        self.step(1040, item=evidence("transfer", 1040, "ordinary"))
        self.step(1060, item=evidence("return_arrived", 1060, "ordinary"))

    def test_no_start_no_motion_and_first_trip_only_ordinary(self):
        targets = [Target("core", 1, 1), Target("casualty", 2, 1), Target("danger", 3, 1), Target("opponent", 4, 1)]
        result = self.step(1000, targets)
        self.assertEqual((result.phase, result.intent), (Phase.READY, Intent.STOP))
        result = self.step(1020, targets, start_event="button_1")
        self.assertEqual((result.phase, result.intent), (Phase.SEARCH, Intent.OBSERVE))
        self.assertIsNone(self.mission.target)

    def test_target_disappearing_or_reclassifying_never_means_transfer(self):
        self.start()
        result = self.step(1020, [Target("ordinary", 3, .99)])
        self.assertEqual((result.phase, self.mission.transferring), (Phase.SAFE_STOP, False))
        self.assertEqual(self.step(1040).phase, Phase.SAFE_STOP)

    def test_arrival_and_gate_action_do_not_confirm_transfer(self):
        self.start()
        result = self.step(1020, item=evidence("approach_arrived", 1020, "ordinary"))
        self.assertEqual((result.phase, result.intent), (Phase.TRANSFER_CONFIRM, Intent.STOP))
        result = self.step(1040, item=evidence("gate_open", 1040, "ordinary"))
        self.assertEqual(result.phase, Phase.TRANSFER_CONFIRM)
        self.assertFalse(self.mission.transferring)

    def test_wrong_target_old_evidence_and_insufficient_support_rejected(self):
        self.start()
        self.step(1020, item=evidence("approach_arrived", 1020, "other"))
        self.assertEqual(self.mission.phase, Phase.APPROACH)
        self.step(1040, item=evidence("approach_arrived", 100, "ordinary"))
        self.assertEqual(self.mission.phase, Phase.APPROACH)
        self.step(1060, item=evidence("approach_arrived", 1060, "ordinary"))
        item = replace(evidence("transfer", 1080, "ordinary"), support_frames=2)
        self.step(1080, item=item)
        self.assertFalse(self.mission.transferring)

    def test_wrong_zone_partial_or_unstable_delivery_keeps_first_trip_locked(self):
        self.delivery_pending()
        for i, item in enumerate((evidence("delivery", 1080, "ordinary", zone="opponent_material"),
                                  evidence("delivery", 1100, "ordinary", zone="own_casualty"),
                                  evidence("delivery", 1120, "ordinary", zone="own_material", complete=False),
                                  replace(evidence("delivery", 1140, "ordinary", zone="own_material"), stable=False))):
            self.step(1080 + i * 20, item=item)
            self.assertFalse(self.mission.first_ordinary_delivered)
            self.assertEqual(self.mission.score, 0)

    def test_delivery_idempotence_and_delivered_object_not_selected_again(self):
        self.delivery_pending()
        item = evidence("delivery", 1080, "ordinary", zone="own_material", event="unique_delivery")
        self.step(1080, item=item)
        self.assertTrue(self.mission.first_ordinary_delivered)
        self.step(1100, item=item)
        self.assertEqual((self.mission.score, len(self.mission.delivered), self.mission.target), (5, 1, None))

    def test_casualty_trip_is_single_and_returns_to_own_casualty_zone(self):
        self.delivery_pending()
        self.step(1080, item=evidence("delivery", 1080, "ordinary", zone="own_material"))
        casualty = Target("casualty", 2, .9)
        self.step(1100, [casualty])
        self.step(1120, [casualty], evidence("approach_arrived", 1120, "casualty"))
        result = self.step(1140, [casualty, Target("other", 1, 1)], evidence("transfer", 1140, "casualty"))
        self.assertEqual((result.intent, result.target_id), (Intent.CASUALTY_ZONE, "casualty"))

    def test_replayed_frame_cannot_rejuvenate_vision(self):
        self.start()
        old = scene(1000, 0, [self.ordinary])
        # Same sequence with a forged fresh receipt must also be ignored.
        self.mission.step(1100, Health(1100, True, True, True), scene=replace(old, received_ms=1100, completed_ms=1100))
        result = self.mission.step(1200, Health(1200, True, True, True), scene=old)
        self.assertEqual(result.reason, "vision_stale")

    def test_camera_restart_stops_without_resetting_progress_or_timer(self):
        self.delivery_pending()
        self.step(1080, item=evidence("delivery", 1080, "ordinary", zone="own_material"))
        result = self.mission.step(1100, Health(1100, True, True, True),
                                   scene=replace(scene(1100, 9, []), camera_boot="new_boot"))
        self.assertEqual((result.phase, self.mission.score, self.mission.started_ms), (Phase.SAFE_STOP, 5, 1000))

    def test_emergency_stop_bad_pose_telemetry_and_forbidden_path_latch_stop(self):
        for health in (Health(1020, True, True, True, True), Health(1020, False, True, True),
                       Health(900, True, True, True), Health(1020, True, False, True), Health(1020, True, True, False)):
            with self.subTest(health=health):
                self.setUp()
                self.start()
                result = self.mission.step(1020, health, scene=scene(1020, 1, [self.ordinary]))
                self.assertEqual(result.phase, Phase.SAFE_STOP)
                self.assertEqual(self.step(1040, start_event="second_button").phase, Phase.SAFE_STOP)

    def test_match_deadline_cannot_be_extended_by_button(self):
        self.start()
        self.step(1020, start_event="second_button")
        self.assertEqual(self.mission.started_ms, 1000)
        result = self.step(181000)
        self.assertEqual((result.phase, result.intent), (Phase.DONE, Intent.STOP))

    def test_late_inference_uses_camera_receipt_not_completion_as_age(self):
        self.start()
        late = Scene("simulated_openmv_boot", 1, 1000, 1200, (self.ordinary,))
        result = self.mission.step(1200, Health(1200, True, True, True), scene=late)
        self.assertEqual(result.reason, "vision_stale")

    def test_model_contract_and_invalid_numeric_health_rejected(self):
        with self.assertRaises(ValueError):
            Target("x", 0, float("nan"))
        with self.assertRaises(ValueError):
            replace(scene(1000, 1, []), model_sha256="unreviewed")
        with self.assertRaises(ValueError):
            Health(1000, 1, True, True)
        with self.assertRaises(ValueError):
            evidence("delivery", 1000, "ordinary", complete=1)

    def test_final_gate_checks_task_freeze_and_stale_planner_separately(self):
        decision = self.start()
        health = Health(1120, True, True, True)
        self.assertEqual(authorize(1120, decision, WheelCandidate(1120, 50, 50), health, scene(1120, 2, []))[:2], (0, 0))
        decision = replace(decision, generated_ms=1120)
        self.assertEqual(authorize(1120, decision, WheelCandidate(1000, 50, 50), health, scene(1120, 2, []))[:2], (0, 0))
        self.assertEqual(authorize(1120, decision, WheelCandidate(1120, 101, 0), health, scene(1120, 2, []))[:2], (0, 0))

    def test_wire_gate_preserves_producer_time_and_earliest_input_deadline(self):
        decision = self.start()
        packet, _ = command_frame(1, 1, 1080, decision, WheelCandidate(1000, 50, 50),
                                   Health(1080, True, True, True), scene(1080, 2, []))
        self.assertEqual((packet.sent_ms, packet.lease_ms), (1000, 100))
        self.assertEqual(packet.sent_ms + packet.lease_ms, 1100)
        decision = replace(decision, generated_ms=1150)
        packet, _ = command_frame(1, 2, 1150, decision, WheelCandidate(1150, 50, 50),
                                   Health(1150, True, True, True), scene(1000, 2, []))
        self.assertEqual((packet.sent_ms, packet.lease_ms), (1150, 50))

    def test_wire_gate_stops_even_if_zero_decision_thread_freezes(self):
        decision = self.step(1000)  # READY and zero output
        packet, reason = command_frame(1, 1, 1100, decision, WheelCandidate(1100, 0, 0),
                                        Health(1100, True, True, True), scene(1100, 2, []))
        self.assertEqual((packet.kind, reason), (Kind.STOP, "decision_or_candidate_stale"))


class IntegrationTests(unittest.TestCase):
    def test_all_scenarios_are_deterministic_and_finish_with_zero(self):
        for name in CASES:
            with self.subTest(name=name):
                result = run_case(name)
                self.assertTrue(result["passed"])
                self.assertEqual(result["final_outputs"], [0, 0])
                self.assertEqual(result, run_case(name))

    def test_saved_inputs_replay_and_changed_decision_is_detected(self):
        record = run_case("normal_three_trips")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "replay.jsonl"
            path.write_text(json.dumps(record) + "\n", encoding="utf-8")
            self.assertEqual(verify_replay(path), 1)
            record["steps"][0]["decision"]["intent"] = "stop"
            path.write_text(json.dumps(record) + "\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                verify_replay(path)


if __name__ == "__main__":
    unittest.main()
