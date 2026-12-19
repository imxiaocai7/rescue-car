"""Check diagnostic counts, source reuse rejection and pending manual review."""

import argparse
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from field_evaluation import (check_independence, export_review, match_frame, prepare_review, read_image,
                              reviewed_rows, sha256, summarize)
from camera_video import CameraVideo

NAMES = ["ordinary_material", "core_material", "casualty", "danger_object", "opponent_robot"]


def truth(cid=0, box=None):
    return {"class_id": cid, "box_xyxy": box or [0, 0, 10, 10]}


def prediction(cid=0, score=0.9, box=None):
    return {**truth(cid, box), "confidence": score}


class MatchingTests(unittest.TestCase):
    def test_duplicate_predictions_do_not_duplicate_true_positive(self):
        result = match_frame([truth()], [prediction(), prediction(score=0.8)])
        self.assertEqual([result[key] for key in ("tp", "fp", "fn")], [1, 1, 0])

    def test_one_prediction_cannot_match_two_targets(self):
        result = match_frame([truth(), truth()], [prediction()])
        self.assertEqual([result[key] for key in ("tp", "fp", "fn")], [1, 0, 1])

    def test_wrong_class_is_a_miss_and_false_positive(self):
        result = match_frame([truth(3)], [prediction(0)])
        self.assertEqual([result[key] for key in ("tp", "fp", "fn")], [0, 1, 1])
        self.assertEqual(result["class_confusions"][0]["truth_class"], 3)
        self.assertEqual(result["danger_targets_with_collectible_prediction"], [0])

    def test_danger_risk_is_reported_even_when_danger_also_correctly_detected(self):
        result = match_frame([truth(3)], [prediction(3), prediction(0, 0.8)])
        self.assertEqual(result["tp"], 1)
        self.assertEqual(result["danger_targets_with_collectible_prediction"], [0])

    def test_nearby_nonoverlapping_material_is_not_danger_confusion(self):
        result = match_frame([truth(3)], [prediction(0, box=[11, 0, 21, 10])])
        self.assertEqual(result["danger_targets_with_collectible_prediction"], [])

    def test_missing_ground_truth_is_not_perfect_recall(self):
        row = {"annotations": [], "predictions": [prediction()], "assessment": match_frame([], [prediction()])}
        result = summarize([row], NAMES)
        self.assertEqual(result["background_images_with_predictions"], 1)
        self.assertEqual(result["per_class"][NAMES[0]]["precision"], 0)
        self.assertIsNone(result["per_class"][NAMES[4]]["recall"])
        self.assertIsNone(result["per_class"][NAMES[4]]["precision"])
        self.assertFalse(result["per_class"][NAMES[4]]["trained"])
        self.assertIsNone(result["false_positives_per_minute"])


class SourceIntegrityTests(unittest.TestCase):
    def setUp(self):
        self.known = {"sessions": {"old"}, "byte_hashes": {"old_bytes"}, "pixel_hashes": {"old_pixels"}}
        self.row = {"file": "a.png", "session_group": "new", "image_sha256": "new_bytes", "pixel_sha256": "new_pixels"}

    def test_old_session_rejected_even_after_renaming_images(self):
        self.row["session_group"] = "old"
        with self.assertRaisesRegex(ValueError, "reuse known sources"):
            check_independence([self.row], self.known, "sealed_test")

    def test_reencoded_identical_pixels_rejected(self):
        self.row["pixel_sha256"] = "old_pixels"
        with self.assertRaises(ValueError):
            check_independence([self.row], self.known, "development_diagnostic")

    def test_legacy_reuse_keeps_explicit_nonindependent_scope(self):
        self.row["session_group"] = "old"
        report = check_independence([self.row], self.known, "legacy_regression")
        self.assertEqual(report["overlapping_images"], 1)
        self.assertFalse(report["independent_from_known_baseline"])

    def test_new_sources_pass_only_known_baseline_check(self):
        self.assertTrue(check_independence([self.row], self.known, "sealed_test")["independent_from_known_baseline"])

    def dataset(self, root):
        images, labels = root / "images/unassigned", root / "labels/unassigned"
        images.mkdir(parents=True)
        labels.mkdir(parents=True)
        image = images / "frame.png"
        image.write_bytes(cv2.imencode(".png", np.zeros((48, 64, 3), dtype=np.uint8))[1].tobytes())
        (labels / "frame.txt").write_text("0 .5 .5 .5 .5\n", encoding="utf-8")
        row = {"file": "frame.png", "split": "unassigned", "session_group": "new",
               "ordinal": 0, "group": "D05",
               "source_sha256": sha256(image), "annotations": [truth(0, [16, 12, 48, 36])],
               "status": "accepted", "evaluation_purpose": "development_diagnostic",
               "review": {"visual_checked": True, "edge_checked": True, "contains_hand": False,
                          "annotations_complete": True, "ground_truth_source": "manual", "reviewer": "tester"}}
        (root / "split_manifest.json").write_text(json.dumps([row]), encoding="utf-8")
        return row

    def test_manifest_and_actual_labels_must_agree(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            row = self.dataset(root)
            self.assertEqual(len(reviewed_rows(root, "unassigned", "development_diagnostic", 5)), 1)
            row["annotations"][0]["class_id"] = 3
            (root / "split_manifest.json").write_text(json.dumps([row]), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "labels disagree"):
                reviewed_rows(root, "unassigned", "development_diagnostic", 5)

    def test_empty_annotations_are_not_automatically_background(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            row = self.dataset(root)
            row["annotations"] = []
            (root / "labels/unassigned/frame.txt").write_text("", encoding="utf-8")
            (root / "split_manifest.json").write_text(json.dumps([row]), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "do not prove background"):
                reviewed_rows(root, "unassigned", "development_diagnostic", 5)

    def test_changed_image_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.dataset(root)
            (root / "images/unassigned/frame.png").write_bytes(cv2.imencode(".png", np.full((48, 64, 3), 100, np.uint8))[1].tobytes())
            with self.assertRaisesRegex(ValueError, "hash changed"):
                reviewed_rows(root, "unassigned", "development_diagnostic", 5)

    def test_relabeling_development_as_sealed_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.dataset(root)
            with self.assertRaisesRegex(ValueError, "declaration missing"):
                reviewed_rows(root, "unassigned", "sealed_test", 5)

    def test_export_refuses_unfinished_annotations_before_writing_dataset(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            row = self.dataset(root)
            row["review"]["annotations_complete"] = False
            decisions = root / "decisions.json"
            decisions.write_text(json.dumps([row]), encoding="utf-8")
            args = argparse.Namespace(decisions=decisions, output=root / "new_export", purpose="development_diagnostic")
            with self.assertRaisesRegex(ValueError, "required before export"):
                export_review(args)
            self.assertFalse(args.output.exists())

    def test_manual_export_roundtrip_retains_purpose_and_truth(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            row = self.dataset(root)
            row["source_file"] = str(root / "images/unassigned/frame.png")
            row["scene_id"] = "D05"
            decisions = root / "decisions.json"
            decisions.write_text(json.dumps([row]), encoding="utf-8")
            args = argparse.Namespace(decisions=decisions, output=root / "new_export", purpose="development_diagnostic")
            export_review(args)
            exported = reviewed_rows(args.output, "unassigned", "development_diagnostic", 5)
            self.assertEqual(len(exported), 1)
            self.assertEqual(exported[0]["scene_id"], "D05")
            provenance = json.loads((args.output / "field_provenance.json").read_text(encoding="utf-8"))
            self.assertFalse(provenance["training_performed"])


class ReviewPreparationTests(unittest.TestCase):
    def test_timestamp_sampling_produces_pending_manual_review_without_predictions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            session = root / "new_session"
            session.mkdir()
            (session / "session.json").write_text(json.dumps({"session_id": "new_session"}), encoding="utf-8")
            video = CameraVideo(session, fps=15)
            for index, seconds in enumerate([0, 0.2, 2.3, 2.4, 5.0]):
                video.write(np.full((48, 64, 3), index * 30, np.uint8),
                            received_monotonic_ns=round((100 + seconds) * 1e9), received_utc="2026-10-30T00:00:00Z")
            video.close()
            args = argparse.Namespace(session=session, output=root / "review", interval=2, scene="D05",
                                      purpose="development_diagnostic")
            known = {"sessions": set(), "byte_hashes": set(), "pixel_hashes": set()}
            with patch("field_evaluation.baseline_fingerprints", return_value=known):
                prepare_review(args)
            rows = json.loads((args.output / "review_decisions.json").read_text(encoding="utf-8"))
            self.assertEqual([row["frame_index"] for row in rows], [0, 2, 4])
            self.assertTrue(all(row["status"] == "pending" and not row["review"]["verified_background"] for row in rows))
            self.assertTrue(all("predictions" not in row for row in rows))
            self.assertTrue((args.output / "index.html").exists())


if __name__ == "__main__":
    unittest.main()
