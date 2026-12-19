"""Contract tests for the raw YOLO26 boundary and parity acceptance logic."""

import unittest

import numpy as np

from model_preparation import compare_detections, decode_bpu


class ExportContractTests(unittest.TestCase):
    def maps(self):
        values = []
        for size in (4, 2, 1):
            values.extend((np.zeros((1, size, size, 5), dtype=np.float32),
                           np.ones((1, size, size, 4), dtype=np.float32)))
        return values

    def test_anchor_order_direct_ltrb_and_sigmoid(self):
        raw = decode_bpu(self.maps(), 5, 32)
        self.assertEqual(raw.shape, (1, 9, 21))
        np.testing.assert_allclose(raw[0, :4, 0], [4, 4, 16, 16])
        np.testing.assert_allclose(raw[0, :4, 1], [12, 4, 16, 16])
        np.testing.assert_allclose(raw[0, :4, 16], [8, 8, 32, 32])
        np.testing.assert_allclose(raw[0, :4, 20], [16, 16, 64, 64])
        np.testing.assert_allclose(raw[0, 4:, :], 0.5)

    def test_rejects_wrong_target_layout(self):
        maps = self.maps()
        maps[0] = maps[0].transpose(0, 3, 1, 2)
        with self.assertRaises(ValueError):
            decode_bpu(maps, 5, 32)

    def test_rejects_incomplete_outputs(self):
        with self.assertRaises(ValueError):
            decode_bpu(self.maps()[:-1], 5, 32)

    def test_comparison_accepts_reordered_detections(self):
        values = np.array([[1, 2, 3, 4, 0.9, 0], [5, 6, 7, 8, 0.8, 3]], dtype=np.float32)
        self.assertTrue(compare_detections(values, values[::-1])["passed"])

    def test_missing_extra_wrong_class_and_score_are_failures(self):
        values = np.array([[1, 2, 3, 4, 0.9, 0], [5, 6, 7, 8, 0.8, 3]], dtype=np.float32)
        self.assertFalse(compare_detections(values, values[:1])["passed"])
        self.assertFalse(compare_detections(values[:1], values)["passed"])
        wrong = values.copy()
        wrong[1, 5] = 0
        self.assertFalse(compare_detections(values, wrong)["passed"])
        wrong = values.copy()
        wrong[0, 4] -= 0.01
        self.assertFalse(compare_detections(values, wrong)["passed"])

    def test_comparison_does_not_reuse_one_candidate_twice(self):
        reference = np.array([[1, 2, 3, 4, 0.9, 0], [1, 2, 3, 4, 0.9, 0]], dtype=np.float32)
        candidate = reference.copy()
        candidate[1, :4] += 10
        self.assertFalse(compare_detections(reference, candidate)["passed"])


if __name__ == "__main__":
    unittest.main()
