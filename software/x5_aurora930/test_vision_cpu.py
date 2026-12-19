import unittest
import numpy as np

from vision_cpu import preprocess, postprocess
from run_vision_cpu import compare


class PortableCpuTests(unittest.TestCase):
    def test_letterbox_rgb_padding_and_range(self):
        image = np.zeros((240, 320, 3), np.uint8)
        image[:] = [10, 20, 30]
        tensor = preprocess(image)
        self.assertEqual(tensor.shape, (1, 3, 320, 320))
        np.testing.assert_allclose(tensor[0, :, 0, 0], np.full(3, 114/255), atol=1e-7)
        np.testing.assert_allclose(tensor[0, :, 40, 0], np.array([30, 20, 10])/255, atol=1e-7)

    def test_class_aware_nms_and_image_coordinate_restoration(self):
        raw = np.zeros((1, 9, 2100), np.float32)
        raw[0, :4, :3] = np.array([[160, 160, 40, 40]]*3).T
        raw[0, 4, 0], raw[0, 4, 1], raw[0, 7, 2] = .9, .8, .7
        output = postprocess(raw, (240, 320, 3))
        self.assertEqual(output[:, 5].tolist(), [0, 3])
        np.testing.assert_allclose(output[:, :4], [[140, 100, 180, 140]]*2)

    def test_empty_detection_is_not_an_error(self):
        self.assertEqual(postprocess(np.zeros((1, 9, 2100), np.float32), (240, 320, 3)).shape, (0, 6))

    def test_invalid_input_and_nan_output_fail(self):
        with self.assertRaises(ValueError):
            preprocess(np.zeros((240, 320), np.uint8))
        with self.assertRaises(ValueError):
            postprocess(np.full((1, 9, 2100), np.nan), (240, 320, 3))

    def test_regression_comparison_does_not_reuse_detection(self):
        reference = [[0, 0, 10, 10, .9, 0], [0, 0, 10, 10, .9, 0]]
        actual = [reference[0], [20, 20, 30, 30, .9, 0]]
        self.assertFalse(compare(reference, actual)['passed'])
        self.assertTrue(compare([], [])['passed'])


if __name__ == '__main__':
    unittest.main()
