import math
import unittest

import numpy as np

from field_rgbd_pose import Calibration, PoseUnavailable, estimate_pose


class FieldPoseTests(unittest.TestCase):
    def setUp(self):
        self.cal = Calibration.from_dict(dict(width=640,height=400,fx=414,fy=414,cx=320,cy=200))
        self.location = np.array([2.40, .60, .30])
        theta = math.radians(23)
        yaw = math.radians(-45)
        yaw_rotation = np.array([[math.cos(yaw), -math.sin(yaw),0],
                                 [math.sin(yaw), math.cos(yaw),0],[0,0,1]])
        pitch_rotation = np.array([[0,-math.sin(theta),math.cos(theta)],
                                   [-1,0,0],[0,-math.cos(theta),-math.sin(theta)]])
        self.field_from_rgb = yaw_rotation @ pitch_rotation
        self.rgb_from_depth = np.array([[.999390827,-.034899497,0],
                                        [.034899497,.999390827,0],[0,0,1]])
        self.depth_offset = np.array([.031,.004,.002])
        field_from_depth = self.field_from_rgb @ self.rgb_from_depth
        depth_origin = self.location + self.field_from_rgb @ self.depth_offset
        y, x = np.indices((400,640))
        rays = np.stack(((x-320)/414,(y-200)/414,np.ones(x.shape)),axis=-1)
        dz = rays @ field_from_depth[2]
        scale = np.divide(-depth_origin[2],dz,out=np.zeros_like(dz),where=dz < -1e-8)
        rng=np.random.default_rng(991)
        scale += rng.normal(0,.002,scale.shape)
        self.depth = np.where((scale>.15)&(scale<3),np.rint(scale*1000),0).astype(np.uint16)
        self.depth[250:380,340:460]=420
        self.edges = [
            self.edge("x_max", "top", [[3,.02,.06],[3,.29,.06]]),
            self.edge("y_min", "bottom", [[2.71,0,0],[2.98,0,0]]),
        ]

    def edge(self, side, level, field_points):
        points = (np.asarray(field_points)-self.location) @ self.field_from_rgb
        assert np.all(points[:,2]>0)
        projected = points @ self.cal.matrix.T
        return dict(side=side,level=level,pixels=(projected[:,:2]/projected[:,2:3]).tolist())

    def solve(self, **kwargs):
        inputs = dict(depth_mm=self.depth,depth_cal=self.cal,rgb_cal=self.cal,edges=self.edges,
                      depth_to_rgb_rotation=self.rgb_from_depth,depth_to_rgb_translation_m=self.depth_offset)
        return estimate_pose(**(inputs|kwargs))

    def test_pose_from_raw_depth_and_perpendicular_mixed_height_rgb_edges(self):
        result = self.solve(fence_height_m=.060)
        np.testing.assert_allclose(result['camera_xyz_m'], self.location, atol=.006)
        np.testing.assert_allclose(result['rotation_field_from_rgb'], self.field_from_rgb, atol=.009)
        self.assertAlmostEqual(result['yaw_deg_ccw_from_field_x'], -45, delta=.35)
        self.assertAlmostEqual(result['floor']['measured_rgb_height_m'], .300, delta=.004)

    def test_bad_geometry_and_invalid_depth_never_return_position(self):
        equal_axis = [self.edges[0], {**self.edges[1],"side":"x_min"}]
        with self.assertRaisesRegex(PoseUnavailable,"each field axis"):
            self.solve(edges=equal_axis)
        with self.assertRaisesRegex(PoseUnavailable,"too few valid"):
            self.solve(depth_mm=np.zeros_like(self.depth))
        with self.assertRaisesRegex(PoseUnavailable,"consistent with camera height"):
            self.solve(camera_height_m=.55)
        with self.assertRaisesRegex(ValueError,"explicit"):
            self.solve(depth_to_rgb_rotation=None)


if __name__ == "__main__":
    unittest.main()
