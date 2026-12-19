# Depth only field wall recognizer

`field_wall_depth_only.py` is the replacement recognition path wired into
`web_console.py`. The RGB line detector in `field_boundary_rgbd.py` is no longer
used by the console. RGB is used only to draw accepted 3D results.

## Acceptance rule

1. Consume one Aurora RGB and raw `uint16` depth pair from the existing
   `TaskDepthCamera` handle. Discard pairs whose device frame index or timestamp
   differs. Transform raw depth with the current depth intrinsics and
   Depth-to-RGB extrinsics.
2. Fit the ground plane from the lower depth image. Reject the frame if plane
   support or residual is insufficient, or the inferred camera pitch is beyond
   30 degrees. Camera height is measured from that plane; it is not hard-coded.
3. In the 3D point cloud, fit upright face planes in the 2–30 mm band. A face
   must span at least 200 mm along the wall, show vertical depth support near
   the nominal 15 mm wall height, and retain support in at least four separated
   length bins. Ground-only seams do not qualify as upright faces.
4. Publish and draw walls only when two accepted planes meet at one unique
   ground-plane corner, with near-perpendicular normals and no more than 450 mm
   of extrapolation. Ambiguous or incomplete observations produce no wall edge.

All thresholds are initial gates, not measured performance claims. The 15 mm
nominal wall height and ±15 mm tolerance do not establish that a detected face
is the field perimeter by themselves. The corner condition rejects isolated
floor seams, but a raised object that forms the same 3D shape can still imitate
a corner. Live viewing is required to measure false detections and misses.

## Runtime requirements

The console must receive both `--rgbd-bridge` and `--rgbd-calibration`; the
calibration must match the currently active stream mode and provide depth/RGB
intrinsics plus Depth-to-RGB extrinsics. The reader accepts both the project
template fields (`depth`, `rotation`, `translation_m`) and the paired-capture
metadata fields (`depth_ir`, `rotation_row_major`, `translation_mm`). With an RGB-only bridge, the screen
reports `RGB only; walls unverified` and draws no wall lines. No secondary
camera handle is opened by this recognition path.

The current running board console was not restarted as part of the code change.
The new detector has therefore not yet been evaluated on the live camera. The
first live review must use the existing console process after its controlled
replacement, keep the chassis stopped, and check the raw scene for both accepted
wall segments and rejected ground seams.
