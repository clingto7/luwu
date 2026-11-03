Status: needs-info
Category: enhancement

# Calibrate LiDAR heading and self-occlusion

## Goal

Measure the LiDAR's zero-angle offset relative to the robot dog's forward axis
and identify scan sectors blocked by the dog body or its mounting hardware.

## Procedure

1. Keep the robot stationary and place a static target at a measured distance
   directly in front of the dog's forward axis.
2. Read a scan and record the target's measured angle and range.
3. Repeat at one or more known headings around the robot to distinguish a
   mounting yaw offset from angle-direction/sign mistakes.
4. Compare the full-circle scan with the physical robot silhouette to mark
   blocked or near-field self-return sectors.
5. Record the resulting LiDAR-to-body yaw offset, usable angular sectors, and
   any range exclusions for later navigation code.

## Acceptance criteria

- The forward-axis angle offset is recorded in degrees with the target setup
  and measured range documented.
- Robot-body or mount occlusion sectors are identified and documented.
- The calibration is repeatable from the same stationary setup.

## Field observation — 2026-10-10

With the dog stationary, a left-side bin introduced a persistent return at SDK angles -100 to -80 degrees (median range 0.305 m, versus 0.514 m before and 0.578 m after removal). A bin behind the scanner introduced persistent returns straddling -180/+180 degrees (about 0.62 m). This puts dog forward near SDK 0 degrees, rear near ±180 degrees, and left near -90 degrees. The forward -15 to +15 degree sector remained around 0.085 m across placements; a bin placed ahead did not yield a distinguishable front return. Full measurements and limitations are in `docs/robotdog/README.md`.

Remaining: visually identify the forward obstruction and measure the usable sector boundaries, including any effect from arm posture. The approximate axes are established, but the exact extrinsic yaw and occlusion mask are not yet accepted for navigation.
