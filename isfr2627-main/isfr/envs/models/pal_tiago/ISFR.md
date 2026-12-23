# Vendored model: MuJoCo Menagerie `pal_tiago`

Source: <https://github.com/google-deepmind/mujoco_menagerie>, directory `pal_tiago`, commit
`c96a32d28fb5da84da38c1da4d749e7a13212855`. Apache-2.0, see `LICENSE`. Copied: `tiago.xml`,
`assets/`, `LICENSE`, `README.md`, `CHANGELOG.md`. `tiago.xml` is unmodified.

`tiago_isfr.xml` is `tiago.xml` with five edits, the first four made by a one-off script while
P1.3a was built:

1. The model is renamed `tiago isfr`.
2. The PAL gripper's palm and finger geoms no longer collide (`contype="0" conaffinity="0"`). The
   Webots robot carries a Robotiq 2F-85 instead.
3. `isfr_robotiq_palm`, a cylinder of radius 0.045 m spanning 0.068 to 0.162 m along `arm_7_link`'s
   z axis, stands in for the Robotiq body in collision checks.
4. `isfr_tcp`, a site 0.230 m along `arm_7_link`'s z axis, is the Robotiq tool centre point. The
   value is 0.0677 m from `arm_7_link` to the Webots end-effector slot (translations 0.055 and
   0.012725 in the R2025a `TiagoFrontArm` PROTO), plus 0.162 m from the slot to the centre of the
   finger pads (0.032 m mount offset in `TiagoRobotiqGripper`, 0.130 m to the pads in
   `Robotiq2f85Gripper`). It is assumed that both arm translations lie along the approach axis.
   P1.3a's Webots transfer run checks it by eye.
5. `head_camera` moves to the Webots Astra's depth sensor (P1.3d, 2026-10-09). With the arm tucked
   and the head tilted to -0.6 rad, a supervisor in Webots put the sensor at (0.287, 0.044, 1.129)
   m in the base's heading frame, looking 0.621 rad below horizontal; the Astra sits 3.5 cm off
   centre in the head's camera slot, its depth sensor 3.7 cm further left, and the Webots base
   pitches 0.021 rad nose down at rest. The camera is placed so that MuJoCo's level base sees from
   the same pose (`DECISIONS.md`, 2026-10-09). Was `pos="0.0908 0.08 0.0" euler="0 -1.57 0"`.

`isfr_scene.xml` adds a floor at z = 0 and a pool of scene geoms that `isfr.envs.mujoco_env`
moves and resizes per episode. The base's free joint puts `base_link` at floor level.

`isfr_nav_scene.xml` (P1.3c) includes `isfr_scene.xml` and adds actuators, so the robot can be
simulated forward in time. The Menagerie model has none. Velocity actuators drive the two wheels,
limited to 10.1523 rad/s and 10 N m, the `maxVelocity` and `maxTorque` of the wheel motors in the
R2025a `TiagoBase` PROTO. Position actuators hold the torso, head and arm where
`isfr.envs.goto_mujoco` puts them, at the tuck. The same module, at runtime, lowers the casters by
0.4 mm, sets their swivel damping to 2 N m s/rad and gives the caster wheels `condim` 3 instead of
the `wheel` class's 6, calibrated against Webots (`DECISIONS.md`, 2026-10-08, and first
2026-09-29); `tiago_isfr.xml` itself is unchanged.
