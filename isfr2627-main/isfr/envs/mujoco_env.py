"""Base placement in MuJoCo, used kinematically (P1.3a).

Nothing is simulated forward in time: the base is teleported, the lidar is
ray cast, and contacts are read after mj_kinematics + mj_collision. A pool
of scene geoms in isfr_scene.xml is moved and resized per episode, which is
why load_model() disables midphase."""

from __future__ import annotations

import math

import mujoco
import numpy as np

from isfr.envs.base import (
    CLEARANCE_CAP,
    LIDAR_OFFSET,
    SCAN_FOV,
    Pose,
    SceneInfo,
    TableBox,
    Verdict,
    standoff,
    wrap,
)
from isfr.envs.ik import TUCK, ArmIK, IKResult, load_model
from isfr.envs.scenes import (
    CAN_HALF_HEIGHT,
    CAN_RADIUS,
    Box,
    Layout,
    sample_layout,
    table_boxes,
)

LIDAR_BEAMS = 667
LIDAR_RANGE = (0.2, 5.6)
SCENE_GROUP_MASK = np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8)
PARK = (100.0, 100.0, -10.0)


class KinematicScene:
    def __init__(self, model: mujoco.MjModel | None = None) -> None:
        self.m = model if model is not None else load_model()
        self.d = mujoco.MjData(self.m)
        self.ik = ArmIK(self.m)
        self.base_qadr = self.m.joint("reference").qposadr[0]
        gid = lambda name: self.m.geom(name).id
        self.table_ids = [gid("table_top"), *(gid(f"table_leg_{i}") for i in range(4))]
        self.wall_ids = [gid("wall_0"), gid("wall_1")]
        self.clutter_ids = [gid(f"clutter_{i}") for i in range(3)]
        self.can_id = gid("can")
        self.scene_ids = {
            *self.table_ids,
            *self.wall_ids,
            *self.clutter_ids,
            self.can_id,
        }
        root = self.m.body("base_link").id
        self.robot_geoms = {
            g
            for g in range(self.m.ngeom)
            if self.m.body_rootid[self.m.geom_bodyid[g]] == root
        }
        arm_root = self.m.body("arm_1_link").id
        arm_bodies = {b for b in range(self.m.nbody) if self._descends(b, arm_root)}
        self.arm_geoms = {
            g for g in self.robot_geoms if self.m.geom_bodyid[g] in arm_bodies
        }
        self.robot_colliders = [
            g
            for g in sorted(self.robot_geoms)
            if self.m.geom_contype[g] or self.m.geom_conaffinity[g]
        ]
        self._set_arm(TUCK)
        self.set_layout(Layout(table=None))
        self.set_base(Pose(0.0, 0.0, 0.0))

    def _descends(self, body: int, ancestor: int) -> bool:
        while body != 0:
            if body == ancestor:
                return True
            body = self.m.body_parentid[body]
        return False

    def _place(self, g: int, box: Box) -> None:
        self.m.geom_pos[g] = (box.x, box.y, box.z)
        self.m.geom_quat[g] = (math.cos(box.yaw / 2), 0.0, 0.0, math.sin(box.yaw / 2))
        # The pool geoms compile with an identity quaternion, so MuJoCo marks
        # them as sharing the world's rotation and ignores geom_quat.
        self.m.geom_sameframe[g] = 0
        self.m.geom_size[g] = (box.hx, box.hy, box.hz)
        self.m.geom_aabb[g] = (0.0, 0.0, 0.0, box.hx, box.hy, box.hz)
        self.m.geom_rbound[g] = math.sqrt(box.hx**2 + box.hy**2 + box.hz**2)

    def _park(self, g: int) -> None:
        self.m.geom_pos[g] = PARK

    def set_layout(self, layout: Layout) -> None:
        boxes = table_boxes(layout.table) if layout.table is not None else []
        for g, box in zip(self.table_ids, boxes):
            self._place(g, box)
        for g in self.table_ids[len(boxes) :]:
            self._park(g)
        for ids, items in (
            (self.wall_ids, layout.walls),
            (self.clutter_ids, layout.clutter),
        ):
            if len(items) > len(ids):
                raise ValueError(
                    f"layout has {len(items)} boxes, the pool holds {len(ids)}"
                )
            for g, box in zip(ids, items):
                self._place(g, box)
            for g in ids[len(items) :]:
                self._park(g)
        if layout.obj is None:
            self._park(self.can_id)
        else:
            self.m.geom_pos[self.can_id] = layout.obj
            self.m.geom_quat[self.can_id] = (1.0, 0.0, 0.0, 0.0)
            self.m.geom_size[self.can_id] = (CAN_RADIUS, CAN_HALF_HEIGHT, 0.0)
            self.m.geom_aabb[self.can_id] = (
                0.0,
                0.0,
                0.0,
                CAN_RADIUS,
                CAN_RADIUS,
                CAN_HALF_HEIGHT,
            )
            self.m.geom_rbound[self.can_id] = math.hypot(CAN_RADIUS, CAN_HALF_HEIGHT)
        mujoco.mj_kinematics(self.m, self.d)

    def set_base(self, pose: Pose) -> None:
        a = self.base_qadr
        self.d.qpos[a : a + 7] = (
            pose.x,
            pose.y,
            0.0,
            math.cos(pose.yaw / 2),
            0.0,
            0.0,
            math.sin(pose.yaw / 2),
        )
        mujoco.mj_kinematics(self.m, self.d)

    def base_pose(self) -> Pose:
        a = self.base_qadr
        w, _, _, z = self.d.qpos[a + 3 : a + 7]
        return Pose(
            float(self.d.qpos[a]), float(self.d.qpos[a + 1]), 2.0 * math.atan2(z, w)
        )

    def _set_arm(self, q: dict[str, float]) -> None:
        for name, value in q.items():
            self.d.qpos[self.m.joint(name).qposadr[0]] = value

    def _contacts(self) -> list[tuple[int, int]]:
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        return [(c.geom1, c.geom2) for c in self.d.contact[: self.d.ncon]]

    def base_collides(self) -> bool:
        """The robot, arm tucked, overlaps the table, a wall, clutter or the can."""
        self._set_arm(TUCK)
        for g1, g2 in self._contacts():
            if (g1 in self.scene_ids and g2 in self.robot_geoms) or (
                g2 in self.scene_ids and g1 in self.robot_geoms
            ):
                return True
        return False

    def clearance(self, cap: float = CLEARANCE_CAP) -> float:
        """The nearest distance from the robot, arm tucked, to the table, a
        wall, clutter or the can, or `cap` if nothing is nearer."""
        self._set_arm(TUCK)
        mujoco.mj_kinematics(self.m, self.d)
        best = cap
        for g in self.scene_ids:
            if np.array_equal(self.m.geom_pos[g], PARK):
                continue
            for r in self.robot_colliders:
                best = min(
                    best, mujoco.mj_geomDistance(self.m, self.d, r, g, best, None)
                )
        return max(best, 0.0)

    def arm_collides(self) -> bool:
        """The arm, as currently set, touches an obstacle or the rest of the
        robot. The can is not an obstacle: the gripper surrounds it by design."""
        obstacles = (self.scene_ids - {self.can_id}) | (
            self.robot_geoms - self.arm_geoms
        )
        for g1, g2 in self._contacts():
            if g1 in self.arm_geoms and g2 in obstacles:
                return True
            if g2 in self.arm_geoms and g1 in obstacles:
                return True
        return False

    def reach(self, obj) -> IKResult:
        """IK for a side grasp of the can at `obj` (world frame): the tool at
        the can's centre, approach axis horizontal, pointing from the base."""
        base = self.base_pose()
        approach = np.array([obj[0] - base.x, obj[1] - base.y, 0.0])
        return self.ik.solve(
            self.d, np.asarray(obj, dtype=float), approach, collides=self.arm_collides
        )

    def scan(self) -> dict:
        """A Hokuyo scan in isfr.robot.Robot.scan()'s format: ranges[i] at
        angle_min + i * angle_increment, counter-clockwise from ahead,
        inf where nothing is within range. Only scene geoms are seen."""
        base = self.base_pose()
        origin = base.apply(LIDAR_OFFSET)
        increment = SCAN_FOV / (LIDAR_BEAMS - 1)
        angles = base.yaw - SCAN_FOV / 2 + increment * np.arange(LIDAR_BEAMS)
        vec = np.stack(
            [np.cos(angles), np.sin(angles), np.zeros(LIDAR_BEAMS)], axis=1
        ).ravel()
        geomid = np.full(LIDAR_BEAMS, -1, dtype=np.int32)
        dist = np.full(LIDAR_BEAMS, -1.0)
        mujoco.mj_multiRay(
            self.m,
            self.d,
            origin,
            vec,
            SCENE_GROUP_MASK,
            1,
            -1,
            geomid,
            dist,
            None,
            LIDAR_BEAMS,
            LIDAR_RANGE[1],
        )
        ranges = np.where(
            (dist < LIDAR_RANGE[0]) | (dist > LIDAR_RANGE[1]), math.inf, dist
        )
        return {
            "ranges": ranges.tolist(),
            "angle_min": -SCAN_FOV / 2,
            "angle_max": SCAN_FOV / 2,
            "angle_increment": increment,
            "range_min": LIDAR_RANGE[0],
            "range_max": LIDAR_RANGE[1],
        }


class MujocoBackend:
    """Random scenes, teleported base, IK verdict. Implements
    isfr.envs.base.Backend for training."""

    def __init__(self, seed: int | None = None) -> None:
        self.scene = KinematicScene()
        self.seed(seed)
        self.layout: Layout | None = None
        self.start = Pose(0.0, 0.0, 0.0)

    def seed(self, seed: int | None) -> None:
        self.rng = np.random.default_rng(seed)
        self.scene.ik.rng = np.random.default_rng(seed)

    def _start_ok(self, layout: Layout, start: Pose) -> bool:
        self.scene.set_layout(layout)
        self.scene.set_base(start)
        return not self.scene.base_collides()

    def new_scene(self) -> SceneInfo:
        self.layout, self.start = sample_layout(self.rng, self._start_ok)
        self.scene.set_layout(self.layout)
        self.scene.set_base(self.start)
        to_start = self.start.inverse()
        t = self.layout.table
        centre = to_start.apply([t.x, t.y])
        table = TableBox(
            float(centre[0]),
            float(centre[1]),
            wrap(t.yaw - self.start.yaw),
            t.length,
            t.width,
            t.height,
        )
        return SceneInfo(to_start.apply(self.layout.obj), table)

    def scan(self) -> dict:
        self.scene.set_base(self.start)
        return self.scene.scan()

    def execute(self, pose: Pose) -> Verdict:
        self.scene.set_base(self.start.compose(pose))
        d = standoff(pose, self.start.inverse().apply(self.layout.obj))
        if self.scene.base_collides():
            return Verdict(False, True, math.inf, pose, standoff=d, clearance=0.0)
        clearance = self.scene.clearance()
        result = self.scene.reach(self.layout.obj)
        return Verdict(
            result.q is not None,
            False,
            result.residual,
            pose,
            result.q,
            standoff=d,
            clearance=clearance,
        )

    def check(self, pose: Pose) -> Verdict:
        """The base is teleported, so checking a pose is executing it."""
        return self.execute(pose)
