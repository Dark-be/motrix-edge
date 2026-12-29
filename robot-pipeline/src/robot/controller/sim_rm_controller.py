# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""RM motion semantics with measured MotrixSim joints and position actuators."""

from __future__ import annotations

import numpy as np

from robot.controller.rm.move_feedback import JointMoveFeedback
from robot.controller.rm_controller import RmController
from robot.kinematics.transforms import pose7_to_transform


class SimRmController(RmController):
    DRIVER = "motrixsim_rm65"
    JOINTS = tuple(f"joint{i}" for i in range(1, 7))
    GRIPPER_JOINT = "4C2_Joint1"
    GRIPPER_OPEN_ANGLE = 0.82
    OBSERVATIONS = (*RmController.OBSERVATIONS, "gripper_geometry")
    FINGERS = ("4C2_Link5", "4C2_Link6")

    def __init__(self, name, config, *, world):
        self.world = world
        super().__init__(name, config)

    def _configure_transport(self, config, *, arm=None, udp=None):
        if set(config) & {"host", "port", "udp_port"}:
            raise ValueError("simulation arm does not accept hardware addresses")

    def connect(self):
        self.stop()
        self._move = JointMoveFeedback()
        initial = self.init_joint if self.init_joint is not None else [0.0] * 6
        for name, value in zip(self.JOINTS, initial):
            self.world.initialize_joint(name, float(value))
        for i in range(1, 7):
            sign = -1 if i in (3, 4) else 1
            self.world.initialize_joint(f"4C2_Joint{i}", sign * self.GRIPPER_OPEN_ANGLE, actuated=i == 1)
        self._gripper_position = 1000

    def disconnect(self):
        self.stop()

    def _joint_snapshot(self):
        return self.world.positions(self.JOINTS)

    def _motion_time(self):
        return self.world.time

    def _motion_feedback(self):
        with self.world.lock:
            return self.world.positions(self.JOINTS), self.world.time

    def _write_joint_target(self, joint):
        self.world.targets(self.JOINTS, joint)

    def _write_gripper_target(self, frame):
        opening = (frame["position"] - 1) / 999
        self.world.targets([self.GRIPPER_JOINT], [opening * self.GRIPPER_OPEN_ANGLE])

    def grip_center(self, joint):
        with self.world.lock:
            geometry = self.read("gripper_geometry")
            flange = self.flange_transform(joint)
            center = (flange @ np.asarray(geometry["T_flange_grip_center"]))[:3, 3]
            return center, geometry["source"], geometry["pad_center_distance_m"]

    def read(self, observation):
        if observation == "gripper_geometry":
            with self.world.lock:
                inverse = np.linalg.inv(pose7_to_transform(self.world.link_pose("Link6")))
                pads = np.array(
                    [
                        (inverse @ pose7_to_transform(self.world.site_pose(f"{name}_pad_center")))[:3, 3]
                        for name in self.FINGERS
                    ]
                )
                center = pads.mean(axis=0)
                transform = np.eye(4)
                transform[:3, 3] = center
                return {
                    "source": "simulation_mesh_pad_centers",
                    "simulation_time_s": self.world.time,
                    "frame": "flange",
                    "length_unit": "m",
                    "pad_centers": dict(zip(self.FINGERS, pads.tolist())),
                    "T_flange_grip_center": transform.tolist(),
                    "pad_center_distance_m": float(np.linalg.norm(pads[0] - pads[1])),
                    "tcp_offset_m": self._tcp_offset.tolist(),
                    "tcp_to_grip_center_m": (center - self._tcp_offset).tolist(),
                }
        if observation == "gripper":
            angle = self.world.positions([self.GRIPPER_JOINT])[0]
            return float(np.clip(angle / self.GRIPPER_OPEN_ANGLE, 0, 1))
        result = super().read(observation)
        if observation == "control":
            result["gripper_source"] = "simulation_joint_state"
        return result

    def stop(self):
        super().stop()
        if self.world.model is not None:
            self.world.targets(self.JOINTS, self.world.positions(self.JOINTS))
            names = [self.GRIPPER_JOINT]
            self.world.targets(names, self.world.positions(names))
            # Holding interrupts the old target; submitting it again must move.
            self._gripper_position = round(self.read("gripper") * 999) + 1
