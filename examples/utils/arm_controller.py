#!/usr/bin/env python
"""Small arm/gripper controller for a Pegasus multirotor articulation.

This is intentionally separate from the flight controller.  Pegasus uses the
first backend's input_reference() for rotor speeds; this backend only sends
position targets to the arm joints through Isaac Sim's dynamic-control API.
"""

import numpy as np

from pegasus.simulator.logic.backends import Backend


class ArmController(Backend):
    """Move one arm joint through a smooth, bounded test motion."""

    def __init__(
        self,
        joint_name="dof_shoulder",
        start_position=-0.25,
        end_position=-0.75,
        move_duration=6.0,
    ):
        super().__init__(config=None)
        self.joint_name = joint_name
        self.start_position = float(start_position)
        self.end_position = float(end_position)
        self.move_duration = max(float(move_duration), 1e-3)

        self._articulation = None
        self._joint = None
        self._elapsed = 0.0

    def _resolve_joint(self):
        if self._articulation is not None and self._joint is not None:
            return

        dc = self.vehicle.get_dc_interface()
        self._articulation = dc.get_articulation(self.vehicle._stage_prefix)
        self._joint = dc.find_articulation_dof(
            self._articulation,
            self.joint_name,
        )

        if self._joint is None:
            raise RuntimeError(
                f"Could not find arm joint '{self.joint_name}' "
                f"on articulation '{self.vehicle._stage_prefix}'."
            )

        print(
            f"[ArmController] Connected to '{self.joint_name}' "
            f"on {self.vehicle._stage_prefix}"
        )

    @staticmethod
    def _smoothstep(alpha):
        alpha = np.clip(alpha, 0.0, 1.0)
        return alpha * alpha * (3.0 - 2.0 * alpha)

    def start(self):
        self._elapsed = 0.0
        self._articulation = None
        self._joint = None

    def stop(self):
        pass

    def reset(self):
        self._elapsed = 0.0
        self._articulation = None
        self._joint = None

    def update_sensor(self, sensor_type, data):
        pass

    def update_graphical_sensor(self, sensor_type, data):
        pass

    def update_state(self, state):
        pass

    def input_reference(self):
        # This backend does not provide rotor commands.
        return []

    def update(self, dt):
        if self.vehicle is None:
            return

        self._resolve_joint()
        self._elapsed += float(dt)

        # Smoothly move from start -> end -> start.
        cycle = 2.0 * self.move_duration
        phase = self._elapsed % cycle

        if phase <= self.move_duration:
            alpha = phase / self.move_duration
            target = self.start_position + (
                self.end_position - self.start_position
            ) * self._smoothstep(alpha)
        else:
            alpha = (phase - self.move_duration) / self.move_duration
            target = self.end_position + (
                self.start_position - self.end_position
            ) * self._smoothstep(alpha)

        self.vehicle.get_dc_interface().set_dof_position_target(
            self._joint,
            float(target),
        )
