"""Python wrapper around the standalone C99 SlabAiPlanner (single source of truth with ESP32)."""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from slab_ctrl.kinematics import ReferencePose, SlabMode
from slab_sim.c_bridge import CSlabAiCommand, CSlabAiController, CSlabAiPlanner, CSlabAiSensors, load_libslab
from slab_sim.robot_params import REAL_HW_SPEC, RobotSpec, URDF_SPEC


class PlannerGoal(IntEnum):
    COMPACT = 0
    QUAD_LOW = 1
    QUAD_TALL = 2
    BALANCE_FRONT = 3
    BALANCE_BACK = 4
    SOMERSAULT_180_FWD = 5
    SOMERSAULT_360_FWD = 6
    SOMERSAULT_180_BWD = 7
    VAULT_OBSTACLE = 8
    CLIMB_STEP = 9
    SOMERSAULT_CONT = 10


@dataclass
class PlannerOutput:
    cmd: ReferencePose
    pitch_dot_ref: float = 0.0
    pivot_hint: int = 0
    phase_label: str = "idle"
    maneuver_done: bool = True
    z2_sym: bool = False


class SlabPlanner:
    """Thin Python interface directly backed by the compiled C99 `SlabAiPlanner` in libslab."""

    def __init__(self, spec: RobotSpec = URDF_SPEC):
        self.spec = spec
        self._lib = load_libslab(rebuild=False)
        self._ctrl = CSlabAiController()
        if spec.name == REAL_HW_SPEC.name:
            self._lib.slab_ai_init_real_hw(ctypes.byref(self._ctrl))
        else:
            self._lib.slab_ai_init(ctypes.byref(self._ctrl))
        self._c = CSlabAiPlanner()
        self._sens = CSlabAiSensors()
        self._cmd = CSlabAiCommand()
        self.reset()

    def reset(self, initial_mode: SlabMode = SlabMode.QUAD_TALL) -> None:
        self._lib.slab_planner_reset(ctypes.byref(self._c), ctypes.byref(self._ctrl), int(initial_mode))

    def set_goal(self, goal: PlannerGoal, step_height: float = 0.16, blind_trigger: bool = False) -> None:
        self._lib.slab_planner_set_goal(ctypes.byref(self._c), int(goal), float(step_height), bool(blind_trigger))

    def step(
        self, quat: np.ndarray, qf_meas: float, qb_meas: float, v_wheel_meas: float,
        vx_cmd: float = 0.0, wz_cmd: float = 0.0, tof_dist_m: float | None = None,
    ) -> PlannerOutput:
        """Advance the C99 planner by one 100 Hz tick."""
        for i in range(4):
            self._sens.quat[i] = float(quat[i])
        self._sens.q_f, self._sens.q_b = float(qf_meas), float(qb_meas)
        w = float(v_wheel_meas) / self.spec.wheel_radius
        self._sens.w_fl = self._sens.w_fr = self._sens.w_bl = self._sens.w_br = w
        done = bool(self._lib.slab_planner_step(
            ctypes.byref(self._c), ctypes.byref(self._ctrl), ctypes.byref(self._sens),
            float(vx_cmd), float(wz_cmd), -1.0 if tof_dist_m is None else float(tof_dist_m),
            ctypes.byref(self._cmd),
        ))
        ref = ReferencePose(
            pitch=float(self._cmd.cmd_pitch), q_f=float(self._cmd.cmd_qf), q_b=float(self._cmd.cmd_qb),
            vx=float(self._cmd.cmd_vx), wz=float(self._cmd.cmd_wz), balance_mode=float(self._cmd.balance_mode),
        )
        return PlannerOutput(
            cmd=ref, pitch_dot_ref=float(self._cmd.cmd_pitch_dot), pivot_hint=int(self._cmd.pivot_hint),
            phase_label=self.phase_label, maneuver_done=done, z2_sym=bool(self._cmd.z2_sym),
        )

    @property
    def cur_qf(self) -> float: return float(self._c.cur_qf)
    @property
    def cur_qb(self) -> float: return float(self._c.cur_qb)
    @property
    def cur_pitch(self) -> float: return float(self._c.cur_pitch)
    @property
    def inverted(self) -> bool: return bool(self._c.inverted)
    @property
    def phase_label(self) -> str: return self._c.phase_label.decode("ascii")
    @property
    def _support(self) -> str: return "front" if self._c.support_front else "back"
    @property
    def _armed_blind_action(self) -> PlannerGoal | None:
        return PlannerGoal(self._c.armed_goal) if self._c.armed_goal >= 0 else None
    @property
    def balance_arm_offset(self) -> float: return float(self._c.balance_arm_offset)
    @balance_arm_offset.setter
    def balance_arm_offset(self, val: float) -> None: self._c.balance_arm_offset = float(val)
    @property
    def balance_pitch_offset(self) -> float: return float(self._c.balance_pitch_offset)
    @balance_pitch_offset.setter
    def balance_pitch_offset(self, val: float) -> None: self._c.balance_pitch_offset = float(val)
