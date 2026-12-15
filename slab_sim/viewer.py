"""Interactive MuJoCo 3D viewer for SlabRobot powered 100% by the compiled C99 ESP32 controller."""

from __future__ import annotations

import argparse
import ctypes
import time

import mujoco
import mujoco.viewer

from slab_ctrl.kinematics import SlabMode, planar_kinematics, preset_pose
from slab_ctrl.planner import PlannerGoal
from slab_sim.c_bridge import (
    CSlabAiController,
    CSlabAiOutput,
    CSlabAiPlanner,
    CSlabAiSensors,
    fill_c_sensors,
    load_libslab,
)
from slab_sim.model import SimHandles, TerrainConfig, load_model, read_forward_tof
from slab_sim.robot_params import REAL_HW_SPEC, URDF_SPEC

HELP_TEXT = """
=== SlabRobot Interactive MuJoCo Viewer (100% C99 ESP32 Controller + Planner) ===
  [1] Compact slab   [2] 4W Low   [3] 4W Tall   [4] 2W Balance Front   [5] 2W Balance Back
  [F] 180° Fwd Flip  [G] 360° Fwd Flip  [H] Continuous 720° Flips  [B] 180° Bwd Flip
  [O] Arm ToF Obstacle Vault       [C] Arm ToF Step Climb
  [W/S] Fwd/Rev   [A/D] Turn   [Space] Stop   [Q/E] Arm offset   [P] 60N Push   [R] Reset
"""


def _reset_pose(m: mujoco.MjModel, d: mujoco.MjData, h: SimHandles, spec) -> None:
    mujoco.mj_resetData(m, d)
    p0 = preset_pose(SlabMode.QUAD_TALL, spec)
    kin0 = planar_kinematics(p0.pitch, p0.q_f, p0.q_b, spec)
    d.qpos[0:3] = [0.0, 0.0, spec.wheel_radius - min(kin0["front_axle"][1], kin0["back_axle"][1]) + 0.002]
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qpos[h.j_fl], d.qpos[h.j_bl] = p0.q_f, p0.q_b
    mujoco.mj_forward(m, d)


def run_viewer(terrain_kind: str = "demo_course", step_height: float = 0.18, use_real_hw_spec: bool = False) -> None:
    spec = REAL_HW_SPEC if use_real_hw_spec else URDF_SPEC
    m, d = load_model(spec, TerrainConfig(kind=terrain_kind, step_height=step_height, start_x=2.20), use_torque_actuators=True)
    h = SimHandles.from_model(m)
    _reset_pose(m, d, h, spec)

    lib = load_libslab(rebuild=False)
    c_ctrl, c_plan, c_sens, c_out = CSlabAiController(), CSlabAiPlanner(), CSlabAiSensors(), CSlabAiOutput()
    (lib.slab_ai_init_real_hw if use_real_hw_spec else lib.slab_ai_init)(ctypes.byref(c_ctrl))
    lib.slab_planner_reset(ctypes.byref(c_plan), ctypes.byref(c_ctrl), int(SlabMode.QUAD_TALL))

    st = {"vx": 0.0, "wz": 0.0, "push": 0, "reset": False}
    goal_keys = {
        "1": PlannerGoal.COMPACT, "2": PlannerGoal.QUAD_LOW, "3": PlannerGoal.QUAD_TALL,
        "4": PlannerGoal.BALANCE_FRONT, "5": PlannerGoal.BALANCE_BACK,
        "F": PlannerGoal.SOMERSAULT_180_FWD, "G": PlannerGoal.SOMERSAULT_360_FWD,
        "H": PlannerGoal.SOMERSAULT_CONT, "B": PlannerGoal.SOMERSAULT_180_BWD,
    }

    def on_key(keycode: int) -> None:
        ch = chr(keycode).upper() if 32 <= keycode < 127 else ""
        if ch in goal_keys:
            lib.slab_planner_set_goal(ctypes.byref(c_plan), int(goal_keys[ch]), step_height, False)
        elif ch in ("O", "C"):
            st["vx"] = 0.65
            g = PlannerGoal.VAULT_OBSTACLE if ch == "O" else PlannerGoal.CLIMB_STEP
            lib.slab_planner_set_goal(ctypes.byref(c_plan), int(g), step_height, True)
        elif ch == "W": st["vx"] = min(1.4, st["vx"] + 0.35)
        elif ch == "S": st["vx"] = max(-1.4, st["vx"] - 0.35)
        elif ch == "A": st["wz"] = min(1.2, st["wz"] + 0.35)
        elif ch == "D": st["wz"] = max(-1.2, st["wz"] - 0.35)
        elif ch == "Q": c_plan.balance_arm_offset = max(-1.2, c_plan.balance_arm_offset - 0.15)
        elif ch == "E": c_plan.balance_arm_offset = min(1.2, c_plan.balance_arm_offset + 0.15)
        elif keycode == 32: st["vx"] = st["wz"] = 0.0
        elif ch == "P": st["push"] = 10
        elif ch == "R": st["reset"] = True

    print(HELP_TEXT)
    with mujoco.viewer.launch_passive(m, d, key_callback=on_key) as viewer:
        viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 115, -18, 2.2
        while viewer.is_running():
            t0 = time.perf_counter()
            if st["reset"]:
                st["reset"] = False
                st["vx"] = st["wz"] = 0.0
                _reset_pose(m, d, h, spec)
                lib.slab_ai_reset(ctypes.byref(c_ctrl), True)
                lib.slab_planner_reset(ctypes.byref(c_plan), ctypes.byref(c_ctrl), int(SlabMode.QUAD_TALL))

            fill_c_sensors(c_sens, d, h)
            tof_d = read_forward_tof(m, d, h, d.sensordata[h.s_quat], spec.wheel_radius)
            lib.slab_ctrl_tick(ctypes.byref(c_ctrl), ctypes.byref(c_plan), ctypes.byref(c_sens), st["vx"], st["wz"], tof_d, ctypes.byref(c_out))
            ctrl_vec = [c_out.leg_torque[0], c_out.leg_torque[1], *c_out.wheel_torque]
            push_f = 60.0 if st["push"] > 0 else 0.0
            st["push"] = max(0, st["push"] - 1)
            for _ in range(2):
                d.ctrl[:] = ctrl_vec
                d.xfrc_applied[h.body_id, :3] = [push_f, 0.0, 0.0]
                mujoco.mj_step(m, d)

            viewer.cam.lookat[:] = [float(d.xpos[h.body_id, 0]), float(d.xpos[h.body_id, 1]), max(0.35, float(d.xpos[h.body_id, 2]))]
            viewer.sync()
            if (rem := spec.control_dt - (time.perf_counter() - t0)) > 0:
                time.sleep(rem)


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive MuJoCo viewer for SlabRobot (100% C99)")
    parser.add_argument("--terrain", type=str, default="demo_course",
                        choices=["flat", "step", "obstacle", "stairs", "slope", "rough", "demo_course"])
    parser.add_argument("--step-height", type=float, default=0.18)
    parser.add_argument("--real-hw", action="store_true", help="Use real hardware geometry from main.c")
    args = parser.parse_args()
    run_viewer(args.terrain, args.step_height, args.real_hw)


if __name__ == "__main__":
    main()
