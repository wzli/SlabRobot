"""Zero-dependency strict C99 GCC build & ctypes bridge for libslab in MuJoCo."""

from __future__ import annotations

import ctypes
import subprocess
from pathlib import Path
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
LIBSLAB_DIR = REPO_ROOT / "libslab"
BUILD_DIR = LIBSLAB_DIR / "build"


# C99 ctypes mirror of libslab/include/slab_ai_ctrl.h
class CSlabAiCommand(ctypes.Structure):
    _fields_ = [
        ("cmd_vx", ctypes.c_float), ("cmd_wz", ctypes.c_float),
        ("cmd_pitch", ctypes.c_float), ("cmd_pitch_dot", ctypes.c_float),
        ("cmd_qf", ctypes.c_float), ("cmd_qb", ctypes.c_float),
        ("balance_mode", ctypes.c_float), ("pivot_hint", ctypes.c_int8), ("z2_sym", ctypes.c_bool),
        ("cmd_qdf", ctypes.c_float), ("cmd_qdb", ctypes.c_float),
    ]


class CSlabAiSensors(ctypes.Structure):
    _fields_ = [
        ("quat", ctypes.c_float * 4), ("gyro", ctypes.c_float * 3),
        ("q_f", ctypes.c_float), ("q_b", ctypes.c_float),
        ("qd_f", ctypes.c_float), ("qd_b", ctypes.c_float),
        ("w_fl", ctypes.c_float), ("w_fr", ctypes.c_float),
        ("w_bl", ctypes.c_float), ("w_br", ctypes.c_float),
    ]


class CSlabAiOutput(ctypes.Structure):
    _fields_ = [
        ("leg_pos_target", ctypes.c_float * 2), ("leg_torque", ctypes.c_float * 2),
        ("wheel_torque", ctypes.c_float * 4), ("raw_action", ctypes.c_float * 4),
        ("latent", ctypes.c_float * 8),
    ]


class CSlabOnlineTrim(ctypes.Structure):
    _fields_ = [
        ("pitch_trim", ctypes.c_float), ("wheel_gain", ctypes.c_float),
        ("leg_trim_f", ctypes.c_float), ("leg_trim_b", ctypes.c_float),
        ("vel_lpf", ctypes.c_float), ("effort_lpf", ctypes.c_float),
        ("enable_online_adapt", ctypes.c_bool),
    ]


class CSlabAiController(ctypes.Structure):
    _fields_ = [
        ("proprio_ring", (ctypes.c_float * 16) * 16),
        ("ring_head", ctypes.c_int), ("ring_initialized", ctypes.c_bool), ("tick", ctypes.c_uint32),
        ("prev_action", ctypes.c_float * 4), ("filt_action", ctypes.c_float * 4), ("last_latent", ctypes.c_float * 8),
        ("trim", CSlabOnlineTrim),
        ("half_body_length", ctypes.c_float), ("leg_length", ctypes.c_float),
        ("leg_com_x", ctypes.c_float), ("leg_com_z", ctypes.c_float),
        ("leg_mass", ctypes.c_float), ("wheel_pair_mass", ctypes.c_float), ("total_mass", ctypes.c_float),
        ("wheel_radius", ctypes.c_float), ("min_leg_pos", ctypes.c_float), ("max_leg_pos", ctypes.c_float),
        ("leg_kp", ctypes.c_float), ("leg_kd", ctypes.c_float),
        ("leg_max_torque", ctypes.c_float), ("wheel_max_torque", ctypes.c_float), ("yaw_kp", ctypes.c_float),
    ]


class CSlabAiPlanner(ctypes.Structure):
    _fields_ = [
        ("goal", ctypes.c_int32), ("next_goal", ctypes.c_int32), ("armed_goal", ctypes.c_int32),
        ("state", ctypes.c_int32),
        ("cur_qf", ctypes.c_float), ("cur_qb", ctypes.c_float), ("cur_pitch", ctypes.c_float),
        ("inverted", ctypes.c_bool), ("z2_sym", ctypes.c_bool),
        ("support_front", ctypes.c_bool), ("armed_has_moved", ctypes.c_bool),
        ("t", ctypes.c_int32), ("dur", ctypes.c_int32), ("stage", ctypes.c_int32),
        ("flips_remaining", ctypes.c_int32), ("flip_dir", ctypes.c_int32), ("stall_ticks", ctypes.c_int32),
        ("step_height", ctypes.c_float),
        ("balance_pitch_offset", ctypes.c_float), ("balance_arm_offset", ctypes.c_float),
        ("pos_odom", ctypes.c_float),
        ("start_qf", ctypes.c_float), ("start_qb", ctypes.c_float),
        ("start_pitch", ctypes.c_float), ("start_vx", ctypes.c_float),
        ("phase_label", ctypes.c_char * 32),
    ]


def fill_c_sensors(sensors: CSlabAiSensors, data: Any, handles: Any, quat: np.ndarray | None = None) -> None:
    """Populate CSlabAiSensors from live MuJoCo data (with optional biased IMU quaternion)."""
    q = data.sensordata[handles.s_quat] if quat is None else quat
    g = data.sensordata[handles.s_gyro]
    for i in range(4):
        sensors.quat[i] = float(q[i])
    for i in range(3):
        sensors.gyro[i] = float(g[i])
    sensors.q_f, sensors.q_b = float(data.qpos[handles.j_fl]), float(data.qpos[handles.j_bl])
    sensors.qd_f, sensors.qd_b = float(data.qvel[handles.v_fl]), float(data.qvel[handles.v_bl])
    sensors.w_fl, sensors.w_fr, sensors.w_bl, sensors.w_br = (float(data.qvel[v]) for v in handles.v_wheels)


def _bind_signatures(lib: ctypes.CDLL) -> ctypes.CDLL:
    if hasattr(lib, "slab_planner_step"):
        P = ctypes.POINTER
        lib.slab_planner_reset.argtypes = [P(CSlabAiPlanner), P(CSlabAiController), ctypes.c_int]
        lib.slab_planner_set_goal.argtypes = [P(CSlabAiPlanner), ctypes.c_int, ctypes.c_float, ctypes.c_bool]
        lib.slab_planner_step.argtypes = [
            P(CSlabAiPlanner), P(CSlabAiController), P(CSlabAiSensors),
            ctypes.c_float, ctypes.c_float, ctypes.c_float, P(CSlabAiCommand),
        ]
        lib.slab_planner_step.restype = ctypes.c_bool
        lib.slab_ctrl_tick.argtypes = [
            P(CSlabAiController), P(CSlabAiPlanner), P(CSlabAiSensors),
            ctypes.c_float, ctypes.c_float, ctypes.c_float, P(CSlabAiOutput),
        ]
        lib.slab_ctrl_tick.restype = ctypes.c_bool
    return lib


def build_libslab(include_ai: bool = True) -> Path:
    """Compile libslab into a shared library; enforces strict C99 checks on slab_ai_ctrl.c."""
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    so_path = BUILD_DIR / "libslab.so"
    sources: list[Path] = [LIBSLAB_DIR / "src" / "slab.c"]
    ai_src = LIBSLAB_DIR / "src" / "slab_ai_ctrl.c"
    if include_ai and ai_src.exists():
        ai_obj = BUILD_DIR / "slab_ai_ctrl.o"
        subprocess.run(
            ["gcc", "-std=c99", "-O2", "-fPIC", "-Wall", "-Wextra", "-Wpedantic", "-Wdouble-promotion", "-Wshadow",
             "-I", str(LIBSLAB_DIR / "include"), "-c", str(ai_src), "-o", str(ai_obj)],
            check=True,
        )
        sources.append(ai_obj)
    subprocess.run(
        ["gcc", "-O2", "-shared", "-fPIC", "-Wall", "-Wextra", "-I", str(LIBSLAB_DIR / "include"),
         *(str(s) for s in sources), "-lm", "-o", str(so_path)],
        check=True,
    )
    return so_path


def load_libslab(rebuild: bool = True) -> ctypes.CDLL:
    """Build (if needed), load, and bind ctypes signatures for libslab.so."""
    so_path = BUILD_DIR / "libslab.so"
    if rebuild or not so_path.exists():
        so_path = build_libslab(include_ai=True)
    return _bind_signatures(ctypes.CDLL(str(so_path)))
