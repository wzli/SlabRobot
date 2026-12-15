"""Modern MuJoCo simulation and modeling infrastructure for SlabRobot."""

from slab_sim.robot_params import RobotSpec, URDF_SPEC, REAL_HW_SPEC
from slab_sim.model import build_scene_xml, load_model, DomainRandomizer, TerrainConfig

__all__ = [
    "RobotSpec",
    "URDF_SPEC",
    "REAL_HW_SPEC",
    "build_scene_xml",
    "load_model",
    "DomainRandomizer",
    "TerrainConfig",
]
