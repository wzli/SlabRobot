"""Headless MuJoCo video and keyframe filmstrip rendering utilities."""

from __future__ import annotations

from pathlib import Path

import imageio.v3 as iio
import mujoco
import numpy as np


class VideoRecorder:
    """Offscreen camera recorder that smoothly tracks SlabRobot."""

    def __init__(
        self,
        model: mujoco.MjModel,
        width: int = 640,
        height: int = 400,
        fps: int = 30,
        azimuth: float = 110.0,
        elevation: float = -16.0,
        distance: float = 2.1,
        lookat_z: float = 0.32,
    ):
        self.fps = fps
        self.lookat_z = lookat_z
        self.renderer = mujoco.Renderer(model, height, width)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.azimuth, self.cam.elevation, self.cam.distance = azimuth, elevation, distance
        self.body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
        self.frames: list[np.ndarray] = []
        self._smooth_pos: np.ndarray | None = None

    def capture(self, data: mujoco.MjData, track: bool = True) -> np.ndarray:
        if track:
            pos = data.xpos[self.body_id]
            target = np.array([float(pos[0]), float(pos[1]), max(self.lookat_z, float(pos[2]))])
            self._smooth_pos = target if self._smooth_pos is None else (self._smooth_pos + 0.15 * (target - self._smooth_pos))
            self.cam.lookat[:] = self._smooth_pos
        self.renderer.update_scene(data, camera=self.cam)
        frame = self.renderer.render()
        self.frames.append(frame)
        return frame

    def save_mp4(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        iio.imwrite(str(out), self.frames, fps=self.fps)
        return out

    def save_filmstrip(self, path: str | Path, num_frames: int = 8, cols: int = 4) -> Path:
        """Save a grid of evenly spaced keyframes as a PNG image for visual review."""
        if not self.frames:
            raise ValueError("No frames captured")
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        selected = [self.frames[int(i)] for i in np.linspace(0, len(self.frames) - 1, num_frames, dtype=int)]
        rows = (num_frames + cols - 1) // cols
        selected += [np.zeros_like(selected[0])] * (rows * cols - len(selected))
        grid = np.vstack([np.hstack(selected[r * cols : (r + 1) * cols]) for r in range(rows)])
        iio.imwrite(str(out), grid)
        return out

    def close(self) -> None:
        self.renderer.close()

    def __enter__(self) -> VideoRecorder:
        return self

    def __exit__(self, *args) -> None:
        self.close()
