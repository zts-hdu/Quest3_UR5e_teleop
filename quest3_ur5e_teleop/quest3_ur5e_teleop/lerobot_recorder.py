"""Camera preview and LeRobot-style dataset recording support."""

from __future__ import annotations

from dataclasses import dataclass
import importlib
import json
from pathlib import Path
import shutil
import threading
import time
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .teleop_core import TwistCommand


ImageShape = Tuple[int, int, int]


@dataclass(frozen=True)
class CameraConfig:
    """Runtime settings for the preview camera."""

    device: str = "auto"
    width: int = 640
    height: int = 480
    fps: float = 30.0
    jpeg_quality: int = 82
    retry_interval: float = 1.0


@dataclass(frozen=True)
class RecorderConfig:
    """Runtime settings for the dataset recorder."""

    root: str = "/home/robot/quest_ur5e_ws/lerobot_datasets"
    repo_id: str = "local/quest3_ur5e"
    fps: float = 30.0
    robot_type: str = "ur5e_quest3_webxr"


class CameraProvider:
    """Continuously read a USB/RealSense color stream and expose JPEG frames."""

    def __init__(self, config: CameraConfig, logger: Any) -> None:
        self.config = config
        self._logger = logger
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._jpeg: Optional[bytes] = None
        self._rgb: Optional[np.ndarray] = None
        self._source = ""
        self._last_error = ""

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="quest3-camera-provider", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    @property
    def source(self) -> str:
        with self._lock:
            return self._source

    @property
    def last_error(self) -> str:
        with self._lock:
            return self._last_error

    def latest_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return bytes(self._jpeg) if self._jpeg else None

    def snapshot_rgb(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if self._rgb is None else self._rgb.copy()

    def _run(self) -> None:
        while not self._stop.is_set():
            capture = None
            source = ""
            try:
                capture, source = self._open_capture()
                if capture is None:
                    self._set_error("no camera device opened")
                    self._stop.wait(self.config.retry_interval)
                    continue
                self._set_source(source)
                self._logger.info(f"Camera preview opened: {source}")
                while not self._stop.is_set():
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise RuntimeError("camera frame read failed")
                    self._store_frame(frame)
            except Exception as error:
                self._set_error(str(error))
                if source:
                    self._logger.warning(f"Camera preview lost ({source}): {error}")
                self._stop.wait(self.config.retry_interval)
            finally:
                if capture is not None:
                    capture.release()

    def _open_capture(self) -> Tuple[Any, str]:
        try:
            cv2 = importlib.import_module("cv2")
        except Exception as error:
            raise RuntimeError(f"OpenCV/cv2 is required for camera preview: {error}")

        for device in self._candidate_devices():
            capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not capture.isOpened():
                capture.release()
                continue
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.height)
            capture.set(cv2.CAP_PROP_FPS, self.config.fps)
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            ok, _frame = capture.read()
            if ok:
                return capture, str(device)
            capture.release()
        return None, ""

    def _candidate_devices(self) -> Sequence[Any]:
        if self.config.device and self.config.device != "auto":
            return (self.config.device,)
        preferred = [
            "/dev/video4",
            "/dev/video2",
            "/dev/video6",
            "/dev/video5",
            "/dev/video3",
            "/dev/video7",
            "/dev/video0",
        ]
        return [item for item in preferred if Path(item).exists()] + [4, 2, 6, 0]

    def _store_frame(self, bgr: np.ndarray) -> None:
        cv2 = importlib.import_module("cv2")
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), int(self.config.jpeg_quality)]
        ok, encoded = cv2.imencode(".jpg", bgr, encode_param)
        if not ok:
            raise RuntimeError("jpeg encoding failed")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        with self._lock:
            self._jpeg = encoded.tobytes()
            self._rgb = rgb
            self._last_error = ""

    def _set_source(self, source: str) -> None:
        with self._lock:
            self._source = source
            self._last_error = ""

    def _set_error(self, error: str) -> None:
        with self._lock:
            self._last_error = error


class LeRobotRecorder:
    """Record controller, action, prompt, and camera frames into a dataset."""

    def __init__(
        self,
        recorder_config: RecorderConfig,
        camera_config: CameraConfig,
        logger: Any,
    ) -> None:
        self.config = recorder_config
        self.camera = CameraProvider(camera_config, logger)
        self._logger = logger
        self._lock = threading.RLock()
        self._dataset: Any = None
        self._backend = "not_loaded"
        self._root = str(Path(self.config.root).expanduser())
        self._repo_id = self.config.repo_id
        self._prompt = ""
        self._recording = False
        self._last_sample_time = 0.0
        self._episode_frames = 0
        self._total_frames = 0
        self._saved_episodes = 0
        self._episode_outcome = "unmarked"
        self._last_error = ""
        self.camera.start()

    def stop(self) -> None:
        with self._lock:
            self._recording = False
        self.camera.stop()

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "dataset_loaded": (
                    self._dataset is not None or self._backend == "local_jsonl"
                ),
                "backend": self._backend,
                "root": self._root,
                "repo_id": self._repo_id,
                "dataset_path": str(self._dataset_dir()),
                "prompt": self._prompt,
                "recording": self._recording,
                "episode_frames": self._episode_frames,
                "total_frames": self._total_frames,
                "saved_episodes": self._saved_episodes,
                "episode_outcome": self._episode_outcome,
                "last_error": self._last_error,
                "camera_available": self.camera.latest_jpeg() is not None,
                "camera_source": self.camera.source,
                "camera_error": self.camera.last_error,
            }

    def create_dataset(self, payload: Mapping[str, Any]) -> Dict[str, Any]:
        root = str(payload.get("root") or self._root)
        repo_id = str(payload.get("repo_id") or self._repo_id)
        prompt = str(payload.get("prompt") or self._prompt)
        with self._lock:
            self._root = root
            self._repo_id = repo_id
            self._prompt = prompt
            self._recording = False
            self._episode_frames = 0
            self._episode_outcome = "unmarked"
            self._last_error = ""
            self._dataset = self._try_create_lerobot_dataset()
            if self._dataset is None:
                self._backend = "local_jsonl"
                self._dataset_dir().mkdir(parents=True, exist_ok=True)
                self._write_manifest()
            return self.status()

    def load_dataset(self, payload: Mapping[str, Any]) -> Dict[str, Any]:
        root = str(payload.get("root") or self._root)
        repo_id = str(payload.get("repo_id") or self._repo_id)
        prompt = str(payload.get("prompt") or self._prompt)
        with self._lock:
            self._root = root
            self._repo_id = repo_id
            self._prompt = prompt
            self._recording = False
            self._episode_frames = 0
            self._episode_outcome = "unmarked"
            self._last_error = ""
            self._dataset = self._try_load_lerobot_dataset()
            if self._dataset is None:
                self._backend = "local_jsonl"
                self._dataset_dir().mkdir(parents=True, exist_ok=True)
                self._load_local_counts()
                self._write_manifest()
            return self.status()

    def start_recording(self, payload: Mapping[str, Any]) -> Dict[str, Any]:
        prompt = str(payload.get("prompt") or self._prompt)
        with self._lock:
            if self._dataset is None and self._backend != "local_jsonl":
                self._dataset = self._try_create_lerobot_dataset()
                if self._dataset is None:
                    self._backend = "local_jsonl"
                    self._dataset_dir().mkdir(parents=True, exist_ok=True)
                    self._write_manifest()
            self._prompt = prompt
            self._recording = True
            self._episode_frames = 0
            self._episode_outcome = "unmarked"
            self._last_sample_time = 0.0
            self._last_error = ""
            return self.status()

    def stop_recording(self) -> Dict[str, Any]:
        with self._lock:
            self._recording = False
            self._clear_lerobot_episode_buffer()
            self._episode_frames = 0
            return self.status()

    def discard_episode(self) -> Dict[str, Any]:
        with self._lock:
            self._recording = False
            self._clear_lerobot_episode_buffer()
            self._episode_frames = 0
            self._episode_outcome = "discarded"
            self._last_error = ""
            return self.status()

    def save_episode(self) -> Dict[str, Any]:
        with self._lock:
            if self._episode_frames <= 0:
                self._last_error = "no frames in current episode"
                return self.status()
            self._recording = False
            if self._dataset is not None:
                self._call_dataset_method("save_episode")
            self._write_episode_metadata()
            self._saved_episodes += 1
            self._episode_frames = 0
            self._episode_outcome = "unmarked"
            self._write_manifest()
            return self.status()

    def mark_episode(self, outcome: str) -> Dict[str, Any]:
        with self._lock:
            if outcome not in ("success", "fail"):
                self._last_error = "outcome must be success or fail"
            else:
                self._episode_outcome = outcome
                self._last_error = ""
            return self.status()

    def export_dataset(self) -> Dict[str, Any]:
        with self._lock:
            self._recording = False
            if self._dataset is not None:
                if not self._call_dataset_method("finalize"):
                    self._call_dataset_method("consolidate")
            self._write_manifest()
            dataset_dir = self._dataset_dir()
            archive_base = dataset_dir.parent / f"{dataset_dir.name}_export"
            archive_path = shutil.make_archive(str(archive_base), "zip", dataset_dir)
            status = self.status()
            status["export_path"] = archive_path
            return status

    def record_sample(
        self,
        packet: Mapping[str, Any],
        command: TwistCommand,
        gripper_closed: bool,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            if not self._recording:
                return
            if now - self._last_sample_time < 1.0 / max(self.config.fps, 1.0):
                return
            self._last_sample_time = now
            frame_index = self._episode_frames
            episode_index = self._saved_episodes
            prompt = self._prompt
            backend = self._backend
        image = self.camera.snapshot_rgb()
        if image is None:
            image = np.zeros((480, 640, 3), dtype=np.uint8)
        frame = self._make_frame(packet, command, gripper_closed, image)
        try:
            if backend == "local_jsonl":
                self._write_local_frame(episode_index, frame_index, frame, prompt)
            elif self._dataset is not None:
                self._add_lerobot_frame(frame, prompt)
            with self._lock:
                self._episode_frames += 1
                self._total_frames += 1
                self._last_error = ""
        except Exception as error:
            with self._lock:
                self._last_error = str(error)
                self._recording = False
            self._logger.error(f"LeRobot recording stopped: {error}")

    def _try_create_lerobot_dataset(self) -> Any:
        dataset_cls = self._lerobot_dataset_cls()
        if dataset_cls is None:
            self._backend = "local_jsonl"
            self._last_error = "lerobot is not installed; using local_jsonl fallback"
            return None
        image_shape = self._current_image_shape()
        features = self._features(image_shape)
        kwargs = {
            "repo_id": self._repo_id,
            "root": self._root,
            "fps": self.config.fps,
            "robot_type": self.config.robot_type,
            "features": features,
            "use_videos": True,
        }
        try:
            dataset = dataset_cls.create(**kwargs)
        except TypeError:
            kwargs.pop("use_videos", None)
            dataset = dataset_cls.create(**kwargs)
        self._backend = "lerobot"
        return dataset

    def _try_load_lerobot_dataset(self) -> Any:
        dataset_cls = self._lerobot_dataset_cls()
        if dataset_cls is None:
            self._backend = "local_jsonl"
            self._last_error = "lerobot is not installed; using local_jsonl fallback"
            return None
        try:
            dataset = dataset_cls(repo_id=self._repo_id, root=self._root)
            if not hasattr(dataset, "add_frame"):
                self._last_error = "loaded LeRobotDataset is read-only in this version"
            self._backend = "lerobot"
            return dataset
        except Exception as error:
            self._last_error = str(error)
            return None

    @staticmethod
    def _lerobot_dataset_cls() -> Any:
        for module_name in (
            "lerobot.datasets.lerobot_dataset",
            "lerobot.common.datasets.lerobot_dataset",
        ):
            try:
                module = importlib.import_module(module_name)
                return getattr(module, "LeRobotDataset")
            except Exception:
                continue
        return None

    def _current_image_shape(self) -> ImageShape:
        image = self.camera.snapshot_rgb()
        if image is None:
            return (self.config_image_height, self.config_image_width, 3)
        height, width, channels = image.shape
        return (int(height), int(width), int(channels))

    @property
    def config_image_width(self) -> int:
        return int(self.camera.config.width)

    @property
    def config_image_height(self) -> int:
        return int(self.camera.config.height)

    @staticmethod
    def _features(image_shape: ImageShape) -> Dict[str, Dict[str, Any]]:
        return {
            "observation.images.realsense": {
                "dtype": "image",
                "shape": image_shape,
                "names": ["height", "width", "channel"],
            },
            "observation.state": {
                "dtype": "float32",
                "shape": (11,),
                "names": [
                    "x",
                    "y",
                    "z",
                    "qx",
                    "qy",
                    "qz",
                    "qw",
                    "trigger",
                    "squeeze",
                    "enabled",
                    "gripper_closed",
                ],
            },
            "action": {
                "dtype": "float32",
                "shape": (6,),
                "names": ["vx", "vy", "vz", "wx", "wy", "wz"],
            },
        }

    @staticmethod
    def _make_frame(
        packet: Mapping[str, Any],
        command: TwistCommand,
        gripper_closed: bool,
        image: np.ndarray,
    ) -> Dict[str, Any]:
        pose = packet.get("pose") if isinstance(packet, Mapping) else {}
        pose = pose if isinstance(pose, Mapping) else {}
        position = pose.get("position") if isinstance(pose, Mapping) else {}
        orientation = pose.get("orientation") if isinstance(pose, Mapping) else {}
        buttons = packet.get("buttons") if isinstance(packet, Mapping) else {}
        buttons = buttons if isinstance(buttons, Mapping) else {}
        state_values = [
            _number(position, "x"),
            _number(position, "y"),
            _number(position, "z"),
            _number(orientation, "x"),
            _number(orientation, "y"),
            _number(orientation, "z"),
            _number(orientation, "w", 1.0),
            _number(buttons, "trigger"),
            _number(buttons, "squeeze"),
            1.0 if bool(packet.get("enable")) else 0.0,
            1.0 if gripper_closed else 0.0,
        ]
        action_values = list(command.linear) + list(command.angular)
        return {
            "observation.images.realsense": image,
            "observation.state": np.asarray(state_values, dtype=np.float32),
            "action": np.asarray(action_values, dtype=np.float32),
        }

    def _add_lerobot_frame(self, frame: Dict[str, Any], prompt: str) -> None:
        try:
            self._dataset.add_frame(frame, task=prompt)
        except TypeError:
            frame_with_task = dict(frame)
            frame_with_task["task"] = prompt
            self._dataset.add_frame(frame_with_task)

    def _write_local_frame(
        self,
        episode_index: int,
        frame_index: int,
        frame: Mapping[str, Any],
        prompt: str,
    ) -> None:
        dataset_dir = self._dataset_dir()
        episode_dir = dataset_dir / "episodes" / f"episode_{episode_index:06d}"
        image_dir = episode_dir / "images"
        image_dir.mkdir(parents=True, exist_ok=True)
        image_path = image_dir / f"frame_{frame_index:06d}.jpg"
        self._write_rgb_jpeg(frame["observation.images.realsense"], image_path)
        row = {
            "frame_index": frame_index,
            "timestamp": time.time(),
            "prompt": prompt,
            "image": str(image_path.relative_to(dataset_dir)),
            "observation.state": _array_list(frame["observation.state"]),
            "action": _array_list(frame["action"]),
        }
        with (episode_dir / "data.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, ensure_ascii=False) + "\n")

    @staticmethod
    def _write_rgb_jpeg(rgb: np.ndarray, path: Path) -> None:
        cv2 = importlib.import_module("cv2")
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok = cv2.imwrite(str(path), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            raise RuntimeError(f"failed to write {path}")

    def _dataset_dir(self) -> Path:
        safe_repo = self._repo_id.replace("/", "__")
        if self._backend == "lerobot":
            return Path(self._root).expanduser() / self._repo_id
        return Path(self._root).expanduser() / safe_repo

    def _write_manifest(self) -> None:
        dataset_dir = self._dataset_dir()
        dataset_dir.mkdir(parents=True, exist_ok=True)
        manifest = {
            "backend": self._backend,
            "repo_id": self._repo_id,
            "root": self._root,
            "fps": self.config.fps,
            "robot_type": self.config.robot_type,
            "total_frames": self._total_frames,
            "saved_episodes": self._saved_episodes,
            "updated_at": time.time(),
        }
        with (dataset_dir / "quest3_lerobot_manifest.json").open(
            "w", encoding="utf-8"
        ) as stream:
            json.dump(manifest, stream, indent=2, ensure_ascii=False)

    def _write_episode_metadata(self) -> None:
        dataset_dir = self._dataset_dir()
        dataset_dir.mkdir(parents=True, exist_ok=True)
        episode = {
            "episode_index": self._saved_episodes,
            "prompt": self._prompt,
            "outcome": self._episode_outcome,
            "frames": self._episode_frames,
            "saved_at": time.time(),
        }
        with (dataset_dir / "quest3_episode_outcomes.jsonl").open(
            "a", encoding="utf-8"
        ) as stream:
            stream.write(json.dumps(episode, ensure_ascii=False) + "\n")

    def _load_local_counts(self) -> None:
        outcomes = self._dataset_dir() / "quest3_episode_outcomes.jsonl"
        if not outcomes.exists():
            return
        with outcomes.open("r", encoding="utf-8") as stream:
            lines = [line for line in stream if line.strip()]
        self._saved_episodes = len(lines)

    def _call_dataset_method(self, name: str) -> bool:
        method = getattr(self._dataset, name, None)
        if method is None:
            return False
        method()
        return True

    def _clear_lerobot_episode_buffer(self) -> None:
        if self._dataset is None:
            return
        for name in ("clear_episode_buffer", "clear_episode"):
            if self._call_dataset_method(name):
                return


def _number(mapping: Mapping[str, Any], key: str, default: float = 0.0) -> float:
    try:
        value = mapping.get(key, default)
        return float(value)
    except Exception:
        return default


def _array_list(value: Any) -> List[float]:
    if hasattr(value, "tolist"):
        return value.tolist()
    return list(value)
