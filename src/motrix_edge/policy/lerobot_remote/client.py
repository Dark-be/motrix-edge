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

"""lerobot remote-inference 策略客户端（zenoh v1 协议：`lerobot-policy-server`）。

与旧的 ``lerobot-act``（gRPC ``async_inference``）**协议完全不同**：新版是 zenoh 上的
「discovery → admission → 观测/动作 一问一答」，服务端只负责推理，块缓存 / 三元切分 /
时序平滑 / 预取时机仍由 ``motrix_edge.rtc`` 统一负责（本客户端只实现 ``infer_chunk``）。

职责边界：
  - 连接 / 会话：``RemoteClient.connect``（发现唯一就绪实例）+ ``admit``（校验相机、state、
    action、语义与频率契约，占用独占会话）；
  - 取块：按服务端声明的特征名组装 ``ObservationSnapshot`` → ``ChunkRequest(mode=chunk)``
    → ``RemoteClient.infer`` → 原始 ``ActionChunk``（首步绝对步号 = 请求步号）。

与旧协议的关键差异（配置 / 语义层面）：
  - 没有 ``actions_per_chunk`` / ``image_size`` / ``pretrained_name_or_path``：模型与块长在
    **服务端**的 deployment YAML 里，端上只按 ``capabilities`` 对齐；图像尺寸取服务端声明的
    特征形状（端侧 letterbox 到该尺寸，与训练分辨率一致）；
  - admission 直接采用服务端 ``action_interval``；Edge 本地 ``infer_freq`` 只控制实际下发节奏；
  - 相机名必须**逐字**等于服务端特征名（如 ``observation.images.piper_0_cam_head``）：
    默认按相机短名自动匹配（``cam_head`` → ``..._cam_head``），可用 yaml 的
    ``camera_map``（端上相机名 → 服务端特征名）显式覆盖。
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from uuid import uuid4

import numpy as np

from lerobot.inference import (
    ChunkRequest,
    ExecutionMode,
    ObservationSnapshot,
    RemoteInferenceConfig,
)
from lerobot.policies import QueueSnapshot
from lerobot.remote_inference import PROTOCOL_VERSION, RemoteClient
from motrix_edge.policy.base import BasePolicyClient
from motrix_edge.policy.contract import (
    KEY_OBS_IMAGE_PREFIX,
    KEY_OBS_QPOS,
    KEY_OBS_QPOS_ERR,
    resize_with_pad,
    to_rgb_uint8,
)
from motrix_edge.rtc import ActionChunk

OBSERVATION_LAYOUT_QPOS = "qpos"
OBSERVATION_LAYOUT_QPOS_ERR = "qpos+qpos_err"
OBSERVATION_LAYOUTS = {OBSERVATION_LAYOUT_QPOS, OBSERVATION_LAYOUT_QPOS_ERR}

DEFAULT_ENDPOINT = "tcp/127.0.0.1:7447"
_HISTORY_FEATURES_KEY = "__lerobot_remote_history_features__"
_HISTORY_PADDING_KEY = "__lerobot_remote_history_padding__"
_HISTORY_READY_KEY = "__lerobot_remote_history_ready__"


def _string_map(config: dict, key: str) -> dict[str, str]:
    """Normalize ``Edge name -> inference feature name`` policy mappings."""
    raw = config.get(key) or {}
    if not isinstance(raw, dict):
        raise ValueError(f"policy.{key} must be a mapping of edge name -> inference feature name")
    if any(not isinstance(source, str) or not isinstance(target, str) for source, target in raw.items()):
        raise ValueError(f"policy.{key} must map string names to string names")
    mapping = {source.strip(): target.strip() for source, target in raw.items()}
    if len(mapping) != len(raw):
        raise ValueError(f"policy.{key} contains duplicate normalized names")
    if any(not source or not target for source, target in mapping.items()):
        raise ValueError(f"policy.{key} names must be non-empty")
    return mapping


def _normalize_observation_layout(value) -> str:
    """规范化 state 布局；缺省纯 qpos（与旧 checkpoint 输入一致）。"""
    layout = OBSERVATION_LAYOUT_QPOS if value in (None, "") else str(value).strip().lower()
    if layout not in OBSERVATION_LAYOUTS:
        raise ValueError(f"invalid observation_layout {value!r} (expect one of {sorted(OBSERVATION_LAYOUTS)})")
    return layout


def _short_name(key: str) -> str:
    """``observation.images.cam_head`` → ``cam_head``。"""
    return key.rsplit(".", 1)[-1]


class LerobotRemoteClient(BasePolicyClient):
    """zenoh 远程推理客户端（服务端 = ``lerobot-policy-server``）。

    **非语言条件策略**：``requires_prompt = False``（ACT 不接受文本条件）；``task`` 仍会随观测
    上报（空串或 yaml 的 policy.task），供支持文本的服务端使用。
    """

    requires_prompt = False

    def __init__(self, policy_config: dict):
        super().__init__(policy_config=policy_config)
        legacy = {"action_layout", "joint_offsets", "gripper_offsets"} & self.policy_config.keys()
        if legacy:
            raise ValueError(
                f"legacy policy keys {sorted(legacy)}: use output_layout/output_arms; migrate offsets outside Edge"
            )
        self.camera_map = _string_map(self.policy_config, "camera_map")
        self.arm_map = _string_map(self.policy_config, "arm_map")
        if len(set(self.camera_map.values())) != len(self.camera_map):
            raise ValueError("policy.camera_map targets must be unique")
        self._adapter_cameras = []
        self._adapter_arms = []
        self._state_dim_per_arm = None
        self._output_dim = None
        self._config = self._build_config()
        if self._config.mode != "chunk" or self._config.chunk_merge != "append":
            raise ValueError("Edge RTC requires mode=chunk and chunk_merge=append")
        self._client: RemoteClient | None = None
        self._admitted = False
        self._camera_map: dict[str, str] = {}
        self._lock = threading.Lock()
        self._request_lock = threading.RLock()
        self._history: dict[str, deque[np.ndarray]] = {}
        self._history_steps = 0
        self._history_captured_at = None
        self.waiting_for_observation = False
        self._task = str(self.policy_config.get("task") or self.policy_config.get("prompt") or "")
        self._observation_layout = _normalize_observation_layout(self.policy_config.get("observation_layout"))

    # -- 配置 ---------------------------------------------------------------
    def _build_config(self) -> RemoteInferenceConfig:
        """从 edge.yml 的 ``policy`` 段构造远程推理配置（会话级，构造即固化）。"""
        endpoint = self.policy_config.get("endpoint") or DEFAULT_ENDPOINT
        return RemoteInferenceConfig(
            endpoint=str(endpoint),
            deployment=str(self.policy_config.get("deployment") or ""),
            semantics=str(self.policy_config.get("semantics") or ""),
            # edge 自己负责块缓存/切分/预取，服务端只返回整块 → append 语义最直接
            mode=str(self.policy_config.get("mode") or "chunk"),
            chunk_merge=str(self.policy_config.get("chunk_merge") or "append"),
            instance=self.policy_config.get("instance") or None,
            expected_artifact=self.policy_config.get("expected_artifact") or None,
            encoding=str(self.policy_config.get("encoding") or "raw"),
            jpeg_quality=int(self.policy_config.get("jpeg_quality") or 90),
            action_timeout_s=float(self.policy_config.get("action_timeout_s") or 5.0),
            handshake_timeout_s=float(self.policy_config.get("handshake_timeout_s") or 10.0),
            zenoh_mode=str(self.policy_config.get("zenoh_mode") or "peer"),
            zenoh_config_path=self.policy_config.get("zenoh_config_path") or None,
        )

    # -- 生命周期 -----------------------------------------------------------
    @property
    def connected(self) -> bool:
        client = self._client
        return client is not None and bool(getattr(client, "present", True))

    def connect(self):
        """连接并发现唯一就绪的 deployment（``DESCRIBE`` 查询 = 新协议的握手）。"""
        self.disconnect()
        client = RemoteClient.connect(self._config)
        if int(getattr(client.capabilities, "history_frames", 1)) > 1 and self._config.encoding != "jpeg":
            client.close()
            raise ValueError(
                "lerobot-remote: history deployments require policy.encoding=jpeg; "
                "raw multi-frame observations exceed practical Zenoh message bounds"
            )
        self._client = client
        self._generation = 0
        self._admitted = False
        self.chunk_seen = False
        self.observed_chunk_len = None
        self.server_metadata = {
            "protocol": f"lerobot/remote-inference/v{PROTOCOL_VERSION}",
            "deployment": self._config.deployment,
            "instance": client.instance_id,
            "artifact_identity": client.artifact_identity,
        }

    def disconnect(self):
        # Do not acquire the in-flight request lock: close cancels its transport wait.
        client, self._client = self._client, None
        self._admitted = False
        self._history.clear()
        self._history_steps = 0
        self._history_captured_at = None
        self.waiting_for_observation = False
        self._generation += 1
        self.server_metadata = {}
        if client is not None:
            client.close()

    def bind_adapter(self, action_dim=None, camera_names=None, arm_names=None, state_dim_per_arm=None):
        """Bind Edge-global observations; policy maps select the inference subset."""
        del action_dim  # compatibility input; state slicing uses the explicit per-arm width
        self._adapter_cameras = [str(name).strip() for name in (camera_names or [])]
        self._adapter_arms = [str(name).strip() for name in (arm_names or [])]
        self._state_dim_per_arm = int(state_dim_per_arm) if state_dim_per_arm else None
        missing_cameras = [name for name in self.camera_map if name not in self._adapter_cameras]
        missing_arms = [name for name in self.arm_map if name not in self._adapter_arms]
        if missing_cameras:
            raise ValueError(
                f"policy.camera_map requests unavailable Edge camera(s) {missing_cameras}; "
                f"available: {self._adapter_cameras}"
            )
        if missing_arms:
            raise ValueError(
                f"policy.arm_map requests unavailable Edge arm(s) {missing_arms}; available: {self._adapter_arms}"
            )

    def state_for_arms(self, values, arms: list[str] | None = None) -> np.ndarray:
        """Select equal-width arm blocks from an adapter-global flattened state vector."""
        array = np.asarray(values, dtype=np.float32).reshape(-1)
        selected = arms or self._adapter_arms
        if not selected or selected == self._adapter_arms:
            return array
        if not self._adapter_arms or not self._state_dim_per_arm:
            raise ValueError("policy arm selection requires adapter arm names and state_dim_per_arm")
        expected = len(self._adapter_arms) * self._state_dim_per_arm
        if array.size != expected:
            raise ValueError(f"adapter state size {array.size} != {expected} for arms {self._adapter_arms}")
        blocks = array.reshape(len(self._adapter_arms), self._state_dim_per_arm)
        return np.concatenate([blocks[self._adapter_arms.index(arm)] for arm in selected])

    def bind_output(self, action_dim):
        """Bind the current adapter's explicit output layout width."""
        self._output_dim = action_dim

    def prepare(self, observation=None):
        """预热：提前完成 admission（占会话 + 校验契约），让首个 rollout 不再等握手。

        **未连接 / 无观测 → no-op**（与其它策略客户端同一契约）；admission 失败会**抛错**，
        因为它不是延迟收益而是契约不一致（相机 / state / 频率对不上），早失败早定位。
        """
        if observation is None or not self.connected:
            return
        self._ensure_admitted(observation)
        if int(getattr(self._client.capabilities, "history_frames", 1)) > 1:
            # The remote server is already model-warmed. Suppress the generic warmup
            # chunk request: MEM must first collect a dense, contiguous rollout history.
            self.chunk_seen = True

    def prepare_observation(self, observation: dict) -> dict:
        """Capture one dense control tick and attach an aligned MEM history window."""
        if self._client is None:
            return observation
        self._ensure_admitted(observation)
        caps = self._client.capabilities
        frames = int(getattr(caps, "history_frames", 1))
        stride = int(getattr(caps, "history_stride", 1))
        if frames <= 1:
            return observation
        captured_at = time.monotonic()
        interval = 1.0 / float(self.policy_config.get("infer_freq", 10.0))
        if self._history_captured_at is not None and captured_at - self._history_captured_at > 2 * interval:
            # Paused rollout must not masquerade as a contiguous history window.
            self._history.clear()
            self._history_steps = 0
        self._history_captured_at = captured_at
        maxlen = (frames - 1) * stride + 1
        features: dict[str, np.ndarray] = {}
        padding: dict[str, np.ndarray] = {}
        self._history_steps += 1
        for spec in caps.features:
            if spec.kind == "rgb_sequence":
                _, height, width, _ = spec.shape
                edge_name = self._camera_map[spec.name]
                current = resize_with_pad(
                    to_rgb_uint8(observation[f"{KEY_OBS_IMAGE_PREFIX}{edge_name}"]), height, width
                )
            elif spec.kind == "rgb":
                height, width = spec.shape[:2]
                edge_name = self._camera_map[spec.name]
                features[spec.name] = resize_with_pad(
                    to_rgb_uint8(observation[f"{KEY_OBS_IMAGE_PREFIX}{edge_name}"]), height, width
                )
                continue
            elif len(spec.shape) == 2:
                current = self._state_values(observation, spec.name).astype(np.float32, copy=False)
            else:
                features[spec.name] = self._state_values(observation, spec.name).astype(np.float32, copy=False)
                continue
            queue = self._history.get(spec.name)
            if queue is None or queue.maxlen != maxlen:
                queue = deque(maxlen=maxlen)
                self._history[spec.name] = queue
            snapshot = np.array(current, copy=True, order="C")
            if not queue:
                queue.extend([snapshot] * maxlen)
            else:
                queue.append(snapshot)
            ages = tuple(range((frames - 1) * stride, -1, -stride))
            features[spec.name] = np.stack([queue[-1 - age] for age in ages], axis=0)
            padding[spec.name] = np.asarray([self._history_steps <= age for age in ages], dtype=np.bool_)
        prepared = dict(observation)
        prepared[_HISTORY_FEATURES_KEY] = features
        prepared[_HISTORY_PADDING_KEY] = padding
        prepared[_HISTORY_READY_KEY] = self._history_steps >= maxlen
        return prepared

    def observation_ready(self, observation: dict) -> bool:
        """Use negotiated masks immediately, or wait for a full history on legacy servers."""
        if self._client is not None and bool(getattr(self._client.capabilities, "history_padding", False)):
            self.waiting_for_observation = False
            return True
        self.waiting_for_observation = not bool(observation.get(_HISTORY_READY_KEY, True))
        return not self.waiting_for_observation

    # -- 推理 ---------------------------------------------------------------
    def infer_chunk(self, observation, index: int | None = None) -> ActionChunk | None:
        """按绝对步号请求一块动作，返回**原始动作块**（首步 = 该步号）。"""
        if self._client is None:
            raise RuntimeError("lerobot-remote: not connected (connect() first)")
        self._ensure_admitted(observation)
        history_required = int(getattr(self._client.capabilities, "history_frames", 1)) > 1
        if history_required and _HISTORY_FEATURES_KEY not in observation:
            observation = self.prepare_observation(observation)
        padding_supported = bool(getattr(self._client.capabilities, "history_padding", False))
        if history_required and not padding_supported and not observation.get(_HISTORY_READY_KEY, False):
            return None
        step = int(index) if index is not None else 0

        snapshot = ObservationSnapshot(
            features=self._observation_features(observation),
            capture_time=time.monotonic(),
            task=self._task,
            observation_id=uuid4().hex,
            padding=self._observation_padding(observation) if padding_supported else {},
        )
        request = ChunkRequest(
            observation=snapshot,
            continuation=QueueSnapshot(
                generation=self._generation,
                cursor=step,
                index=step,
                model_actions=None,
                canonical_actions=None,
                provenance=(),
            ),
            request_id=uuid4().hex,
            generation=self._generation,
            mode=ExecutionMode(self._config.mode),
            delay=0,
            submitted_at=time.monotonic(),
        )
        with self._request_lock:
            client = self._client
            if client is None:
                raise RuntimeError("lerobot-remote: disconnected")
            result = client.infer(request)
        if client is not self._client or request.generation != self._generation:
            return None
        actions = result.canonical_actions.detach().cpu().numpy().astype(np.float32, copy=False)
        chunk = ActionChunk(actions=actions, start_index=step)
        self._note_chunk_len(chunk)
        return chunk

    # -- 内部 ---------------------------------------------------------------
    _generation = 0

    def reset(self):
        """Clear local MEM history and reset the admitted server policy generation."""
        self._history.clear()
        self._history_steps = 0
        self._history_captured_at = None
        self.waiting_for_observation = False
        with self._request_lock:
            if self._client is None or not self._admitted:
                return
            self._generation += 1
            self._client.control("reset", self._generation)

    def _ensure_admitted(self, observation) -> None:
        """首次推理 / 布局变化时完成 admission（校验并占用独占会话）。"""
        with self._lock:
            if self._admitted:
                return
            client = self._client
            if client is None:
                raise RuntimeError("lerobot-remote: not connected")
            caps = client.capabilities
            self._camera_map = self._resolve_cameras(caps, observation)
            for spec in caps.features:
                if spec.kind in {"rgb", "rgb_sequence"}:
                    continue
                state = self._state_values(observation, spec.name)
                shape = spec.shape[1:] if len(spec.shape) == 2 and caps.history_frames > 1 else spec.shape
                if state.size != int(np.prod(shape)):
                    raise ValueError(
                        f"state size {state.size} does not match server feature {spec.name!r} shape {spec.shape}"
                    )
            if self._output_dim is not None and tuple(caps.action_feature.shape) != (self._output_dim,):
                raise ValueError(
                    f"remote action shape {caps.action_feature.shape} does not match output width {self._output_dim}"
                )
            server_interval = float(caps.action_interval)
            if not math.isfinite(server_interval) or server_interval <= 0:
                raise ValueError(f"lerobot-remote: server declares invalid action_interval={server_interval!r}")
            client.admit(
                features=caps.features,
                action_feature=caps.action_feature,
                semantics=self._config.semantics,
                # 这是模型动作块的采样周期；Edge 实际消费 / 下发节奏由 policy.infer_freq 独立控制。
                action_interval=caps.action_interval,
                mode=self._config.mode,
            )
            if client is not self._client:
                raise RuntimeError("lerobot-remote: disconnected during admission")
            self._admitted = True
            self.observed_chunk_len = int(caps.execution_steps)

    def _resolve_cameras(self, caps, observation) -> dict[str, str]:
        """服务端图像特征名 → 端上相机名（显式 camera_map 优先，其次短名后缀匹配）。"""
        candidates = list(self._adapter_cameras or [])
        if not candidates:
            candidates = [
                key[len(KEY_OBS_IMAGE_PREFIX) :] for key in observation if key.startswith(KEY_OBS_IMAGE_PREFIX)
            ]
        mapping: dict[str, str] = {}
        for spec in caps.features:
            if spec.kind not in {"rgb", "rgb_sequence"}:
                continue
            explicit = next((edge for edge, feature_name in self.camera_map.items() if feature_name == spec.name), None)
            if explicit is not None:
                mapping[spec.name] = explicit
                continue
            if self.camera_map:
                raise ValueError(
                    f"lerobot-remote: server camera {spec.name!r} is not declared in policy.camera_map "
                    f"targets {list(self.camera_map.values())!r}"
                )
            short = _short_name(spec.name)
            matches = [c for c in candidates if c == short or short.endswith(c) or c.endswith(short)]
            if len(matches) != 1:
                raise ValueError(
                    f"lerobot-remote: cannot map server camera {spec.name!r} to an edge camera "
                    f"({matches!r} out of {candidates!r}); set policy.camera_map "
                    "{edge_camera: server_feature_name}"
                )
            mapping[spec.name] = matches[0]
        missing = [edge for edge in mapping.values() if f"{KEY_OBS_IMAGE_PREFIX}{edge}" not in observation]
        if missing:
            raise ValueError(
                f"lerobot-remote: observation is missing camera(s) {missing!r}; "
                f"available: {[k for k in observation if k.startswith(KEY_OBS_IMAGE_PREFIX)]!r}"
            )
        return mapping

    def _state_values(self, observation, feature_name: str | None = None) -> np.ndarray:
        """Select mapped arms and assemble one inference-side state feature."""
        arms = None
        if self.arm_map:
            if feature_name is None:
                targets = list(dict.fromkeys(self.arm_map.values()))
                if len(targets) == 1:
                    feature_name = targets[0]
            arms = [arm for arm, target in self.arm_map.items() if target == feature_name]
            if not arms:
                raise ValueError(
                    f"lerobot-remote: state feature {feature_name!r} is not declared in policy.arm_map "
                    f"targets {list(self.arm_map.values())!r}"
                )
        qpos = self.state_for_arms(observation[KEY_OBS_QPOS], arms)
        if self._observation_layout != OBSERVATION_LAYOUT_QPOS_ERR:
            return qpos
        if KEY_OBS_QPOS_ERR not in observation:
            raise KeyError(f"{KEY_OBS_QPOS_ERR!r} is required by observation_layout={self._observation_layout!r}")
        raw_qpos = np.asarray(observation[KEY_OBS_QPOS], dtype=np.float32).reshape(-1)
        raw_qpos_err = np.asarray(observation[KEY_OBS_QPOS_ERR], dtype=np.float32).reshape(-1)
        if raw_qpos_err.shape != raw_qpos.shape:
            raise ValueError(f"qpos_err shape {raw_qpos_err.shape} != qpos shape {raw_qpos.shape}")
        qpos_err = self.state_for_arms(observation[KEY_OBS_QPOS_ERR], arms)
        return np.concatenate((qpos, qpos_err))

    def _observation_features(self, observation) -> dict[str, np.ndarray]:
        """按服务端声明的特征名组装观测（state 向量 + 端侧 letterbox 到声明尺寸的 RGB）。"""
        caps = self._client.capabilities
        history = observation.get(_HISTORY_FEATURES_KEY)
        if history is not None:
            expected = {spec.name for spec in caps.features}
            if set(history) != expected:
                raise ValueError(
                    f"lerobot-remote: history feature names differ from server contract: "
                    f"{sorted(history)} != {sorted(expected)}"
                )
            return {name: np.asarray(value) for name, value in history.items()}
        features: dict[str, np.ndarray] = {}
        for spec in caps.features:
            if spec.kind == "rgb":
                height, width = int(spec.shape[0]), int(spec.shape[1])
                image = observation[f"{KEY_OBS_IMAGE_PREFIX}{self._camera_map[spec.name]}"]
                features[spec.name] = resize_with_pad(to_rgb_uint8(image), height, width)
            elif spec.kind == "rgb_sequence":
                raise ValueError("lerobot-remote: MEM deployment requires prepare_observation() history")
            else:
                state = self._state_values(observation, spec.name)
                expected = int(np.prod(spec.shape)) if spec.shape else state.size
                if state.size != expected:
                    raise ValueError(
                        f"lerobot-remote: state size {state.size} does not match server feature "
                        f"{spec.name!r} shape {spec.shape} "
                        f"(observation_layout={self._observation_layout!r})"
                    )
                features[spec.name] = state.astype(np.float32, copy=False)
        return features

    def _observation_padding(self, observation) -> dict[str, np.ndarray]:
        """Return per-feature MEM masks aligned with the sampled histories."""
        padding = observation.get(_HISTORY_PADDING_KEY)
        if padding is None:
            return {}
        expected = {
            spec.name
            for spec in self._client.capabilities.features
            if spec.kind == "rgb_sequence"
            or (int(getattr(self._client.capabilities, "history_frames", 1)) > 1 and len(spec.shape) == 2)
        }
        if set(padding) != expected:
            raise ValueError(
                f"lerobot-remote: history padding names differ from server contract: "
                f"{sorted(padding)} != {sorted(expected)}"
            )
        return {name: np.asarray(value, dtype=np.bool_) for name, value in padding.items()}


__all__ = ["LerobotRemoteClient", "OBSERVATION_LAYOUT_QPOS", "OBSERVATION_LAYOUT_QPOS_ERR"]
