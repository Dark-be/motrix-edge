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

"""Protocol-independent policy output offsets; never mutate RTC-owned arrays."""

import math

import numpy as np

from motrix_edge.geometry.transforms import pose_to_transform, transform_to_pose


def validate_output_offsets(raw):
    """Validate transport-independent structure; runtime binding checks arms and widths."""
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ValueError("output_offsets must be an object keyed by arm name")
    result = {}
    for arm, segments in raw.items():
        if not isinstance(arm, str) or not arm or arm != arm.strip():
            raise ValueError("output_offsets arm names must be nonempty without surrounding whitespace")
        if not isinstance(segments, dict) or not segments:
            raise ValueError(f"output_offsets.{arm} must be a nonempty segment object")
        if "pose_parent" in segments and "pose_local" in segments:
            raise ValueError("pose_parent and pose_local are mutually exclusive")
        result[arm] = {}
        for kind, vector in segments.items():
            if kind not in {"joint", "gripper", "pose_parent", "pose_local"}:
                raise ValueError(f"unsupported output offset segment {kind!r}")
            if (
                not isinstance(vector, (list, tuple))
                or not vector
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in vector)
            ):
                raise ValueError(f"output_offsets.{arm}.{kind} must be a nonempty finite numeric vector")
            if kind.startswith("pose_") and len(vector) != 6:
                raise ValueError(f"{kind} must contain 6 values (xyz + rpy)")
            result[arm][kind] = [float(v) for v in vector]
    return result


class PolicyOutputOffsets:
    """Bind offsets once to the session's output order and adapter-declared segment widths."""

    def __init__(self, config, *, arms, segments):
        self._operations = []
        offsets = validate_output_offsets(config)
        self._width = 0
        if not offsets:
            return
        if not arms or not segments:
            raise ValueError("output_offsets requires named output_arms and adapter layout metadata")
        unknown = set(offsets) - set(arms)
        if unknown:
            raise ValueError(f"output_offsets contains arms outside output_arms: {sorted(unknown)}")
        per_arm = sum(dim for _, dim in segments)
        self._width = per_arm * len(arms)
        for index, arm in enumerate(arms):
            available = {}
            cursor = index * per_arm
            for kind, dim in segments:
                available[kind] = (slice(cursor, cursor + dim), dim)
                cursor += dim
            for kind, values in offsets.get(arm, {}).items():
                segment = "pose" if kind.startswith("pose_") else kind
                if segment not in available:
                    raise ValueError(f"offset {arm}.{kind} is incompatible with output layout")
                target, width = available[segment]
                if width != len(values):
                    raise ValueError(f"offset {arm}.{kind} requires {width} values, got {len(values)}")
                offset = np.asarray(values, dtype=np.float64)
                if segment == "pose":
                    offset = pose_to_transform(offset)
                self._operations.append((target, kind, offset))

    def apply(self, action):
        """Apply once to a copy; no configuration leaves the existing dispatch path unchanged."""
        if not self._operations:
            return action
        values = np.asarray(action, dtype=np.float64)
        if values.shape != (self._width,) or not np.isfinite(values).all():
            raise ValueError(f"offset input must be a finite action vector of width {self._width}")
        output = values.copy()
        with np.errstate(over="raise", invalid="raise"):
            for target, kind, offset in self._operations:
                if kind.startswith("pose_"):
                    pose = pose_to_transform(output[target])
                    transformed = offset @ pose if kind == "pose_parent" else pose @ offset
                    output[target] = transform_to_pose(transformed)
                else:
                    output[target] += offset
        if not np.isfinite(output).all():
            raise ValueError("offset output must be finite")
        return output
