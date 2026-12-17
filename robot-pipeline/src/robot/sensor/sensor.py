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

import time

from utils.observation_time import KEY_TIMESTAMP_METADATA, KEY_TIMESTAMP_NS


class Sensor:
    KIND = "sensor"
    OBSERVATIONS: tuple[str, ...] = ()
    STREAMS: dict[str, tuple[str, ...]] = {}

    def __init__(self, name="sensor"):
        self.name = name

    def manifest(self) -> dict:
        return {
            "kind": self.KIND,
            "operations": [],
            "observations": [{"name": name} for name in self.OBSERVATIONS]
            + [
                {"name": name, "transport": "stream", "channels": list(channels)}
                for name, channels in self.STREAMS.items()
            ],
        }

    def read(self, observation: str):
        raise ValueError(f"unknown observation {observation!r}")

    def read_stream(self, observation: str, channel: str):
        raise ValueError(f"unknown stream {observation!r}/{channel!r}")

    def connect(self):
        raise NotImplementedError("This method should be implemented by the subclass")

    def disconnect(self):
        raise NotImplementedError("This method should be implemented by the subclass")

    def get_information(self):
        raise NotImplementedError("This method should be implemented by the subclass")

    @staticmethod
    def _new_frame() -> dict:
        """Create the common frame envelope before a potentially blocking acquisition."""
        timestamp_ns = time.time_ns()
        return {
            KEY_TIMESTAMP_NS: timestamp_ns,
            KEY_TIMESTAMP_METADATA: {"color": {"capture_start_ns": timestamp_ns}},
        }
