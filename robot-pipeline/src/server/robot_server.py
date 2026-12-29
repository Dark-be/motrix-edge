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

"""Single entry point for assembled robot models."""

from __future__ import annotations

import argparse
import os
import threading

from config import ENV_CONFIG_NAME, config_source, get_log_dir, load_config_resolved
from robot import build_robot
from server.assembly_server import create_assembly_app
from utils.data_handler import debug_print, file_log_enabled, set_log_level
from utils.logging import uvicorn_log_config

_APP_LOCK = threading.Lock()


def build_app(config_name: str | None = None, machine: str | None = None):
    name = config_name if config_name is not None else (os.getenv(ENV_CONFIG_NAME) or "").strip()
    if not name:
        raise ValueError(f"choose a robot config with --config or ${ENV_CONFIG_NAME}")
    cfg, applied_machine = load_config_resolved(name, machine)
    set_log_level(cfg.get("INFO_LEVEL"))
    debug_print("SERVER", f"model={config_source(name)} machine={applied_machine or '-'}", "INFO")
    runtime = cfg.get("runtime", {})
    control_hz = float(runtime.get("control_hz", 100.0))
    robot = build_robot(cfg["robot"], collector=cfg.get("collector"), control_hz=control_hz)
    app = create_assembly_app(robot, control_hz=control_hz)
    server = cfg.get("server", {})
    app.state.host = server.get("host", "0.0.0.0")
    app.state.port = server.get("port", 8090)
    return app


def __getattr__(name: str):
    if name == "app":
        with _APP_LOCK:
            app = globals().get("app")
            if app is None:
                app = build_app()
                globals()["app"] = app
        return app
    raise AttributeError(name)


def main() -> None:
    import uvicorn

    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--config", default=None)
    parser.add_argument("--machine", default=None)
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    args = parser.parse_args()
    app = build_app(args.config, args.machine)
    log_dir = get_log_dir()
    file_enabled = file_log_enabled()
    if file_enabled:
        os.makedirs(log_dir, exist_ok=True)
    uvicorn.run(
        app,
        host=args.host or app.state.host,
        port=args.port or app.state.port,
        log_config=uvicorn_log_config(os.path.join(log_dir, "uvicorn.log"), file_enabled=file_enabled),
    )


if __name__ == "__main__":
    main()
