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

"""日志开关测试：``MOTRIX_EDGE_LOG_FILE`` 解析 + uvicorn log_config 的 handler 裁剪。"""

import logging

import uvicorn
from uvicorn.config import LOGGING_CONFIG

from motrix_edge.utils.data_handler import file_log_enabled, set_log_level
from motrix_edge.utils.logging import uvicorn_log_config, uvicorn_log_level


def test_file_log_enabled_reads_env(monkeypatch):
    monkeypatch.delenv("MOTRIX_EDGE_LOG_FILE", raising=False)
    assert file_log_enabled() is False  # 缺省关闭
    monkeypatch.setenv("MOTRIX_EDGE_LOG_FILE", "1")
    assert file_log_enabled() is True
    monkeypatch.setenv("MOTRIX_EDGE_LOG_FILE", "false")
    assert file_log_enabled() is False
    monkeypatch.setenv("MOTRIX_EDGE_LOG_FILE", "")
    assert file_log_enabled() is False
    monkeypatch.setenv("MOTRIX_EDGE_LOG_FILE", "on")
    assert file_log_enabled() is True


def test_set_log_level_comes_from_config(monkeypatch):
    """级别**只**来自配置（yml 的 ``INFO_LEVEL``）：不设 / 非法值 → INFO。

    回归：曾支持 ``MOTRIX_EDGE_LOG_LEVEL`` 环境变量覆盖；现按「配置一处生效」删掉——
    该变量即便还在环境里也必须**被忽略**（否则 compose 转发一次就静默盖死 yml）。
    """
    monkeypatch.setenv("MOTRIX_EDGE_LOG_LEVEL", "error")
    assert set_log_level("DEBUG") == "DEBUG"  # yml 的值生效，环境变量不参与解析
    assert set_log_level("debug") == "DEBUG"  # 大小写归一
    assert set_log_level("nope") == "INFO"  # 非法值 → 缺省
    assert set_log_level() == "INFO"  # yml 没写 → 缺省
    set_log_level("INFO")  # 复原模块级状态，避免影响其他用例


def test_uvicorn_log_config_default_keeps_error_output():
    """缺省：只静默 HTTP access；uvicorn 启动 / 错误保留默认终端 handler（排障可见）。"""
    cfg = uvicorn_log_config("/tmp/uvicorn.log", file_enabled=False)
    assert cfg["loggers"]["uvicorn.access"]["handlers"] == ["null"]
    assert cfg["loggers"]["uvicorn"]["handlers"] == ["default"]  # 未被 null 覆盖
    assert "file" not in cfg["handlers"]  # 不写文件
    # deepcopy 生效：不得原地改 uvicorn 默认配置
    assert LOGGING_CONFIG["loggers"]["uvicorn.access"]["handlers"] == ["access"]


def test_uvicorn_log_config_file_enabled():
    """开启：access 只写文件；uvicorn（启动 / 错误）终端 + 文件。"""
    cfg = uvicorn_log_config("/tmp/uvicorn.log", file_enabled=True)
    assert cfg["loggers"]["uvicorn.access"]["handlers"] == ["file"]
    assert cfg["loggers"]["uvicorn"]["handlers"] == ["default", "file"]
    assert cfg["handlers"]["file"]["filename"] == "/tmp/uvicorn.log"
    assert cfg["handlers"]["file"]["class"] == "logging.handlers.RotatingFileHandler"


def test_uvicorn_log_config_quiet_startup_only_lowers_startup_info():
    """``quiet_startup``：只把 uvicorn 启动 INFO 降为 WARNING，不动 handler 与其它 logger。

    两条分支（写 / 不写文件）都必须生效——否则「卡片 + uvicorn 启动行」会按文件日志开关决定是否重复，
    现场看起来像两套行为。关掉时（默认）保留 INFO：非终端没卡片，进程 / 地址仍要可见。
    """
    for file_enabled in (False, True):
        base = uvicorn_log_config("/tmp/uvicorn.log", file_enabled=file_enabled)
        cfg = uvicorn_log_config("/tmp/uvicorn.log", file_enabled=file_enabled, quiet_startup=True)

        assert cfg["loggers"]["uvicorn.error"]["level"] == "WARNING"
        assert base["loggers"]["uvicorn.error"].get("level", "INFO") == "INFO"  # 默认不降级
        # 只动级别：access / uvicorn 的 handler 与关闭时完全一致（WARNING 以上仍可见）
        assert cfg["loggers"]["uvicorn.access"] == base["loggers"]["uvicorn.access"]
        assert cfg["loggers"]["uvicorn"] == base["loggers"]["uvicorn"]


def test_uvicorn_log_level_unlocks_quiet_startup():
    """静默启动必须让 ``Config.log_level`` **不覆盖** ``log_config`` 的级别。

    uvicorn 的 ``configure_logging`` 在 ``dictConfig`` 之后无条件 ``setLevel(log_level)``：
    写死 ``"info"`` 会把 ``quiet_startup`` 完全静默掉（卡片与 “Uvicorn running on …” 重复）。
    """
    assert uvicorn_log_level(quiet_startup=True) is None
    assert uvicorn_log_level(quiet_startup=False) == "info"


def test_quiet_startup_holds_after_uvicorn_configure_logging():
    """真跑一遍 ``configure_logging``：``uvicorn.error`` 实际级别 WARNING，access 仍 INFO。

    回归：只看 ``log_config`` 字典会漏掉 uvicorn 的级别覆盖，功能实际不生效。
    """
    names = ("uvicorn", "uvicorn.error", "uvicorn.access")
    snapshot = [(lg.level, lg.propagate, list(lg.handlers)) for lg in map(logging.getLogger, names)]

    async def _app(scope, receive, send):  # pragma: no cover - 不处理请求
        pass

    try:
        cfg = uvicorn_log_config("/tmp/uvicorn.log", file_enabled=False, quiet_startup=True)
        uvicorn.Config(
            _app,
            host="127.0.0.1",
            port=0,
            log_level=uvicorn_log_level(quiet_startup=True),
            log_config=cfg,
        ).configure_logging()

        assert logging.getLogger("uvicorn.error").level == logging.WARNING
        assert logging.getLogger("uvicorn.access").level == logging.INFO  # 文件 access 日志不受影响
    finally:
        for logger, (level, propagate, handlers) in zip(map(logging.getLogger, names), snapshot):
            logger.setLevel(level)
            logger.propagate = propagate
            logger.handlers = handlers
