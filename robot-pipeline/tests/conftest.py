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

"""robot-pipeline 测试的公共夹具。

**清掉宿主环境的配置变量**：`MOTRIX_ROBOT_PIPELINE_CFG` / `MOTRIX_ROBOT_PIPELINE_MACHINE` 在部署机
上是正常用法，但在开发机 / CI 上被导出时会透传进被测代码（与子进程），让用例在「名字解析」这一步
莫名其妙地失败（非法值如 `a/b`、`x.yml.yml` 会直接抛 ValueError）。用例需要时自己用 monkeypatch 设。
"""

import pytest


@pytest.fixture(autouse=True)
def _clean_robot_pipeline_env(monkeypatch):
    """每个用例都从「两个名字变量都没设」开始（用例内仍可用 monkeypatch 覆盖）。"""
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_CFG", raising=False)
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE", raising=False)
