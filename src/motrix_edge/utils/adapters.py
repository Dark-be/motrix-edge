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

"""适配器注册表打印（CLI ``motrix-edge adapters list``）。"""


def print_adapters() -> None:
    """打印所有已注册的机器人 / 策略适配器（motrix-edge adapters list）。"""
    from motrix_edge.adapter import robot_adapters
    from motrix_edge.policy import policy_adapters

    robot_adapters_list = robot_adapters()
    if robot_adapters_list:
        print("Supported robot adapters:")
        for rtype, cls_name, module_path in robot_adapters_list:
            print(f"  {rtype:<30} {cls_name}  ({module_path})")

    policy_adapters_list = policy_adapters()
    if policy_adapters_list:
        print("Supported policy adapters:")
        for ptype, cls_name, module_path in policy_adapters_list:
            print(f"  {ptype:<30} {cls_name}  ({module_path})")

    if not robot_adapters_list and not policy_adapters_list:
        print("No adapters registered.")


__all__ = ["print_adapters"]
