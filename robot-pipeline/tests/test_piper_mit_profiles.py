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

"""Piper MIT profile 配置解析的纯单元测试。"""

import importlib
import sys
from types import ModuleType, SimpleNamespace

import pytest
from robot.controller.piper.mit_profiles import DEFAULT_MIT_PROFILE, resolve_mit_profiles


def _profile(*, kp: float = 1.0, kd: float = 0.5) -> list[dict]:
    return [{"vel_ref": 0.0, "kp": kp, "kd": kd, "t_ref": 0.0} for _ in range(6)]


def test_default_profile_keeps_name_and_resolved_values():
    resolved = resolve_mit_profiles({}, ("left", "right"))

    assert resolved == {"left": DEFAULT_MIT_PROFILE, "right": DEFAULT_MIT_PROFILE}
    assert resolved["left"].name == "default"
    assert [params.kp for params in resolved["left"].joints] == [6.0, 4.0, 6.0, 3.0, 3.0, 2.0]
    assert resolved["left"].params()[0] == {"vel_ref": 0.0, "kp": 6.0, "kd": 0.8, "t_ref": 0.0}
    assert list(resolved["left"].params()[0]) == ["vel_ref", "kp", "kd", "t_ref"]


def test_exact_arm_mapping_resolves_independent_profiles():
    resolved = resolve_mit_profiles(
        {
            "mit": {
                "profile": {"left": "compliant", "right": "default"},
                "profiles": {"compliant": _profile(kp=2.5)},
            }
        },
        ("left", "right"),
    )

    assert resolved["left"].name == "compliant"
    assert resolved["left"].joints[0].kp == 2.5
    assert resolved["right"] is DEFAULT_MIT_PROFILE


@pytest.mark.parametrize(
    ("mit", "message"),
    [
        ({"profile": {"left": "default"}}, "must match"),
        ({"profile": "missing"}, "Unknown MIT profile"),
        ({"profiles": {"unsafe": _profile(kp=-1.0)}, "profile": "unsafe"}, "non-negative"),
        ({"profiles": {"unsafe": _profile(kd=float("nan"))}, "profile": "unsafe"}, "finite"),
        ({"profiles": {"short": _profile()[:-1]}, "profile": "short"}, "exactly 6"),
        ({"profiles": {"bad": [{"kp": 1.0}] * 6}, "profile": "bad"}, "contain exactly"),
        ({"profiles": {"bad": _profile(kp=True)}, "profile": "bad"}, "not boolean"),
        ({"profiles": {"bad": _profile(kp="2.0")}, "profile": "bad"}, "must be numeric"),
        ({"profiles": {"default": _profile()}}, "reserved 'default'"),
        ({"profiles": {" padded ": _profile()}}, "non-empty strings"),
        ({"profil": "default"}, "unknown keys"),
        ({1: "default"}, "unknown keys"),
    ],
)
def test_invalid_profile_config_is_rejected(mit, message):
    with pytest.raises(ValueError, match=message):
        resolve_mit_profiles({"mit": mit}, ("left", "right"))


def test_integer_parameters_are_accepted_and_normalized_to_float():
    resolved = resolve_mit_profiles(
        {"mit": {"profile": "ints", "profiles": {"ints": _profile(kp=2, kd=1)}}},
        ("follower",),
    )

    params = resolved["follower"].joints[0]
    assert (params.kp, params.kd) == (2.0, 1.0)
    assert isinstance(params.kp, float)


def test_piper_control_detail_records_resolved_profile_without_gravity(monkeypatch):
    previous_sdk = sys.modules.get("pyAgxArm")
    sdk = ModuleType("pyAgxArm")
    sdk.AgxArmFactory = SimpleNamespace()
    sdk.ArmModel = SimpleNamespace(PIPER="piper")
    sdk.PiperFW = SimpleNamespace(V188="v188")
    sdk.create_agx_arm_config = lambda **kwargs: kwargs
    sys.modules["pyAgxArm"] = sdk
    try:
        controller_module = importlib.import_module("robot.controller.piper_controller")
        monkeypatch.setattr(controller_module, "ArmModel", sdk.ArmModel)
        controller = controller_module.PiperController("test")

        detail = controller.control_detail

        assert detail["mode"] == detail["ctrl_mode"] == "mit"
        assert detail["role"] == "follower"
        assert detail["mit_profile"] == "default"
        assert detail["mit_params"] == controller.mit_profile.params()
        assert detail["gravity"] is None

        arm = SimpleNamespace(
            OPTIONS=SimpleNamespace(EFFECTOR=SimpleNamespace(AGX_GRIPPER="gripper")),
            set_joint_limits_enabled=lambda _enabled: None,
            init_effector=lambda _kind: object(),
            connect=lambda **_kwargs: None,
            set_follower_mode=lambda: None,
            enable=lambda: True,
        )
        monkeypatch.setattr(controller_module, "AgxArmFactory", SimpleNamespace(create_arm=lambda _cfg: arm))
        monkeypatch.setattr(controller_module, "create_agx_arm_config", lambda **kwargs: kwargs)
        custom = resolve_mit_profiles(
            {"mit": {"profile": "custom", "profiles": {"custom": _profile(kp=2.5, kd=0.3)}}},
            ("follower",),
        )["follower"]
        controller.connect(mit_profile=custom)
        assert controller.control_detail["mit_profile"] == "custom"
        assert controller.control_detail["mit_params"] == custom.params()

        controller.role = "leader"
        assert controller.control_detail["mode"] == "read_only"

        controller.role = "follower"
        controller.ctrl_mode = "joint"
        assert controller.control_detail["mode"] == "joint"
        assert controller.control_detail["mit_profile"] is None
        assert controller.control_detail["mit_params"] is None
    finally:
        if previous_sdk is None:
            sys.modules.pop("pyAgxArm", None)
        else:
            sys.modules["pyAgxArm"] = previous_sdk
