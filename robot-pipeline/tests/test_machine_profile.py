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

"""机器档案（每台机器一份配置）的读取与解析（robot-pipeline 侧）。

钉住以下几件事：

- **叠加语义**：``load_config(name, machine)`` = 机型 yml → **深合并** → ``<根>/config/robot/<machine>.yml``；
  名单（``list``）**整体替换**、映射递归合并；显式指定的档案缺失 → 报错（不静默用机型默认）；
  不指定时用**目录里唯一的那份**（一份都没有 → 不叠加），多份 → 报错要求显式指定；
- **档案名**：任意名字（**读侧没有内置默认名**，写档工具默认写 ``default``），只能是文件名（不含路径
  成分）；``.yaml`` 后缀直接报错而不是静默变 ``x.yaml.yml``；
- **严格 YAML**：顶层不是映射、语法错误都报错，且报错带**来源**（文件路径 / 包内示例名）；
- **残留档案**：双后缀这类寻址不到的文件既不进候选、也不参与解析（删掉即可）。

档案目前手写（格式见设计文档「机器档案的内容契约」）；探测 / 交互 / 写档工具在后续 MR 提供。
"""

import importlib
import sys
from pathlib import Path

import pytest
import yaml


@pytest.fixture(scope="module")
def config():
    """``robot-pipeline/src`` 下的 ``config`` 包（纯读侧，不依赖硬件 SDK）。"""
    src = Path(__file__).resolve().parents[1] / "src"
    if str(src) not in sys.path:
        sys.path.insert(0, str(src))
    return importlib.import_module("config")


@pytest.fixture
def ext_dir(tmp_path, monkeypatch):
    """**实际配置目录**（``<根>/config``）：机型 yml 与 ``robot/<machine>.yml`` 都放这里。

    根目录由 ``MOTRIX_ROBOT_PIPELINE_DIR`` 指定（未设时回落 ``<cwd>/motrix-robot-pipeline``）。
    """
    root = tmp_path / "root"
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(root))
    # MACHINE 的清理由 tests/conftest.py 的 autouse fixture 负责，这里不再重复一遍
    config_dir = root / "config"
    config_dir.mkdir(parents=True)
    return config_dir


def write_profile(ext_dir: Path, name: str, payload: dict) -> Path:
    """直接落一份档案文件（写入工具属后续 MR；读侧用例只要文件存在）。"""
    (ext_dir / "robot").mkdir(exist_ok=True)
    path = ext_dir / "robot" / f"{name}.yml"
    path.write_text(yaml.safe_dump({"machine": name, **payload}), encoding="utf-8")
    return path


# ---- 机器档案：路径 / 叠加语义 / 解析 -------------------------------------------


def test_machine_path_always_under_config_dir(config, tmp_path, monkeypatch):
    """档案路径 = ``<根>/config/robot/<machine>.yml``；根由环境变量决定（未设 → ``<cwd>`` 兜底）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    assert config.machine_path("pc16") == tmp_path / "config" / "robot" / "pc16.yml"

    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_DIR", raising=False)
    monkeypatch.chdir(tmp_path)
    assert config.machine_path("pc16") == tmp_path / "motrix-robot-pipeline" / "config" / "robot" / "pc16.yml"


def test_deep_merge_recurses_maps_and_replaces_lists(config):
    """映射递归合并（只覆盖写到的键）；列表 / 标量整体替换。"""
    base = {"robot": {"ports": {"left": "can_left", "right": "can_right"}, "init_joint": [0, 0, 0]}}
    overlay = {"robot": {"ports": {"left": "m_left"}, "init_joint": [1, 1, 1]}}

    merged = config.deep_merge(base, overlay)

    assert merged["robot"]["ports"] == {"left": "m_left", "right": "can_right"}
    assert merged["robot"]["init_joint"] == [1, 1, 1]
    assert base["robot"]["ports"]["left"] == "can_left"  # 不改原对象


def test_load_config_applies_machine_profile(config, ext_dir):
    """外部目录的同名机型 yml + ``robot/<machine>.yml`` 深合并：只覆盖写到的键。"""
    (ext_dir / "dual_piper_assembly.yml").write_text(
        yaml.safe_dump({"robot": {"type": "dual_piper_robot", "ports": {"left": "can_left"}, "step_rad": 0.1}}),
        encoding="utf-8",
    )
    (ext_dir / "robot").mkdir()
    (ext_dir / "robot" / "pc16.yml").write_text(
        yaml.safe_dump({"robot": {"ports": {"left": "m_left", "right": "m_right"}, "name": "dual_piper_pc16"}}),
        encoding="utf-8",
    )

    cfg = config.load_config("dual_piper_assembly.yml", "pc16")

    assert cfg["robot"]["ports"] == {"left": "m_left", "right": "m_right"}  # 覆盖
    assert cfg["robot"]["step_rad"] == 0.1  # 机型默认保留
    assert config.list_machines() == ["pc16"]


def test_load_config_without_profile_falls_back_silently(config, ext_dir):
    """没有档案 → 按机型默认跑（不报错、不编值）。"""
    (ext_dir / "dual_piper_assembly.yml").write_text(
        yaml.safe_dump({"robot": {"type": "dual_piper_robot"}}), encoding="utf-8"
    )

    assert config.load_config("dual_piper_assembly.yml") == {"robot": {"type": "dual_piper_robot"}}


def test_env_machine_without_profile_is_skipped(config, ext_dir, monkeypatch):
    """环境变量给了名字但没有那份档案 → 静默不叠加，**也不**回退到目录里唯一的那份。

    env 里的旧名字不应让本机悄悄套用别的档案（否则机器会带着错机器的序列号 / CAN 绑定运行）；
    启动清单的 ``machine`` 行会把这种情况显示出来。
    """
    (ext_dir / "dual_piper_assembly.yml").write_text(
        yaml.safe_dump({"robot": {"type": "dual_piper_robot", "name": "model"}}), encoding="utf-8"
    )
    write_profile(ext_dir, "only-one", {"robot": {"name": "other-machine"}})
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_MACHINE", "typo-name")

    cfg = config.load_config("dual_piper_assembly.yml")  # 不抛错

    assert cfg["robot"]["name"] == "model"  # 只读机型本体，没有叠加 only-one
    # 解析本身仍返回 env 的名字（好让调用方知道「环境变量指了谁」）；但缺档的 env 名字**不进清单**——
    # load_config_resolved 此时返回 applied=None，清单显示「无档案 → 按机型默认」。
    assert config.resolve_machine() == "typo-name"


def test_load_config_explicit_machine_must_exist(config, ext_dir):
    """显式 ``--machine`` 但档案不存在 → 报错（避免「以为加载了档案」）。"""
    with pytest.raises(FileNotFoundError, match="机器档案不存在"):
        config.load_config("dual_piper_assembly.yml", "pc16")


def test_load_config_reads_packaged_default_without_writing_and_accepts_name_without_suffix(config, ext_dir):
    """机型名不带 ``.yml`` 也认；缺少现场配置时只读包内示例，不自动落盘。"""
    assert not (ext_dir / "dual_piper_assembly.yml").exists()

    cfg = config.load_config("dual_piper_assembly")  # 无后缀

    assert cfg["robot"]["type"] == "dual_piper"  # 内容来自包内示例
    assert not (ext_dir / "dual_piper_assembly.yml").exists()
    assert config.config_path("dual_piper_assembly.yml") == ext_dir / "dual_piper_assembly.yml"
    assert config.load_config("dual_piper_assembly") == config.load_config("dual_piper_assembly.yml")


def test_missing_config_error_lists_only_addressable_names(config, ext_dir):
    """报错的候选列表只放**能原样寻址**的名字：前导 `-` / 首尾空白 / `.yaml` 的残留不列。

    列出来等于「提示可用却传不进去」——`_yml_name` 会 strip 或直接拒绝，和 start.sh 的菜单同口径。
    """
    config_dir = ext_dir  # 已是 `<根>/config`
    (config_dir / "-dash.yml").write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")
    (config_dir / " lead.yml").write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")
    (config_dir / "bad.yaml").write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")
    (config_dir / "a\nb.yml").write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")  # 行协议下不可寻址
    (config_dir / "ok.yml").write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")

    with pytest.raises(FileNotFoundError) as exc:
        config.load_config("nope")

    message = str(exc.value)
    assert "ok.yml" in message
    assert "-dash.yml" not in message and " lead.yml" not in message and "bad.yaml" not in message
    # 含换行：列出来会在「逐行读候选」的消费方被拆成两条假条目。报错里是 `repr`，换行渲染成 `\n` 两个字符
    assert "a\\nb.yml" not in message


def test_unknown_config_name_fails_loudly(config, ext_dir):
    """机型名写错（现场与包内都没有）→ 立刻 ``FileNotFoundError`` 并列出可用项。

    回落空配置会让下游抛 ``AttributeError: 'NoneType' has no attribute 'get'``，报错点离真正原因很远。
    """
    with pytest.raises(FileNotFoundError, match="机型配置不存在"):
        config.load_config("dua_piper")  # 拼错

    with pytest.raises(FileNotFoundError, match="可用"):
        config.load_base_config("no_such_model.yml")

    # 「可用」是**现场 ∪ 包内**的并集（与 start.sh 的菜单同口径）：现场已有的其它机型也要列出来
    (ext_dir / "local_only.yml").write_text("robot:\n  type: mobile_base_assembly\n", encoding="utf-8")
    with pytest.raises(FileNotFoundError) as excinfo:
        config.load_base_config("no_such_model")
    assert "local_only.yml" in str(excinfo.value)
    assert "mobile_base_assembly.yml" in str(excinfo.value)


def test_new_packaged_example_loads_without_registering_its_name(config, ext_dir, tmp_path, monkeypatch):
    """包内示例以**目录内容**为准，不靠手写白名单：新增 `src/config/<机型>.yml` 后忘了登记也能装。

    否则 ``start.sh`` 的菜单（扫目录）能选、装载却报「包内也没有示例」——两处口径漂移。
    """
    package = tmp_path / "pkg"
    package.mkdir()
    (package / "brand_new.yml").write_text("robot:\n  type: brand_new\n", encoding="utf-8")
    monkeypatch.setattr(config, "_PACKAGE_DIR", package)

    assert config.load_config("brand_new")["robot"]["type"] == "brand_new"
    assert "brand_new.yml" in config.packaged_config_names()


def test_packaged_config_names_skips_unaddressable_names(config, tmp_path, monkeypatch):
    """包内目录出现病态文件名（前导 `-` / 首尾空白 / 含换行）时，「可用」不列它——与现场侧同口径。"""
    package = tmp_path / "pkg"
    package.mkdir()
    for name in ("ok.yml", "-dash.yml", " lead.yml", "a\nb.yml", "bad.yaml"):
        (package / name).write_text("robot: {type: mobile_base_assembly}\n", encoding="utf-8")
    monkeypatch.setattr(config, "_PACKAGE_DIR", package)

    assert config.packaged_config_names() == ["ok.yml"]


def test_packaged_lookup_rejects_path_components(config, tmp_path, monkeypatch):
    """即便绕过机型名校验，包内查找也不接受路径成分（不能借 ``../`` 读到包外文件）。"""
    package = tmp_path / "pkg"
    package.mkdir()
    (tmp_path / "outside.yml").write_text("secret: 1", encoding="utf-8")
    monkeypatch.setattr(config, "_PACKAGE_DIR", package)

    assert config.packaged_config_path("../outside.yml") is None
    assert config.packaged_config_path("outside.yaml") is None


def test_config_name_ignores_surrounding_whitespace(config, ext_dir):
    """机型配置名与档案名同口径：两侧空白忽略（env 里常带 ``\n``，否则会去找 ``dual_piper\n.yml``）。"""
    assert config.load_base_config("  dual_piper_assembly  ") == config.load_base_config("dual_piper_assembly")
    assert config.config_source("dual_piper_assembly\n") == config.config_source("dual_piper_assembly")
    with pytest.raises(ValueError, match="机型配置名不合法"):  # 只有空白 = 空名，仍是用法错误
        config.load_base_config("   ")


def test_local_copy_wins_over_packaged_example(config, ext_dir):
    """现场副本优先于包内示例。"""
    (ext_dir / "mobile_base_assembly.yml").write_text(
        yaml.safe_dump({"robot": {"type": "mobile_base_assembly", "name": "现场改过"}}), encoding="utf-8"
    )

    cfg = config.load_config("mobile_base_assembly.yml")

    assert cfg["robot"]["name"] == "现场改过"


def test_machine_path_rejects_path_like_names(config):
    """机器名直接拼进档案文件名：含路径成分 / ``.`` / ``..`` 一律拒绝（否则可写出配置根之外）。"""
    for bad in ("", ".", "..", "a/b", "/abs/path", "a\\b"):
        with pytest.raises(ValueError, match="机器名不合法"):
            config.machine_path(bad)


def test_config_name_rejects_path_components(config, ext_dir, tmp_path):
    """机型名只能是配置目录下的文件名：绝对路径 / ``..`` / 子目录一律拒绝（否则会读配置根之外的 YAML）。"""
    (tmp_path / "evil.yml").write_text(
        yaml.safe_dump({"robot": {"type": "mobile_base_assembly", "name": "escaped"}}), "utf-8"
    )

    for bad in ("../evil.yml", str(tmp_path / "evil.yml"), "sub/model.yml"):
        with pytest.raises(ValueError, match="机型配置名不合法"):
            config.load_config(bad)
        with pytest.raises(ValueError, match="机型配置名不合法"):
            config.config_source(bad)


@pytest.mark.parametrize("body", ["null", "- a", "0", "just-a-string"])
def test_non_mapping_yaml_is_rejected(config, ext_dir, body):
    """``null`` / 列表 / 标量不再被 ``or {}`` 归一成空配置：与「顶层必须是映射」的契约一致。"""
    (ext_dir / "dual_piper_assembly.yml").write_text(body, encoding="utf-8")
    with pytest.raises(ValueError, match="顶层必须是 YAML 映射"):
        config.load_base_config("dual_piper_assembly.yml")


@pytest.mark.parametrize("body", ["null", "- a", "0", "just-a-string"])
def test_non_mapping_machine_profile_is_rejected(config, ext_dir, body):
    """档案侧的同一契约**单独覆盖**：机型配置保持合法，否则会先在机型配置处失败（断言不到档案解析）。"""
    (ext_dir / "mobile_base_assembly.yml").write_text("robot:\n  type: mobile_base_assembly\n", encoding="utf-8")
    (ext_dir / "robot").mkdir(exist_ok=True)
    (ext_dir / "robot" / "pc16.yml").write_text(body, encoding="utf-8")

    with pytest.raises(ValueError, match="顶层必须是 YAML 映射"):
        config.load_config("mobile_base_assembly", "pc16")


def test_non_utf8_bytes_name_the_file(config, ext_dir):
    """手写档案存成 GBK 等非 UTF-8：报错要带**来源路径**（裸 ``UnicodeDecodeError`` 指不出是哪份）。"""
    write_profile(ext_dir, "gbk", {})
    path = ext_dir / "robot" / "gbk.yml"
    path.write_bytes("robot:\n  name: 双足\n".encode("gbk"))

    with pytest.raises(ValueError, match="不是 UTF-8 编码的文本") as exc:
        config.load_config("mobile_base_assembly", "gbk")
    assert str(path) in str(exc.value)


def test_yaml_syntax_error_names_the_file(config, ext_dir):
    """缩进 / tab 写坏的 YAML：报错必须指得出是哪份文件（手写档案最常见的错法）。"""
    bad = ext_dir / "mobile_base_assembly.yml"
    bad.write_text("robot:\n\ttype: mobile_base_assembly\n", encoding="utf-8")  # tab 缩进 = 语法错误

    with pytest.raises(ValueError, match="YAML 解析失败") as excinfo:
        config.load_base_config("mobile_base_assembly")

    assert str(bad) in str(excinfo.value)


@pytest.mark.parametrize("body", ["---\n", "---\n...\n", "--- # 文档开始\n"])
def test_yaml_document_markers_only_count_as_empty(config, ext_dir, body):
    """只写了 ``---`` / ``...`` 的文档就是空配置（从模板粘出来的形态），不是非法 null。"""
    (ext_dir / "dual_piper_assembly.yml").write_text(body, encoding="utf-8")

    assert config.load_base_config("dual_piper_assembly.yml") == {}


def test_empty_yaml_file_is_an_empty_mapping(config, ext_dir):
    """空文件按「什么都没配」处理（不是非法值），机型本体就是空的。"""
    (ext_dir / "dual_piper_assembly.yml").write_text("", encoding="utf-8")

    assert config.load_base_config("dual_piper_assembly.yml") == {}


def test_explicit_empty_machine_name_is_an_error(config, ext_dir, monkeypatch):
    """``--machine ""`` 是用法错误：不能静默回退到环境变量（那会加载另一台机器）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_MACHINE", "other")

    with pytest.raises(ValueError, match="机器名不合法"):
        config.explicit_machine("")
    with pytest.raises(ValueError, match="机器名不合法"):
        config.load_config("mobile_base_assembly", "  ")

    assert config.explicit_machine() == "other"  # 没给显式参数时才用 env


def test_directory_cannot_masquerade_as_config_file(config, ext_dir):
    """``<根>/config/mobile_base_assembly.yml`` 是目录时按「现场没有这份配置」处理（回落包内示例），不冒充。"""
    (ext_dir / "mobile_base_assembly.yml").mkdir()

    source = config.config_source("mobile_base_assembly")  # 清单里给的是补过后缀的名字
    assert source.startswith("mobile_base_assembly.yml → ")
    assert Path(source.split(" → ", 1)[1]).is_file()  # 报的是真实存在的包内示例路径
    assert config.load_base_config("mobile_base_assembly")["robot"]["type"] == "rm_mobile"  # 读的是包内示例


def test_config_source_agrees_with_loader(config, ext_dir):
    """两侧都没有的名字 → 与 ``load_config`` 同口径报错（不返回一个不存在的包内路径）。"""
    with pytest.raises(FileNotFoundError, match="机型配置不存在"):
        config.config_source("dua_piper")


def test_config_source_prefers_local_copy(config, ext_dir):
    """现场副本优先：清单报的就是这一份（不是包内示例）。"""
    (ext_dir / "dual_piper_assembly.yml").write_text("robot:\n  type: x\n", encoding="utf-8")

    assert (
        config.config_source("dual_piper_assembly")
        == f"dual_piper_assembly.yml → {ext_dir / 'dual_piper_assembly.yml'}"
    )
    assert config.config_source("dual_piper_assembly.yml") == config.config_source("dual_piper_assembly")  # 后缀可省


def test_yml_name_rejects_yaml_suffix(config):
    """``.yaml`` 显式报错：静默补成 ``x.yaml.yml`` 会找不到文件、回落空配置（现场极难查）。"""
    with pytest.raises(ValueError, match="不支持 .yaml"):
        config.load_base_config("dual_piper.yaml")
    with pytest.raises(ValueError, match="不支持 .yaml"):
        config.load_config("dual_piper.yaml")


def test_resolve_machine_uses_the_only_profile(config, ext_dir):
    """读侧不 special-case 任何名字：目录里只有一份档案就自动选中它。"""
    assert config.resolve_machine() is None  # 一份都没有 → 不叠加

    write_profile(ext_dir, "default", {"robot": {"name": "x"}})

    assert config.resolve_machine() == "default"
    assert config.list_machines() == ["default"]


@pytest.mark.parametrize("leftover", ["pc16.yml.yml", "x.yaml.yml"])
def test_list_machines_ignores_unaddressable_leftovers(config, ext_dir, leftover):
    """双后缀残留（旧版把名字直拼成 ``<名>.yml`` 的产物）不参与解析，也不进「多份档案」候选。"""
    (ext_dir / "robot").mkdir(exist_ok=True)
    (ext_dir / "robot" / leftover).write_text("machine: x\n", encoding="utf-8")

    assert config.list_machines() == []
    assert config.resolve_machine() is None  # 只有残留 → 不叠加，也不报「不支持 .yaml」
    assert config.load_config("mobile_base_assembly") == config.load_base_config("mobile_base_assembly")


def test_list_machines_ignores_directories_and_broken_symlinks(config, ext_dir):
    """同名目录 / 断链符号链接不是档案：不能进候选（否则自动解析会选中一个读不开的目标）。"""
    robot = ext_dir / "robot"
    robot.mkdir()
    (robot / "dir-profile.yml").mkdir()  # 误建的目录
    (robot / "broken.yml").symlink_to(robot / "missing-target.yml")  # 断链
    (robot / "good.yml").write_text("machine: good\n", encoding="utf-8")
    (robot / "linked.yml").symlink_to(robot / "good.yml")  # 指向真实文件：运维意图成立，照旧算

    assert config.list_machines() == ["good", "linked"]  # 目录与断链都被排除，文件符号链接保留
    with pytest.raises(ValueError, match="存在多份机器档案"):  # good + linked（同一份文件的两个名字）
        config.resolve_machine()


def test_resolve_machine_requires_explicit_choice_when_several_profiles(config, ext_dir):
    """目录里有多份档案 → 必须显式指定（猜错会读到另一台机器的序列号 / CAN 绑定）。"""
    write_profile(ext_dir, "default", {"robot": {"name": "x"}})
    write_profile(ext_dir, "left-arm", {"robot": {"name": "y"}})

    with pytest.raises(ValueError, match="存在多份机器档案"):
        config.resolve_machine()
    with pytest.raises(ValueError, match="存在多份机器档案"):
        config.load_config("mobile_base_assembly")

    assert config.resolve_machine("left-arm") == "left-arm"  # 显式指定即可
    assert config.load_config("mobile_base_assembly", "left-arm")["robot"]["name"] == "y"


def test_resolve_machine_prefers_explicit_then_env(config, ext_dir, monkeypatch):
    """``--machine`` > 环境变量 > 唯一档案。"""
    write_profile(ext_dir, "default", {"robot": {"name": "x"}})
    write_profile(ext_dir, "other", {"robot": {"name": "y"}})

    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_MACHINE", "other")
    assert config.resolve_machine() == "other"
    assert config.resolve_machine("default") == "default"


def test_resolve_machine_rejects_invalid_explicit_name(config, ext_dir):
    """显式名字同样要过文件名校验（读写两侧都拦）。"""
    with pytest.raises(ValueError, match="机器名不合法"):
        config.resolve_machine("../escape")


@pytest.mark.parametrize("raw", [" pc16 ", " pc16", "pc16\r\n", "pc16 .yml", "pc16 .yml "])
def test_machine_name_ignores_surrounding_whitespace(config, ext_dir, raw):
    """入口（``explicit_machine``）与路径助手（``machine_path``）同口径忽略两侧空白。

    不统一的话 ``--machine " pc16 "`` 会归一到 ``pc16``，而 ``machine_path(" pc16 ")`` 却去找
    `` pc16 .yml``——同一个名字两种寻址结果。名字**中间**的空格照旧保留（``my robot`` 是合法名字）。
    """
    write_profile(ext_dir, "pc16", {"robot": {"name": "dual_piper_pc16"}})

    assert config.profile_stem(raw) == "pc16"
    assert config.explicit_machine(raw) == "pc16"
    assert config.machine_path(raw) == ext_dir / "robot" / "pc16.yml"
    assert config.profile_stem("my robot") == "my robot"


def test_list_machines_ignores_files_with_surrounding_whitespace(config, ext_dir):
    """文件名首尾带空白的档案寻址不到（入口会 strip），因此不进候选——别指望它被自动叠加。"""
    robot = ext_dir / "robot"
    robot.mkdir(exist_ok=True)
    (robot / " pc16 .yml").write_text("machine: x\n", encoding="utf-8")
    (robot / "my robot.yml").write_text("machine: y\n", encoding="utf-8")  # 中间空格合法，照旧算

    assert config.list_machines() == ["my robot"]
    assert config.resolve_machine() == "my robot"


def test_machine_name_accepts_redundant_yml_suffix(config, ext_dir):
    """``--machine pc16.yml`` 与 ``pc16`` 等价（否则会去找 ``pc16.yml.yml``，报错还看不懂）。"""
    write_profile(ext_dir, "pc16", {"robot": {"name": "dual_piper_pc16"}})

    assert config.explicit_machine("pc16.yml") == "pc16"
    assert config.machine_path("pc16.yml") == ext_dir / "robot" / "pc16.yml"
    assert config.resolve_machine("pc16.yml") == "pc16"
    assert config.load_config("mobile_base_assembly", "pc16.yml")["robot"]["name"] == "dual_piper_pc16"


@pytest.mark.parametrize("bad", ["", ".", "..", "a/b.yml", "a\\b.yml", "/abs.yml", "-x.yml", "-1"])
def test_machine_and_config_names_share_the_same_file_name_rules(config, bad):
    """机器档案名与机型配置名的文件名规则是同一套（只有报错措辞不同）。

    含以 ``-`` 开头：命令行上它会被 argparse 当成选项（``--config -x`` / ``--machine -1``），
    名字取不到就等于「文件叫什么都不能用」，所以统一在规则层拒绝。
    """
    with pytest.raises(ValueError):
        config.check_machine_name(bad)
    with pytest.raises(ValueError):
        config.check_config_name(bad)


@pytest.mark.parametrize("bad", ["..yml", "...yml"])
def test_machine_name_rejects_dot_names_produced_by_suffix_strip(config, bad):
    """剥掉 `.yml` 落成 `.` / `..` 的输入同样拒绝，且报错指向**用户输入**而不是归一结果。

    不拦的话 `profile_stem` 会交回一个自己都不接受的名字（`machine_path` 二次归一才报错，还说成
    `'.' 不合法`），「返回值已归一」的承诺就破了。
    """
    with pytest.raises(ValueError, match="归一后是"):
        config.profile_stem(bad)
    with pytest.raises(ValueError):
        config.machine_path(bad)


@pytest.mark.parametrize("bad", ["pc16.yml.yml", "x.yaml.yml"])
def test_machine_name_rejects_double_suffix(config, bad):
    """双后缀不可寻址（`list_machines` 也不列它），显式传进来要报错而不是蒙对一个文件。"""
    with pytest.raises(ValueError, match="双后缀"):
        config.profile_stem(bad)
    with pytest.raises(ValueError, match="双后缀"):
        config.machine_path(bad)


def test_machine_name_rejects_yaml_suffix_and_bare_suffix(config, ext_dir):
    """``.yaml`` 显式拒绝（与机型配置名同口径）；只有后缀的名字也拒绝（会拼出 ``.yml``）。"""
    with pytest.raises(ValueError, match="不支持 .yaml"):
        config.explicit_machine("pc16.yaml")
    with pytest.raises(ValueError, match="不支持 .yaml"):
        config.machine_path("pc16.yaml")
    with pytest.raises(ValueError, match="没有名字"):
        config.explicit_machine(".yml")


# ---- 非 yml 数据文件（重力参数）：现场副本优先，否则包内兜底 -----------------------


def test_resolve_config_file_prefers_local_copy(config, ext_dir):
    """``<根>/config/<name>`` 存在就用它——现场标的参数必须盖住包内那份。"""
    params = ext_dir / "gravity" / "piper_6dof.json"
    params.parent.mkdir()
    params.write_text("{}", encoding="utf-8")
    assert config.resolve_config_file("gravity/piper_6dof.json") == params


def test_resolve_config_file_falls_back_to_packaged(config, ext_dir):
    """没有现场副本 → 包内同名资源（源码 / 普通包安装下一定在文件系统里）。"""
    packaged = config.resolve_config_file("gravity/piper_6dof.json")
    assert packaged.is_file()
    assert packaged.parent.name == "gravity"


@pytest.mark.parametrize("bad", ["/etc/passwd", "../../etc/passwd", "gravity/../../x.json"])
def test_resolve_config_file_rejects_escaping_names(config, ext_dir, bad):
    """绝对路径 / ``..`` 直接拒绝：否则能读写配置目录（乃至包目录）之外的文件。"""
    with pytest.raises(ValueError, match="配置文件名不合法"):
        config.resolve_config_file(bad)


def test_resolve_config_file_reports_missing_file(config, ext_dir):
    """两侧都没有 → FileNotFoundError（调用方据此降级），报文里给出**两个**找过的位置。"""
    with pytest.raises(FileNotFoundError, match="gravity/nope.json"):
        config.resolve_config_file("gravity/nope.json")
