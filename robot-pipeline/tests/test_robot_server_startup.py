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

"""robot server 的启动路径：**导入无副作用**、只构建一次、配置名来源与启动清单。

回归点（都在现场输出里直接可见）：

- 导入 ``server.robot_server`` 不该构建 app：曾经在模块级写 ``app = build_app()``，与 ``main()``
  里按 ``--config`` 的二次构建叠加 → 启动日志 / 采集器初始化各打两遍、配置白读一遍
  （丢弃的那份也已经建过 robot / collector，将来构造函数里接硬件就是双开）；
- 配置名优先级：``--config`` > ``$MOTRIX_ROBOT_PIPELINE_CFG`` > ``test_robot.yml``
  （文档曾写 ``$ROBOT_SERVER_CFG``，代码里并不读——现场会静默起成虚拟机器人）；env 空串 / 纯空白按
  「未设置」，命令行显式空值则是用法错误；
- 启动清单给出**实际生效**的配置文件路径与**绝对**落盘目录（相对路径按启动时 cwd 解析），机器档案行
  复用同一次解析结果，``WARNING`` / ``ERROR`` 下整段被抑制；
- argparse 不接受 ``--conf`` 这类前缀缩写（否则能绕过 ``start.sh`` 的「配置名只写一次」守卫）。
"""

import importlib
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

_REPO_ROOT = Path(__file__).resolve().parents[2]  # 仓库根（robot-pipeline/tests → 上两级）
_RPH_SRC = _REPO_ROOT / "robot-pipeline" / "src"


@pytest.fixture(scope="module")
def server():
    """导入 robot-pipeline 的 ``server.robot_server``（离线：``test_robot`` 不需要硬件 SDK）。"""
    if str(_RPH_SRC) not in sys.path:
        sys.path.insert(0, str(_RPH_SRC))
    return importlib.import_module("server.robot_server")


def _run_in_rph_src(code: str, tmp_path: Path) -> subprocess.CompletedProcess:
    """在 robot-pipeline/src 的项目口径下跑一段脚本（配置根与 cwd 都指向临时目录，防污染仓库）。

    ``cwd`` 必须一起挪走：``collector.save_dir`` 是相对路径（``./data/...``），真实构建 env 的用例
    会在 cwd 下建目录——留在 ``robot-pipeline/src`` 就会往源码树里扔 ``data/``。
    """
    env = {
        **os.environ,
        # robot-pipeline/src（config / env / server / robot）与仓库 src（motrix_edge 契约）都要在路径上
        "PYTHONPATH": os.pathsep.join([str(_RPH_SRC), str(_REPO_ROOT / "src")]),
        "MOTRIX_ROBOT_PIPELINE_DIR": str(tmp_path / "root"),
    }
    # 宿主（部署机）导出的名字变量会透传进子进程：非法值（`a/b` / `pc16.yml.yml`）会让被调用例在
    # 与自身无关的环节失败。与 test_start_script._run 同口径清掉。
    env.pop("MOTRIX_ROBOT_PIPELINE_CFG", None)
    env.pop("MOTRIX_ROBOT_PIPELINE_MACHINE", None)
    return subprocess.run(
        [sys.executable, "-c", code],
        cwd=tmp_path,
        env=env,
        capture_output=True,
        text=True,
        timeout=120,
    )


def test_import_builds_nothing(tmp_path):
    """导入即无副作用：不打启动清单、不建 env / app（模块级 ``app`` 已改惰性构建）。"""
    done = _run_in_rph_src("import server.robot_server", tmp_path)

    assert done.returncode == 0, done.stderr
    assert done.stdout == "", f"导入就产生了输出：{done.stdout!r}"


def test_main_builds_app_exactly_once(tmp_path):
    """``python src/server/robot_server.py --config X`` 只构建一次（回归：曾构建两次）。"""
    code = "\n".join(
        [
            "import sys",
            "import server.robot_server as srv",
            "orig = srv.load_config_resolved",
            "calls = []",
            "def counting(name, machine=None):",
            "    calls.append(name)",
            "    return orig(name, machine)",
            "srv.load_config_resolved = counting",  # 每次 build_app 恰好调用一次
            "srv.serve = lambda app, host=None, port=None: None",  # 不起 uvicorn
            'sys.argv = ["robot_server.py", "--config", "test_robot"]',
            "srv.main()",
            'print("BUILD_COUNT", len(calls), calls)',
        ]
    )
    done = _run_in_rph_src(code, tmp_path)

    assert done.returncode == 0, done.stderr
    assert "BUILD_COUNT 1 ['test_robot']" in done.stdout, done.stdout


def test_main_rejects_option_abbreviation(tmp_path):
    """``--conf`` 这类前缀缩写必须报用法错误。

    否则 argparse 会把它当成第二个 ``--config``（取最后一个），`start.sh dual_piper --conf x` 就绕过了
    脚本的「配置名只写一次」守卫，清单与实际启动的机器人不是同一个。
    """
    code = "\n".join(
        [
            "import sys",
            "import server.robot_server as srv",
            'sys.argv = ["robot_server.py", "--conf", "test_robot"]',
            "srv.main()",
        ]
    )
    done = _run_in_rph_src(code, tmp_path)

    assert done.returncode == 2, (done.returncode, done.stderr)
    assert "unrecognized arguments: --conf test_robot" in done.stderr
    assert "BUILD" not in done.stdout  # 在 build / 起服务之前就退出


def test_app_attribute_is_built_lazily_and_cached(server, monkeypatch):
    """``uvicorn server.robot_server:app``：取属性时才建，且缓存（重复取值不重建）。"""
    built = []

    def fake_build(*args, **kwargs):
        built.append(args)
        return SimpleNamespace(state=SimpleNamespace())

    # 先换 build_app：delattr 要先探测属性是否存在，探测会命中模块 ``__getattr__``，
    # 那时若还是真 build_app 就会按进程环境真建一份（开发者导出了 MOTRIX_ROBOT_PIPELINE_CFG 时
    # 可能去 import 硬件 SDK）。
    monkeypatch.setattr(server, "build_app", fake_build)
    # 用 delitem 而非 delattr：后者要先 getattr 探测，探测本身就会触发 __getattr__ 构建一次
    monkeypatch.delitem(server.__dict__, "app", raising=False)
    try:
        assert server.app is server.app  # 两次取值同一实例
        assert len(built) == 1
    finally:
        # ``__getattr__`` 会把 fake app 写回模块全局；删一次，别把替身泄漏给同进程的后续用例
        server.__dict__.pop("app", None)


def test_whitespace_config_env_is_treated_as_unset(server, monkeypatch, tmp_path):
    """``MOTRIX_ROBOT_PIPELINE_CFG`` 纯空白 = 未设置（机器档案名链与 start.sh 都这么判）。

    不这么判的话直连 server 会抛「机型配置名不合法」，而同一 env 走 start.sh 却正常起默认机型。
    """
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_CFG", "   ")
    monkeypatch.setattr(server, "get_env", lambda cfg: object())
    monkeypatch.setattr(
        server, "create_app", lambda env, host=None, port=None: SimpleNamespace(state=SimpleNamespace())
    )
    seen: list[str] = []
    original = server.load_config_resolved
    monkeypatch.setattr(
        server, "load_config_resolved", lambda name, machine=None: (seen.append(name), original(name, machine))[1]
    )

    server.build_app()

    assert seen == ["test_robot.yml"]  # 纯空白没被当配置名


def test_explicit_empty_config_is_a_usage_error(server, monkeypatch, tmp_path):
    """``--config ""`` 不能静默回退到 env / 默认机型（那会启动另一台机器人），要与 ``--machine ""`` 同口径。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_CFG", "test_robot.yml")

    with pytest.raises(ValueError, match="机型配置名不合法"):
        server.build_app("")


def test_build_app_resolves_machine_once(server, monkeypatch, tmp_path):
    """档案解析只做一次：清单显示的档案就是实际合并的那份（不再各扫一遍目录）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE", raising=False)
    robot = tmp_path / "root" / "config" / "robot"
    robot.mkdir(parents=True)
    (robot / "default.yml").write_text("robot:\n  name: from-profile\n", encoding="utf-8")
    # 关键场景：加载时没叠加任何档案（返回 None），但目录里此刻有一份——清单必须如实报「无档案」，
    # 不能自己再扫一遍目录、把一个并没有合并进去的档案显示成已生效（这正是重复解析的分歧窗口）。
    monkeypatch.setattr(server, "load_config_resolved", lambda name, machine=None: ({"server": {}}, None))
    monkeypatch.setattr(server, "get_env", lambda cfg: object())
    monkeypatch.setattr(
        server, "create_app", lambda env, host=None, port=None: SimpleNamespace(state=SimpleNamespace())
    )
    notes: list[str] = []
    monkeypatch.setattr(server, "_machine_note", lambda m: (notes.append(m), m)[1])

    server.build_app()

    assert notes == [None], "清单只显示加载时实际叠加的档案，不自己再解析一次"
    assert (robot / "default.yml").is_file()  # 目录里确实有一份（旧实现会把它显示成已生效）


@pytest.mark.parametrize("bad", [5, True, ["INFO"]])
def test_build_app_rejects_non_string_info_level(server, monkeypatch, tmp_path, bad):
    """档案里把 ``INFO_LEVEL`` 写成非字符串 → 带键名的 ValueError（不是 `.upper()` 的裸 AttributeError）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.setattr(server, "load_config_resolved", lambda name, machine=None: ({"INFO_LEVEL": bad}, None))

    with pytest.raises(ValueError, match="INFO_LEVEL 必须是字符串"):
        server.build_app()


def test_config_module_has_no_compat_aliases():
    """旧的 ``ROOT_DIR_ENV`` / ``DEFAULT_ROOT_DIR_NAME`` 别名已删（无调用方），与删除 ``DEFAULT_CONFIG_FILES`` 一致。"""
    config_mod = importlib.import_module("config")

    for name in ("ROOT_DIR_ENV", "DEFAULT_ROOT_DIR_NAME", "DEFAULT_CONFIG_FILES"):
        assert not hasattr(config_mod, name)
        assert name not in config_mod.__all__


@pytest.mark.parametrize("bad", [[1, 2], "hello", 5, False])
def test_build_app_rejects_non_mapping_server_section(server, monkeypatch, tmp_path, bad):
    """``server: [1, 2]`` 这类真值非映射：带键名 ValueError，不在清单打完后再抛裸 AttributeError。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.setattr(server, "_log_startup", lambda *args: None)  # 只测 server 段的加固
    monkeypatch.setattr(server, "load_config_resolved", lambda name, machine=None: ({"server": bad}, None))

    with pytest.raises(ValueError, match="server 段必须是映射"):
        server.build_app()


def test_config_name_precedence(server, monkeypatch, tmp_path):
    """``--config`` > ``$MOTRIX_ROBOT_PIPELINE_CFG`` > ``test_robot.yml``。"""
    # 钉住运行根：否则启动清单会去列真实 <cwd>/motrix-robot-pipeline 下的档案
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE", raising=False)
    seen: list[str] = []
    monkeypatch.setattr(
        server, "load_config_resolved", lambda name, machine=None: (seen.append(name), ({"server": {}}, None))[1]
    )
    monkeypatch.setattr(server, "get_env", lambda cfg: object())
    monkeypatch.setattr(
        server, "create_app", lambda env, host=None, port=None: SimpleNamespace(state=SimpleNamespace())
    )

    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_CFG", "dual_piper")
    server.build_app()
    assert seen[-1] == "dual_piper"

    server.build_app("single_piper")
    assert seen[-1] == "single_piper"  # 显式参数优先于环境变量

    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_CFG")
    server.build_app()
    assert seen[-1] == "test_robot.yml"  # 兜底：虚拟机器人（无硬件，最安全）


def test_robot_note_lists_wiring(server):
    note = server._robot_note(
        {
            "type": "dual_piper_robot",
            "ports": {"left": "left", "right": "right", "left_master": "m_left", "right_master": "m_right"},
            "cameras": {"cam_head": "1", "cam_left_wrist": "2", "cam_right_wrist": "3"},
            "gravity": {"enabled": True, "alpha": 1.0, "t_ff_limit": 16.0},
        }
    )

    assert note == (
        "dual_piper_robot（DualPiperRobot） | ports 4 路 | cameras 3 路 | gravity α=1.0 / t_ff_limit=16.0 N·m"
    )


def test_robot_note_uses_gravity_defaults_when_section_is_present(server):
    assert server._robot_note({"type": "test_robot", "gravity": {}}) == (
        "test_robot（TestRobot） | gravity α=1.0 / t_ff_limit=16.0 N·m"
    )


def test_robot_note_marks_arm_overrides_without_importing_robot_class(server):
    note = server._robot_note(
        {
            "type": "dual_piper_robot",
            "gravity": {
                "enabled": False,
                "arms": {"left": {"enabled": True, "alpha": 0.5}},
            },
        }
    )

    assert note == ("dual_piper_robot（DualPiperRobot） | gravity common disabled | gravity arms overrides 1")


@pytest.mark.parametrize(
    ("robot_cfg", "match"),
    [
        ({"type": 5}, "robot.type 必须是字符串"),
        ({"type": ["x"]}, "robot.type 必须是字符串"),
        ({"type": "test_robot", "ports": 5}, "robot.ports 必须是映射"),
        ({"type": "test_robot", "cameras": ["cam"]}, "robot.cameras 必须是映射"),
        # falsy 非 None 也算写错（`or {}` 会把它静默换成默认，类型错就查不出来了）
        ({"type": "test_robot", "ports": []}, "robot.ports 必须是映射"),
        ({"type": "test_robot", "cameras": 0}, "robot.cameras 必须是映射"),
        ({"type": "test_robot", "gravity": {"enabled": "false"}}, "robot.gravity.enabled 必须是布尔值"),
        ({"type": "test_robot", "gravity": {"alpha": "0.5"}}, "robot.gravity.alpha 必须是数字"),
        ({"type": "test_robot", "gravity": {"t_ff_limit": True}}, "robot.gravity.t_ff_limit 必须是数字"),
        ({"type": "test_robot", "gravity": {"arms": []}}, "robot.gravity.arms 必须是映射"),
        ({"type": 0}, "robot.type 必须是字符串"),
        ({"type": []}, "robot.type 必须是字符串"),
    ],
)
def test_robot_note_rejects_value_level_type_errors(server, robot_cfg, match):
    """段内值类型写错也带键名报，不留给 ``join`` / 注册表查询抛裸 ``TypeError``。"""
    with pytest.raises(ValueError, match=match):
        server._robot_note(robot_cfg)


def test_machine_note_reports_applied_profile_path(server, monkeypatch, tmp_path):
    """档案真的叠加了：清单给 ``<名>（档案 <路径>）``——这是现场唯一能确认「加载了哪份档案」的行。"""
    root = tmp_path / "root"
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(root))
    robot = root / "config" / "robot"
    robot.mkdir(parents=True)
    (robot / "pc16.yml").write_text("robot:\n  name: from-profile\n", encoding="utf-8")

    assert server._machine_note("pc16") == f"pc16（档案 {robot / 'pc16.yml'}）"


def test_machine_note_says_which_env_name_was_ignored(server, monkeypatch):
    """env 给了名字但没匹配上：清单要说出那个名字，不能只写「无档案 → 按机型默认」。

    这正是「以为加载了档案」最难查的一侧：现场看到的是「这台机器没配档案」，而真实原因是
    ``$MOTRIX_ROBOT_PIPELINE_MACHINE`` 写了个不存在的名字（server 静默不叠加）。
    """
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_MACHINE", " typo-name ")
    assert server._machine_note(None) == (
        "（无档案 → 按机型默认；MOTRIX_ROBOT_PIPELINE_MACHINE=typo-name 未匹配，已忽略）"
    )

    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE")
    assert server._machine_note(None) == "（无档案 → 按机型默认）"  # 压根没给名字：保持原样


def test_robot_note_rejects_explicit_null_section(server):
    """档案里写一行 `robot:` 会把整段抹成 None（深合并对非映射整体替换）：带键名报错，不留裸 AttributeError。"""
    with pytest.raises(ValueError, match="robot 段必须是映射"):
        server._robot_note(None, present=True)
    # 段缺失（机型配置本身写坏、没有 robot）：清单显示 "-"，随后 get_env → get_robot 在
    # `robot_config.get("type")` 处抛 AttributeError——这是本 MR **之前**就有的路径，不在本层加固范围
    # （档案抹段已由上面那条显式 null 的用例拦下，不会走到这里）
    assert server._robot_note(None, present=False) == "-"


@pytest.mark.parametrize("bad", [["act_mcap"], "test_robot", 3, False])
def test_robot_note_rejects_non_mapping_section(server, bad):
    """``robot:`` 整段写成列表 / 标量 → 带键名的 ValueError（与 ``collector`` 段同口径）。"""
    with pytest.raises(ValueError, match="robot 段必须是映射"):
        server._robot_note(bad)


def test_robot_note_omits_absent_wiring(server):
    """没有接线 / 前馈的机型（如 test_robot）只报类型与实现类，不留空占位。"""
    assert server._robot_note({"type": "test_robot"}) == "test_robot（TestRobot）"


def test_collector_note_resolves_absolute_save_dir(server, tmp_path, monkeypatch):
    """落盘目录给绝对路径：相对路径按启动时 cwd 解析（docker 里 cwd 与挂载不同，最容易看错）。"""
    monkeypatch.chdir(tmp_path)
    note = server._collector_note({"save_dir": "./data/test_robot", "image_format": "jpeg"})

    assert note == (
        f"save_dir={(tmp_path / 'data' / 'test_robot').resolve()} | image_format=jpeg（MCAP 落盘；配置值 jpeg）"
    )


def test_collector_note_reports_real_output_format_not_config_value(server, tmp_path, monkeypatch):
    """``image_format`` 只报**实际输出编码**：配置写 ``raw`` 也照收，但落盘恒为 JPEG。

    把配置值当「生效值」回显会让现场误以为关掉了有损压缩（见 ``ActMcapCollector`` 的写块）。
    """
    monkeypatch.chdir(tmp_path)
    note = server._collector_note({"save_dir": "./data/x", "image_format": "raw"})

    assert "image_format=jpeg（MCAP 落盘；配置值 raw）" in note


@pytest.mark.parametrize("bad", [False, 0, [], {}])
def test_collector_save_dir_rejects_non_path_values(server, bad):
    """``save_dir: false / 0 / []`` 是写错的配置：报错而不是静默把数据落到 ``./data``。"""
    with pytest.raises(ValueError, match="collector.save_dir 必须是路径字符串"):
        server.resolve_save_dir({"save_dir": bad})
    with pytest.raises(ValueError, match="collector.save_dir 必须是路径字符串"):
        server._collector_note({"save_dir": bad})


@pytest.mark.parametrize("bad", [["act_mcap"], "act_mcap", 3, False, 0, [], ""])
def test_collector_section_must_be_mapping(server, bad):
    """``collector:`` 整段写成列表 / 标量 / falsy 值 → 带键名的 ValueError（不是 ``'list' has no attribute 'get'``）。

    启动照样 fail-fast，但报错必须指得出是哪一段写错了；启动清单与 collector 走同一函数，报错点一致。
    falsy 非 ``None``（``false`` / ``0`` / ``[]`` / ``""``）同样报错是**有意**的：``BaseEnv`` 的
    ``BaseEnv`` 按**键**补缺省会把这些 falsy 段当成「没配」照常跑；清单先于 ``get_env`` 执行把它们拦下。
    """
    match = "collector 段必须是映射"
    with pytest.raises(ValueError, match=match):
        server.resolve_save_dir(bad)
    with pytest.raises(ValueError, match=match):
        server._collector_note(bad)


@pytest.mark.parametrize("collector_cfg", [{}, {"save_dir": None}, {"save_dir": ""}, {"save_dir": "   "}])
def test_collector_note_agrees_with_collector_on_empty_save_dir(server, tmp_path, monkeypatch, collector_cfg):
    """清单与 collector 同口径：缺键 / 显式 null / 空串都落到 ``./data``（同一输入比对两侧）。"""
    monkeypatch.chdir(tmp_path)
    from collector.mcap_collector import ActMcapCollector

    actual = ActMcapCollector(dict(collector_cfg))._save_dir.resolve()  # collector 存相对路径，清单报绝对

    assert server._collector_note(collector_cfg).startswith(f"save_dir={actual}")


def test_collector_note_does_not_expand_tilde(server, tmp_path, monkeypatch):
    """``~`` 不展开：collector 落盘也不展开（``Path('~/x')``），清单必须报同一个目录。"""
    monkeypatch.chdir(tmp_path)
    note = server._collector_note({"save_dir": "~/data"})

    assert note.startswith(f"save_dir={tmp_path / '~' / 'data'}")


def test_startup_block_reports_effective_paths(server, capsys, tmp_path, monkeypatch):
    """启动清单：config 行给实际读到的文件，各行标签对齐（现场一眼能扫）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE", raising=False)
    cfg, applied = server.load_config_resolved("test_robot")

    server._log_startup("test_robot", applied, cfg, "INFO")
    out = capsys.readouterr().out

    assert "robot process server 启动" in out
    assert f"config    {server.config_source('test_robot')}" in out
    assert not (tmp_path / "root" / "config" / "test_robot.yml").exists()
    assert "machine   " in out and "（无档案 → 按机型默认）" in out
    assert "robot     test_robot（TestRobot）" in out
    assert "runtime   multistream" in out
    assert "log       INFO" in out
    assert "collect   save_dir=/" in out  # 绝对路径


def test_runtime_note_reports_effective_multistream_schedule(server):
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}

    note = server._runtime_note(
        {
            "enabled": True,
            "control_hz": 100,
            "follower_state_hz": 100,
            "leader_read_hz": 30,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        }
    )

    assert note == "multistream | control=100Hz | state=100Hz | leader=30Hz | cameras=head=30Hz, wrist=30Hz"


def test_runtime_note_reuses_env_default_rate_resolution(server):
    note = server._runtime_note({"enabled": True, "control_hz": 20})

    assert note == "multistream | control=20Hz | state=20Hz | leader=20Hz | cameras=auto (see /v1/health)"


def test_runtime_note_omitted_streams_does_not_guess_camera_names(server):
    note = server._runtime_note({})

    assert note == "multistream | control=30Hz | state=30Hz | leader=30Hz | cameras=auto (see /v1/health)"


def test_runtime_note_rejects_explicit_null_streams(server):
    with pytest.raises(ValueError, match="streams must be a mapping"):
        server._runtime_note(None)


def test_runtime_note_reuses_strict_stream_schema(server):
    with pytest.raises(ValueError, match="streams contains unknown keys"):
        server._runtime_note({"enabled": True, "contrl_hz": 100})


def test_app_attribute_built_once_under_concurrent_first_access(server, monkeypatch):
    """两个线程同时首次取 ``app``：加锁前后只建一份（否则真机会双开 robot / collector）。"""
    import threading
    import time

    built = []
    lock = threading.Lock()

    def slow_build(*args, **kwargs):
        time.sleep(0.05)  # 让两个线程一定重叠在「查缺失 → 构建」的窗口里
        with lock:
            built.append(args)
        return SimpleNamespace(state=SimpleNamespace())

    monkeypatch.setattr(server, "build_app", slow_build)
    monkeypatch.delitem(server.__dict__, "app", raising=False)
    try:
        got = []
        threads = [threading.Thread(target=lambda: got.append(server.app)) for _ in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        assert len(built) == 1
        assert all(item is got[0] for item in got)
    finally:
        server.__dict__.pop("app", None)


@pytest.mark.parametrize("level", ["WARNING", "ERROR"])
def test_startup_block_hidden_from_warning_up(server, capsys, tmp_path, monkeypatch, level):
    """清单全部以 INFO 输出：``INFO_LEVEL`` 设成 WARNING / ERROR 时整段不打（文档同此措辞）。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "root"))
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_MACHINE", raising=False)

    set_log_level = server.set_log_level
    try:
        server._log_startup("test_robot", None, {}, set_log_level(level))
        assert capsys.readouterr().out == ""
    finally:
        set_log_level("INFO")  # 进程内级别是全局状态：**无条件**还原，断言失败也不能把它留在 WARNING
