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

"""``scripts/start.sh``：离线冒烟（不碰真实硬件 / 配置）。

脚本决定「用哪份机型配置、从哪里找、把哪些参数透传出去」，解析错了表现为菜单漏项、误报配置不存在、
或交给 server 的参数与实际启动的不是同一份。这里用替身 ``uv`` 捕获它最终交给 server 的参数，钉住这几类
对外可见的规则：

- **配置名来源与写法**：位置参数 / ``--config <名>`` / ``--config=<名>`` 三种写法等价、且只向 server
  透传一份；env 优先级（含「空串 / 纯空白 = 未设置」）；空值 / 重复 / 选项样式值的用法错误（码 2），
  找不到配置（码 1）；
- **名字与根目录**：``.yaml`` / 路径成分 / ``.`` / ``..`` 的明确拒绝；两侧空白按 **Python ``str.strip()``
  的字符集**归一（含 NBSP 这类 glibc ``[[:space:]]`` 不认的字符）；运行根与实际配置目录的 ``~`` 展开；
- **参数透传**：``--machine`` / ``--host`` 等原样交给 server（脚本不镜像档案名的归一与缺档回显——那是
  server 启动清单的职责，两处镜像曾是这一族分歧的来源）；
- **菜单**：``dual_piper`` 置首、含空格的名字不被截断、非交互环境回退默认配置。
"""

import os
import subprocess
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
START = ROOT / "scripts" / "start.sh"


@pytest.fixture
def fake_uv(tmp_path):
    """替身 ``uv``：不真起服务，只回显收到的参数**及其边界**。

    用 ``printf '[%s]'`` 逐个参数打（不是 ``"$*"``）：否则单个 ``"my robot.yml"`` 与两个参数
    ``my`` / ``robot.yml`` 的输出完全一样，脚本哪天把 `"$CONFIG_NAME"` 的引号写掉也测不出来。
    """
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    uv = bin_dir / "uv"
    uv.write_text(
        '#!/bin/sh\nprintf "FAKE_UV\\n"\nfor arg in "$@"; do printf "ARG %s\\n" "$arg"; done\n',
        encoding="utf-8",
    )
    uv.chmod(0o755)
    return bin_dir


def _run(
    *args: str,
    root: Path,
    tools: Path,
    env_extra: dict | None = None,
    cfg: str | None = None,
    drop_env: tuple[str, ...] = (),
):
    env = {**os.environ, "MOTRIX_ROBOT_PIPELINE_DIR": str(root)}
    env.pop("MOTRIX_ROBOT_PIPELINE_CFG", None)
    env.pop("MOTRIX_ROBOT_PIPELINE_MACHINE", None)  # 宿主导出时会顶掉脚本的「未设 → …」回退文案
    for key in drop_env:  # 模拟服务 / 包装脚本清掉变量的形态（`HOME` 被清时 `set -u` 会炸）
        env.pop(key, None)
    env.update(env_extra or {})
    if cfg is not None:
        env["MOTRIX_ROBOT_PIPELINE_CFG"] = cfg
    env["PATH"] = os.pathsep.join([str(tools), env["PATH"]])
    return subprocess.run(
        ["bash", str(START), *args], cwd=ROOT, env=env, capture_output=True, text=True, timeout=120, input=""
    )


def _run_menu_eof(*args: str, root: Path, tools: Path) -> tuple[int, str]:
    """在**真终端**（pty）里跑脚本：菜单出现后送 Ctrl-D，返回 (退出码, 全部输出)。

    `select` 分支只有 stdin 是 tty 才进得去，普通 `subprocess` + 管道覆盖不到 EOF 形态。
    """
    import pty
    import select as select_mod

    master, slave = pty.openpty()
    env = {**os.environ, "MOTRIX_ROBOT_PIPELINE_DIR": str(root)}
    env.pop("MOTRIX_ROBOT_PIPELINE_CFG", None)
    env.pop("MOTRIX_ROBOT_PIPELINE_MACHINE", None)
    env["PATH"] = os.pathsep.join([str(tools), env["PATH"]])
    proc = subprocess.Popen(
        ["bash", str(START), *args], stdin=slave, stdout=slave, stderr=slave, env=env, cwd=ROOT, close_fds=True
    )
    os.close(slave)
    out = b""
    sent = False
    deadline = time.monotonic() + 30  # **整个循环**的截止时间：只给单次 select 设超时，提示文案一变就会无限互等
    try:
        while time.monotonic() < deadline:
            ready, _, _ = select_mod.select([master], [], [], 0.3)
            if ready:
                try:
                    chunk = os.read(master, 4096)
                except OSError:  # 从端已关闭：本进程里看不到的 EOF，不能当成失败
                    break
                if not chunk:
                    break
                out += chunk
                if not sent and "请选择".encode() in out:
                    time.sleep(0.2)
                    os.write(master, b"\x04")  # Ctrl-D = EOF
                    sent = True
            if proc.poll() is not None:
                break
    finally:
        os.close(master)
        if proc.poll() is None:  # 超时 / 异常路径也要收掉子进程，测试失败必须是有界的
            proc.kill()
        proc.wait(timeout=10)
    return proc.returncode, out.decode("utf-8", "replace")


def _available_names(done: subprocess.CompletedProcess) -> list[str]:
    """非交互回退时逐行列出的可用配置名（``    可用：<名>`` 的行，保留脚本给出的顺序）。"""
    prefix = "    可用："
    return [line[len(prefix) :] for line in done.stderr.splitlines() if line.startswith(prefix)]


_UV_PREFIX = ["run", "python", "src/server/robot_server.py"]  # 脚本 exec 的固定前缀


def _fake_uv_args(done: subprocess.CompletedProcess) -> list[str]:
    """替身 ``uv`` 实际收到的参数**数组**（保留边界：含空格的配置名是一个元素）。"""
    lines = done.stdout.splitlines()
    start = lines.index("FAKE_UV")
    return [line[len("ARG ") :] for line in lines[start + 1 :] if line.startswith("ARG ")]


def _write_model_config(root: Path, name: str = "dual_piper") -> None:
    config_dir = root / "config"
    config_dir.mkdir(parents=True, exist_ok=True)
    (config_dir / f"{name}.yml").write_text(yaml.safe_dump({"robot": {"type": "test_robot"}}), encoding="utf-8")


@pytest.mark.parametrize("flag", ["--help", "-h"])
def test_start_passes_help_through_with_default_config(fake_uv, tmp_path, flag):
    """``--help`` / ``-h`` 直接用默认配置透传给 server（不弹菜单、不需要配置名）。

    这条分支是脚本里唯一「不看运行根里有什么、也不做存在性检查」的路径（server 会自己打印参数说明），
    所以要单独钉：它一旦退化成走菜单 / 名字校验，`start.sh --help` 在没有配置的新机器上就会先失败。
    """
    root = tmp_path / "root"  # 刻意不建任何 yml

    done = _run(flag, root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "查看 server 参数说明" in done.stdout  # 走的是 --help 分支，不是菜单 / 非交互回退
    assert "非交互环境" not in done.stderr
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "test_robot.yml", flag]


def test_start_honours_config_env_var(fake_uv, tmp_path):
    """``$MOTRIX_ROBOT_PIPELINE_CFG`` 当默认机型（与 server 同一套变量）。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run(root=root, tools=fake_uv, cfg="dual_piper")

    assert done.returncode == 0, done.stderr
    assert "--config dual_piper.yml" in done.stdout
    assert "MOTRIX_ROBOT_PIPELINE_CFG=dual_piper" in done.stderr


#: Python `str.strip()` 会剥、但 glibc 的 `[[:space:]]` 不剥的字符（脚本必须自己补上）
_PYTHON_ONLY_SPACES = ["\x1c", "\x1d", "\x1e", "\x1f", "\x85", "\u00a0", "\u2007", "\u202f"]


@pytest.mark.parametrize("pad", _PYTHON_ONLY_SPACES + [" ", "\u3000", "\u2003"])
def test_start_trims_config_name_like_python_strip(fake_uv, tmp_path, pad):
    """配置名两侧空白按 **Python `str.strip()` 的字符集**归一（不只是 ASCII / locale 的 `[[:space:]]`）。

    期望值直接问 Python：脚本侧的 `trim_name` 与 `config._yml_name` 的 `str.strip()` 必须同集，否则
    `CFG="test_robot<NBSP>"` 会一侧正常、另一侧报「找不到配置」。
    """
    root = tmp_path / "root"
    _write_model_config(root)
    name = f"test_robot{pad}"
    assert name.strip() == "test_robot"  # 前提：Python 确实会剥掉这个字符

    done = _run(root=root, tools=fake_uv, cfg=name)

    assert done.returncode == 0, done.stderr
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "test_robot.yml"]


def test_start_keeps_multibyte_name_when_no_utf8_locale(fake_uv, tmp_path):
    """切不到 UTF-8 locale（老系统 / 精简镜像）时不能按字节剥名字：`°robot.yml` 必须原样可用。

    假 `locale` 让脚本看不到 C.UTF-8：`charmap` 报 ANSI_X3.4-1968、`-a` 只有 C / POSIX。此时
    extras 循环若仍按字节迭代，会剥掉 `°` 的首字节 `\\xc2`，名字变成读不出的另一个串 → 退码 1。
    """
    root = tmp_path / "root"
    _write_model_config(root, "\u00b0robot")
    locale_stub = fake_uv / "locale"
    locale_stub.write_text(
        "#!/bin/sh\n"
        'case "$1" in\n'
        "  charmap) echo ANSI_X3.4-1968 ;;\n"
        "  -a) printf 'C\\nPOSIX\\n' ;;\n"
        "  *) exit 1 ;;\n"
        "esac\n",
        encoding="utf-8",
    )
    locale_stub.chmod(0o755)

    done = _run(root=root, tools=fake_uv, cfg="\u00b0robot.yml", env_extra={"LC_ALL": "C"})

    assert done.returncode == 0, done.stderr
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "\u00b0robot.yml"]


def test_start_treats_whitespace_config_env_as_unset(fake_uv, tmp_path):
    """``$MOTRIX_ROBOT_PIPELINE_CFG`` 是纯空白 → 按「未设置」处理（与 server 侧 `strip()` 同口径）。

    不这么判会去起一个名字为空白的配置（回显 ``使用环境变量 MOTRIX_ROBOT_PIPELINE_CFG=``、随后报找不到）。
    """
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run(root=root, tools=fake_uv, cfg="  \t ")

    assert done.returncode == 0, done.stderr
    assert "使用环境变量" not in done.stderr  # 没把它当成用户给的名字
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "test_robot.yml"]


def test_start_rejects_dash_config_name_from_env(fake_uv, tmp_path):
    """env 带来的名字以 ``-`` 开头（命令行上会被当选项）→ 用法错误（码 2），不是「找不到配置」。"""
    root = tmp_path / "root"
    _write_model_config(root)
    (root / "config" / "-robot.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")

    done = _run(root=root, tools=fake_uv, cfg="-robot.yml")

    assert done.returncode == 2
    assert "配置名不能以 - 开头" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_noninteractive_falls_back_and_lists_union(fake_uv, tmp_path):
    """无位置参数、无 env、stdin 非终端 → 回退 test_robot.yml，并把「实际目录 ∪ 包内示例」列出来。"""
    root = tmp_path / "root"
    _write_model_config(root, "custom-only-local")  # 只在运行根里存在

    done = _run(root=root, tools=fake_uv)  # input="" → stdin 是管道，非 tty

    assert done.returncode == 0, done.stderr
    assert "--config test_robot.yml" in done.stdout
    # 非交互分支把 union 后的列表打到 stderr；包内示例与运行根里的本地配置都在
    assert "custom-only-local.yml" in done.stderr
    assert "dual_piper.yml" in done.stderr


@pytest.mark.parametrize(
    "extra",
    [
        ["--machine", "pc16"],
        ["--machine=pc16"],
        ["--machine", "-1"],  # 值以 - 开头也照样交给 server（它自己会拒绝）
        ["--machine", "--host", "0.0.0.0"],
        ["--host", "0.0.0.0", "--port", "8090"],
    ],
)
def test_start_passes_options_through_verbatim(fake_uv, tmp_path, extra):
    """``--machine`` / ``--host`` 等一律原样交给 server，脚本**不再**预演档案名的归一与回显。

    机器档案的归一、缺档语义与实际叠加结果都在 server（`config.profile_stem` + 启动清单）；脚本曾经
    用 shell 镜像同一套规则，每补一档就差一档（空白 / `-` / 负数 / 后缀前空白…），现在只保证「不吞掉」。
    """
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("dual_piper", *extra, root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "机器档案" not in done.stdout  # 不再有预演行
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "dual_piper.yml", *extra]


@pytest.mark.parametrize("config_args", [["--config=--host"], ["--config", "--host", "0.0.0.0"]])
def test_start_config_option_like_value_is_usage_error(fake_uv, tmp_path, config_args):
    """`--config` 的值长得像选项（两种写法）：用法错误（码 2），不是「找不到配置」。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run(*config_args, root=root, tools=fake_uv)

    assert done.returncode == 2
    assert "--config 后面要跟配置名" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_menu_eof_is_a_clean_cancel(fake_uv, tmp_path):
    """菜单里按 Ctrl-D（EOF）= 取消：明确提示 + 退码 2，而不是被补成 `.yml` 后报「找不到配置」。"""
    root = tmp_path / "root"
    _write_model_config(root)

    code, out = _run_menu_eof(root=root, tools=fake_uv)

    assert code == 2, out
    assert "未选择配置（已取消）" in out
    assert ".yml（已查" not in out  # 不要再出现「找不到配置文件 .yml」
    assert "FAKE_UV" not in out


def test_start_lists_dual_piper_first(fake_uv, tmp_path):
    """「可用：」把 dual_piper.yml 排在最前（现场最常用）。

    顺序是脚本**特意**排的：删掉 start.sh 里置首的那三行，只断言「在列表里」的用例仍然全绿，
    所以这里断言相对位置。用字典序本该更靠前的 ``aaa_local`` 当对照。
    """
    root = tmp_path / "root"
    _write_model_config(root, "aaa_local")

    done = _run(root=root, tools=fake_uv)

    names = _available_names(done)
    assert names.index("dual_piper.yml") < names.index("aaa_local.yml")
    assert names.index("dual_piper.yml") < names.index("single_piper.yml")


def test_start_option_before_bare_value_is_not_a_config_name(fake_uv, tmp_path):
    """选项在前时，裸值**不**当配置名（设计文档如此声明）：按默认机型起、裸值原样透传给 server。

    只有第一个参数不以 ``-`` 开头才算配置名——脚本无法在不复刻 server 全部选项的前提下区分
    「选项取值」与「配置名」，所以要求选项在前时改用 ``--config``。
    """
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("--host", "0.0.0.0", "dual_piper", root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "config=test_robot.yml" in done.stdout
    assert "--host 0.0.0.0 dual_piper" in done.stdout  # 原样透传：由 server 的 argparse 报用法错误


def test_start_positional_config_beats_env(fake_uv, tmp_path):
    """位置参数优先于 ``$MOTRIX_ROBOT_PIPELINE_CFG``（脚本镜像的同一分级，server 侧另有用例）。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("test_robot", root=root, tools=fake_uv, cfg="dual_piper")

    assert done.returncode == 0, done.stderr
    assert "--config test_robot.yml" in done.stdout
    assert "MOTRIX_ROBOT_PIPELINE_CFG=dual_piper" not in done.stderr  # 没走 env 分支


def test_start_echoes_copy_pasteable_command_for_spaced_name(fake_uv, tmp_path):
    r"""含空格的配置名：回显的「等价命令」必须能原样照抄（转义成 ``my\ robot.yml``）。"""
    root = tmp_path / "root"
    _write_model_config(root, "my robot")

    done = _run("my robot.yml", "--host", "0.0.0.0", root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "--config my\\ robot.yml --host 0.0.0.0" in done.stdout
    # 回显不算数：真正交给 server 的也必须是一个参数（`"$CONFIG_NAME"` 去掉引号就会变成两个）
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "my robot.yml", "--host", "0.0.0.0"]


def test_start_rejects_unknown_config(fake_uv, tmp_path):
    """配置既不在实际配置目录也不在包内示例 → 报错退出，不起服务。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("no_such_model", root=root, tools=fake_uv)

    assert done.returncode == 1
    assert "找不到配置文件" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_rejects_explicit_empty_config_name(fake_uv, tmp_path):
    """``start.sh ""`` 是用法错误（退出码 2），不能当成「未指定」静默回退到 env / 默认机型。

    与 server 的 ``--config ""`` 同口径；包装脚本把空变量展开进来时正是这个形态。
    """
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("", root=root, tools=fake_uv)

    assert done.returncode == 2, done.stderr
    assert "配置名不能为空" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_missing_config_exits_1_even_without_local_yml(fake_uv, tmp_path):
    """运行根还没有任何 yml 时，报错分支的退出码仍是 1（不是 ``ls`` 失败带出来的 2）。

    回归：列可用配置曾用 ``ls *.yml``，glob 落空时 ls 退出 2、``pipefail`` 把它变成脚本退出码，
    与「用法错误 = 2、找不到配置 = 1」的约定漂移（新机器首次部署打错名字正是这个形态）。
    """
    root = tmp_path / "empty-root"  # 连 config 目录都没有

    done = _run("no_such_model", root=root, tools=fake_uv)

    assert done.returncode == 1, done.stderr
    assert "找不到配置文件" in done.stderr
    assert "test_robot.yml" in done.stderr  # 包内示例仍列出来（可用配置提示没丢）
    assert "FAKE_UV" not in done.stdout


@pytest.mark.parametrize("name", ["dual_piper.yaml", "../evil.yml", "sub/model.yml", ".", ".."])
def test_start_rejects_unsupported_config_names(fake_uv, tmp_path, name):
    """``.yaml``、含路径成分、``.`` / ``..`` 明确拒绝（口径与 ``config.check_config_name`` 一致）。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run(name, root=root, tools=fake_uv)

    assert done.returncode == 2
    assert "不支持 .yaml" in done.stderr or "不能含路径分隔符" in done.stderr or "不能是 . 或 .." in done.stderr
    assert "FAKE_UV" not in done.stdout


@pytest.mark.parametrize("option_form", [["--config", "dual_piper"], ["--config=dual_piper"]])
def test_start_accepts_config_option_form(fake_uv, tmp_path, option_form):
    """``--config <名>`` / ``--config=<名>`` 与位置参数等价，且**只**透传一份 ``--config``。

    两个都传会让 argparse 取最后一个：清单 / 校验看的是脚本补的那份，实际起的是另一台机器人。
    """
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run(*option_form, "--host", "0.0.0.0", root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "config=dual_piper.yml" in done.stdout
    # 交给 server 的 --config 只有一份（脚本补的那份与用户给的那份不能同时出现），且取值仍是一个参数
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "dual_piper.yml", "--host", "0.0.0.0"]


def test_start_rejects_config_given_twice(fake_uv, tmp_path):
    """位置参数与 ``--config`` 同时给 → 用法错误（不猜哪个生效）。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("dual_piper", "--config", "test_robot", root=root, tools=fake_uv)

    assert done.returncode == 2
    assert "配置名只写一次" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_rejects_config_option_without_value(fake_uv, tmp_path):
    """``--config`` 后面缺值 → 用法错误，不能当成「没指定」去弹菜单 / 回退默认机型。"""
    root = tmp_path / "root"
    _write_model_config(root)

    done = _run("--config", root=root, tools=fake_uv)

    assert done.returncode == 2
    assert "--config 后面要跟配置名" in done.stderr
    assert "FAKE_UV" not in done.stdout


def test_start_menu_keeps_config_names_with_spaces(fake_uv, tmp_path):
    """非交互回退时列出的可用配置名不被截断（配置名允许含空格，只禁止路径成分）。"""
    root = tmp_path / "root"
    _write_model_config(root)
    _write_model_config(root, "my robot")

    done = _run(root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    # 逐行列出：`my robot.yml` 必须独占一行，不能与相邻名字用空格拼成一片
    assert "my robot.yml" in _available_names(done)


def test_start_menu_lists_dot_prefixed_config(fake_uv, tmp_path):
    """点号开头的合法配置名（`.lab.yml`）也要进菜单 /「可用」——server 能装载它，缺了就是口径差。

    bash 的 `*.yml` 默认不匹配点号开头的文件（Python 的 `Path.glob` 会），所以枚举要开 `dotglob`。
    """
    root = tmp_path / "root"
    _write_model_config(root, ".lab")

    menu = _run(root=root, tools=fake_uv)
    direct = _run(".lab", root=root, tools=fake_uv)

    assert direct.returncode == 0, direct.stderr
    assert ".lab.yml" in _available_names(menu)
    assert _fake_uv_args(direct) == [*_UV_PREFIX, "--config", ".lab.yml"]


def test_start_menu_skips_names_padded_with_python_only_space(fake_uv, tmp_path):
    """文件名首部带 NBSP：server 会 strip 成另一个名字，所以不进菜单 /「可用」（与 `trim_name` 同字符集）。"""
    root = tmp_path / "root"
    _write_model_config(root)
    (root / "config" / "\u00a0padded.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")

    done = _run(root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    assert "\u00a0padded.yml" not in _available_names(done)


def test_start_menu_skips_names_with_newline(fake_uv, tmp_path):
    """名字中间含换行的文件在行协议下不可寻址（会把自己拆成两个条目）→ 不进菜单 /「可用」。"""
    root = tmp_path / "root"
    _write_model_config(root)
    (root / "config" / "a\nb.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")

    done = _run(root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    names = _available_names(done)
    assert "dual_piper.yml" in names
    assert not any("\n" in name or name in {"a", "b.yml"} for name in names)


def test_start_menu_skips_unaddressable_config_names(fake_uv, tmp_path):
    """首尾带空白 / 以 ``-`` 开头的文件名不进菜单与「可用」：main 侧会 strip 或拒绝，选中即失败。"""
    root = tmp_path / "root"
    _write_model_config(root)
    config_dir = root / "config"
    (config_dir / " leading.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")
    (config_dir / "-dash.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")
    (config_dir / "back\\slash.yml").write_text("robot:\n  type: test_robot\n", encoding="utf-8")

    done = _run(root=root, tools=fake_uv)

    assert done.returncode == 0, done.stderr
    names = _available_names(done)
    assert "dual_piper.yml" in names
    assert " leading.yml" not in names
    assert "-dash.yml" not in names
    assert "back\\slash.yml" not in names  # 含反斜杠：`_check_file_name` 与脚本校验都拒绝


def test_start_expands_tilde_in_root_dir(fake_uv, tmp_path):
    """根目录写 ``~/rt`` 时按 ``$HOME`` 展开（配置层 expanduser 的同一口径）。

    配置名用**只存在于运行根**的 ``custom``：否则包内示例会让存在性检查无论如何都通过，
    展开逻辑回归时用例也不失败。
    """
    home = tmp_path / "home"
    _write_model_config(home / "rt", "custom")

    done = _run(
        "custom",
        root=home,
        tools=fake_uv,
        env_extra={"HOME": str(home), "MOTRIX_ROBOT_PIPELINE_DIR": "~/rt"},
    )

    assert done.returncode == 0, done.stderr
    assert "--config custom.yml" in done.stdout
    # 存在性检查用的是展开后的根：`custom.yml` 只在 `~/rt/config` 下，展开失败就会退码 1
    assert "找不到配置文件" not in done.stderr


def test_start_expands_tilde_without_home_env(fake_uv, tmp_path):
    """``HOME`` 被清掉时仍能展开 ``~``：按 passwd 解析（Python 的 ``Path.expanduser()`` 同口径）。

    直接读 ``$HOME`` 在 ``set -u`` 下会让整个脚本退出——连 ``--help`` 都挡住。这里用一个假 ``getent``
    固定家目录，断言配置确实从展开后的根里找到。
    """
    home = tmp_path / "home"
    _write_model_config(home / "rt", "custom")
    getent = fake_uv / "getent"
    getent.write_text(f'#!/bin/sh\necho "$1:x:1000:1000::{home}:/bin/sh"\n', encoding="utf-8")
    getent.chmod(0o755)

    done = _run(
        "custom",
        root=home,
        tools=fake_uv,
        env_extra={"MOTRIX_ROBOT_PIPELINE_DIR": "~/rt"},
        drop_env=("HOME",),
    )

    assert done.returncode == 0, done.stderr
    assert _fake_uv_args(done) == [*_UV_PREFIX, "--config", "custom.yml"]


def test_start_expands_tilde_with_empty_home_like_python(fake_uv, tmp_path, monkeypatch):
    """``HOME=""``（已设置但为空）不是「未设置」：Python 把 ``~/rt`` 展开成 ``/rt``，脚本必须同口径。

    拿 passwd 家目录去替换的话，脚本预检 `<passwd-home>/rt/config`，而 server 实际读 `/rt/config`
    ——预检通过却起不来，或者读到另一份现场配置。
    """
    fake_home = tmp_path / "fakehome"
    getent = fake_uv / "getent"
    getent.write_text(f'#!/bin/sh\necho "$1:x:1000:1000::{fake_home}:/bin/sh"\n', encoding="utf-8")
    getent.chmod(0o755)

    monkeypatch.setenv("HOME", "")
    expected = os.path.join(os.path.expanduser("~/rt"), "config")  # 期望值直接问 Python，不手写常量
    done = _run(
        "nope",
        root=tmp_path,
        tools=fake_uv,
        env_extra={"MOTRIX_ROBOT_PIPELINE_DIR": "~/rt", "HOME": ""},
    )

    assert done.returncode == 1
    assert f"（已查 {expected}" in done.stderr
    assert str(fake_home) not in done.stderr  # 不能偷偷用 passwd 家目录


def test_start_expands_bare_tilde_with_empty_home_like_python(fake_uv, tmp_path, monkeypatch):
    """``HOME=""`` 时裸 ``~`` 的展开结果与 ``os.path.expanduser`` **实测一致**，且不用 passwd 家目录。

    期望值直接问 Python，而不是手写常量：`posixpath.expanduser` 末尾是 ``(userhome + path[i:]) or root``
    ——空 ``HOME`` 下裸 ``~`` 拼出空串，于是回落成 ``/``（不是 cwd）。
    """
    fake_home = tmp_path / "fakehome"
    getent = fake_uv / "getent"
    getent.write_text(f'#!/bin/sh\necho "$1:x:1000:1000::{fake_home}:/bin/sh"\n', encoding="utf-8")
    getent.chmod(0o755)

    monkeypatch.setenv("HOME", "")
    expected = os.path.join(os.path.expanduser("~"), "config")
    done = _run("nope", root=tmp_path, tools=fake_uv, env_extra={"MOTRIX_ROBOT_PIPELINE_DIR": "~", "HOME": ""})

    assert done.returncode == 1
    assert f"（已查 {expected}" in done.stderr
    assert str(fake_home) not in done.stderr


def test_start_expands_tilde_user_form(fake_uv, tmp_path):
    """``~user/...`` 也展开（配置层 expanduser 会展开，脚本侧同口径；用假 ``getent`` 固定家目录）。"""
    home = tmp_path / "alice-home"
    _write_model_config(home / "rt", "custom")
    getent = fake_uv / "getent"
    getent.write_text(f'#!/bin/sh\necho "alice:x:1000:1000::{home}:/bin/sh"\n', encoding="utf-8")
    getent.chmod(0o755)

    done = _run(
        "custom",
        root=home,
        tools=fake_uv,
        env_extra={"MOTRIX_ROBOT_PIPELINE_DIR": "~alice/rt"},
    )

    assert done.returncode == 0, done.stderr
    assert "--config custom.yml" in done.stdout


@pytest.mark.parametrize("getent_exit", [2, 127])
def test_start_survives_unresolvable_tilde_user(fake_uv, tmp_path, getent_exit):
    """``~user`` 查不到家目录（用户不存在 / 系统没有 getent）→ 照常走到存在性检查并报「找不到配置」。

    钉住的是**可诊断性**：失败要说清「哪个路径下没有配置」，而不是无输出的静默退出。
    """
    getent = fake_uv / "getent"
    getent.write_text(f"#!/bin/sh\nexit {getent_exit}\n", encoding="utf-8")
    getent.chmod(0o755)

    done = _run(
        "custom",
        root=tmp_path / "unused",
        tools=fake_uv,
        env_extra={"MOTRIX_ROBOT_PIPELINE_DIR": "~alice/rt"},
    )

    assert done.returncode != 0
    assert "找不到配置文件" in done.stderr  # 报的是「路径不存在」，不是无输出的静默中断
