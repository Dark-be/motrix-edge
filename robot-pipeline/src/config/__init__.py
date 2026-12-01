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

"""robot server 运行目录、配置加载与机器档案。

``MOTRIX_ROBOT_PIPELINE_DIR`` 指定运行根目录，未设置时使用
``<cwd>/motrix-robot-pipeline``：

    <根>/
    <根>/config/<model>.yml          现场机型配置
    <根>/config/robot/<machine>.yml  机器差异档案
    <根>/logs/                       日志

读取时现场机型配置优先，否则使用包内只读示例，再深合并机器档案。**本模块只读**：不创建目录、
不写文件——档案可手写（格式见 ``wiki/design/robot_pipeline_machine_profile.md`` 的「机器档案的内容
契约」），探测 / 交互填档工具在后续 MR 提供。路径在调用时解析，不保留 import 时快照。
"""

import copy
import os
import tempfile
from pathlib import Path

import yaml

# 环境变量名（单点定义；两个项目的根各用一个变量，均以 ``MOTRIX_`` 开头）。
ENV_ROOT_DIR = "MOTRIX_ROBOT_PIPELINE_DIR"
#: 机型配置名（如 ``dual_piper``）：给脚本/服务一个「默认机型」，省去每次传 ``--config``。
ENV_CONFIG_NAME = "MOTRIX_ROBOT_PIPELINE_CFG"
#: 机器档案名（每台机器一份）：``<根>/config/robot/<machine>.yml``。
ENV_MACHINE = "MOTRIX_ROBOT_PIPELINE_MACHINE"
# 根下的两个子目录（配置与日志同一个根）
CONFIG_DIR_NAME = "config"
LOG_DIR_NAME = "logs"
# 未设环境变量时的根目录名：<cwd>/motrix-robot-pipeline。加 ``motrix-`` 前缀而不是直接叫
# ``robot-pipeline``：避免与仓库里的 ``robot-pipeline/`` 源码目录同名——从仓库根启动时
# 配置 / 日志会被写进源码目录。
ROOT_DIR_NAME = "motrix-robot-pipeline"

#: 机器档案在配置目录下的子目录名（``<根>/config/robot/``）。
PROFILE_DIR_NAME = "robot"


def get_root_dir() -> Path:
    """根目录：``$MOTRIX_ROBOT_PIPELINE_DIR``；未设置 → ``<cwd>/motrix-robot-pipeline``（``~`` 展开）。"""
    env = os.getenv(ENV_ROOT_DIR)
    return Path(env).expanduser() if env else Path.cwd() / ROOT_DIR_NAME


def get_config_dir() -> Path:
    """实际配置目录：``<根>/config``（机型 yml 与 ``robot/<machine>.yml`` 都在这里）。"""
    return get_root_dir() / CONFIG_DIR_NAME


def get_log_dir() -> Path:
    """日志目录：``<根>/logs``。"""
    return get_root_dir() / LOG_DIR_NAME


def config_path(name: str) -> Path:
    """返回现场配置路径 ``<root>/config/<name>``，不创建文件。"""
    return get_config_dir() / name


#: 包内示例所在目录（`src/config/`）。只支持**源码 / 普通包安装**——这两种形态下它一定在文件系统里，
#: 所以不再为 zipimport 之类的 `Traversable` 留分支（包装进 zip 时请用常规 wheel 安装）。
_PACKAGE_DIR = Path(__file__).resolve().parent


def packaged_config_path(name: str) -> Path | None:
    """包内示例的**真实路径**；名字不像配置文件名 / 包内没有 → ``None``。

    不按白名单判定，只拦「不是配置目录下的文件名」（防 ``../`` 逃出包目录）：可用配置以**目录内容**
    为准，新增 ``src/config/<机型>.yml`` 不必再改代码。
    """
    if name != Path(name).name or not name.endswith(".yml"):
        return None
    path = _PACKAGE_DIR / name
    return path if path.is_file() else None


def packaged_config_names() -> list[str]:
    """包内**能原样寻址**的配置示例名（排序）。

    报错文案（以及后续写档工具的候选清单）都用它：以**目录内容**为准，避免与手写清单漂移。
    与现场侧的 :func:`_list_local_config_names` 同一套可寻址口径（首尾空白 / 前导 ``-`` / 含换行 /
    归一后变名的都跳过）：两侧「可用」列表必须一致，否则会出现「提示可用却传不进去」。
    """
    names = []
    for path in _PACKAGE_DIR.glob("*.yml"):
        if not path.is_file() or "\n" in path.name:
            continue
        try:
            if _yml_name(path.name) == path.name:
                names.append(path.name)
        except ValueError:
            continue
    return sorted(names)


def _load_yaml_mapping(text: str, source) -> dict:
    """把 YAML 文本读成**顶层映射**（空文件 → ``{}``）。

    不做 ``yaml.safe_load(text) or {}`` 那种归一：``null`` / 空列表 / 标量会被静默当成空配置，
    与「顶层必须是映射」的契约不符（空机型配置随后在缺 ``robot.type`` 处以无关的异常失败）。

    Raises:
        ValueError: YAML 语法错误（带来源），或顶层不是映射（空文件除外）。
    """
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:  # 缩进 / tab 写坏：报错必须指得出是哪份文件
        raise ValueError(f"{source}: YAML 解析失败：{exc}") from exc
    if data is None:
        # 只有空白 / 注释 / 文档标记（`---` / `...`）= 空文件（合法的「什么都没配」）；
        # 写出 `null` 之类仍按契约报错
        content = []
        for line in text.splitlines():
            code = line.split("#", 1)[0].strip()  # 去行内注释：`--- # 文档开始` 也只是标记
            if code and code not in {"---", "..."}:
                content.append(code)
        if not content:
            return {}
        raise ValueError(f"{source}: 顶层必须是 YAML 映射（实际是 null）")
    if not isinstance(data, dict):
        raise ValueError(f"{source}: 顶层必须是 YAML 映射（实际是 {type(data).__name__}）")
    return data


def _list_local_config_names() -> list[str]:
    """``<根>/config/*.yml`` 里**能原样寻址**的配置名（残留不列：首尾空白 / 前导 ``-`` / ``.yaml`` / 含换行）。"""
    names = []
    for path in get_config_dir().glob("*.yml"):
        # 含换行的名字在「逐行列出候选」的协议下被拆成两条，与 start.sh 的枚举口径一致按残留跳过
        if not path.is_file() or "\n" in path.name:
            continue
        try:
            # 归一后与文件名一致才列：`-dash.yml` 会被拒、` leading.yml` 会被 strip 成另一个名字，
            # 列出来就是「提示可用却传不进去」（与 start.sh 的菜单口径一致）。
            if _yml_name(path.name) == path.name:
                names.append(path.name)
        except ValueError:
            continue
    return names


def _load_yaml_file(path: Path) -> dict:
    """读取并解析一个 YAML 文件；**所有**错误都带来源路径（含编码错误）。

    手写档案的第一类错误其实是编码（Windows 记事本存成 GBK / 带 BOM 的 UTF-16）：`read_text` 抛的
    ``UnicodeDecodeError`` 不带文件名，现场只能从 traceback 行号反推是哪一份写坏，与「报错必须指得出
    是哪份文件」的口径不符。
    """
    try:
        text = path.read_text(encoding="utf-8")
    except UnicodeDecodeError as exc:
        raise ValueError(f"{path}: 不是 UTF-8 编码的文本（{exc}）——请转存为 UTF-8") from exc
    return _load_yaml_mapping(text, path)


def _missing_config_error(name: str) -> FileNotFoundError:
    """「现场与包内都没有这份配置」的统一报错（列出**两侧**可用项：``<根>/config/*.yml`` ∪ 包内示例）。"""
    local = _list_local_config_names()
    return FileNotFoundError(
        f"机型配置不存在：{config_path(name)}（现场与包内都没有 {name}）；"
        f"可用：{sorted({*packaged_config_names(), *local})}，或把配置文件放到 {get_config_dir()}"
    )


def _check_file_name(name: str, what: str) -> str:
    """校验 ``name`` 可当配置目录下的**文件名**，返回原名（机型配置名与机器档案名共用）。

    这些名字同时来自命令行与环境变量，直接拼进路径会让绝对路径丢弃配置根、``../`` 逃出配置
    根——那就能读写配置目录之外的任意 YAML，与「名字 = 配置目录下的文件名」的契约不符。

    以 ``-`` 开头也拒绝：命令行上它会被 argparse 当成选项（``--config -x`` / ``--machine -1``），
    入口根本取不到这个值，于是「文件明明叫这个名字却只能靠环境变量用」——同一个名字两种可用性。
    统一在名字规则里禁掉，脚本的存在性检查、菜单枚举与 server 的口径就不会分叉。

    Raises:
        ValueError: 空、含路径分隔符、以 ``-`` 开头、或是 ``.`` / ``..``。
    """
    if (
        not name
        or name in {".", ".."}
        or name.startswith("-")
        or "/" in name
        or "\\" in name
        or Path(name).is_absolute()
    ):
        raise ValueError(f"{what}不合法：{name!r}（只能是文件名：不含路径分隔符、不以 - 开头，不能是 . / ..）")
    return name


def check_machine_name(machine: str) -> str:
    """机器档案名的基础校验（不含路径成分），返回原名。

    Raises:
        ValueError: 空、含路径分隔符、以 ``-`` 开头、或是 ``.`` / ``..``（见 :func:`_check_file_name`）。
    """
    return _check_file_name(machine, "机器名")


def profile_stem(machine: str) -> str:
    """档案名归一：``pc16`` 与 ``pc16.yml`` 等价（与机型配置名 :func:`_yml_name` 同口径）。

    不归一的话 ``--machine pc16.yml`` 会去找 ``pc16.yml.yml``：显式给名字时报一个带双后缀的
    「档案不存在」，环境变量给名字时更是静默不叠加，两种现场都很难从根因上看出是后缀写错了。

    两侧空白一律忽略（与机型配置名 :func:`_yml_name` 同口径）：入口（:func:`explicit_machine`）与公开
    路径助手（:func:`machine_path`）都走这个函数，不先 strip 的话 ``--machine " pc16 "`` 会归一到
    ``pc16``，而 ``machine_path(" pc16 ")`` 却去找 `` pc16 .yml``——同一个名字两种寻址结果。反过来，
    *文件名本身*带首尾空白的档案因此寻址不到（``list_machines`` 也不列），删掉即可。

    Raises:
        ValueError: 名字不合法 / 只有后缀 / 用了 ``.yaml``（见 :func:`check_machine_name`）。
    """
    name = _reject_yaml_suffix(check_machine_name(machine.strip()), "机器档案名")
    if name.endswith(".yml"):
        # 剥完再 strip 一次：`"pc16 .yml"` 第一次 strip 只去掉两端，后缀前的空格要剥掉后缀后才露出来。
        # 不补这一步，返回值会带尾随空格，而 ``machine_path`` 会再归一一次把它去掉——同一个名字
        # 在「入口交回的名字」与「路径助手」两处不一致。
        name = name[: -len(".yml")].strip()
        if not name:
            raise ValueError(f"机器档案名不合法：{machine!r}（只有后缀，没有名字）")
        # 再剥一层还是后缀 = `pc16.yml.yml` / `x.yaml.yml` 这种双后缀：它们既不是可寻址的档案名
        # （`list_machines` 也不列它们），也不能靠「再拼一个 .yml」蒙对一个别人看不见的文件。
        if name.endswith((".yml", ".yaml")):
            raise ValueError(f"机器档案名不合法：{machine!r}（不要写双后缀，档案名不带 .yml）")
        # 剥完落成 `.` / `..`（`..yml` / `...yml`）：过不了自己的文件名规则，也不能让它们当「返回值」——
        # 那会让 `machine_path` 拿一个 `profile_stem` 自己都不接受的名字去二次归一，报错还指向 `'.'`。
        if name in {".", ".."}:
            raise ValueError(f"机器档案名不合法：{machine!r}（归一后是 {name!r}）")
    return name


def machine_path(machine: str) -> Path:
    """机器档案路径：``<根>/config/robot/<machine>.yml``（``.yml`` 后缀可省，是否存在由调用方判断）。

    Raises:
        ValueError: 机器名含路径成分 / 只有后缀 / 双后缀 / 用了 ``.yaml``（见 :func:`profile_stem`）。
    """
    return get_config_dir() / PROFILE_DIR_NAME / f"{profile_stem(machine)}.yml"


def explicit_machine(explicit: str | None = None) -> str | None:
    """``--machine`` / ``$MOTRIX_ROBOT_PIPELINE_MACHINE`` 指定的档案名（都没给 → ``None``）。

    两个来源的优先级与合法名校验只在这里定义一次，:func:`resolve_machine` 与后续的档案写入工具
    共用，避免两处各写一套顺序。返回值已归一（``pc16.yml`` → ``pc16``）。

    Raises:
        ValueError: 名字不合法（见 :func:`profile_stem`）。
    """
    if explicit is not None:
        # 显式给了 ``--machine`` 却传空串：按用法错误报，不能静默回退到环境变量（那会加载另一台机器）
        # 两侧空白由 ``profile_stem`` 统一忽略，这里不再各 strip 一遍。
        return profile_stem(explicit)

    env = (os.getenv(ENV_MACHINE) or "").strip()
    return profile_stem(env) if env else None


def resolve_machine(explicit: str | None = None) -> str | None:
    """要叠加哪份机器档案（``None`` = 不叠加，按机型默认跑）。

    取值顺序：``explicit``（``--machine``）> ``MOTRIX_ROBOT_PIPELINE_MACHINE`` > **唯一的**已有档案。
    部署根本来就是一台机器一个，所以「目录里只有一份档案」时不需要任何参数；存在多份说明现场混放了
    别的机器的档案，必须显式指定（猜错会读到另一台机器的序列号 / CAN 绑定）。

    Raises:
        ValueError: 显式 / 环境变量给的名字不合法，或存在多份档案却没指定。
    """
    given = explicit_machine(explicit)
    if given:
        return given
    existing = list_machines()
    if len(existing) > 1:
        raise ValueError(
            f"存在多份机器档案（{'、'.join(existing)}）：请用 --machine 指定要用的那份，"
            f"或设 {ENV_MACHINE}；只保留本机那一份时不用指定"
        )
    return existing[0] if existing else None


def _addressable_stem(path: Path) -> str | None:
    """``*.yml`` 文件对应的档案名；无法用 :func:`machine_path` 还原出同一个文件 → ``None``。"""
    try:
        stem = profile_stem(path.name)
        return stem if machine_path(stem) == path else None
    except ValueError:
        return None


def list_machines() -> list[str]:
    """已有的机器档案名（``<根>/config/robot/*.yml`` 的文件名去后缀，排序）；无 → []。

    只列**能原样寻址**的档案。早期版本把名字直接拼成 ``<名>.yml``，名字里带后缀时会写出
    ``pc16.yml.yml`` 这种文件：它的 stem 是 ``pc16.yml``，再归一一次会变成 ``pc16`` 并指向另一个
    文件——既不参与解析，也不该出现在「存在多份档案，请选择」的候选里。这类残留直接删掉即可。
    """
    directory = get_config_dir() / PROFILE_DIR_NAME
    if not directory.is_dir():
        return []
    # 只认**文件**：同名目录 / 断链符号链接不能算档案，否则自动解析会选中一个读不开的目标
    # （符号链接指向真实文件时 ``is_file()`` 为真，运维意图照旧成立）。
    return sorted(stem for path in directory.glob("*.yml") if path.is_file() and (stem := _addressable_stem(path)))


def deep_merge(base: dict, overlay: dict) -> dict:
    """深合并：两者都是 ``dict`` 时递归合并，其余类型（含 ``list``）整体替换。

    所以档案写 ``robot.ports.left`` 只覆盖这一个端口（机型 yml 的其余端口不受影响），而
    ``init_joint`` 这类列表写进档案即整体替换（不会与机型默认逐元素混起来）。
    """
    merged = dict(base or {})
    for key, value in (overlay or {}).items():
        current = merged.get(key)
        merged[key] = (
            deep_merge(current, value)
            if isinstance(current, dict) and isinstance(value, dict)
            else copy.deepcopy(value)
        )
    return merged


def list_configs() -> list[str]:
    """可供 setup 选择的现场与包内机型配置名（去重、排序）。"""
    return sorted({*packaged_config_names(), *_list_local_config_names()})


PROFILE_HEADER = """\
# 机器档案（每台机器一份）：只写这台机器不同的键，其余继承机型配置。
# 由 scripts/setup_robot.sh 生成或更新；可以继续手工维护。
"""


def save_machine_profile(machine: str, patch: dict) -> Path:
    """深合并并原子写入机器差异档案，返回最终路径。"""
    if not isinstance(patch, dict):
        raise ValueError("机器档案补丁必须是映射")
    stem = profile_stem(machine)
    path = machine_path(stem)
    current = _load_yaml_file(path) if path.is_file() else {}
    merged = deep_merge(current, patch)
    merged.setdefault("machine", stem)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = PROFILE_HEADER + yaml.safe_dump(merged, allow_unicode=True, sort_keys=False)
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
        raise
    return path


def check_config_name(name: str) -> str:
    """校验机型配置名是 ``<根>/config`` 下的**文件名**，返回原名。

    ``name`` 同时来自 ``--config`` 与环境变量，直接拼进 :func:`config_path` 会让绝对路径丢弃配置
    根、``../`` 逃出配置根——那就能读到配置目录之外的任意 YAML，与「配置名 = 配置目录下的文件名」
    的契约不符。

    Raises:
        ValueError: 空、含路径分隔符、以 ``-`` 开头、或是 ``.`` / ``..``（见 :func:`_check_file_name`）。
    """
    return _check_file_name(name, "机型配置名")


def _reject_yaml_suffix(name: str, what: str) -> str:
    """统一拒绝 ``.yaml``：静默当成另一个名字（``x.yaml.yml``）只会报一个看不懂的文件名。

    机型配置名与机器档案名共用同一条口径，避免两处各写一份措辞。
    """
    if name.endswith(".yaml"):
        raise ValueError(f"{what}不支持 .yaml 后缀：{name!r}（本项目的配置文件统一用 .yml）")
    return name


def _yml_name(name: str) -> str:
    """机型配置名补齐 ``.yml`` 后缀并校验（``dual_piper`` 与 ``dual_piper.yml`` 等价）。

    命令行（``--config``）与脚本都允许不写后缀；不补的话会当成另一个文件名、找不到就报错。
    """
    # 两侧空白一律忽略：机器档案名那条链（explicit_machine）本来就 strip，两侧口径必须一致；
    # 否则 env 里带 ``\n`` 的 ``dual_piper`` 会变成 ``dual_piper\n.yml``，报「机型配置不存在」
    # 而「可用」列表里明明有 ``dual_piper.yml``，现场看不出是空白问题。
    name = _reject_yaml_suffix(check_config_name((name or "").strip()), "机型配置名")
    return name if name.endswith(".yml") else f"{name}.yml"


def resolve_config_file(name: str) -> Path:
    """配置文件 / 数据文件的真实路径：``<根>/config/<name>`` 存在则用它，否则取包内同名资源。

    用于**非 yml 数据文件**（重力标定产物 ``gravity/*.json``）：**不播种**——没有现场副本时查找
    包内同名资源，两处都没有则由调用方处理缺文件。名字是配置目录下的相对路径，可带子目录
    （``gravity/x.json``）。

    与 :func:`packaged_config_path` 同口径：只支持**源码 / 普通包安装**（包内资源一定在文件系统里）。

    Raises:
        ValueError: 绝对路径或含 ``..``（能读写配置目录 / 包目录之外的文件）。
        FileNotFoundError: 现场与包内都没有这个文件。
    """
    path = Path(name)
    if path.is_absolute() or ".." in path.parts:
        raise ValueError(f"配置文件名不合法：{name!r}（只能是配置目录下的相对路径，不含 ..）")
    local = config_path(name)
    if local.is_file():
        return local
    packaged = _PACKAGE_DIR / path
    if packaged.is_file():
        return packaged
    raise FileNotFoundError(f"找不到配置数据文件 {name!r}（现场 {local} 与包内 {packaged} 都没有）")


def config_source(name: str) -> str:
    """该机型配置**实际生效**的来源，供启动清单 / 排障打印（``.yml`` 后缀可省）。

    与 :func:`load_config` 同一取值口径（含「两侧都没有就报错」）：现场副本 → 包内示例，两者都给真实
    路径（只支持源码 / 普通包安装，见 :data:`_PACKAGE_DIR`）。

    Raises:
        FileNotFoundError: 现场与包内都没有这份配置。
    """
    name = _yml_name(name)
    local = config_path(name)
    if local.is_file():
        return f"{name} → {local}"
    packaged = packaged_config_path(name)
    if packaged is None:
        raise _missing_config_error(name)
    return f"{name} → {packaged}"


def load_base_config(name: str) -> dict:
    """加载机型配置本体（**不含**机器档案），不写入文件。

    Raises:
        FileNotFoundError: 现场与包内都没有这份配置（机型名写错时立刻报，而不是回落到空配置
            让下游抛 ``AttributeError``）。
        ValueError: 配置顶层不是 YAML 映射。
    """
    name = _yml_name(name)
    path = config_path(name)
    if not path.is_file():
        packaged = packaged_config_path(name)
        if packaged is None:
            raise _missing_config_error(name)
        path = packaged
    return _load_yaml_file(path)


def load_config(name: str, machine: str | None = None) -> dict:
    """加载机型配置并深合并机器档案，返回合并后的配置（不含档案名）。

    Args:
        name: 机型配置名（``dual_piper`` / ``dual_piper.yml`` 等价）。
        machine: 机器档案名；``None`` → 按 :func:`resolve_machine` 解析。

    取值顺序与缺档语义与 :func:`load_config_resolved` 完全相同（规则只在那里写一遍）；需要「实际
    叠加了哪份档案」的调用方（启动清单）直接用那个函数。
    """
    return load_config_resolved(name, machine)[0]


def load_config_resolved(name: str, machine: str | None = None) -> tuple[dict, str | None]:
    """加载机型配置并深合并机器档案，另外返回**实际叠加**的档案名（``None`` = 没叠加）。

    取值顺序与缺档语义（**唯一出处**，:func:`load_config` 只是取 ``[0]``）：

    - 机型配置：``<根>/config/<机型>.yml``（现场副本，整份替换）→ 包内示例 → 两侧都没有报错；
    - 机器档案：``--machine`` > ``$MOTRIX_ROBOT_PIPELINE_MACHINE`` > 目录里唯一的那份；一份都没有
      就不叠加。**显式**给了名字但档案不存在 → ``FileNotFoundError``（「以为加载了档案」最难查）；
      **环境变量**里的旧名字没有对应档案 → 静默不叠加，不悄悄套用别的机器的档案，启动清单会显示
      「无档案」。

    解析只做一次：调用方（robot server 的启动清单）直接复用这个结果，避免「合并用的档案」与
    「清单显示的档案」中间隔一次目录扫描而出现分歧（唯一档案被删 / 多出一份时就对不上了）。

    Raises:
        FileNotFoundError: 显式指定的 ``machine`` 没有档案；或机型配置两侧都没有。
        ValueError: 机型配置或档案不是 YAML 映射；或存在多份档案却没指定。
    """
    cfg = load_base_config(name)
    resolved = resolve_machine(machine)
    if not resolved:
        return cfg, None
    path = machine_path(resolved)
    if not path.is_file():
        # 只有**真的给了名字**（``--machine`` 非空）才报错；env 里的旧名字 / 空串不阻断启动
        if machine and machine.strip():
            raise FileNotFoundError(
                f"机器档案不存在：{path}"
                "（档案格式见 wiki/design/robot_pipeline_machine_profile.md「机器档案的内容契约」，可直接手写）"
            )
        return cfg, None
    overlay = _load_yaml_file(path)
    return deep_merge(cfg, overlay), resolved


__all__ = [
    "ENV_ROOT_DIR",
    "ENV_CONFIG_NAME",
    "ENV_MACHINE",
    "ROOT_DIR_NAME",
    "CONFIG_DIR_NAME",
    "LOG_DIR_NAME",
    "PROFILE_DIR_NAME",
    "get_root_dir",
    "get_config_dir",
    "get_log_dir",
    "config_path",
    "packaged_config_path",
    "packaged_config_names",
    "resolve_config_file",
    "config_source",
    "load_base_config",
    "load_config",
    "load_config_resolved",
    "machine_path",
    "profile_stem",
    "check_machine_name",
    "check_config_name",
    "explicit_machine",
    "resolve_machine",
    "list_machines",
    "deep_merge",
]
