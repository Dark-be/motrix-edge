#!/bin/bash
# 启动机器人进程服务器（通用入口，按 config 自动匹配机器人）。
#
# 用法:
#   bash scripts/start.sh                                  # 交互菜单选择机型（dual_piper 置首；非交互回退默认 test_robot）
#   bash scripts/start.sh test_robot                       # 直接指定配置名（.yml 后缀可省略，跳过菜单）
#   bash scripts/start.sh dual_piper.yml --host 0.0.0.0 --port 8090
#   bash scripts/start.sh --config dual_piper --host 0.0.0.0 --port 8090   # 与上一行等价
#   bash scripts/start.sh dual_piper --machine pc16                       # 指定机器档案（档案须已存在）
#   bash scripts/start.sh --help                           # 查看 server 参数说明（用默认配置）
#
# 说明:
#   - 配置 / 日志根：$MOTRIX_ROBOT_PIPELINE_DIR（未设 → <cwd>/motrix-robot-pipeline）；包内 src/config/*.yml 只是示例
#     配置名给一次即生效：**第一个参数**不以 “-” 开头时直接作为配置名，或 `--config <名>` / `--config=<名>`
#     （选项在前时必须用 --config 形式；其余参数透传给 server）
#   - 配置名优先级：位置参数 > $MOTRIX_ROBOT_PIPELINE_CFG > 交互菜单 > test_robot.yml（与 server 同一套变量）
#   - 菜单列的是「实际配置目录 ∪ 包内示例」（同名以实际目录为准）
#   - 配置名 / 档案名都是**文件名**：不含路径成分、不以 `-` 开头（CLI 上会被当成选项）、不能是 `.` / `..`
#   - 机器档案（每台机器一份，部署工具默认写 robot/default.yml）由 server 自动叠加目录里唯一的那份；
#     存在多份时用 --machine 指定（或设 MOTRIX_ROBOT_PIPELINE_MACHINE）
#   - 等价命令: uv run python src/server/robot_server.py --config <name> [args...]

set -euo pipefail

# 定位项目根（本脚本位于 <root>/scripts/）
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

# 实际配置目录（与 server 同一套解析：$MOTRIX_ROBOT_PIPELINE_DIR 或 <cwd>/motrix-robot-pipeline）
# 配置层对该变量做 expanduser()（`~` 与 `~user` 都展开），脚本侧同口径展开，否则菜单 / 存在性
# 检查会看错目录。
# 展开 `~` / `~/...`：严格镜像 `os.path.expanduser()` 的口径——
#   * `HOME` **已设置**就用它的值，**空串也算**（Python 此时把 `~/rt` 展开成 `/rt`，不能拿 passwd
#     去替换，否则脚本预检的目录与 server 实际读的目录不是同一个）；
#   * `HOME` 完全未设置时才查 passwd（`set -u` 下直接引用 `$HOME` 会让整个脚本退出，连 `--help` 都被挡）；
#     查不到（没有 passwd 条目 / 没有 getent）时原样返回输入，走统一的存在性错误分支。
user_home() {
    if [ "${HOME+set}" = "set" ]; then
        printf '%s' "$HOME"
        return
    fi
    getent passwd "$(id -u)" 2>/dev/null | cut -d: -f6 || true
}

expand_tilde() {
    local home
    case "$1" in
        "~" | "~/"*)
            home="$(user_home)"
            if [ -z "$home" ] && [ "${HOME+set}" != "set" ]; then
                printf '%s' "$1"
                return
            fi
            case "$1" in
                # 空 `HOME`（已设置为空串）：`posixpath.expanduser` 末尾是
                # `(userhome + path[i:]) or root`——裸 `~` 拼出空串后回落成 `/`（不是 cwd），
                # `~/rt` 则是 `/rt`。这里用 `${home:-/}` 对齐同一语义。
                "~") printf '%s' "${home:-/}" ;;
                *) printf '%s' "$home/${1#\~/}" ;;
            esac
            ;;
        "~"*)
            # ~user/...：查 passwd 取该用户的家目录。查不到（没有这个用户 / 系统没有 getent）时 home 为
            # 空 → 原样返回，不会静默换成别的目录。注意这**不是**统一的干净报错：配置名只存在于运行根时
            # 会走后面的「找不到配置文件」（退出码 1），但命中包内示例时脚本照常 exec，由 server 的
            # Path.expanduser() 抛 RuntimeError；两侧 ~user 口径（含失败时怎么报）统一见 issue #97。
            # 显式吞掉管道失败（getent 2 = 无此用户 / 127 = 没有 getent）：不依赖「命令替换里 errexit
            # 关闭」这个细节，脚本在 `set -euo pipefail` 下也一定继续走统一的存在性错误分支。
            local user home
            user="${1#\~}"
            user="${user%%/*}"
            home="$(getent passwd "$user" 2>/dev/null | cut -d: -f6)" || home=""
            if [ -n "$home" ]; then
                printf '%s' "$home${1#*~"$user"}" # 剩余部分自带 `/`
            else
                printf '%s' "$1"
            fi
            ;;
        *) printf '%s' "$1" ;;
    esac
}
RUNTIME_ROOT="$(expand_tilde "${MOTRIX_ROBOT_PIPELINE_DIR:-$ROOT_DIR/motrix-robot-pipeline}")"
# 去掉末尾 `/`：空 HOME 下 `~` 会展开成 `/`，不处理就会拼出 `//config`（Python 的 `Path` 归一成
# `/config`，两边报错文案就不一致）。`/` 去掉后正好剩空串，`"" /config` 仍是 `/config`。
RUNTIME_ROOT="${RUNTIME_ROOT%/}"
CONFIG_DIR="$RUNTIME_ROOT/config"

# 去掉两侧空白（与 config._yml_name 的 ``str.strip()`` 同口径：配置名 = 文件名，首尾空白没有意义）。
# 用参数展开而不是 `read`：`read` 的默认 IFS 只含空格 / 制表 / 换行，**不剥 `\r`**——而 CRLF 的 `.env`
# （本项目共用仓库根 `.env`）正好会带 `\r`，那样脚本会去找 `dual_piper\r.yml` 而 server 侧正常。
# ``[[:space:]]`` 的字符集**跟 locale 走**：C locale 下只认 ASCII，全角空格会残留，脚本就会按一个
# server 不会用的名字去找文件（Python 的 ``strip()`` 认 Unicode 空白）。所以这里先确保是 UTF-8 locale。
if [ "$(locale charmap 2>/dev/null)" != "UTF-8" ] && locale -a 2>/dev/null | grep -qix 'C\.utf-\?8'; then
    export LC_ALL=C.UTF-8
fi
# 下面的 extras 循环要先确认**当前**是 UTF-8 locale：C locale 下 `${var:i:1}` 是按**字节**取值，
# `\xc2` / `\xe2` 会作为独立字节参与首尾剥离，把 `°robot.yml` / `—lab.yml` 这类合法多字节名字的
# 首字节剥掉（切不到 C.UTF-8 的老系统才会走到）。切不到时退化为只剥 `[[:space:]]`：少剥几个空白，
# 好过把名字改坏。
TRIM_EXTRAS_OK=0
if [ "$(locale charmap 2>/dev/null)" = "UTF-8" ]; then
    TRIM_EXTRAS_OK=1
fi
# Python `str.strip()` 比 glibc 的 `[[:space:]]` **多剥**这几个字符（在 C.UTF-8 下实测枚举）：
# U+001C–U+001F、U+0085、U+00A0（NBSP）、U+2007、U+202F。所以「locale 是 UTF-8」并不够——不补这几个，
# `MOTRIX_ROBOT_PIPELINE_CFG="test_robot<NBSP>"` 在脚本侧会变成另一个文件名，server 侧却正常 strip。
PYTHON_EXTRA_SPACES=$'\x1c\x1d\x1e\x1f\xc2\x85\xc2\xa0\xe2\x80\x87\xe2\x80\xaf'
trim_name() {
    local value="$1" before extras i char
    extras="$PYTHON_EXTRA_SPACES"
    # 两侧可能交替出现（`" <NBSP> <空格>"`），剥到不再变化为止
    while :; do
        before="$value"
        value="${value#"${value%%[![:space:]]*}"}" # 去首部空白（含 \r）
        value="${value%"${value##*[![:space:]]}"}" # 去尾部空白（含 \r）
        if [ "$TRIM_EXTRAS_OK" -eq 1 ]; then
            for ((i = 0; i < ${#extras}; i++)); do
                char="${extras:i:1}"
                value="${value#"$char"}"
                value="${value%"$char"}"
            done
        fi
        [ "$value" = "$before" ] && break
    done
    printf '%s' "$value"
}

# 可用的机型配置 = 实际配置目录 ∪ 包内示例（同名只留一份；顺序由调用方决定）
# 只列**能原样寻址**的名字：首尾带空白的文件 server 会 strip 成另一个名字去找，以 `-` 开头的命令行上
# 会被当成选项——把这类残留列进菜单 /「可用」，选中即失败（与档案侧的残留口径一致）。
list_config_names() {
    local name
    # 点号开头的文件（`.lab.yml`）也是合法的配置名（server 侧 `_yml_name` 只拒绝单独的 `.` / `..`），
    # 而 bash 的 `*.yml` 默认**不匹配**点号开头——不打开 dotglob 就会出现「`start.sh .lab` 能起、
    # 菜单与「可用」里却找不到」的口径差（Python 的 `Path.glob` 本来就会列出它）。
    shopt -s dotglob
    for f in "$CONFIG_DIR"/*.yml "$ROOT_DIR"/src/config/*.yml; do
        [ -f "$f" ] || continue
        name="$(basename "$f")"
        [ "$name" = "$(trim_name "$name")" ] || continue
        # 残留一律跳过：前导 `-`（命令行上会被当选项）、含路径分隔符（含反斜杠，`_check_file_name` 同拒）、
        # 名字中间含换行（行协议下会被拆成两条）
        case "$name" in -*) continue ;; esac
        case "$name" in */* | *\\* | *$'\n'*) continue ;; esac
        printf '%s\n' "$name"
    done | awk '!seen[$0]++'
}

# 特殊：--help / -h 直接透传（用默认配置让 server 打印参数说明，不弹选择菜单）
if [ $# -gt 0 ] && { [ "$1" = "--help" ] || [ "$1" = "-h" ]; }; then
    echo "==> 查看 server 参数说明（默认配置 test_robot.yml）"
    exec uv run python src/server/robot_server.py --config "test_robot.yml" "$@"
fi

# 配置名（两种写法，等价）：
#   - **第一个参数**不以 `-` 开头时直接作为配置名（`start.sh dual_piper`；选项在前时须用 --config）
#   - `--config <名>` / `--config=<名>`（README 的「方式二」就是这么写的）
# 后者必须在这里**抽出来并从透传参数里去掉**：否则 exec 时会同时出现「脚本补的 --config」与「用户给的
# --config」，argparse 取最后一个——清单与校验看的是另一份，等于静默起错机器人。同时给两种写法则报错。
CONFIG_NAME=""
CONFIG_GIVEN=0
PASSTHROUGH=()
FIRST_ARG=1
while [ $# -gt 0 ]; do
    case "$1" in
        --config)
            # 缺值 / 下一个 token 以 `-` 开头（`--config --host …`）都算用法错误：配置名规则本来就不允许
            # 以 `-` 开头（CLI 上会被当成选项），拼出一个虚构的 `--host.yml` 只会退成「找不到配置」。
            if [ $# -lt 2 ] || [[ "${2-}" == -* ]]; then
                echo "错误：--config 后面要跟配置名（省略整个参数才会用环境变量 / 菜单 / 默认机型）" >&2
                exit 2
            fi
            if [ "$CONFIG_GIVEN" -eq 1 ]; then
                echo "错误：配置名只写一次（位置参数与 --config 不能同时给）" >&2
                exit 2
            fi
            CONFIG_NAME="$2"
            CONFIG_GIVEN=1
            shift 2
            ;;
        --config=*)
            if [ "$CONFIG_GIVEN" -eq 1 ]; then
                echo "错误：配置名只写一次（位置参数与 --config 不能同时给）" >&2
                exit 2
            fi
            CONFIG_NAME="${1#--config=}"
            # 与 `--config <名>` 同口径：以 `-` 开头的值不可能是配置名（名字规则禁止）。
            if [[ "$CONFIG_NAME" == -* ]]; then
                echo "错误：--config 后面要跟配置名（省略整个参数才会用环境变量 / 菜单 / 默认机型）" >&2
                exit 2
            fi
            CONFIG_GIVEN=1
            shift
            ;;
        -*)
            # `--machine` / `--host` 等其余参数一律原样透传：档案名的归一、缺档语义与回显全在 server
            # （`config.profile_stem` + 启动清单），脚本不再镜像一套——两处镜像曾是这一族分歧的来源。
            PASSTHROUGH+=("$1")
            shift
            ;;
        *)
            # 只有**第一个参数**且不以 `-` 开头时才算配置名（选项在前时请改用 --config）。
            # 之后的裸值原样透传：它可能是某个选项的**取值**
            # （`--host 0.0.0.0`），脚本无法在不复刻 server 全部选项定义的前提下区分「取值」与
            # 「多余的位置参数」，所以只做「不吞掉」——真写错了由 server 的 argparse 报用法错误。
            if [ "$FIRST_ARG" -eq 1 ] && [ "$CONFIG_GIVEN" -eq 0 ]; then
                CONFIG_NAME="$1"
                CONFIG_GIVEN=1
            else
                PASSTHROUGH+=("$1")
            fi
            shift
            ;;
    esac
    FIRST_ARG=0
done
if [ "${#PASSTHROUGH[@]}" -gt 0 ]; then
    set -- "${PASSTHROUGH[@]}"
else
    set --
fi

CONFIG_NAME="$(trim_name "$CONFIG_NAME")"

# 显式给了位置参数却是空串 → 用法错误（与 server 的 `--config ""` 同口径）。
# 不能当成「未指定」继续走回退链：包装脚本把空变量展开进来时，那会静默起成另一台机器人。
if [ "$CONFIG_GIVEN" -eq 1 ] && [ -z "$CONFIG_NAME" ]; then
    echo "错误：配置名不能为空（省略参数才会用环境变量 / 菜单 / 默认机型）" >&2
    exit 2
fi

# 未指定位置参数：环境变量给默认机型（与 server 同一套变量），仍为空才弹菜单
if [ -z "$CONFIG_NAME" ] && [ -n "$(trim_name "${MOTRIX_ROBOT_PIPELINE_CFG:-}")" ]; then
    # 纯空白按「未设置」处理（与 config 侧 `(os.getenv(...) or "").strip()` 同口径），也不回显空名字
    CONFIG_NAME="$(trim_name "$MOTRIX_ROBOT_PIPELINE_CFG")"
    echo "==> 使用环境变量 MOTRIX_ROBOT_PIPELINE_CFG=$CONFIG_NAME" >&2
fi

# 未指定配置名：交互菜单选择「实际配置目录 ∪ 包内示例」（dual_piper 置首，其余按名称）
if [ -z "$CONFIG_NAME" ]; then
    mapfile -t AVAILABLE_CFGS < <(
        # 逐行处理，不拼「序号 + 空格 + 名字」再按空白取列：配置名允许含空格（只禁止路径成分），
        # 那样会把 `my robot.yml` 截成 `my`。
        all="$(list_config_names)"
        [ -n "$all" ] || exit 0 # 一个都没有：数组留空，由下面统一报错
        if printf '%s\n' "$all" | grep -qx 'dual_piper.yml'; then
            printf '%s\n' 'dual_piper.yml' # 现场最常用，排首位
        fi
        printf '%s\n' "$all" | grep -vx 'dual_piper.yml' | sort || true
    )
    if [ "${#AVAILABLE_CFGS[@]}" -eq 0 ]; then
        echo "错误：$CONFIG_DIR 与 src/config/ 下都没有可用的 *.yml 配置" >&2
        exit 1
    fi

    if [ -t 0 ]; then
        echo "请选择要启动的机器人配置："
        select CONFIG_NAME in "${AVAILABLE_CFGS[@]}"; do
            if [ -n "$CONFIG_NAME" ]; then
                break
            fi
            echo "无效选择，请输入列表中的编号（1-${#AVAILABLE_CFGS[@]}）。" >&2
        done
        # 读到 EOF（Ctrl-D）时 `select` 正常结束循环、CONFIG_NAME 仍是空字符串（实测退出码 0）——
        # 不拦的话会走到下面的名字校验，被补成 `.yml` 后报「找不到配置文件 .yml」，看着像配置丢了。
        if [ -z "$CONFIG_NAME" ]; then
            echo "错误：未选择配置（已取消）" >&2
            exit 2 # 与「用法错误」同一档：不是找不到配置（1），而是压根没给
        fi
    else
        # 非交互环境（管道 / CI / 脚本内调用）无菜单可用，回退默认配置
        CONFIG_NAME="test_robot.yml"
        echo "==> 非交互环境：使用默认配置 $CONFIG_NAME" >&2
        # 可用配置**逐行**列出（与上面「找不到配置」那支同口径）：配置名允许含空格，拼成一行会让
        # `my robot.yml` 与相邻名字连成一片，现场分不清哪个是哪个。
        printf '    可用：%s\n' "${AVAILABLE_CFGS[@]}" >&2
    fi
fi

# 校验配置名与后缀（口径与 config 的名字规则一致：只能是配置目录下的文件名，.yml 可省）
case "$CONFIG_NAME" in
    . | ..)
        echo "错误：配置名不能是 . 或 ..（只能是 $CONFIG_DIR 或 src/config 下的文件名）" >&2
        exit 2
        ;;
    -*)
        # 名字规则（config._check_file_name）同样拒绝以 `-` 开头：命令行上它会被当成选项。
        # 走到这里的是菜单 / 环境变量带进来的名字，提前说清楚，别等 server 抛 ValueError。
        echo "错误：配置名不能以 - 开头（命令行上会被当成选项）：$CONFIG_NAME" >&2
        exit 2
        ;;
    */* | *\\*)
        echo "错误：配置名不能含路径分隔符（只能是 $CONFIG_DIR 或 src/config 下的文件名）：$CONFIG_NAME" >&2
        exit 2
        ;;
    *.yaml)
        echo "错误：不支持 .yaml 后缀（本项目配置文件统一用 .yml）：$CONFIG_NAME" >&2
        exit 2
        ;;
    *.yml) ;;
    *) CONFIG_NAME="$CONFIG_NAME.yml" ;;
esac

# 校验配置文件存在（实际配置目录优先，其次包内示例——server 也是这个取值顺序）
# 退出码约定：用法错误 = 2（见上），配置找不到 = 1。
if [ ! -f "$CONFIG_DIR/$CONFIG_NAME" ] && [ ! -f "$ROOT_DIR/src/config/$CONFIG_NAME" ]; then
    echo "错误：找不到配置文件 $CONFIG_NAME（已查 $CONFIG_DIR 与 $ROOT_DIR/src/config）" >&2
    echo "可用配置：" >&2
    # 不用 `ls *.yml`：运行根还没有任何 yml 时 glob 会原样传给它、ls 以 2 退出，`pipefail` 下
    # 直接把脚本带走，退出码从 1 变成 2（新机器首次部署打错配置名正是这个形态）。
    list_config_names | sort -u >&2
    exit 1
fi

echo "==> 启动机器人服务器：config=$CONFIG_NAME"
# 机器档案（`--machine` / env）不在脚本里预演：它的归一、缺档语义与实际叠加结果都由 server 的启动
# 清单（`machine` 行）报告，脚本只透传参数（规则见 wiki/design/robot_pipeline_machine_profile.md）。
# 「等价命令」回显：每个参数都按 shell 规则转义（printf %q），含空格的配置名 / 选项取值也能原样照抄
# （直接拼 $CONFIG_NAME 会把 `my robot.yml` 回显成两个参数，照抄即失败）。
printf -v EQUIV_CMD '%q' "$CONFIG_NAME"
for arg in "$@"; do
    printf -v QUOTED_ARG '%q' "$arg"
    EQUIV_CMD="$EQUIV_CMD $QUOTED_ARG"
done
echo "==> 命令: uv run python src/server/robot_server.py --config $EQUIV_CMD"
exec uv run python src/server/robot_server.py --config "$CONFIG_NAME" "$@"
