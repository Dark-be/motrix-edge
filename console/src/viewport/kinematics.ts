/**
 * 机械臂正解（前向运动学）——**纯前端近似显示**用。
 *
 * 每个机型一份 profile（DH 参数 + 限位回落表 + 默认机位），按 edge 的 adapter 机型
 * （`/v1/health` 的 `robot.type`）选择；网页里画的姿态与真机姿态**同源**（与
 * robot-pipeline 的关节口径一致）。这里只做展示（点 / 线连杆 + 期望轨迹），不参与任何
 * 下发（下发走 `robot execute`，语义由机器人侧解释）。
 *
 * 坐标系：DH 基座系（z 轴沿关节 1 轴向上，与机器人基座系一致）。渲染侧把整组内容旋转
 * 到 three.js 的 y-up（见 armScene）。
 */

/** 单臂自由度数（六轴，Piper / RM65 同）。 */
export const ARM_DOF = 6;

export type Vec3 = [number, number, number];
/** 3×3 旋转矩阵（行主序 9 元） */
type Mat3 = [number, number, number, number, number, number, number, number, number];

export interface Pose {
    R: Mat3;
    p: Vec3;
}

/** Modified DH 参数：`[alpha, a, d, theta_offset]`（四元组变换 = `Tx(a)·Rx(alpha)·Rz(θ)·Tz(d)`）。 */
export type DhRow = readonly [number, number, number, number];

/** 机型 profile：DH 正解表 + 关节限位回落表 + 默认机位。 */
export interface ArmProfile {
    /** 机型标识 = edge adapter type（如 `piper` / `single_rm_mobile`） */
    id: string;
    /** 展示名 */
    label: string;
    /** Modified DH 表（`dh.length` = 关节数） */
    dh: readonly DhRow[];
    /** 关节软限位回落表（弧度 `[min, max]`；`capabilities.joint_limits` 上报优先于它） */
    jointLimits: readonly (readonly [number, number])[];
    /** 安装预旋转 `[roll, pitch, yaw]`（URDF rpy 固定轴 XYZ，`R = Rz(y)·Ry(p)·Rx(r)`）：
     *  臂基座在整机上的**固定安装角**（斜装 / 侧装机型用；缺省 = 直装，Piper 用）。 */
    baseRpy?: Vec3;
    /** 默认机位（three 世界系，y-up）：相机位置 / 注视点（按机型构图，`复位` 按钮也回到这里） */
    camera: Vec3;
    target: Vec3;
}

// ---- Piper（松灵双臂，基线机型） -------------------------------------------------

/** Modified DH 参数（与 robot-pipeline 的 Piper 运动学同源）。 */
export const PIPER_DH: readonly DhRow[] = [
    [0.0, 0.0, 0.123, 0.0],
    [-Math.PI / 2, 0.0, 0.0, (-172.22 * Math.PI) / 180.0],
    [0.0, 0.28503, 0.0, (-102.78 * Math.PI) / 180.0],
    [Math.PI / 2, -0.021984, 0.25075, 0.0],
    [-Math.PI / 2, 0.0, 0.0, 0.0],
    [Math.PI / 2, 0.0, 0.091, 0.0],
];

/** Piper 关节软限位（弧度，`[min, max]`；= SDK 机型限位内缩 0.001 rad，与 robot-pipeline 同源）——滑块量程的 Piper 回落段。 */
export const PIPER_JOINT_LIMITS: readonly (readonly [number, number])[] = [
    [-2.616994, 2.616994],
    [0.0, 3.140593],
    [-2.96606, 0.0],
    [-1.74433, 1.74433],
    [-1.22073, 1.22073],
    [-1.7443, 1.7443],
];

// ---- RM65-B（睿尔曼 single_rm_mobile 单臂） ---------------------------------------------
//
// 推导自厂商 URDF（rm-lifting-console/ros_ws/.../rm_Lifting_robot_65B_jaw_description）：
// rm65.urdf.xacro（臂本体）+ platform.urdf.xacro 的 **安装固定关节 rpy=(π/2, π/2, 0)**
// （臂斜装在升降平台顶，"旗杆"式：基座板竖直、J1 轴物理上是水平铰链）。
//
// 沿用 #111 的 URDF 推导参数；直接读取 qpos，安装旋转不改变硬件目标。
// 本仓测试只验证数学变换和 profile 选择，不声称完成当前装配的真机验证。
// 装配约束见 wiki/design/single_rm_mobile.md。

/** RM65-B modified DH（URDF 纯推导，基座系 = 臂基座；安装角走 profile.baseRpy）。
 *  URDF X4/X6 各带 0.3 mm 的建模小量，四元组形式装不下，按亚毫米舍去。 */
export const RM65_DH: readonly DhRow[] = [
    [0.0, 0.0, 0.2405, -Math.PI], // J1 腰回转；off 吸收 URDF link1 的 -π 安装扭角
    [Math.PI / 2, 0.0, 0.0, Math.PI / 2], // J2 肩；URDF X2 = Ry(-π/2)·Rx(π/2) ≡ Rx(π/2)·Rz(π/2)
    [0.0, 0.256, 0.0, Math.PI / 2], // J3 肘；URDF X3 = Tx(0.256)·Rz(π/2)
    [Math.PI / 2, 0.0, 0.21, 0.0], // J4 腕摆；URDF X4 = Ty(-0.21)·Rx(π/2) ≡ Rx(π/2)·Tz(0.21)
    [-Math.PI / 2, 0.0, 0.0, 0.0], // J5 腕滚；URDF X5 = Rx(-π/2)
    [Math.PI / 2, 0.0, 0.11203, 0.0], // J6 法兰；URDF X6 = Ty(-0.11203)·Rx(π/2) ≡ Rx(π/2)·Tz(0.11203)
];

/** RM65 关节软限位回落表（弧度）——与 robot-pipeline `single_rm_mobile_robot.JOINT_LIMITS_RAD` 同源（固件口径）。 */
export const RM65_JOINT_LIMITS: readonly (readonly [number, number])[] = [
    [-3.11, 3.11],
    [-2.27, 2.27],
    [-2.36, 2.36],
    [-3.11, 3.11],
    [-2.23, 2.23],
    [-6.28, 6.28],
];

// ---- 机型注册表 -------------------------------------------------------------------

/** 机型注册表：key 匹配 edge adapter type；未知机型回落 Piper（保持旧行为）。 */
export const ARM_PROFILES: readonly ArmProfile[] = [
    {
        id: "piper",
        label: "Piper",
        dh: PIPER_DH,
        jointLimits: PIPER_JOINT_LIMITS,
        // 双臂安装间距 0.7 m：注视点取两臂中点（历史默认机位，原样保留）
        camera: [1.0, 0.66, 0.12],
        target: [0, 0.18, 0.35],
    },
    {
        id: "single_rm_mobile",
        label: "RM65-B",
        dh: RM65_DH,
        jointLimits: RM65_JOINT_LIMITS,
        // 桅杆斜装（"旗杆"式）：全零 = 水平平伸、home = 竖直朝上
        baseRpy: [Math.PI / 2, Math.PI / 2, 0],
        // home 高 0.58 m（竖直）/ 平伸 0.82 m：机位取侧前方 45°，注视臂中部
        camera: [0.95, 0.75, 0.55],
        target: [0, 0.3, 0],
    },
];

/** 按 edge adapter 机型取 profile（未知 / 未连回落 Piper）。 */
export function profileFor(robotType: string | null | undefined): ArmProfile {
    const type = (robotType ?? "").trim().toLowerCase();
    return ARM_PROFILES.find((profile) => profile.id === type) ?? ARM_PROFILES[0];
}

const IDENTITY: Mat3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];

/** URDF 固定轴 XYZ rpy → 旋转矩阵（`R = Rz(yaw)·Ry(pitch)·Rx(roll)`）。 */
function rpyMatrix(rpy: readonly number[]): Mat3 {
    const [r, p, y] = rpy;
    const cr = Math.cos(r);
    const sr = Math.sin(r);
    const cp = Math.cos(p);
    const sp = Math.sin(p);
    const cy = Math.cos(y);
    const sy = Math.sin(y);
    const rx: Mat3 = [1, 0, 0, 0, cr, -sr, 0, sr, cr];
    const ry: Mat3 = [cp, 0, sp, 0, 1, 0, -sp, 0, cp];
    const rz: Mat3 = [cy, -sy, 0, sy, cy, 0, 0, 0, 1];
    return mul3(rz, mul3(ry, rx));
}

function add(a: Vec3, b: Vec3): Vec3 {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

/** 行主序 3×3 相乘：`a · b`。 */
function mul3(a: Mat3, b: Mat3): Mat3 {
    const out = new Array<number>(9);
    for (let r = 0; r < 3; r += 1) {
        for (let c = 0; c < 3; c += 1) {
            out[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
        }
    }
    return out as Mat3;
}

/** `R · v`。 */
function mulVec(R: Mat3, v: Vec3): Vec3 {
    return [
        R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
        R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
        R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
    ];
}

/** Modified DH 单连杆齐次矩阵（`Rx(alpha)·Tx(a)·Rz(theta)·Tz(d)`）拆成 `(R, p)`。 */
function dhMatrix(alpha: number, a: number, d: number, theta: number): Pose {
    const ca = Math.cos(alpha);
    const sa = Math.sin(alpha);
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    return {
        R: [ct, -st, 0, st * ca, ct * ca, -sa, st * sa, ct * sa, ca],
        p: [a, -d * sa, d * ca],
    };
}

/** 把任意长度的关节值适配到单臂自由度（不足补 0、超出截断）。 */
export function fitJoints(values: readonly number[] | null | undefined): number[] {
    const out = new Array<number>(ARM_DOF).fill(0);
    if (!values) return out;
    for (let i = 0; i < ARM_DOF && i < values.length; i += 1) out[i] = values[i];
    return out;
}

/** 正解链：`result[0]` = 基座系（含安装预旋转），`result[i]` = 关节 i 原点系，共 `DOF + 1` 个。 */
export function fkChain(joints: readonly number[], profile: ArmProfile = ARM_PROFILES[0]): Pose[] {
    const base: Pose = { R: profile.baseRpy ? rpyMatrix(profile.baseRpy) : IDENTITY, p: [0, 0, 0] };
    const chain: Pose[] = [base];
    let acc = base;
    for (let i = 0; i < profile.dh.length; i += 1) {
        const [alpha, a, d, offset] = profile.dh[i];
        const link = dhMatrix(alpha, a, d, (joints[i] ?? 0) + offset);
        acc = { R: mul3(acc.R, link.R), p: add(mulVec(acc.R, link.p), acc.p) };
        chain.push(acc);
    }
    return chain;
}

/** 末端（法兰）位姿：`xyz + rpy`（米 / 弧度）——与 `/v1/preview` 的 `pose` 同约定。 */
export function fkEEF(
    joints: readonly number[],
    profile: ArmProfile = ARM_PROFILES[0]
): { xyz: Vec3; rpy: Vec3; chain: Pose[] } {
    const chain = fkChain(joints, profile);
    const end = chain[chain.length - 1];
    const R = end.R;
    // 行主序 R → rpy（ZYX 内旋约定）
    const pitch = Math.atan2(-R[6], Math.hypot(R[0], R[3]));
    const roll = Math.atan2(R[7], R[8]);
    const yaw = Math.atan2(R[3], R[0]);
    return { xyz: end.p, rpy: [roll, pitch, yaw], chain };
}

/** 关节原点位置（画连杆用）：长度 = `DOF + 1`（基座 → 法兰）。 */
export function jointPositions(joints: readonly number[], profile: ArmProfile = ARM_PROFILES[0]): Vec3[] {
    return fkChain(joints, profile).map((pose) => pose.p);
}

/** profile 内第 `i` 关节限位（弧度）；超出表长时回落到 ±180°。 */
export function profileJointLimit(profile: ArmProfile, i: number): [number, number] {
    const limit = profile.jointLimits[i];
    return limit ? [limit[0], limit[1]] : [-Math.PI, Math.PI];
}

/** @deprecated 旧 Piper 表别名（= `profileJointLimit(Piper, i)`）；手动页机型化合入后删除。 */
export function jointLimit(i: number): [number, number] {
    return profileJointLimit(ARM_PROFILES[0], i);
}

/** 扁平值按 `arms` 切成每臂一段（除不尽则整条当一臂）——与 preview 的分行口径一致。 */
export function splitByArms(values: readonly number[] | null | undefined, arms: readonly string[]): number[][] {
    if (!values || values.length === 0) return [];
    if (arms.length <= 1 || values.length % arms.length !== 0) return [Array.from(values)];
    const per = values.length / arms.length;
    return arms.map((_, i) => Array.from(values.slice(i * per, (i + 1) * per)));
}

/** 臂名缩写（`left` → `L`，`right` → `R`，其它取首字母大写；无名 → `A`）。 */
export function armShort(name: string, index: number): string {
    const text = (name || "").trim();
    if (!text) return String.fromCharCode(65 + (index % 26));
    return text[0].toUpperCase();
}

/** 关节标签（`L0…L5` / `R0…R5`）：手动滑块与 3D 关节球一致。 */
export function jointLabels(armName: string, index: number): string[] {
    const short = armShort(armName, index);
    return Array.from({ length: ARM_DOF }, (_, i) => `${short}${i}`);
}
