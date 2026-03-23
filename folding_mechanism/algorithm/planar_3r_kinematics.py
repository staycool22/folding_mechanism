import math
from dataclasses import dataclass
from typing import Iterable, Literal


# 固定采用单分支逆解：elbow_up
ElbowPreference = Literal["elbow_up"]
# 连续性模式固定为 strict：连续门控不通过则拒绝输出
ContinuityMode = Literal["strict"]


@dataclass(frozen=True)
class ArmLengths:
    # 三段连杆长度（单位 m）
    l1: float
    l2: float
    l3: float


@dataclass(frozen=True)
class JointLimits:
    # 三个关节的角度上下限（单位 rad）
    theta1: tuple[float, float]
    theta2: tuple[float, float]
    theta3: tuple[float, float]


@dataclass(frozen=True)
class MotorAngleLimitsDeg:
    l1: tuple[float, float]
    l2: tuple[float, float]
    l3: tuple[float, float]


DEFAULT_MOTOR_LIMITS_DEG = MotorAngleLimitsDeg(
    l1=(60.0, 150.0),
    l2=(-120.0, 120.0),
    l3=(-85.0, 85.0),
)


@dataclass(frozen=True)
class Pose2D:
    # 末端位姿：
    # xe, ze 是末端位置；phi 是末端绝对角
    xe: float
    ze: float
    phi: float


@dataclass(frozen=True)
class IKCandidate:
    # 单个候选逆解
    theta1: float
    theta2: float
    theta3: float
    branch: str
    reachable: bool
    within_limits: bool
    residual: float
    reason: str = ""


def motor_limits_deg_to_joint_limits(limits_deg: MotorAngleLimitsDeg = DEFAULT_MOTOR_LIMITS_DEG) -> JointLimits:
    return JointLimits(
        theta1=(math.radians(limits_deg.l1[0]), math.radians(limits_deg.l1[1])),
        theta2=(math.radians(limits_deg.l2[0]), math.radians(limits_deg.l2[1])),
        theta3=(math.radians(limits_deg.l3[0]), math.radians(limits_deg.l3[1])),
    )


def motor_angles_within_limits_deg(
    theta1_deg: float,
    theta2_deg: float,
    theta3_deg: float,
    limits_deg: MotorAngleLimitsDeg = DEFAULT_MOTOR_LIMITS_DEG,
) -> bool:
    return (
        limits_deg.l1[0] <= theta1_deg <= limits_deg.l1[1]
        and limits_deg.l2[0] <= theta2_deg <= limits_deg.l2[1]
        and limits_deg.l3[0] <= theta3_deg <= limits_deg.l3[1]
    )


def _clamp(value: float, low: float, high: float) -> float:
    # 把 value 限制在 [low, high] 内，避免 acos 浮点溢出
    return max(low, min(high, value))


def _angle_error(a: float, b: float) -> float:
    # 计算角度差（包裹到 [-pi, pi]），用于“最短角距离”
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _angles_cost(a: Iterable[float], b: Iterable[float]) -> float:
    # 多关节角距离代价（平方和）
    pairs = zip(a, b)
    return sum(_angle_error(x, y) ** 2 for x, y in pairs)


def _phi_to_math(phi: float) -> float:
    return phi + (math.pi / 2)


def _phi_from_math(phi_math: float) -> float:
    return phi_math - (math.pi / 2)


def _continuity_ok(
    current_angles: tuple[float, float, float],
    candidate: IKCandidate,
    sign_threshold: float,
    max_joint_step: float,
) -> bool:
    # 连续性门控：
    # 1) 单步角度变化不超过 max_joint_step
    # 2) theta2/theta3 在显著非零时不允许直接跨符号
    d1 = abs(_angle_error(candidate.theta1, current_angles[0]))
    d2 = abs(_angle_error(candidate.theta2, current_angles[1]))
    d3 = abs(_angle_error(candidate.theta3, current_angles[2]))
    if d1 > max_joint_step or d2 > max_joint_step or d3 > max_joint_step:
        return False
    c2 = current_angles[1]
    n2 = candidate.theta2
    c3 = current_angles[2]
    n3 = candidate.theta3
    if abs(c2) > sign_threshold and abs(n2) > sign_threshold and (c2 * n2 < 0):
        return False
    if abs(c3) > sign_threshold and abs(n3) > sign_threshold and (c3 * n3 < 0):
        return False
    return True


def forward_kinematics(theta1: float, theta2: float, theta3: float, lengths: ArmLengths) -> Pose2D:
    # 正运动学：由关节角计算末端位姿
    phi_math = theta1 + theta2 + theta3
    xw = lengths.l1 * math.cos(theta1) + lengths.l2 * math.cos(theta1 + theta2)
    zw = lengths.l1 * math.sin(theta1) + lengths.l2 * math.sin(theta1 + theta2)
    xe = xw + lengths.l3 * math.cos(phi_math)
    ze = zw + lengths.l3 * math.sin(phi_math)
    return Pose2D(xe=xe, ze=ze, phi=_phi_from_math(phi_math))


def wrist_from_end_effector(xe: float, ze: float, phi: float, lengths: ArmLengths) -> tuple[float, float]:
    # 已知末端位姿反推腕点（第三关节）位置
    phi_math = _phi_to_math(phi)
    xw = xe - lengths.l3 * math.cos(phi_math)
    zw = ze - lengths.l3 * math.sin(phi_math)
    return xw, zw


def _in_limits(candidate: tuple[float, float, float], limits: JointLimits | None) -> bool:
    # 关节限位检查
    if limits is None:
        return True
    t1, t2, t3 = candidate
    return (
        limits.theta1[0] <= t1 <= limits.theta1[1]
        and limits.theta2[0] <= t2 <= limits.theta2[1]
        and limits.theta3[0] <= t3 <= limits.theta3[1]
    )


def _fit_to_limits(
    candidate: tuple[float, float, float],
    limits: JointLimits | None,
    reference: tuple[float, float, float] | None = None,
) -> tuple[tuple[float, float, float], bool]:
    # 在等价角 (±2pi) 中寻找最合适表达：
    # - 无 reference：优先最小偏移
    # - 有 reference：优先最接近当前姿态
    if limits is None:
        return candidate, True
    best: tuple[float, float, float] | None = None
    best_cost = float("inf")
    shifts = (-2 * math.pi, 0.0, 2 * math.pi)
    for s1 in shifts:
        for s2 in shifts:
            for s3 in shifts:
                option = (candidate[0] + s1, candidate[1] + s2, candidate[2] + s3)
                if not _in_limits(option, limits):
                    continue
                if reference is None:
                    cost = (s1 * s1) + (s2 * s2) + (s3 * s3)
                else:
                    cost = _angles_cost(option, reference)
                if cost < best_cost:
                    best = option
                    best_cost = cost
    if best is None:
        return candidate, False
    return best, True


def _above_min_y(candidate: tuple[float, float, float], lengths: ArmLengths, min_y: float, epsilon: float) -> bool:
    # 工作空间高度约束：三个关节点都不能低于 min_y
    t1, t2, t3 = candidate
    y1 = lengths.l1 * math.sin(t1)
    y2 = y1 + lengths.l2 * math.sin(t1 + t2)
    y3 = y2 + lengths.l3 * math.sin(t1 + t2 + t3)
    return y1 >= (min_y - epsilon) and y2 >= (min_y - epsilon) and y3 >= (min_y - epsilon)


def solve_all_inverse_kinematics(
    xe: float,
    ze: float,
    phi: float,
    lengths: ArmLengths,
    limits: JointLimits | None = None,
    min_y: float | None = None,
    current_angles: tuple[float, float, float] | None = None,
    epsilon: float = 1e-4,
) -> list[IKCandidate]:
    # 计算所有数学分支候选解，并进行限位/工作空间过滤打标
    phi_math = _phi_to_math(phi)
    xw, zw = wrist_from_end_effector(xe, ze, phi, lengths)
    r_sq = xw * xw + zw * zw
    r = math.sqrt(r_sq)

    # 可达性外环检查：目标太远
    if r > (lengths.l1 + lengths.l2) + epsilon:
        return [
            IKCandidate(0.0, 0.0, 0.0, "none", False, False, float("inf"), "目标点超出最大臂展")
        ]
    # 可达性内环检查：目标太近（落在两连杆差长形成的内孔）
    if r < abs(lengths.l1 - lengths.l2) - epsilon:
        return [
            IKCandidate(0.0, 0.0, 0.0, "none", False, False, float("inf"), "目标点落入不可达内环")
        ]

    candidates: list[tuple[float, float, float, str]] = []

    # 特解A：垂直奇异位姿（腕点在 y 轴且 r≈L1+L2）
    if abs(xw) < epsilon and abs(r - (lengths.l1 + lengths.l2)) < epsilon:
        t1 = math.pi / 2 if zw > 0 else -math.pi / 2
        t2 = 0.0
        t3 = phi_math - t1 - t2
        candidates.append((t1, t2, t3, "vertical_singular"))
    # 特解B：完全折叠（仅 L1≈L2 且腕点回到原点）
    elif r < epsilon and abs(lengths.l1 - lengths.l2) < epsilon:
        t1 = 0.0
        t2 = math.pi
        t3 = phi_math - t1 - t2
        candidates.append((t1, t2, t3, "folded_singular"))
    else:
        # 常规2R逆解：固定采用 elbow_up 分支
        cos_t2 = (r_sq - lengths.l1 * lengths.l1 - lengths.l2 * lengths.l2) / (2 * lengths.l1 * lengths.l2)
        cos_t2 = _clamp(cos_t2, -1.0, 1.0)
        t2 = -math.acos(cos_t2)
        alpha = math.atan2(zw, xw)
        beta = math.atan2(lengths.l2 * math.sin(t2), lengths.l1 + lengths.l2 * math.cos(t2))
        t1 = alpha - beta
        t3 = phi_math - t1 - t2
        candidates.append((t1, t2, t3, "elbow_up"))

    # 对每个分支做：等价角拟合、工作空间约束检查、残差计算
    solved: list[IKCandidate] = []
    for t1, t2, t3, branch in candidates:
        fitted, within_limits = _fit_to_limits((t1, t2, t3), limits, reference=current_angles)
        above_min_y = True if min_y is None else _above_min_y(fitted, lengths, min_y=min_y, epsilon=epsilon)
        pose = forward_kinematics(fitted[0], fitted[1], fitted[2], lengths)
        residual = math.hypot(pose.xe - xe, pose.ze - ze) + abs(_angle_error(pose.phi, phi))
        effective_valid = within_limits and above_min_y
        reasons: list[str] = []
        if not within_limits:
            reasons.append("关节角超限")
        if not above_min_y:
            reasons.append("连杆越过Y下限")
        reason = " | ".join(reasons)
        solved.append(
            IKCandidate(
                theta1=fitted[0],
                theta2=fitted[1],
                theta3=fitted[2],
                branch=branch,
                reachable=True,
                within_limits=effective_valid,
                residual=residual,
                reason=reason,
            )
        )
    return solved


def inverse_kinematics(
    xe: float,
    ze: float,
    phi: float,
    lengths: ArmLengths,
    limits: JointLimits | None = None,
    min_y: float | None = None,
    current_angles: tuple[float, float, float] | None = None,
    preference: ElbowPreference = "elbow_up",
    continuity_mode: ContinuityMode = "strict",
    sign_flip_threshold: float = math.radians(8.0),
    max_joint_step: float = math.radians(115.0),
) -> IKCandidate | None:
    # 主逆解入口：返回“一个最合适”的候选解
    candidates = solve_all_inverse_kinematics(
        xe,
        ze,
        phi,
        lengths,
        limits=limits,
        min_y=min_y,
        current_angles=current_angles,
    )
    valid = [c for c in candidates if c.reachable and c.within_limits]
    if not valid:
        return None

    # 单分支模式下，始终启用连续门控与连续性惩罚
    if current_angles is not None:
        continuity_valid = [
            c
            for c in valid
            if _continuity_ok(
                current_angles=current_angles,
                candidate=c,
                sign_threshold=sign_flip_threshold,
                max_joint_step=max_joint_step,
            )
        ]
        if not continuity_valid:
            return None
        pool = continuity_valid
        current_t2 = current_angles[1]
        current_t3 = current_angles[2]

        def continuity_penalty(c: IKCandidate) -> float:
            # 对符号翻转进行代价惩罚，降低分支突切概率
            penalty = 0.0
            if abs(current_t2) > 1e-3 and abs(c.theta2) > 1e-3 and (current_t2 * c.theta2 < 0):
                penalty += 1.5
            if abs(current_t3) > 1e-3 and abs(c.theta3) > 1e-3 and (current_t3 * c.theta3 < 0):
                penalty += 0.8
            return penalty

        return min(
            pool,
            key=lambda c: continuity_penalty(c) + _angles_cost((c.theta1, c.theta2, c.theta3), current_angles),
        )
    return valid[0]
