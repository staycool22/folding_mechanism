# 三轴折叠机构运动学说明（与当前工程实现一致）

本文档以当前代码实现为准，覆盖以下模块：
- `folding_mechanism.algorithm.planar_3r_kinematics`
- 上层调用脚本（`tests`、`ui`、`tools`）中的解算使用方式

## 1. 机构与坐标定义

该机构是平面 3R（X-Z 平面）：
- X：水平向前
- Z：竖直向上
- 三个转轴平行，底座不自转

角度定义与代码约定：
- `theta1/theta2/theta3`：电机关节角（rad）
- 末端姿态输入 `phi` 采用工程约定，不是数学坐标系直接角
- 代码内部做了姿态换算：
  - `phi_math = phi + pi/2`
  - `phi = phi_math - pi/2`

因此当前工程中常用语义是：
- `phi = 0` 对应末端朝“竖直上方”方向（用于与实机零位/业务习惯对齐）

## 2. 数据结构与默认约束

核心结构体：
- `ArmLengths(l1, l2, l3)`：三段连杆长度（m）
- `JointLimits(theta1, theta2, theta3)`：关节限位（rad）
- `MotorAngleLimitsDeg(l1, l2, l3)`：电机限位（deg）
- `IKCandidate(...)`：单个候选逆解

默认电机角度限位（deg）：
- L1: `[60, 150]`
- L2: `[-120, 120]`
- L3: `[-85, 85]`

对应实现见 [planar_3r_kinematics.py:L35-L39](file:///e:/folding_mechanism/folding_mechanism/algorithm/planar_3r_kinematics.py#L35-L39)。

## 3. 正运动学

内部数学姿态角：
$$
\phi_{math} = \theta_1 + \theta_2 + \theta_3
$$

腕点：
$$
x_w = L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2)
$$
$$
z_w = L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)
$$

末端：
$$
x_e = x_w + L_3\cos(\phi_{math}), \quad
z_e = z_w + L_3\sin(\phi_{math})
$$

对外返回姿态为工程角：
$$
\phi = \phi_{math} - \frac{\pi}{2}
$$

## 4. 逆运动学流程（当前实现）

### 4.1 末端反推腕点

先将工程姿态转为内部数学姿态，再反推腕点：
$$
\phi_{math} = \phi + \frac{\pi}{2}
$$
$$
x_w = x_e - L_3\cos(\phi_{math}), \quad
z_w = z_e - L_3\sin(\phi_{math})
$$

### 4.2 可达性检查

设 $r=\sqrt{x_w^2+z_w^2}$：
- 若 $r > L_1+L_2+\epsilon$：超出最大臂展，不可达
- 若 $r < |L_1-L_2|-\epsilon$：落入内环，不可达

### 4.3 特殊分支

1) `vertical_singular`  
条件：`abs(xw) < eps` 且 `abs(r - (L1+L2)) < eps`  
处理：`theta1 = ±pi/2`, `theta2 = 0`, `theta3 = phi_math - theta1 - theta2`

2) `folded_singular`  
条件：`r < eps` 且 `abs(L1-L2) < eps`  
处理：`theta1 = 0`, `theta2 = pi`, `theta3 = phi_math - theta1 - theta2`

### 4.4 常规分支（固定单分支）

当前工程**固定只用 elbow_up**：
$$
\theta_2 = -\arccos\left(\text{clamp}\left(\frac{r^2-L_1^2-L_2^2}{2L_1L_2},-1,1\right)\right)
$$
$$
\alpha = \text{atan2}(z_w,x_w),\quad
\beta = \text{atan2}(L_2\sin\theta_2,\ L_1+L_2\cos\theta_2)
$$
$$
\theta_1 = \alpha-\beta,\quad
\theta_3 = \phi_{math}-\theta_1-\theta_2
$$

### 4.5 限位拟合与过滤

每个候选解都会做：
1. 等价角拟合（在每轴 `{-2π,0,+2π}` 中找最优表达）
2. 关节限位检查（`JointLimits`）
3. 可选工作空间下限检查（`min_y`，要求每个关节点高度不低于阈值）
4. 残差计算（位置误差 + 姿态误差）

## 5. 主入口 inverse_kinematics 的选解逻辑

主入口先拿所有 `reachable & within_limits` 的候选：
- 没有候选：返回 `None`
- 有 `current_angles`：按“连续性代价 + 角距离代价”选最小
- 无 `current_angles`：返回第一个有效候选

连续性代价包含符号翻转惩罚：
- `theta2` 翻转：`+1.5`
- `theta3` 翻转：`+0.8`

## 6. 与接口参数的实际关系（重要）

当前版本中，以下参数保留在签名里用于兼容，但未参与硬约束筛选：
- `preference`
- `continuity_mode`
- `sign_flip_threshold`
- `max_joint_step`

另外，`_continuity_ok(...)` 函数已实现但当前主流程未调用。  
因此目前是“**软惩罚选最近解**”，不是“**硬门控拒绝解**”。

## 7. 工程使用建议

1. 实机下发前务必做二次检查：
   - `motor_angles_within_limits_deg(...)`
   - 业务侧行程/碰撞约束
2. 若目标接近奇异位姿，优先启用候选可视化（UI 已有）并保留回退策略。
3. 若后续需要严格连续门控，可在 `inverse_kinematics` 中接入 `_continuity_ok`，再决定是“拒绝”还是“降级回退”。

## 8. 关键代码位置

- 模块定义与默认限位：[planar_3r_kinematics.py:L12-L39](file:///e:/folding_mechanism/folding_mechanism/algorithm/planar_3r_kinematics.py#L12-L39)
- 姿态换算与 FK/腕点计算：[planar_3r_kinematics.py:L101-L149](file:///e:/folding_mechanism/folding_mechanism/algorithm/planar_3r_kinematics.py#L101-L149)
- 全量候选解求解：[planar_3r_kinematics.py:L204-L283](file:///e:/folding_mechanism/folding_mechanism/algorithm/planar_3r_kinematics.py#L204-L283)
- 主逆解入口与选解策略：[planar_3r_kinematics.py:L285-L331](file:///e:/folding_mechanism/folding_mechanism/algorithm/planar_3r_kinematics.py#L285-L331)
