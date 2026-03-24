# 三轴机械臂运动学解算文档 (平面 3R 构型)

## 1. 机械臂构型与物理约束
本机械臂由三个旋转关节（R-R-R）组成，底座不能旋转。所有三个关节的旋转轴相互平行，因此机械臂的运动被严格限制在一个**二维平面**内。
这是一种典型的**平面 3R 机构（Planar 3R Mechanism）**。

### 1.1 结构特点
* **关节 1（肩关节）**：控制连杆 L1 俯仰。
* **关节 2（肘关节）**：控制连杆 L2 相对于 L1 俯仰。
* **关节 3（腕关节）**：控制连杆 L3 相对于 L2 俯仰。
* **末端约束**：工作时，连杆 L3 必须与水平面保持固定夹角 $\phi$（由任务动态给定，如要求始终保持水平，则 $\phi = 0$）。

### 1.2 符号与参数定义
| 符号 | 含义 |
| :--- | :--- |
| $L_1, L_2, L_3$ | 连杆 1、2、3 的物理长度 (m) |
| $\theta_1, \theta_2, \theta_3$ | 关节 1、2、3 的电机控制角度 (rad) |
| $(x_e, z_e)$ | 末端执行器在工作平面内的二维坐标 (m) |
| $(x_w, z_w)$ | 腕点（关节 3 轴心）的二维坐标 (m) |
| $\phi$ | 连杆 L3 与水平面的绝对夹角 (rad)，**逆解时的已知常量** |

### 1.3 零位定义与坐标系
采用二维直角坐标系 (X-Z 平面)：
* **X 轴**：水平向前。
* **Z 轴**：竖直向上。
* **原点 (0,0)**：基座（关节1的旋转轴心）。

**零位姿态（所有 $\theta = 0$ 时）**：
* 所有的连杆 $L_1, L_2, L_3$ 均水平向前伸直（沿 X 轴正方向）。
* 此时末端位置为 $(L_1+L_2+L_3, 0)$，$\phi = 0$。

---

## 2. 正运动学 (Forward Kinematics)
已知关节角度 $(\theta_1, \theta_2, \theta_3)$，求解末端坐标 $(x_e, z_e)$ 和末端绝对姿态角 $\phi$。

基于平面几何，各连杆相对于水平面的绝对倾角为：
* L1 绝对角： $\alpha_1 = \theta_1$
* L2 绝对角： $\alpha_2 = \theta_1 + \theta_2$
* L3 绝对角： $\alpha_3 = \theta_1 + \theta_2 + \theta_3$

### 2.1 末端姿态角
$$
\phi = \theta_1 + \theta_2 + \theta_3
$$

### 2.2 末端位置
腕点坐标 $(x_w, z_w)$：
$$
x_w = L_1 \cos(\theta_1) + L_2 \cos(\theta_1 + \theta_2)
$$
$$
z_w = L_1 \sin(\theta_1) + L_2 \sin(\theta_1 + \theta_2)
$$

末端坐标 $(x_e, z_e)$：
$$
x_e = x_w + L_3 \cos(\phi)
$$
$$
z_e = z_w + L_3 \sin(\phi)
$$

---

## 3. 逆运动学 (Inverse Kinematics)
已知目标末端坐标 $(x_e, z_e)$ 和目标末端姿态 $\phi$，求解各关节角度 $(\theta_1, \theta_2, \theta_3)$。

### 步骤 1：反推腕点坐标
由于 $\phi$ 是已知的强制约束，我们可以直接从末端坐标反推关节 3（腕点）的位置：
$$
x_w = x_e - L_3 \cos(\phi)
$$
$$
z_w = z_e - L_3 \sin(\phi)
$$

### 步骤 2：求解前两轴角度 ($\theta_1, \theta_2$)
此时问题降维成一个标准的 **平面 2R 机械臂** 求逆解。
计算基座到腕点的直线距离平方 $r^2$：
$$
r^2 = x_w^2 + z_w^2
$$

**可达性检查**：
* 如果 $\sqrt{r^2} > L_1 + L_2$，目标点太远，无法到达。
* 如果 $\sqrt{r^2} < |L_1 - L_2|$，目标点太近，由于连杆长度限制无法到达。

利用余弦定理求解 $\theta_2$：
$$
\cos(\theta_2) = \frac{r^2 - L_1^2 - L_2^2}{2 L_1 L_2}
$$
$$
\theta_2 = \pm \arccos(\cos(\theta_2))
$$
*(注：$\theta_2 > 0$ 和 $\theta_2 < 0$ 分别对应“肘部向下”和“肘部向上”两种构型。在实际代码中，应根据机械臂是否会与地面干涉来选择一个符号，或者选择距离当前角度最近的解)*

求解 $\theta_1$：
$$
\alpha = \text{atan2}(z_w, x_w)
$$
$$
\beta = \text{atan2}(L_2 \sin(\theta_2), L_1 + L_2 \cos(\theta_2))
$$
$$
\theta_1 = \alpha - \beta
$$

### 步骤 3：求解第三轴角度 ($\theta_3$)
根据正向运动学中姿态角的累加关系：
$$
\theta_3 = \phi - \theta_1 - \theta_2
$$

---

## 4. 核心控制逻辑伪代码 (Python)

```python
import math

def inverse_kinematics_planar_3r(xe, ze, phi, L1, L2, L3, limits=None):
    """
    平面 3R 机构逆运动学解算
    :param xe: 末端目标 X 坐标 (前方)
    :param ze: 末端目标 Z 坐标 (高度)
    :param phi: L3 连杆与水平面的绝对夹角约束 (rad)，例如垂直于地面时 phi = pi/2 或 -pi/2
    :param limits: 关节限位 [(min1, max1), (min2, max2), (min3, max3)]，单位 rad
    :return: (theta1, theta2, theta3) 或 None (不可达)
    """
    # 1. 计算腕点坐标
    xw = xe - L3 * math.cos(phi)
    zw = ze - L3 * math.sin(phi)
    
    # 2. 计算基座到腕点的距离平方
    r_sq = xw**2 + zw**2
    r = math.sqrt(r_sq)
    
    # 3. 特殊构型（特解）处理
    EPSILON = 1e-4
    
    # 特解 A：完全垂直（L1, L2, L3 均垂直于地面，即腕点在原点正上方/下方，r ≈ L1+L2）
    # 当 xw ≈ 0 时，说明腕点在基座的正上方或正下方。
    # 如果此时 r ≈ L1 + L2，说明手臂完全伸直且垂直。
    if abs(xw) < EPSILON and abs(r - (L1 + L2)) < EPSILON:
        # 如果 z_w > 0，向上垂直；如果 z_w < 0，向下垂直
        theta1 = math.pi / 2 if zw > 0 else -math.pi / 2
        theta2 = 0.0
        theta3 = phi - theta1 - theta2
        return theta1, theta2, theta3
        
    # 特解 B：完全折叠（L1, L2 平行于地面，且完全重叠/折叠）
    # 当腕点回到原点附近 (r ≈ 0)，这意味着 L1 和 L2 长度相等 (L1=L2) 且完全折回重合。
    # 此时 theta1 和 theta2 有无数解，需要人为规定。
    if r < EPSILON:
        if abs(L1 - L2) < EPSILON:
            # 假设默认让 L1, L2 保持水平姿态折叠（平行于地面）
            theta1 = 0.0        # L1 水平向前
            theta2 = math.pi    # L2 完全折回 (180度)
            theta3 = phi - theta1 - theta2
            return theta1, theta2, theta3
        else:
            # 如果 L1 != L2，腕点不可能回到原点，此状态不可达
            return None

    # 4. 边界与可达性常规检查
    if r > (L1 + L2) + EPSILON or r < abs(L1 - L2) - EPSILON:
        return None  # 目标超出工作空间
        
    # 5. 求解 theta2 的两个可能数学解（肘部向下和肘部向上）
    cos_t2 = (r_sq - L1**2 - L2**2) / (2 * L1 * L2)
    # 处理浮点数精度问题导致的溢出（尤其是接近完全伸直或完全折叠时）
    cos_t2 = max(-1.0, min(1.0, cos_t2)) 
    
    theta2_sol1 = math.acos(cos_t2)       # 解1：肘部向下 (theta2 >= 0)
    theta2_sol2 = -math.acos(cos_t2)      # 解2：肘部向上 (theta2 <= 0)
    
    # 存储所有物理上限位合法的候选解
    valid_solutions = []
    
    for t2 in (theta2_sol1, theta2_sol2):
        # 6. 求解对应的 theta1
        alpha = math.atan2(zw, xw)
        beta = math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
        t1 = alpha - beta
        
        # 7. 求解对应的 theta3
        t3 = phi - t1 - t2
        
        # 8. 关节限位检查 (Limit Check)
        if limits is None or (
            limits[0][0] <= t1 <= limits[0][1] and
            limits[1][0] <= t2 <= limits[1][1] and
            limits[2][0] <= t3 <= limits[2][1]
        ):
            valid_solutions.append((t1, t2, t3))
            
    # 9. 结果输出与多解决策
    if not valid_solutions:
        return None # 理论上可达，但被物理限位卡死，视为不可达
        
    # 如果有多个可行解，通常选择与当前机械臂真实姿态最接近的一个（最短路径原则）
    # 这里为了伪代码简洁，默认返回第一个可行解
    return valid_solutions[0]
```

## 5. 常见工程注意事项
1. **工作空间保护**：严禁给出干涉区域（如 $z_e < 0$ 且超出底座边缘）的坐标点，避免机械臂撞击地面或自身。
2. **多解决策**：如果机械臂允许手肘朝上（$\theta_2 < 0$）和手肘朝下（$\theta_2 > 0$），需要在程序中加入平滑切换和最优解选择逻辑。
3. **奇异点规避与特解处理**：
   * **完全垂直**：当 $x_w \approx 0$ 且 $r \approx L_1+L_2$ 时，常规的 `atan2` 可能会因为 $x_w$ 接近 0 产生角度跳变。此时强制令 $\theta_1 = \pm 90^\circ$，$\theta_2 = 0$ 是最稳妥的特解。
   * **完全折叠**：当目标腕点回到基座原点时（前提是 $L_1 = L_2$），数学上有无数解。我们在算法中强制人为给定 $\theta_1 = 0^\circ, \theta_2 = 180^\circ$，使其保持水平折叠姿态。
4. **关节限位限制**：实际硬件电机有物理限位（例如 $\theta_2$ 可能只能在 -150° 到 150° 之间转动，这就意味着**完全折叠在物理上可能无法实现**，会发生电机碰撞），代码计算出的 $(\theta_1, \theta_2, \theta_3)$ 在发送给电机前，必须经过限位检查和截断。