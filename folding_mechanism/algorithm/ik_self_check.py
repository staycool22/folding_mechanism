import math
import random

from algorithm.planar_3r_kinematics import ArmLengths, JointLimits, forward_kinematics, inverse_kinematics


def run_self_check(samples: int = 2000, seed: int = 7) -> int:
    random.seed(seed)
    lengths = ArmLengths(0.35, 0.28, 0.18)
    limits = JointLimits(
        theta1=(-math.radians(170), math.radians(170)),
        theta2=(-math.radians(150), math.radians(150)),
        theta3=(-math.radians(170), math.radians(170)),
    )
    fail = 0
    for _ in range(samples):
        t1 = random.uniform(*limits.theta1)
        t2 = random.uniform(*limits.theta2)
        t3 = random.uniform(*limits.theta3)
        pose = forward_kinematics(t1, t2, t3, lengths)
        solved = inverse_kinematics(
            xe=pose.xe,
            ze=pose.ze,
            phi=pose.phi,
            lengths=lengths,
            limits=limits,
            current_angles=(t1, t2, t3),
            preference="closest",
        )
        if solved is None:
            fail += 1
            continue
        back = forward_kinematics(solved.theta1, solved.theta2, solved.theta3, lengths)
        err = math.hypot(back.xe - pose.xe, back.ze - pose.ze) + abs(math.atan2(math.sin(back.phi - pose.phi), math.cos(back.phi - pose.phi)))
        if err > 1e-6:
            fail += 1
    print(f"self_check: samples={samples}, fail={fail}, pass={samples - fail}")
    return fail


if __name__ == "__main__":
    raise SystemExit(1 if run_self_check() else 0)
