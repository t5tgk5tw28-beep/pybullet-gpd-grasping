import numpy as np
import pybullet as p
import pybullet_data
from scene import build_scene
from robot import load_panda, arm_to, ik, READY, EE_LINK, FINGERS


def mat2quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x, y, z = 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x, y, z = (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x, y, z = (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return np.array([x, y, z, w])


def parse_grasps(path="grasps.txt"):
    """读取所有候选，按 score 降序排序返回列表"""
    grasps = []
    for line in open(path).read().splitlines():
        if line.strip():
            grasps.append([float(t) for t in line.split()])
    grasps.sort(key=lambda v: -v[0])   # v[0] 是 score，降序
    return grasps


def try_grasp(arm, truth, v, offset=0.04):
    """执行单个候选抓取，返回 (是否成功, 方块颜色, 抬起前高度, 抬起后高度)"""
    pos = np.array(v[1:4])
    R = np.array(v[4:13]).reshape(3, 3, order="F")
    z = R[:, 0]                 # approach：Panda z 指向物体
    y = R[:, 1]                 # binormal：Panda y = 手指开合方向
    x = np.cross(y, z)          # 叉积保证右手系 det=+1
    q = list(mat2quat(np.column_stack([x, y, z])))
    approach = z
    pos = pos + approach * offset       # 指尖深入补偿

    best = min(truth, key=lambda t: np.linalg.norm(np.array(t[2]) - pos))
    box_id = best[1]
    z0 = p.getBasePositionAndOrientation(box_id)[0][2]

    pre = pos - approach * 0.12
    arm_to(arm, ik(arm, pre, q), 0.04, 240)    # 预接近（张开手指）
    arm_to(arm, ik(arm, pos, q), 0.04, 240)    # 下降到抓取点
    arm_to(arm, ik(arm, pos, q), 0.0, 240)     # 合拢夹住
    lift = pos - approach * 0.12
    arm_to(arm, ik(arm, lift, q), 0.0, 240)    # 抬起

    z1 = p.getBasePositionAndOrientation(box_id)[0][2]
    return z1 > z0 + 0.05, best[0], z0, z1


# ===== 主流程 =====
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")
truth = build_scene(0)
arm = load_panda()
arm_to(arm, READY, 0.04, 300)

grasps = parse_grasps()
print(f"共 {len(grasps)} 个候选，按 score 降序尝试")

for i, v in enumerate(grasps):
    print(f"\n--- 候选 {i+1}/{len(grasps)}  score={v[0]:.1f} ---")
    success, color, z0, z1 = try_grasp(arm, truth, v)
    print(f"{color} 方块: 抬起前 {z0:.3f} -> 抬起后 {z1:.3f}")
    if success:
        print(f"候选 {i+1} 抓取成功！")
        break
    print(f"候选 {i+1} 失败，复位后尝试下一个")
    arm_to(arm, READY, 0.04, 300)      # 回 READY + 张开手指
else:
    print("所有候选都失败了")

input("按回车关闭窗口...")
p.disconnect()

