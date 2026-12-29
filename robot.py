import time
import pybullet as p

READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]   # 准备姿势
EE_LINK = 11          # 抓握点（panda_grasptarget）
FINGERS = [9, 10]     # 两根手指

def load_panda():
    return p.loadURDF("franka_panda/panda.urdf",
                      basePosition=[0, 0, 0], useFixedBase=True)

def arm_to(arm, q, gap, steps):
    """臂关节走到 q，手指张/合到 gap，持续 steps 步"""
    for _ in range(steps):
        p.setJointMotorControlArray(arm, list(range(7)), p.POSITION_CONTROL,
                                    targetPositions=q, forces=[200] * 7)
        p.setJointMotorControlArray(arm, FINGERS, p.POSITION_CONTROL,
                                    targetPositions=[gap, gap], forces=[20, 20])
        p.stepSimulation()
        time.sleep(1 / 240)

def ik(arm, xyz, orn):
    sol = p.calculateInverseKinematics(arm, EE_LINK, xyz, orn,maxNumIterations=200, residualThreshold=1e-6)
    return list(sol[:7])

