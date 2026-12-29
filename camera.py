import numpy as np
import pybullet as p

W, H = 640, 480
FOV = 60.0
NEAR, FAR = 0.1, 3.0
EYE = [0.45, 0.0, 1.30]        # 相机位置
TARGET = [0.45, 0.0, 0.0]      # 相机看向哪
UP = [0.0, 1.0, 0.0]           # 图像“上方”对应世界 +y

VIEW = p.computeViewMatrix(EYE, TARGET, UP)
PROJ = p.computeProjectionMatrixFOV(FOV, W / H, NEAR, FAR)

def render():
    """返回 rgb(H×W×3)、depth(H×W)、seg(H×W)"""
    img = p.getCameraImage(W, H, VIEW, PROJ)
    rgb = np.array(img[2], dtype=np.uint8).reshape(H, W, 4)[:, :, :3]
    depth = np.array(img[3]).reshape(H, W)
    seg = np.array(img[4]).reshape(H, W)
    return rgb, depth, seg

def pixel_to_world(u, v, d):
    """像素坐标 (u,v)（列,行）和深度缓冲值 d -> 世界坐标 [x,y,z]"""
    f = np.array(TARGET, float) - np.array(EYE, float)
    f /= np.linalg.norm(f)                 # 相机朝前
    r = np.cross(f, UP); r /= np.linalg.norm(r)   # 相机朝右
    uu = np.cross(r, f)                    # 相机朝上

    t = np.tan(np.radians(FOV / 2))
    ndc_x = (u + 0.5) / W * 2 - 1
    ndc_y = 1 - (v + 0.5) / H * 2
    direction = f + r * ndc_x * (W / H) * t + uu * ndc_y * t

    z = NEAR * FAR / (FAR - (FAR - NEAR) * d)     # 深度缓冲 -> 沿光轴真实距离
    return np.array(EYE, float) + z * direction


