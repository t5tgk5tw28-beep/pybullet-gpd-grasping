import subprocess
from pathlib import Path
import numpy as np
import pybullet as p
import pybullet_data
from PIL import Image
from scene import build_scene
from robot import load_panda, arm_to, ik, READY
from camera import W, H, FOV, NEAR, FAR, EYE, TARGET, UP, render

ROOT = Path(__file__).resolve().parent
GPD_BUILD = Path("/home/mc0s/robotics/gpd/build")
GPD_EXE = GPD_BUILD / "save_grasps"
GPD_CFG = Path("/home/mc0s/robotics/gpd/cfg/pybullet_params.cfg")
PCD = ROOT / "scene.pcd"
GRASPS = Path("/home/mc0s/robotics/gpd/build/grasps.txt")
SHOTS_DIR = ROOT / "shots"

forward = np.array(TARGET, float) - np.array(EYE, float)
forward /= np.linalg.norm(forward)
right = np.cross(forward, UP); right /= np.linalg.norm(right)
up = np.cross(right, forward)


def mat2quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0); w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s; y = (R[0, 2] - R[2, 0]) * s; z = (R[1, 0] - R[0, 1]) * s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]); w = (R[2, 1] - R[1, 2]) / s
            x, y, z = 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]); w = (R[0, 2] - R[2, 0]) / s
            x, y, z = (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]); w = (R[1, 0] - R[0, 1]) / s
            x, y, z = (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return np.array([x, y, z, w])


def export_cloud():
    _, depth, _ = render()
    nx = (np.arange(W) + 0.5) / W * 2 - 1
    ny = 1 - (np.arange(H) + 0.5) / H * 2
    t = np.tan(np.radians(FOV / 2))
    direction = (forward[None, None, :]
                 + (nx[None, :] * (W / H) * t)[..., None] * right
                 + (ny[:, None] * t)[..., None] * up)
    z = NEAR * FAR / (FAR - (FAR - NEAR) * depth)
    points = np.array(EYE) + z[..., None] * direction
    x, y, h = points[..., 0], points[..., 1], points[..., 2]
    mask = ((depth < 0.999) & (x > 0.25) & (x < 0.65)
            & (y > -0.30) & (y < 0.30) & (h > 0.005) & (h < 0.30))
    cloud = points[mask].astype(np.float32)
    with PCD.open("w") as f:
        f.write("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                f"WIDTH {len(cloud)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                f"POINTS {len(cloud)}\nDATA ascii\n")
        np.savetxt(f, cloud, fmt="%.6f")
    return len(cloud)


def run_gpd():
    if GRASPS.exists():
        GRASPS.unlink()
    subprocess.run([str(GPD_EXE), str(GPD_CFG), str(PCD)],
                   cwd="/home/mc0s/robotics/gpd/build",
                   capture_output=True, text=True, timeout=300)
    return GRASPS.exists() and GRASPS.stat().st_size > 0


def parse_grasps():
    grasps = []
    for line in GRASPS.read_text().splitlines():
        if line.strip():
            grasps.append([float(t) for t in line.split()])
    grasps.sort(key=lambda v: -v[0])
    return grasps


def try_grasp(arm, truth, v, offset=0.04):
    pos = np.array(v[1:4])
    R = np.array(v[4:13]).reshape(3, 3, order="F")
    z = R[:, 0]; y = R[:, 1]; x = np.cross(y, z)
    q = list(mat2quat(np.column_stack([x, y, z])))
    approach = z
    pos = pos + approach * offset
    best = min(truth, key=lambda t: np.linalg.norm(np.array(t[2]) - pos))
    box_id = best[1]
    z0 = p.getBasePositionAndOrientation(box_id)[0][2]
    pre = pos - approach * 0.12
    arm_to(arm, ik(arm, pre, q), 0.04, 240)
    arm_to(arm, ik(arm, pos, q), 0.04, 240)
    arm_to(arm, ik(arm, pos, q), 0.0, 240)
    lift = pos - approach * 0.12
    arm_to(arm, ik(arm, lift, q), 0.0, 240)
    z1 = p.getBasePositionAndOrientation(box_id)[0][2]
    return z1 > z0 + 0.05, best[0]


def save_snapshot(seed, idx, color):
    SHOTS_DIR.mkdir(exist_ok=True)
    eye = [0.65, -0.75, 0.55]
    target = [0.45, 0.0, 0.12]
    up = [0, 0, 1]
    view = p.computeViewMatrix(eye, target, up)
    proj = p.computeProjectionMatrixFOV(fov=55, aspect=4.0 / 3.0, nearVal=0.05, farVal=5.0)
    w, h, rgba, depth, seg = p.getCameraImage(W, H, viewMatrix=view,
        projectionMatrix=proj, renderer=p.ER_TINY_RENDERER)
    rgb = np.asarray(rgba, dtype=np.uint8).reshape(H, W, 4)[:, :, :3]
    name = f"seed{seed}_{color}_cand{idx}.png"
    Image.fromarray(rgb).save(str(SHOTS_DIR / name))
    print(f"  [截图] {name}", flush=True)


def one_seed(seed):
    print(f"[seed {seed}] 重建场景...", flush=True)
    p.resetSimulation()
    p.setGravity(0, 0, -9.81)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")
    truth = build_scene(seed)
    arm = load_panda()
    arm_to(arm, READY, 0.04, 300)
    print(f"[seed {seed}] 导出点云...", flush=True)
    n = export_cloud()
    print(f"[seed {seed}] 点云 {n} 点", flush=True)
    if n == 0:
        return seed, False, 0, "点云为空"
    print(f"[seed {seed}] GPD 检测中...", flush=True)
    if not run_gpd():
        return seed, False, 0, "GPD无输出"
    grasps = parse_grasps()
    print(f"[seed {seed}] {len(grasps)} 个候选，开始抓取", flush=True)
    if not grasps:
        return seed, False, 0, "无候选"
    for i, v in enumerate(grasps):
        success, color = try_grasp(arm, truth, v)
        if success:
            save_snapshot(seed, i + 1, color)
            return seed, True, i + 1, f"{color} 候选{i+1}成功"
        arm_to(arm, READY, 0.04, 300)
    return seed, False, len(grasps), "全部候选失败"


if __name__ == "__main__":
    N = 10
    p.connect(p.DIRECT)
    results = []
    for seed in range(N):
        res = one_seed(seed)
        results.append(res)
        print(f"seed {seed}: 成功={res[1]}  尝试次数={res[2]}  {res[3]}", flush=True)
    n_ok = sum(r[1] for r in results)
    tried = [r[2] for r in results if r[1]]
    print(f"\n===== 成功率: {n_ok}/{N} = {n_ok/N*100:.0f}% =====")
    if tried:
        print(f"成功场景平均尝试次数: {sum(tried)/len(tried):.2f}")
    p.disconnect()
