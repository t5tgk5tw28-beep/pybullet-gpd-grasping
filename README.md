# PyBullet + GPD 抓取规划管线

一个**类别无关**的机器人抓取闭环管线：用 **PyBullet** 做仿真，用 **GPD（Grasp Pose Detection，抓取姿态检测）**&#8203; 从单视角点云中检测并执行 6 自由度抓取姿态，让 Franka Panda 机械臂抓取任意物体（方块、圆柱、球……）。

> **核心思路：** 不针对每种物体手写抓取规则，而是把单视角点云喂给 GPD，让它直接从几何结构里学习抓取可行性——一套模型，适用所有物体。

---

## 管线总览

```
┌──────────┐     ┌───────────────┐     ┌────────────────┐     ┌──────────┐     ┌──────────────┐
│  相机    │ ──▶ │   点云        │ ──▶ │  GPD (LeNet)   │ ──▶ │   IK /   │ ──▶ │  抓取并抬起  │
│  (EYE)   │     │  (单视角)     │     │  抓取评分      │     │  臂到位  │     │  评测        │
└──────────┘     └───────────────┘     └────────────────┘     └──────────┘     └──────────────┘
```

1. **感知** —— 由固定眼在手上的相机渲染深度点云。
2. **检测** —— GPD 采样抓取候选，并用学到的质量评分排序。
3. **执行** —— 把 GPD 的抓取坐标系映射到 Panda 末端，跑 IK、闭合手指、抬起。
4. **评测** —— 按评分从高到低依次尝试候选；抬起成功即判定该场景抓取成功。
5. **可视化** —— 保存每次成功抓取的侧视角截图，用于文档展示。

---

## 特性

- **类别无关** —— 无任何按形状划分的规则，对未见过的物体几何也适用。
- **多候选重试** —— 若最高分候选失败，机械臂复位到 READY 再尝试下一个候选。
- **正确的坐标系对齐** —— 处理 GPD → Panda 的坐标系映射（approach / binormal / axis），以及手掌底部到手尖的偏移。
- **无头批量评测** —— 在 `DIRECT` 模式下运行，通过子进程调用 GPD，实现快速离线测试。
- **自动截图** —— 用侧视角渲染（`ER_TINY_RENDERER`）出图，供 README 和简历使用。

---

## 环境要求

- Ubuntu 20.04 / 22.04
- Python 3.8+
- [PyBullet](https://pybullet.org)（`pip install pybullet`）
- [GPD](https://github.com/atenpas/gpd)（已编译，`build/` 目录下有 `save_grasps`）

---

## 快速开始

```bash
cd ~/pybullet_learn/grasping

# 运行单场景抓取演示
python3 demo.py

# 运行完整离线评测（N 个场景）
python3 batch_eval.py --num 20
```

GPD 以子进程方式调用（工作目录必须是 GPD 的 `build/`，这样它才能找到模型文件）：

```python
subprocess.run([GPD_BUILD + "/save_grasps", "grasps.txt"],
               cwd=GPD_BUILD, ...)
```

---

## 项目结构

```
grasping/
├── camera.py       # 眼在手上的相机，点云采集
├── scene.py        # 随机场景（方块 / 圆柱 / 球，拒绝采样避免重叠）
├── robot.py        # Panda 加载、IK、机械臂运动
├── batch_eval.py   # 离线评测主脚本
├── demo.py         # 单场景演示
├── shots/          # 侧视角成功截图
└── docs/           # README / 简历用的演示图
```

---

## 坐标系映射（最关键的部分）

GPD 返回的旋转矩阵按**列序**排列为 `[approach, binormal, axis]`；Panda 末端坐标系用的是 `[z, y, x]`。映射关系如下：

```python
z = approach            # 抓取接近方向 → Panda 末端 z 轴
y = binormal
x = cross(y, z)         # 重建的右手系 x 轴
R_panda = column_stack([x, y, z])
```

GPD 返回的位置是**手掌底部**，而 Panda 的 `EE_LINK` 在**指尖**，因此沿接近方向加一个偏移：

```python
ee_pos = grasp_pos + 0.04 * approach
```

---

## 实验结果

| 指标 | 数值 |
| ---- | ---- |
| 评测场景数 | 20 |
| **总成功率** | **90%（18 / 20）**&#8203; |
| 最高分单候选成功率 | 75%（15 / 20） |
| 多候选重试救回 | +15 个百分点（3 个场景） |
| 平均尝试次数 | 1.44 |

多候选重试能救回「最高分抓取失败」的场景：机械臂复位到 `READY`，再按评分顺序尝试下一个候选。

---

## 抓取示例


| ![方块](docs/seed4_red_cube_cand1.png) | ![球](docs/demo_sphere.png) |

---

## 致谢

- [GPD](https://github.com/atenpas/gpd) —— 抓取姿态检测（ten Pas 等）
- [PyBullet](https://pybullet.org) —— 物理仿真与渲染

