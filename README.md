# Mars-Planner 🚀

Mars-Planner 是一套面向工业界的**自动驾驶局部轨迹规划（Local Trajectory Planning）**系统原型。本系统参考了百度 Apollo 经典的 **EM Planner（横纵向解耦）** 架构。针对复杂城市或高速路况，实现了能够兼顾安全性（绝对避障）与舒适性（平滑曲率、控制加减速）的综合决策大脑。

## 🎯 核心特性与架构 (Architecture)

本系统在 **Frenet 坐标系 (S-L)** 与 **时间-空间图 (S-T 图)** 下独立求解并融合轨迹：

1. **Path Planning (横向路径规划 / E-Step)**
   * **DP 走廊开辟**: 基于格子空间(Lattice)的动态规划，前向计算避开静态障碍物的粗糙参考线。加入对软硬边界的检测机制。
   * **QP 轨迹平滑**: (基于 `osqp`) 利用离散点差分矩阵 (FEM Pos Deviation)，构建以路径平滑度 (dl) 和曲率 (ddl) 为核心的二次规划 (Quadratic Programming) 凸面优化模型，将极其生硬的折线“猛拉”成丝滑可追踪的曲线。
   
2. **Speed Planning (纵向速度规划 / M-Step)**
   * **S-T Graph 降维打击**: 将前方横穿的行人、插队的动态车辆抽象投影到 S-T 时间距离图中，呈现为带有时间戳的禁戒矩阵框。
   * **动态速度流形**: 基于 DP 在安全无碰撞的时间缝隙中插入速度流线以最小化加速度体感损耗，实现加速超车、减速让行等拟人化驾驶操作。

## 📂 目录结构 (Structure)

```text
mars_planner/
├── config.py                # 全局物理配置、网格打点步长与代价权重(Cost Weights)
├── dp_path_planner.py       # 横向空间 DP 搜索求解器
├── qp_path_smoother.py      # 横向空间 QP 平滑求解器 (依赖 osqp, scipy)
├── dp_speed_planner.py      # 纵向时间 ST 图 DP 求解器
├── em_planner.py            # 中央控制大脑：时空解耦调度的总入口
├── demo_path_planner.py     # ✅ 测试 1: 仅测试避让静态障碍的路径平滑
├── demo_speed_planner.py    # ✅ 测试 2: 仅测试 ST 图的动态障碍物速度博弈
├── demo_em_planner.py       # ✅ 测试 3: 双联仪表盘 - EM 解耦轨迹融合最终输出图
└── demo_animation.py        # ✅ 测试 4: 时空推演联动效果动画验证！
```

## 🛠️ 环境依赖 (Dependencies)

本项目纯 Python 编写，涉及核心数学与矩阵运算库：
```bash
pip install numpy matplotlib scipy osqp
```
> **提示**: `osqp` 提供了核心二次规划能力，未安装的情况下代码会自动降级使用粗糙 DP 参考线展示结果。

## 🚦 快速开始 (Quick Start)

想要体验最壮观的带小车交互与双仪表监控界面，请直接运行终极动画演示代码：

```bash
python demo_animation.py
```
> 上面的命令会拉起一个 Matplotlib 画布，展示**实时车辆在 L(S) 地图的前进** 与 **S(T) 进度流** 的插值同步推演动画。

---

## 💼 致求职者：如何将本项目写进简历？

如果您正在准备自动驾驶算法/规控方向的求职，可以参考以下描述项：
* **项目描述**: 搭建基于横纵向解耦结构 (类 Apollo EM Planner) 的局部决策规划器。
* **算法实现**: 
  * 熟悉 Frenet 坐标转换，构建 S-L 网格，采用**动态规划 (DP)** 进行带边界硬约束与安全缓冲软约束的前向搜索寻找 Path Reference。
  * 将规控问题抽象为**二次规划 (QP) 凸优化问题**，使用差分矩阵针对路径曲率与偏离代价设立 Hessian 矩阵，利用 OSQP 求解器实现平滑的高质量可行迹。
  * 构建**时空图 (ST-Graph)** 处理动态障碍物环境，利用 DP 规划平移、滑行与匀速通过的速度(Speed Profile)策略窗口。
* **开发成果**: 使用 Python+Matplotlib 实现了工程化系统大盘验证，算法效果达到零碰撞、路径二阶可导。框架支持灵活的模块拆卸调试。