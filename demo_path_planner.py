import matplotlib.pyplot as plt
import numpy as np
import matplotlib.patches as patches
from config import PlannerConfig
from dp_path_planner import DPPathPlanner
from qp_path_smoother import QPPathSmoother

def main():
    print("=== Mars-Planner / Lattice DP 横向路径规划测试 ===")
    
    cfg = PlannerConfig()
    planner = DPPathPlanner(cfg)
    
    # 模拟场景：车辆在车道中心线起步 (L=0)
    init_l = 0.0
    
    # 静态障碍物列表格式：(S向位置, L向位置, 障碍物圆半径)
    obs_list = [
        (20.0, 0.5, 1.5),   # 场景1：前方正中稍微偏左有一辆抛锚的车
        (40.0, -2.0, 1.2)   # 场景2：绕过第一辆车后，右侧有施工雪糕筒
    ]
    
    # 执行规划 (DP 阶段)
    s_opt, l_opt_dp = planner.plan(init_l, obs_list)
    
    if s_opt is not None:
        # 准备 QP 的边界 (考虑道路边界和障碍物安全距离)
        bounds_l_min = np.full(len(s_opt), -cfg.MAX_L)
        bounds_l_max = np.full(len(s_opt), cfg.MAX_L)
        
        # 将障碍物投影到边界约束上
        for i, s in enumerate(s_opt):
            for obs_s, obs_l, obs_r in obs_list:
                # 简单计算：如果在这个 S 的范围内
                if abs(s - obs_s) < obs_r + cfg.VEHICLE_LENGTH / 2.0:
                    safe_r = obs_r + cfg.VEHICLE_WIDTH / 2.0 + 0.3
                    # 如果 DP 选择从障碍物的左边走
                    if l_opt_dp[i] > obs_l:
                        bounds_l_min[i] = max(bounds_l_min[i], obs_l + safe_r)
                    # 如果 DP 选择从障碍物的右边走
                    else:
                        bounds_l_max[i] = min(bounds_l_max[i], obs_l - safe_r)

        # 执行平滑 (QP 阶段)
        smoother = QPPathSmoother(cfg)
        l_opt_qp = smoother.smooth(l_opt_dp, bounds_l_min, bounds_l_max)
        
        plot_frenet_path(s_opt, l_opt_dp, l_opt_qp, obs_list, cfg)

def plot_frenet_path(s_opt, l_opt_dp, l_opt_qp, obs_list, cfg):
    """在 Frenet (S-L) 坐标空间下绘制规划结果"""
# -------------------------- 设置中文字体 start --------------------------
    plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'PingFang SC']
    plt.rcParams['axes.unicode_minus'] = False
# -------------------------- 设置中文字体 end --------------------------

    fig, ax = plt.subplots(figsize=(12, 5))
    
    # 画车道线
    ax.axhline(y=0, color='gray', linestyle='-.', alpha=0.5, label='车道中心线 (Reference Line)')
    ax.axhline(y=cfg.MAX_L, color='black', linestyle='-', linewidth=2, label='道路左边界')
    ax.axhline(y=-cfg.MAX_L, color='black', linestyle='-', linewidth=2, label='道路右边界')
    
    # 画障碍物
    for s, l, r in obs_list:
        # 画真实障碍物大小
        obs_circle = patches.Circle((s, l), r, color='r', alpha=0.6, label='障碍物')
        ax.add_patch(obs_circle)
        # 画膨胀后的安全危险区域（也就是会触发 cost 软约束的区域）
        safe_circle = patches.Circle((s, l), r + cfg.VEHICLE_WIDTH/2, color='orange', alpha=0.2, label='安全缓冲膨胀区')
        ax.add_patch(safe_circle)
        
    # 画 DP 求解出来的粗糙横向路径
    ax.plot(s_opt, l_opt_dp, 'gray', linestyle='--', marker='o', alpha=0.6, label='DP 参考路径 (DP Path)')
    
    # 画 QP 平滑后的丝滑横向轨迹
    ax.plot(s_opt, l_opt_qp, 'b-', linewidth=3, label='QP 平滑轨迹 (QP Smooth Path)')
    
    # 去重处理 Legend
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys(), loc='upper left')
    
    ax.set_title("Mars-Planner 第一步: Frenet 坐标系下的动态规划横向避障 (Path DP)")
    ax.set_xlabel("纵向距离 S (m)")
    ax.set_ylabel("横向偏移量 L (m)")
    ax.axis('equal')
    ax.grid(True)
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()