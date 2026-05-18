import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
from em_planner import EMPlanner

def main():
    # 模拟真实世界：感知模块抛给我的数据
    
    # 本车状态：当前刚好在车道正中行驶
    init_l = 0.0
    
    # 静态障碍物 (违停车辆或者路障坑洞)
    # [S向位置, L向位置, 大小半径]
    static_obs = [
        (15.0, 0.5, 1.5), 
        (35.0, -1.5, 1.2)
    ]
    
    # 动态障碍物 (过马路的电动车或者正在加塞的其他车)
    # 在 ST 投影图中: [T开始, T结束, S入侵起点, S入侵终点]
    dynamic_st_obs = [
        (3.0, 6.0, 20.0, 26.0)
    ]
    
    # 实例化我们的决策大脑！
    brain = EMPlanner()
    success, result = brain.plan(init_l, static_obs, dynamic_st_obs)
    
    if success:
        s_opt_path, l_opt_dp, l_opt_qp, t_opt, s_opt_speed = result
        plot_system_dashboard(s_opt_path, l_opt_dp, l_opt_qp, static_obs, t_opt, s_opt_speed, dynamic_st_obs)

def plot_system_dashboard(s_path, l_dp, l_qp, static_obs, t_speed, s_speed, st_obs):
    """绘制工业级双联监控大屏 (Dashboard)"""
    plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei']
    plt.rcParams['axes.unicode_minus'] = False
    
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))
    
    # ========= 上半区：横向空间规划监控窗 (Map/Frenet View) =========
    ax1.axhline(y=0, color='gray', linestyle='-.', alpha=0.5, label='中心线')
    for s, l, r in static_obs:
        ax1.add_patch(patches.Circle((s, l), r, color='r', alpha=0.5, label='静态障碍物'))
        ax1.add_patch(patches.Circle((s, l), r+1.0, color='orange', alpha=0.2, label='缓冲带'))
    
    ax1.plot(s_path, l_dp, 'gray', linestyle='--', alpha=0.6, marker='o', markersize=3, label='DP参考线 (粗糙)')
    ax1.plot(s_path, l_qp, 'b-', linewidth=3, label='最终执行横向轨迹 (QP丝滑)')
    ax1.set_title("横向规划 (Path Planning E-Step) - Frenet S-L 坐标系")
    ax1.set_xlabel("S 纵向行驶距离 (m)")
    ax1.set_ylabel("L 横向偏移 (m)")
    ax1.axis('equal')
    ax1.legend(loc='upper right')
    ax1.grid(True)
    
    # ========= 下半区：时空图速度规划监控窗 (ST Graph View) =========
    for obs in st_obs:
        t_min, t_max, s_min, s_max = obs
        rect = patches.Rectangle((t_min, s_min), t_max-t_min, s_max-s_min, 
                                 edgecolor='r', facecolor='salmon', alpha=0.6, label='动态障碍物占位')
        ax2.add_patch(rect)
        
    ax2.plot(t_speed, s_speed, 'g-o', linewidth=3, label='最终执行速度曲线 S(T)')
    ax2.set_title("纵向速度规划 (Speed Planning M-Step) - S-T 时间距离系")
    ax2.set_xlabel("T 预测未来时间 (秒)")
    ax2.set_ylabel("S 已规划纵向距离 (米)")
    ax2.legend(loc='upper left')
    ax2.grid(True)
    
    v_opt = np.diff(s_speed) / np.diff(t_speed)
    for i in range(len(t_speed)-1):
        mid_t = (t_speed[i] + t_speed[i+1])/2
        mid_s = (s_speed[i] + s_speed[i+1])/2
        ax2.text(mid_t, mid_s + 2, f'v={v_opt[i]:.1f}', color='darkgreen', fontsize=9)
    
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()