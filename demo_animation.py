import matplotlib.pyplot as plt
import matplotlib.animation as animation
import matplotlib.patches as patches
import numpy as np
from em_planner import EMPlanner
from config import PlannerConfig

def main():
    cfg = PlannerConfig()
    # 场景设定与之前一致
    init_l = 0.0
    static_obs = [(15.0, 0.5, 1.5), (35.0, -1.5, 1.2)]
    dynamic_st_obs = [(3.0, 6.0, 20.0, 26.0)]
    
    brain = EMPlanner()
    success, result = brain.plan(init_l, static_obs, dynamic_st_obs)
    
    if success:
        s_opt_path, _, l_opt_qp, t_opt_speed, s_opt_speed = result
        play_animation(s_opt_path, l_opt_qp, t_opt_speed, s_opt_speed, static_obs, dynamic_st_obs, cfg)

def play_animation(s_path, l_qp, t_speed, s_speed, static_obs, st_obs, cfg):
    """基于插值生成自动驾驶汽车行驶动画"""
    plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei']
    plt.rcParams['axes.unicode_minus'] = False
    
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))
    
    # ================= 1. 初始化横向地图视图 =================
    ax1.axhline(y=0, color='gray', linestyle='-.', alpha=0.5, label='中心线')
    for s, l, r in static_obs:
        ax1.add_patch(patches.Circle((s, l), r, color='r', alpha=0.5))
        ax1.add_patch(patches.Circle((s, l), r + 1.0, color='orange', alpha=0.2))
        
    ax1.plot(s_path, l_qp, 'b-', linewidth=2, alpha=0.3, label='规划轨迹走廊')
    
    # 车辆图层 (绿色方块)
    car_rect = patches.Rectangle((0, 0), cfg.VEHICLE_LENGTH, cfg.VEHICLE_WIDTH, 
                                 edgecolor='darkgreen', facecolor='lime', lw=2, zorder=5, label='自动驾驶汽车')
    ax1.add_patch(car_rect)
    
    ax1.set_xlim(0, cfg.MAX_S)
    ax1.set_ylim(-cfg.MAX_L-1, cfg.MAX_L+1)
    ax1.set_title("横向空间规划监控窗 (Map/Frenet View)")
    ax1.set_xlabel("S 纵向行驶距离 (m)")
    ax1.set_ylabel("L 横向偏移 (m)")
    ax1.legend(loc='upper right')
    
    # ================= 2. 初始化纵向 ST 图视图 =================
    for obs in st_obs:
        t_min, t_max, s_min, s_max = obs
        rect = patches.Rectangle((t_min, s_min), t_max-t_min, s_max-s_min, 
                                 edgecolor='r', facecolor='salmon', alpha=0.6, label='障碍物时间窗口')
        ax2.add_patch(rect)
        
    ax2.plot(t_speed, s_speed, 'g-o', linewidth=2, alpha=0.3, label='ST 参考速度曲线')
    
    # 动画游标图层
    time_line = ax2.axvline(x=0, color='magenta', linestyle='--', linewidth=2, label='当前时间游标')
    car_st_dot, = ax2.plot([], [], 'mo', markersize=10, zorder=5)
    
    ax2.set_xlim(0, cfg.MAX_T)
    ax2.set_ylim(0, cfg.MAX_S)
    ax2.set_title("纵向速度规划 (Speed Planning M-Step)")
    ax2.set_xlabel("T 预测时间 (秒)")
    ax2.set_ylabel("S 纵向距离 (米)")
    ax2.legend(loc='upper left')

    # ================= 3. 更新动画帧的逻辑 =================
    # 根据10FPS的刷新率来计算帧数
    dt_frame = 0.1 
    max_time = t_speed[-1]
    frames = int(max_time / dt_frame)
    
    def update(frame):
        curr_t = frame * dt_frame
        
        # 核心：根据时间 t 插值出当前纵向距离 S
        curr_s = np.interp(curr_t, t_speed, s_speed)
        
        # 根据当前的纵向距离 S，再插值出当前汽车应该在的横向偏距 L
        curr_l = np.interp(curr_s, s_path, l_qp)
        
        # 更新图1：在地图上的绿车位置 (需要校正汽车中心点)
        car_x = curr_s - cfg.VEHICLE_LENGTH / 2.0
        car_y = curr_l - cfg.VEHICLE_WIDTH / 2.0
        car_rect.set_xy((car_x, car_y))
        
        # 更新图2：在 ST 图上的游标位置
        time_line.set_xdata([curr_t, curr_t])
        car_st_dot.set_data([curr_t], [curr_s])
        
        return car_rect, time_line, car_st_dot

    # 循环播放，间隔毫秒计算
    ani = animation.FuncAnimation(fig, update, frames=frames, interval=dt_frame*1000, 
                                  blit=True, repeat=True)
    
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()