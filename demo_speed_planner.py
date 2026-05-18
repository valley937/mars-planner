import matplotlib.pyplot as plt
import numpy as np
import matplotlib.patches as patches
from config import PlannerConfig
from dp_speed_planner import DPSpeedPlanner

def main():
    print("=== Mars-Planner / ST-Graph DP 纵向速度规划测试 ===")
    
    cfg = PlannerConfig()
    planner = DPSpeedPlanner(cfg)
    
    # 构造动态障碍物的 ST 投影表
    # 格式：(t_min, t_max, s_min, s_max)
    # 表示障碍物在某一时间段占据了路径上的某段纵向距离
    st_obs_list = [
        # 场景: t=2秒到5秒时，前方S=20米处有一名行人（或者缓慢卡车）通过，占据了S:18~24米的位置
        (2.0, 5.0, 18.0, 24.0),
        # 场景: t=6秒到8秒时，前方S=45米处有另一个障碍物插队
        (6.0, 8.0, 42.0, 48.0)
    ]
    
    # 执行 ST 图速度规划
    t_opt, s_opt = planner.plan(st_obs_list)
    
    if t_opt is not None:
        plot_st_graph(t_opt, s_opt, st_obs_list, cfg)

def plot_st_graph(t_opt, s_opt, st_obs_list, cfg):
    """可视化 ST 速度走廊图"""
    plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei']
    plt.rcParams['axes.unicode_minus'] = False

    fig, ax = plt.subplots(figsize=(10, 6))
    
    # 绘制障碍物的 ST 投影 (红色禁区矩形)
    for obs in st_obs_list:
        t_min, t_max, s_min, s_max = obs
        # 计算矩形宽度(T跨度)和高度(S跨度)
        width = t_max - t_min
        height = s_max - s_min
        rect = patches.Rectangle((t_min, s_min), width, height, linewidth=1, 
                                 edgecolor='r', facecolor='salmon', alpha=0.6, label='动态障碍物ST禁区')
        ax.add_patch(rect)
        
    # 绘制 DP 给出的最优速度规划参考线
    v_opt = np.diff(s_opt) / np.diff(t_opt) # 计算每一段的速度
    ax.plot(t_opt, s_opt, 'b-o', linewidth=3, label='DP 最优速度参考 (ST Profile)')
    
    # 将速度标注在拐点处
    for i in range(len(t_opt)-1):
        mid_t = (t_opt[i] + t_opt[i+1])/2
        mid_s = (s_opt[i] + s_opt[i+1])/2
        ax.text(mid_t, mid_s + 2, f'V={v_opt[i]:.1f}m/s', color='blue', fontsize=9)

    # 去重处理 Legend
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys(), loc='upper left')
    
    ax.set_title("Mars-Planner 第二步: 基于 ST 图的纵向速度规划 (Speed DP)")
    ax.set_xlabel("时间 T (秒)")
    ax.set_ylabel("纵向距离 S (米)")
    ax.set_xlim(0, cfg.MAX_T)
    ax.set_ylim(0, cfg.MAX_S)
    ax.grid(True)
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()