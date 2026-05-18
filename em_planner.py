from config import PlannerConfig
from dp_path_planner import DPPathPlanner
from qp_path_smoother import QPPathSmoother
from dp_speed_planner import DPSpeedPlanner
import numpy as np

class EMPlanner:
    """Mars-Planner 自动驾驶统一协调中枢
    负责交替调用横向路径规划(Path)与纵向速度规划(Speed)
    实现 Apollo EM Planner 解耦架构的完整闭环
    """
    def __init__(self):
        self.cfg = PlannerConfig()
        self.path_dp = DPPathPlanner(self.cfg)
        self.path_qp = QPPathSmoother(self.cfg)
        self.speed_dp = DPSpeedPlanner(self.cfg)
        
    def plan(self, init_l, static_obs_list, dynamic_st_obs_list):
        print("\n" + "="*50)
        print("🚀 [Mars-Planner] 启动主控循环: 获取到静态与动态障碍物")
        print("="*50)
        
        # ----------------------------------------------------
        # Phase 1: 路径规划层 (E-Step) - 在空间上绕开阻碍
        # ----------------------------------------------------
        # 1. 找粗糙安全走廊
        s_opt_path, l_opt_dp = self.path_dp.plan(init_l, static_obs_list)
        if s_opt_path is None:
            return False, "❌ [Fatal] 横向 DP 避障空间求解失败，无安全避让通道"
            
        # 2. 提取走廊边界
        bounds_l_min = np.full(len(s_opt_path), -self.cfg.MAX_L)
        bounds_l_max = np.full(len(s_opt_path), self.cfg.MAX_L)
        
        for i, s in enumerate(s_opt_path):
            for obs_s, obs_l, obs_r in static_obs_list:
                if abs(s - obs_s) < obs_r + self.cfg.VEHICLE_LENGTH / 2.0:
                    safe_r = obs_r + self.cfg.VEHICLE_WIDTH / 2.0 + 0.3
                    if l_opt_dp[i] > obs_l:
                        bounds_l_min[i] = max(bounds_l_min[i], obs_l + safe_r)
                    else:
                        bounds_l_max[i] = min(bounds_l_max[i], obs_l - safe_r)
                        
        # 3. QP优化，输出连续曲率的丝滑轨迹
        print(">> [QP Smoother] 正通过凸优化(Convex Optimization)平滑路径约束...")
        l_opt_qp = self.path_qp.smooth(l_opt_dp, bounds_l_min, bounds_l_max)
        
        # ----------------------------------------------------
        # Phase 2: 速度规划层 (M-Step) - 在时间上穿插缝隙
        # ----------------------------------------------------
        # (注：严谨的系统应把沿平滑曲线 l_opt_qp 的几何投射到 ST图 上，此处演示直接用外部传入的 ST 障碍)
        t_opt_speed, s_opt_speed = self.speed_dp.plan(dynamic_st_obs_list)
        if t_opt_speed is None:
            return False, "❌ [Fatal] 纵向 ST 速度规划被封死，必须触发AEB紧急制动"
            
        print("✅ [Mars-Planner] 局部轨迹(Local Trajectory)生成成功！准备下发至线控底盘！")
        
        # 实际工业界会在这里把 S(T) 加上 L(S)
        # 用微积分融合算出每一个 (x, y, v, a, jerk, theta) 的点集序列发送给底层 Control 模块
        trajectorypack = (s_opt_path, l_opt_dp, l_opt_qp, t_opt_speed, s_opt_speed)
        
        return True, trajectorypack