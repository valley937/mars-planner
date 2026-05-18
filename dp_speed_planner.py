import numpy as np

class DPSpeedPlanner:
    """基于动态规划的 ST 图速度规划器 (M-Step)
    工作在 ST (纵向位置 - 时间) 坐标系下
    """
    def __init__(self, config):
        self.cfg = config
        
        # 构建 S-T 离散网格空间
        self.t_grid = np.arange(0, self.cfg.MAX_T + self.cfg.DT, self.cfg.DT)
        self.s_grid = np.arange(0, self.cfg.MAX_S + self.cfg.DS, self.cfg.DS)
        
        self.num_t = len(self.t_grid)
        self.num_s = len(self.s_grid)

    def is_collision(self, t, s, st_obs_list):
        """检测当前 (T, S) 点到底有没有撞击 ST 空间障碍物"""
        for obs in st_obs_list:
            t_min, t_max, s_min, s_max = obs
            # 扩展一下安全边界，保留 4 米长的车身空间
            s_safe_min = s_min - self.cfg.VEHICLE_LENGTH / 2.0
            s_safe_max = s_max + self.cfg.VEHICLE_LENGTH / 2.0
            
            if t_min <= t <= t_max and s_safe_min <= s <= s_safe_max:
                return True
        return False

    def plan(self, st_obs_list):
        """寻找 ST 投影图中的最优速度曲线 S(T)"""
        # cost_table[t_idx, s_idx]
        cost_table = np.full((self.num_t, self.num_s), float('inf'))
        parent_table = np.zeros((self.num_t, self.num_s), dtype=int)
        
        # 初始状态：T=0, S=0 必定为起点
        cost_table[0, 0] = 0.0
        
        print(">> [DP Speed] 开始在 ST 图中搜索纵向速度走廊...")
        
        for i in range(self.num_t - 1):
            t_curr = self.t_grid[i]
            t_next = self.t_grid[i + 1]
            
            for j in range(self.num_s):  # 遍历现在的S
                if cost_table[i, j] == float('inf'):
                    continue
                s_curr = self.s_grid[j]
                
                for k in range(j, self.num_s): # 遍历未来的S (时间不仅倒流，且只能前进，所以范围是 j 到 num_s)
                    s_next = self.s_grid[k]
                    
                    # 1. 速度边界约束计算
                    v = (s_next - s_curr) / self.cfg.DT
                    if v > self.cfg.MAX_SPEED or v < 0: # 车辆不倒车，且不超速
                        continue
                        
                    # 2. 障碍物碰撞检查 (撞了直接判死刑)
                    if self.is_collision(t_next, s_next, st_obs_list):
                        cost_obs = self.cfg.W_ST_OBS
                    else:
                        cost_obs = 0.0
                        
                    # 3. 期望速度偏离代价
                    cost_v_ref = self.cfg.W_SPEED_REF * (v - self.cfg.TARGET_SPEED)**2
                    
                    # 虽然严格的加速度计算需要三个点，这里简化用 v与目标速度差异 代理动力学损耗
                    # （真实的 QP 阶段会基于这个 DP 管制域严丝合缝求解加速度和平顺度）
                    edge_cost = cost_v_ref + cost_obs
                    new_cost = cost_table[i, j] + edge_cost
                    
                    if new_cost < cost_table[i+1, k]:
                        cost_table[i+1, k] = new_cost
                        parent_table[i+1, k] = j
                        
        print(">> [DP Speed] 前向搜索完成，提取 ST 轨迹...")
        
        # 往往我们并不是要求跑到最大距离，而是求到达 MAX_T 时距离最远且安全的代价
        best_end_idx = np.argmin(cost_table[-1, :])
        if cost_table[-1, best_end_idx] >= self.cfg.W_ST_OBS:
            print(">> [DP Speed Error] 全军覆没，找不到不撞车的速度配置！")
            return None, None
            
        opt_s_idx = [best_end_idx]
        curr_idx = best_end_idx
        
        for i in range(self.num_t - 1, 0, -1):
            curr_idx = parent_table[i, curr_idx]
            opt_s_idx.append(curr_idx)
            
        opt_s_idx.reverse() # 时间正序
        opt_s = [self.s_grid[idx] for idx in opt_s_idx]
        return self.t_grid, np.array(opt_s)