import numpy as np

class DPPathPlanner:
    """基于动态规划的高速公路横向避障路径规划器 (Lattice Path Planner)
    工作在 Frenet 坐标系 (S-L) 下
    """
    def __init__(self, config):
        self.cfg = config
        
        # 1. 构建 S-L 离散网格空间
        self.s_grid = np.arange(0, self.cfg.MAX_S + self.cfg.DS, self.cfg.DS)
        self.l_grid = np.arange(-self.cfg.MAX_L, self.cfg.MAX_L + self.cfg.DL, self.cfg.DL)
        
        self.num_s = len(self.s_grid)
        self.num_l = len(self.l_grid)

    def calc_obs_cost(self, s, l, obs_list):
        """计算障碍物排斥代价（建立风向标场/人工势场）"""
        cost = 0.0
        for obs in obs_list:
            obs_s, obs_l, obs_r = obs
            # 计算当前网格点与障碍物中心的欧氏距离
            dist = np.hypot(s - obs_s, l - obs_l)
            
            # 硬约束：绝对不能撞到（加上半车宽的安全缓冲）
            if dist < obs_r + self.cfg.VEHICLE_WIDTH / 2.0 + 0.2:
                return float('inf')
            
            # 软约束：离得越近，心里越慌，代价越高
            safe_dist = obs_r + self.cfg.VEHICLE_WIDTH + 1.0
            if dist < safe_dist:
                cost += self.cfg.W_OBS * (safe_dist - dist) ** 2
        return cost

    def plan(self, init_l, obs_list):
        """寻找避开障碍物的最优横向偏移曲线 L(s)"""
        # 初始化 DP 表：行是距离S，列是偏移量L
        cost_table = np.full((self.num_s, self.num_l), float('inf'))
        parent_table = np.zeros((self.num_s, self.num_l), dtype=int)
        
        # 寻找最近的初始出发点索引
        init_l_idx = np.argmin(np.abs(self.l_grid - init_l))
        cost_table[0, init_l_idx] = 0.0
        
        print(">> [DP Path] 开始生成横向避障通道...")
        
        # 前向搜索传递代价
        for i in range(self.num_s - 1):
            s_next = self.s_grid[i + 1]
            
            for j in range(self.num_l): # 遍历当前可能的位置
                if cost_table[i, j] == float('inf'):
                    continue
                l_curr = self.l_grid[j]
                
                for k in range(self.num_l): # 遍历下一步可能的位置
                    l_next = self.l_grid[k]
                    
                    # 1. 障碍物代价检查 (如果撞了直接放弃这条支线)
                    cost_obs = self.calc_obs_cost(s_next, l_next, obs_list)
                    if cost_obs == float('inf'):
                        continue
                        
                    # 2. 几何平顺性代价 (变化率 dl)
                    dl = (l_next - l_curr) / self.cfg.DS
                    cost_smooth = self.cfg.W_DL * (dl ** 2)
                    
                    # 3. 参考线代价 (偏离中心线的惩罚)
                    cost_ref = self.cfg.W_L * (l_next ** 2)
                    
                    # 贝尔曼更新：选取最小总代价
                    edge_cost = cost_smooth + cost_ref + cost_obs
                    new_cost = cost_table[i, j] + edge_cost
                    
                    if new_cost < cost_table[i+1, k]:
                        cost_table[i+1, k] = new_cost
                        parent_table[i+1, k] = j
                        
        print(">> [DP Path] 前向搜索完成，提取最优轨迹...")
        
        # 反向回溯提取轨迹
        best_end_idx = np.argmin(cost_table[-1, :])
        if cost_table[-1, best_end_idx] == float('inf'):
            print(">> [DP Path Error] 无法找到避障通行空间！")
            return None, None
            
        opt_l_idx = [best_end_idx]
        curr_idx = best_end_idx
        
        for i in range(self.num_s - 1, 0, -1):
            curr_idx = parent_table[i, curr_idx]
            opt_l_idx.append(curr_idx)
            
        opt_l_idx.reverse() # 从起点到终点正序排列
        opt_l = [self.l_grid[idx] for idx in opt_l_idx]
        
        return self.s_grid, np.array(opt_l)