import numpy as np
import scipy.sparse as sparse
try:
    import osqp
    HAS_OSQP = True
except ImportError:
    HAS_OSQP = False
    print(">> [Warning] OSQP 求解器未安装。尝试在终端运行 'pip install osqp scipy'。QP 平滑将被跳过，退化为原始 DP 路径。")

class QPPathSmoother:
    """基于离散点(FEM)的二次规划路径平滑器"""
    def __init__(self, config):
        self.cfg = config
        
        # 平滑权重
        self.weight_fem_pos_deviation = 1e5  # 与参考线偏差的惩罚
        self.weight_path_length = 1.0        # 点间距惩罚(dl)
        self.weight_path_curvature = 1000.0  # 曲率惩罚(ddl)
        
    def smooth(self, dp_l_path, bounds_l_min, bounds_l_max):
        """
        :param dp_l_path: DP求解出来的粗糙横向路径 [l_0, l_1, ..., l_n]
        :param bounds_l_min: 各个点的横向下界
        :param bounds_l_max: 各个点的横向上界
        :return: 平滑后的横向路径 [l_opt_0, l_opt_1, ..., l_opt_n]
        """
        n = len(dp_l_path)
        
        # 1. 构建二次型矩阵 P (Hessian)
        # J = w_ref * (x - x_ref)^2 + w_len * (x[i+1] - x[i])^2 + w_curv * (x[i+1] - 2x[i] + x[i-1])^2
        # 我们用差分矩阵来构建
        
        # 长度项的差分矩阵 D1
        D1 = sparse.diags([-1, 1], [0, 1], shape=(n-1, n))
        
        # 曲率项的差分矩阵 D2
        D2 = sparse.diags([1, -2, 1], [0, 1, 2], shape=(n-2, n))
        
        # 组合 P 矩阵
        P = (self.weight_fem_pos_deviation * sparse.eye(n) +
             self.weight_path_length * (D1.T @ D1) +
             self.weight_path_curvature * (D2.T @ D2))
             
        # OSQP要求P是对称的上三角矩阵或完整对称矩阵，转为 csc 格式
        P = P.tocsc()
        
        # 2. 构建线性项 q
        q = -self.weight_fem_pos_deviation * np.array(dp_l_path)
        
        # 3. 构建约束条件
        # 我们需要保留在道路边界内，并避开障碍物膨胀区域
        A = sparse.eye(n).tocsc()
        l_min = np.array(bounds_l_min)
        l_max = np.array(bounds_l_max)
        
        # 保持起点不变
        l_min[0] = dp_l_path[0]
        l_max[0] = dp_l_path[0]
        
        # 4. 求解 QP
        if not HAS_OSQP:
            return dp_l_path
            
        prob = osqp.OSQP()
        prob.setup(P, q, A, l_min, l_max, warm_start=True, verbose=False)
        res = prob.solve()
        
        if res.info.status != 'solved':
            print(">> [QP Smoother Error] QP 求解失败，使用原始 DP 路径！状态:", res.info.status)
            return dp_l_path
            
        return res.x