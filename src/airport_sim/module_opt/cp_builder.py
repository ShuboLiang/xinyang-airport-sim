"""算法2 的 CP-SAT 模型构建与求解。

把机场三级流水线(牵引→保障→起飞)建模为约束规划(CP-SAT)问题,
最大化仿真时长内成功起飞的飞机数量。模型对应论文 §sec:milp 的 MILP,
但用 OR-Tools 的 CP-SAT 求解器(累计约束处理资源容量更高效)。

变量(时间均离散为整数秒):
  b[i]            飞机 i 是否在 T 内成功起飞
  y[i,j]          飞机 i 是否停放在停机坪 j
  w[i,l]          飞机 i 是否使用虚拟跑道 lane l
  x[i,v,k]        飞机 i 是否由牵引车 v 的第 k 趟拖出
  z[v,k,j]        车次 (v,k) 是否前往停机坪 j
  trip_used[v,k]  车次 (v,k) 是否被使用
  D[v,k],Atrip[v,k]  车次出发时刻 / 到达停机坪时刻
  A[i],s[i],ready[i],c[i],a[i],f[i]  飞机各阶段时刻

资源容量用累计约束(AddCumulative)处理:
  - 保障人员:M_svc 个并发槽位,每架占用 [s_i, s_i+S_i+τ)
  - 通道:每个停机坪 K_j 个并发,占用 [c_i, c_i+h_{i,j})
  - 同 lane 冷却:每条 lane 容量 1,占用 [f_i, f_i+δ_i)
  - 相邻 lane 占用冲突:每条 lane 容量 1,占用 [f_i, f_i+ρ_i),
    当飞机在该 lane 或左右相邻 lane 上时激活

目标:max  W·Σb[i] − Σ f_i·b[i]   (W=T+1,先最大化起飞数,再最小化总起飞时刻)
"""
from ortools.sat.python import cp_model


def _round(x):
    return int(round(float(x)))


def build_and_solve(params, time_limit_sec=60.0, num_workers=8, log=True,
                    hint=None):
    """根据参数字典构建 CP-SAT 模型并求解,返回解字典。

    hint: 可选的暖启动解字典(键与返回值 sol 中的 vars 同名),用于给求解器
    一个初始可行解,使其在大规模实例上至少不差于启发式。键:
      b,y,w,x,z,trip_used,D,Atrip,A,s,ready,c,a,f
    """
    N = params["N"]
    T = params["T"]
    J = params["aprons"]              # 停机坪名列表
    L = params["lanes"]               # lane 字典列表
    Ln = params["lane_neighbors"]     # l -> 相邻 lane 索引列表
    m = params["m"]
    c_cap = params["c_cap"]
    K = params["K_max"]
    t_one = params["t_one"]           # [j] 单程牵引时间
    t_round = params["t_round"]       # [j] 往返 + 安全间隔
    g = params["g"]                   # 同路线出发安全间隔
    Cap = params["C"]                 # [j] 停机坪容量
    Kch = params["K_ch"]              # [j] 通道并发容量
    S = params["S"]                   # [i] 保障时间
    rho = params["rho"]               # [i] 跑道占用
    delta = params["delta"]           # [i] 起飞间隔
    tau = params["tau"]               # 保障班组转移时间
    Msvc = params["M_svc"]            # 保障并发槽位数
    ataxi = params["apron_taxi"]      # [i][j] 停机坪内滑行时间
    h = params["h"]                   # [i][j] 通道占用时长
    q = params["q"]                   # [i][j][l] 通道出口→lane 中心滑行时间
    nJ = len(J)
    nL = len(L)

    model = cp_model.CpModel()

    # ---------------- 决策变量 ----------------
    b = [model.NewBoolVar(f"b_{i}") for i in range(N)]
    y = [[model.NewBoolVar(f"y_{i}_{j}") for j in range(nJ)] for i in range(N)]
    w = [[model.NewBoolVar(f"w_{i}_{l}") for l in range(nL)] for i in range(N)]
    x = [[[model.NewBoolVar(f"x_{i}_{v}_{k}") for k in range(K)]
          for v in range(m)] for i in range(N)]
    z = [[[model.NewBoolVar(f"z_{v}_{k}_{j}") for j in range(nJ)]
          for k in range(K)] for v in range(m)]
    trip_used = [[model.NewBoolVar(f"tu_{v}_{k}") for k in range(K)]
                 for v in range(m)]

    D = [[model.NewIntVar(0, T, f"D_{v}_{k}") for k in range(K)] for v in range(m)]
    Atrip = [[model.NewIntVar(0, T, f"At_{v}_{k}") for k in range(K)]
             for v in range(m)]

    A = [model.NewIntVar(0, T, f"A_{i}") for i in range(N)]
    s = [model.NewIntVar(0, T, f"s_{i}") for i in range(N)]
    ready = [model.NewIntVar(0, T, f"ready_{i}") for i in range(N)]
    cvar = [model.NewIntVar(0, T, f"c_{i}") for i in range(N)]
    avar = [model.NewIntVar(0, T, f"a_{i}") for i in range(N)]
    f = [model.NewIntVar(0, T, f"f_{i}") for i in range(N)]
    ataxi_i = [model.NewIntVar(0, T, f"ataxi_{i}") for i in range(N)]
    cdur = [model.NewIntVar(0, T, f"cdur_{i}") for i in range(N)]
    rtaxi = [model.NewIntVar(0, T, f"rtaxi_{i}") for i in range(N)]
    fb = [model.NewIntVar(0, T, f"fb_{i}") for i in range(N)]

    # ---------------- 暖启动提示 ----------------
    if hint is not None:
        _apply_hint(model, hint, {
            "b": b, "y": y, "w": w, "x": x, "z": z, "trip_used": trip_used,
            "D": D, "Atrip": Atrip, "A": A, "s": s, "ready": ready,
            "c": cvar, "a": avar, "f": f,
        })

    # ---------------- 停机坪分配 ----------------
    for i in range(N):
        model.Add(sum(y[i][j] for j in range(nJ)) == b[i])
    max_rho = max(rho) if rho else 0
    # 停机坪占用为"并发容量"而非总数:飞机占槽位 [A_i, f_i+ρ_i),起飞后才释放
    for j in range(nJ):
        if Cap[j] <= 0:
            continue
        ap_ivs = []
        for i in range(N):
            end_ap = model.NewIntVar(0, T + max_rho, f"apend_{i}_{j}")
            model.Add(end_ap == f[i] + rho[i])
            size_ap = model.NewIntVar(0, T + max_rho, f"apsz_{i}_{j}")
            iv = model.NewOptionalIntervalVar(A[i], size_ap, end_ap, y[i][j],
                                              f"apiv_{i}_{j}")
            ap_ivs.append(iv)
        model.AddCumulative(ap_ivs, [1] * N, Cap[j])

    # ---------------- 牵引车次 ----------------
    for i in range(N):
        model.Add(sum(x[i][v][k] for v in range(m) for k in range(K)) == b[i])
    for v in range(m):
        for k in range(K):
            model.Add(sum(x[i][v][k] for i in range(N)) <= c_cap * trip_used[v][k])
            for i in range(N):
                model.Add(x[i][v][k] <= trip_used[v][k])
            model.Add(sum(z[v][k][j] for j in range(nJ)) == trip_used[v][k])
        for k in range(K - 1):
            # 按下标顺序使用车次
            model.Add(trip_used[v][k] >= trip_used[v][k + 1])

    # 飞机所在停机坪 == 其车次目的地
    for i in range(N):
        pa = model.NewIntVar(0, max(nJ - 1, 0), f"pa_{i}")
        model.Add(pa == sum(j * y[i][j] for j in range(nJ)))
        for v in range(m):
            for k in range(K):
                ta = model.NewIntVar(0, max(nJ - 1, 0), f"ta_{i}_{v}_{k}")
                model.Add(ta == sum(j * z[v][k][j] for j in range(nJ)))
                model.Add(pa - ta <= T * (1 - x[i][v][k]))
                model.Add(ta - pa <= T * (1 - x[i][v][k]))

    # 车次时序与到达时刻
    for v in range(m):
        for k in range(K):
            model.Add(Atrip[v][k] == D[v][k] +
                      sum(t_one[j] * z[v][k][j] for j in range(nJ)))
        for k in range(K - 1):
            model.Add(D[v][k + 1] >= D[v][k] +
                      sum(t_round[j] * z[v][k][j] for j in range(nJ)))
        # 跨车辆同停机坪出发需 ≥ g 间隔(析取)
        for v2 in range(v + 1, m):
            for k in range(K):
                for k2 in range(K):
                    for j in range(nJ):
                        if Cap[j] <= 0:
                            continue
                        order = model.NewBoolVar(f"sep_{v}_{k}_{v2}_{k2}_{j}")
                        model.Add(D[v2][k2] >= D[v][k] + g).OnlyEnforceIf(
                            [z[v][k][j], z[v2][k2][j], order])
                        model.Add(D[v][k] >= D[v2][k2] + g).OnlyEnforceIf(
                            [z[v][k][j], z[v2][k2][j], order.Not()])

    # 飞机到达停机坪时刻 = 车次到达 + 停机坪内滑行
    for i in range(N):
        model.Add(ataxi_i[i] == sum(ataxi[i][j] * y[i][j] for j in range(nJ)))
        for v in range(m):
            for k in range(K):
                model.Add(A[i] >= Atrip[v][k] + ataxi_i[i] - T * (1 - x[i][v][k]))
                model.Add(A[i] <= Atrip[v][k] + ataxi_i[i] + T * (1 - x[i][v][k]))

    # ---------------- 保障 ----------------
    for i in range(N):
        model.Add(s[i] >= A[i])
        # ready = s + S 仅对起飞飞机生效;未起飞飞机 S 可能 > T,不应强制绑定
        model.Add(ready[i] == s[i] + S[i]).OnlyEnforceIf(b[i])

    svc_intervals = []
    for i in range(N):
        size = S[i] + tau
        end = model.NewIntVar(0, T + size, f"svce_{i}")
        iv = model.NewOptionalIntervalVar(s[i], size, end, b[i], f"svciv_{i}")
        svc_intervals.append(iv)
    model.AddCumulative(svc_intervals, [1] * N, Msvc)

    # ---------------- 通道 ----------------
    for i in range(N):
        model.Add(cvar[i] >= ready[i])
        model.Add(cdur[i] == sum(h[i][j] * y[i][j] for j in range(nJ)))

    for j in range(nJ):
        if Kch[j] <= 0:
            continue
        ch_ivs = []
        for i in range(N):
            size = h[i][j]
            end = model.NewIntVar(0, T + size, f"che_{i}_{j}")
            iv = model.NewOptionalIntervalVar(cvar[i], size, end, y[i][j],
                                              f"chiv_{i}_{j}")
            ch_ivs.append(iv)
        model.AddCumulative(ch_ivs, [1] * N, Kch[j])

    # ---------------- 跑道与起飞 ----------------
    # t[i,j,l] = y[i,j] ∧ w[i,l]
    t = {}
    for i in range(N):
        for j in range(nJ):
            for l in range(nL):
                tijl = model.NewBoolVar(f"t_{i}_{j}_{l}")
                model.Add(tijl <= y[i][j])
                model.Add(tijl <= w[i][l])
                model.Add(tijl >= y[i][j] + w[i][l] - 1)
                t[(i, j, l)] = tijl

    for i in range(N):
        model.Add(rtaxi[i] == sum(q[i][j][l] * t[(i, j, l)]
                                  for j in range(nJ) for l in range(nL)))
        model.Add(avar[i] == cvar[i] + cdur[i] + rtaxi[i])
        model.Add(f[i] >= avar[i])
        model.Add(sum(w[i][l] for l in range(nL)) == b[i])
        model.Add(f[i] + rho[i] <= T).OnlyEnforceIf(b[i])
        # fb[i] = f[i] * b[i]
        model.Add(fb[i] <= T * b[i])
        model.Add(fb[i] <= f[i])
        model.Add(fb[i] >= f[i] - T * (1 - b[i]))

    # 同 lane 冷却:[f_i, f_i+δ_i) 容量 1
    for l in range(nL):
        ivs = []
        for i in range(N):
            size = delta[i]
            end = model.NewIntVar(0, T + size, f"lce_{i}_{l}")
            iv = model.NewOptionalIntervalVar(f[i], size, end, w[i][l],
                                              f"lciv_{i}_{l}")
            ivs.append(iv)
        model.AddCumulative(ivs, [1] * N, 1)

    # 相邻 lane 占用冲突:[f_i, f_i+ρ_i) 在该 lane 或相邻 lane 上时容量 1
    for l in range(nL):
        ivs = []
        for i in range(N):
            neigh = Ln[l]
            block = model.NewBoolVar(f"blk_{i}_{l}")
            model.AddMaxEquality(block, [w[i][l]] + [w[i][n] for n in neigh])
            size = rho[i]
            end = model.NewIntVar(0, T + size, f"rbe_{i}_{l}")
            iv = model.NewOptionalIntervalVar(f[i], size, end, block,
                                              f"rbiv_{i}_{l}")
            ivs.append(iv)
        model.AddCumulative(ivs, [1] * N, 1)

    # ---------------- 目标 ----------------
    W = T + 1
    model.Maximize(W * sum(b) - sum(fb))

    # ---------------- 求解 ----------------
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = float(time_limit_sec)
    solver.parameters.num_search_workers = int(num_workers)
    solver.parameters.log_search_progress = bool(log)
    status = solver.Solve(model)

    if status not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return {"status": "infeasible", "objective": 0, "vars": None}

    sol = {
        "status": "optimal" if status == cp_model.OPTIMAL else "feasible",
        "objective": int(solver.ObjectiveValue()),
        "best_bound": float(solver.BestObjectiveBound()) if status == cp_model.FEASIBLE else None,
        "b": [solver.Value(b[i]) for i in range(N)],
        "y": [[solver.Value(y[i][j]) for j in range(nJ)] for i in range(N)],
        "w": [[solver.Value(w[i][l]) for l in range(nL)] for i in range(N)],
        "x": [[[solver.Value(x[i][v][k]) for k in range(K)]
               for v in range(m)] for i in range(N)],
        "z": [[[solver.Value(z[v][k][j]) for j in range(nJ)]
               for k in range(K)] for v in range(m)],
        "trip_used": [[solver.Value(trip_used[v][k]) for k in range(K)]
                      for v in range(m)],
        "D": [[solver.Value(D[v][k]) for k in range(K)] for v in range(m)],
        "Atrip": [[solver.Value(Atrip[v][k]) for k in range(K)] for v in range(m)],
        "A": [solver.Value(A[i]) for i in range(N)],
        "s": [solver.Value(s[i]) for i in range(N)],
        "ready": [solver.Value(ready[i]) for i in range(N)],
        "c": [solver.Value(cvar[i]) for i in range(N)],
        "a": [solver.Value(avar[i]) for i in range(N)],
        "f": [solver.Value(f[i]) for i in range(N)],
    }
    return sol


def _apply_hint(model, hint, vars_by_name):
    """把启发式解作为提示喂给 CP-SAT(不保证可行,求解器会自动校验/丢弃)。"""
    for name, var_array in vars_by_name.items():
        vals = hint.get(name)
        if vals is None:
            continue
        _hint_recursive(model, var_array, vals)


def _hint_recursive(model, var_node, val_node):
    """对嵌套列表结构的变量逐元素 AddHint。"""
    if isinstance(var_node, list):
        for v, val in zip(var_node, val_node):
            _hint_recursive(model, v, val)
    else:
        try:
            model.AddHint(var_node, int(val_node))
        except Exception:
            pass
