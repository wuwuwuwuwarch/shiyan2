#!/usr/bin/env python3
"""
========================================================
 RSSI-Distance 实测数据最小二乘法拟合
========================================================
测量数据（RSSI绝对值，实际为负值）：
        1米   6米
  A:    57    70    ← 2026-04-27 第三次更新（最新实测）
  B:    55    82    ← 2026-04-27 第三次更新（最新实测）
  C:    62    73    ← 2026-04-27 第三次更新（最新实测）

模型：distance = 10 ^ ((|RSSI| - RSSI_1m) / (10 * n))
等价线性化：|RSSI| = RSSI_1m + 10*n * log10(distance)
"""
import numpy as np

# =========================================================
# ★ 最新实测数据（2026-04-27 第三次更新）
# =========================================================
# 三个信标均在1米和6米处实测
# A信标：1m=57, 6m=70
# B信标：1m=55, 6m=82
# C信标：1m=62, 6m=73
dist_A = np.array([1, 6])
rssi_A = np.array([57, 70])

dist_B = np.array([1, 6])
rssi_B = np.array([55, 82])

dist_C = np.array([1, 6])
rssi_C = np.array([62, 73])

print("=" * 70)
print("RSSI-Distance 实测数据最小二乘法拟合")
print("=" * 70)

def fit_beacon(name, distances, rssi_abs):
    print(f"\n{'─'*50}")
    print(f"  信标 {name}")
    print(f"{'─'*50}")
    
    print(f"\n  原始数据:")
    for d, r in zip(distances, rssi_abs):
        print(f"    {d:.0f}米 → RSSI = -{r:.0f} dBm")
    
    if len(distances) < 2:
        # 只有1个数据点，直接使用
        rssi_1m = rssi_abs[0]
        n = 2.0  # 默认值
        print(f"\n  ⚠ 只有1个数据点，使用默认n=2.0")
    else:
        # 最小二乘拟合: |RSSI| = a + b * log10(d)
        log_d = np.log10(distances)
        A = np.vstack([np.ones_like(log_d), log_d]).T
        coeffs, residuals, rank, s = np.linalg.lstsq(A, rssi_abs, rcond=None)
        a, b = coeffs
        
        rssi_1m = a
        n = b / 10.0
        
        print(f"\n  拟合结果:")
        print(f"    1米处RSSI = {rssi_1m:.1f} dBm")
        print(f"    路径损耗因子 n = {n:.3f}")
        print(f"    拟合公式: d = 10^((|RSSI|{-rssi_1m:+.1f})/({10*n:.1f}))")
        
        # 计算拟合值和误差
        fitted_rssi = a + b * log_d
        rssi_errors = rssi_abs - fitted_rssi
        rmse_rssi = np.sqrt(np.mean(rssi_errors**2))
        print(f"    RSSI均方根误差 = {rmse_rssi:.2f} dBm")
        
        fitted_dist = 10 ** ((rssi_abs - rssi_1m) / (10 * n))
        dist_errors = fitted_dist - distances
        rmse_dist = np.sqrt(np.mean(dist_errors**2))
        print(f"    距离均方根误差 = {rmse_dist:.2f} 米")
        
        print(f"\n  拟合值 vs 实测值:")
        print(f"    {'距离':>5s} {'实测RSSI':>10s} {'拟合RSSI':>10s} {'拟合距离':>10s}")
        for d, r, fr, fd in zip(distances, rssi_abs, fitted_rssi, fitted_dist):
            print(f"    {d:5.0f}  {-r:8.0f}dBm  {-fr:8.1f}dBm  {fd:8.2f}m")
    
    # 推荐配置值
    rssi_1m_int = -round(rssi_1m)
    n_val = round(n * 10) / 10
    print(f"\n  ★ 推荐配置:")
    print(f"    _ONE_METER_RSSI  = ({rssi_1m_int})")
    print(f"    _PATH_LOSS_N     = {n_val:.1f}f")
    
    return -rssi_1m_int, n_val

# 拟合A信标
rssi_1m_A, n_A = fit_beacon('A (2026-04-27最新实测)', dist_A, rssi_A)

# 拟合B信标
rssi_1m_B, n_B = fit_beacon('B', dist_B, rssi_B)

# 拟合C信标
rssi_1m_C, n_C = fit_beacon('C', dist_C, rssi_C)

# =========================================================
# 验证当前代码参数与新数据的差异
# =========================================================
print("\n\n" + "=" * 70)
print("验证当前代码参数 vs 新实测数据（A信标）")
print("=" * 70)

# 当前代码参数
old_rssi_1m_A = -61
old_n_A = 1.4

print(f"\n  当前代码配置: RSSI_1m={old_rssi_1m_A}, n={old_n_A}")
print(f"  新实测推荐:   RSSI_1m={rssi_1m_A}, n={n_A}")
print()

test_dists = [0.5, 1, 2, 3, 5, 8, 10, 15, 20]
print(f"  {'距离':>5s} {'旧模型距离':>10s} {'新模型距离':>10s}")
print(f"  {'─'*27}")
for d in test_dists:
    # 旧模型反算距离
    old_rssi = old_rssi_1m_A + 10 * old_n_A * np.log10(d)
    old_dist = 10 ** ((abs(old_rssi) - abs(old_rssi_1m_A)) / (10 * old_n_A))
    
    # 新模型反算距离
    new_rssi = -rssi_1m_A + 10 * n_A * np.log10(d)
    new_dist = 10 ** ((abs(new_rssi) - abs(rssi_1m_A)) / (10 * n_A))
    
    print(f"  {d:5.1f}m  {old_dist:8.2f}m  {new_dist:8.2f}m")

# =========================================================
# 新模型预测RSSI表格
# =========================================================
print(f"\n\n{'='*70}")
print(f"A信标新模型预测（RSSI_1m={rssi_1m_A}, n={n_A}）：")
print(f"{'='*70}")
print(f"  {'距离':>5s} {'预测RSSI':>10s}")
test_dists2 = [0.5, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10]
for d in test_dists2:
    pred_rssi = -rssi_1m_A + 10 * n_A * np.log10(d)
    print(f"  {d:5.1f}m  {pred_rssi:8.1f}dBm")

print(f"\n\n{'='*70}")
print("更新 positioning.h 的配置值")
print("="*70)
print(f"""
在 positioning.h 中更新以下宏定义：

// A信标：2026-04-27最新实测 1m=-56, 2m=-62, 3m=-66, 5m=-74
#define BEACON_1_ONE_METER_RSSI  ({rssi_1m_A})  // 拟合RSSI_1m={rssi_1m_A}
#define BEACON_1_PATH_LOSS_N  {n_A:.1f}f           // 拟合n={n_A}

// B信标：1m=-62, 3m=-74（仅2个点，n值误差大）
#define BEACON_2_ONE_METER_RSSI  ({rssi_1m_B})  // 拟合RSSI_1m={rssi_1m_B}
#define BEACON_2_PATH_LOSS_N  {n_B:.1f}f           // 拟合n={n_B}

// C信标：查表模式（禁用此对数模型）
#define BEACON_3_ONE_METER_RSSI  ({rssi_1m_C})  // 仅查表溢出时使用
#define BEACON_3_PATH_LOSS_N  {n_C:.1f}f           // 仅查表溢出时使用
""")
