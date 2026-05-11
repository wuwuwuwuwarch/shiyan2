import math

# 实际信标位置
A = (6.5, -2.3)
B = (2.2, 2.3)
C = (2.8, 4.8)

# 用户实际站在AC中点
actual_pos = ((A[0]+C[0])/2, (A[1]+C[1])/2)
print(f"AC中点(实际位置): ({actual_pos[0]:.1f}, {actual_pos[1]:.1f})")
print(f"系统显示位置 ME: (6.9, 2.8)")
print()

# 验证距离
for name, p1, p2 in [('A-B', A, B), ('A-C', A, C), ('B-C', B, C)]:
    d = math.sqrt((p1[0]-p2[0])**2 + (p1[1]-p2[1])**2)
    print(f"{name} 实际距离: {d:.2f}m")

print()
print("=== 从AC中点看向信标的实际方向角 ===")
for name, pos in [('A', A), ('B', B), ('C', C)]:
    dx = pos[0] - actual_pos[0]
    dy = pos[1] - actual_pos[1]
    azimuth = math.atan2(dx, dy) * 180 / math.pi
    print(f"看向信标{name}: {azimuth:.1f}°")

# 验证CalculateTargetAzimuth: atan2(dx, dy) 北=0
print()
print("=== 分析转向偏移问题 ===")
print("你说转向数据往右偏移了60度")
print("注意：在button_handler.c的Button_HandlePoint和Button_HandleNav中")
print("turnAngle = -NormalizeAngle(CalculateTargetAzimuth() - g_currentAzimuth)")
print("这个负号是反转左右方向用的")
print()
print("实际从AC中点(4.65,1.25)看向信标B(2.2,2.3):")
dx = B[0] - actual_pos[0]
dy = B[1] - actual_pos[1]
az = math.atan2(dx, dy) * 180 / math.pi
print(f"  atan2(dx={dx:.1f}, dy={dy:.1f}) = {az:.1f}°")
print(f"  即面向北偏西{abs(az):.1f}°")

# 分析问题：如果系统显示ME = (6.9, 2.8)
# 实际的AC中点是(4.65, 1.25)
# 那么系统显示的位置偏移了多少
print()
print("=== 位置偏移 ===")
dx_pos = 6.9 - actual_pos[0]
dy_pos = 2.8 - actual_pos[1]
print(f"系统ME({6.9},{2.8}) vs AC中点({actual_pos[0]:.2f},{actual_pos[1]:.2f})")
print(f"偏移: dx={dx_pos:.1f}, dy={dy_pos:.1f}")
