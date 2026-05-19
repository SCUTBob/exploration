import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline
from sklearn.neighbors import KDTree


# ============================================================
# 参数
# ============================================================

dis = 0.6
angle = 27
delta_angle = angle / 3
scale = 0.65 #角度偏移

# correspondence 参数
voxel_size = 0.02
search_radius = 0.45 #决定了x=0时候，y的范围
offset_x = 2
offset_y = 2
voxel_num_x = 101
voxel_num_y = 201


# ============================================================
# 保存 ply
# ============================================================

# def save_ply(filename, data, property_names):
#     """
#     data shape:
#         (N, dim)
#     """

#     with open(filename, 'w') as f:

#         f.write("ply\n")
#         f.write("format ascii 1.0\n")
#         f.write(f"element vertex {len(data)}\n")

#         for p in property_names:

#             if "id" in p:
#                 f.write(f"property int {p}\n")
#             else:
#                 f.write(f"property float {p}\n")

#         f.write("end_header\n")

#         for row in data:

#             line = ""

#             for val in row:

#                 if isinstance(val, (int, np.integer)):
#                     line += f"{int(val)} "
#                 else:
#                     line += f"{float(val):.6f} "

#             f.write(line.strip() + "\n")


def save_ply(filename, data, property_names):

    with open(filename, 'w') as f:

        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(data)}\n")

        for p in property_names:

            if "id" in p:
                f.write(f"property int {p}\n")
            else:
                f.write(f"property float {p}\n")

        f.write("end_header\n")

        for row in data:

            line = ""

            for val, pname in zip(row, property_names):

                if "id" in pname:
                    line += f"{int(val)} "
                else:
                    line += f"{float(val):.6f} "

            f.write(line.strip() + "\n")

# ============================================================
# 生成轨迹
# ============================================================

print("\nGenerating paths...")

path_start_all = [] #第一段
path_all = []   #三段
path_list = [] #第三段终点

path_id = 0
group_id = 0

plt.figure(figsize=(12, 10))

for shift1 in np.arange(-angle, angle + 1e-6, delta_angle):

    # --------------------------------------------------------
    # 第一段:将角度作为因变量，将距离作为自变量，用三次样条插值的方式生成角度关于距离的函数。再通过这个对应关系生成路径x，y。
    # --------------------------------------------------------

    waypts_start_r = np.array([0, dis])
    waypts_start_shift = np.array([0, shift1])

    path_start_r = np.arange(0, dis + 0.001, 0.01)

    spline_start = CubicSpline(
        waypts_start_r,
        waypts_start_shift
    )

    path_start_shift = spline_start(path_start_r)

    path_start_x = path_start_r * np.cos(np.deg2rad(path_start_shift)) 
    path_start_y = path_start_r * np.sin(np.deg2rad(path_start_shift))
    path_start_z = np.zeros_like(path_start_x)

    for i in range(len(path_start_x)):

        path_start_all.append([
            path_start_x[i],
            path_start_y[i],
            path_start_z[i],
            group_id
        ])

    # --------------------------------------------------------
    # 第二、第三段
    # --------------------------------------------------------

    shift2_list = np.arange(
        -angle * scale + shift1,
        angle * scale + shift1 + 1e-6,
        delta_angle * scale
    )

    for shift2 in shift2_list:

        shift3_list = np.arange(
            -angle * scale**2 + shift2,
            angle * scale**2 + shift2 + 1e-6,
            delta_angle * scale**2
        )

        for shift3 in shift3_list:

            # waypoint
            r_waypts = np.array([
                0,
                dis,
                2 * dis,
                3 * dis - 0.001,
                3 * dis
            ])

            shift_waypts = np.array([
                0,
                shift1,
                shift2,
                shift3,
                shift3
            ])

            spline_path = CubicSpline(
                r_waypts,
                shift_waypts
            )

            path_r = np.arange(0, 3 * dis + 0.001, 0.01)

            path_shift = spline_path(path_r)

            path_x = path_r * np.cos(np.deg2rad(path_shift))
            path_y = path_r * np.sin(np.deg2rad(path_shift))
            path_z = np.zeros_like(path_x)

            # 保存 path
            for i in range(len(path_x)):

                path_all.append([
                    path_x[i],
                    path_y[i],
                    path_z[i],
                    path_id,
                    group_id
                ])

            # 保存终点
            path_list.append([
                path_x[-1],
                path_y[-1],
                path_z[-1],
                path_id,
                group_id
            ])

            # 可视化
            plt.plot(path_x, path_y, linewidth=0.5)

            path_id += 1

    print(f"group_id = {group_id}")

    group_id += 1#注意这里的分组！！

print(f"\nTotal path number: {path_id}")

# ============================================================
# 保存 ply
# ============================================================

path_start_all = np.array(path_start_all)
path_all = np.array(path_all)
path_list = np.array(path_list)
save_ply(
    "startPaths.ply",
    path_start_all,
    ["x", "y", "z", "group_id"]
)

save_ply(
    "paths.ply",
    path_all,
    ["x", "y", "z", "path_id", "group_id"]
)

save_ply(
    "pathList.ply",
    path_list,
    ["end_x", "end_y", "end_z", "path_id", "group_id"]
)

print("\nPLY saved.")

# ============================================================
# 可视化
# ============================================================

plt.axis("equal")
plt.grid(True)
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Trajectory Library")

plt.show()


# ============================================================
# 构建 voxel，外层为x，内层为y。因此ind = ind_y + ind_x * voxl_num_y
# ============================================================

print("\nPreparing voxels...")

voxel_points = []

for ind_x in range(voxel_num_x):

    x = offset_x - voxel_size * ind_x #当ind_x=0时，表示为最远段

    scale_y = (
        x / offset_x
        + search_radius / offset_y
        * (offset_x - x) / offset_x
    )

    for ind_y in range(voxel_num_y):

        y = scale_y * (offset_y - voxel_size * ind_y)

        voxel_points.append([x, y])

voxel_points = np.array(voxel_points) #这里保存的是基于当前坐标系的物理坐标，其顺序为从右上角开始，由上到下，由右到左

print("Voxel number:", len(voxel_points))
# --- 可视化部分 ---
plt.figure(figsize=(10, 6))

# 绘制散点图
# 使用 'k.' 表示黑色小点，s=1 控制点的大小
plt.scatter(voxel_points[:, 0], voxel_points[:, 1], s=1, c='black', alpha=0.5)

# 设置坐标轴标签
plt.xlabel('X (Longitudinal Distance)')
plt.ylabel('Y (Lateral Distance)')
plt.title('Voxel Grid Visualization (Trapezoidal FOV)')

# 保持纵横比相等，这样梯形看起来不会变形
plt.axis('equal')

# 添加网格，方便观察
plt.grid(True, linestyle='--', alpha=0.7)

# 显示图形
plt.show()




# ============================================================
# KDTree 搜索
# ============================================================

print("\nCollision checking...")

path_xy = path_all[:, :2]

tree = KDTree(path_xy)

indices = tree.query_radius(
    voxel_points,
    r=search_radius
)#这里搜索0.45m范围相当于将障碍物碰撞，将车看成质点

# ============================================================
# 保存 correspondence
# ============================================================

print("\nSaving correspondences...")

with open("correspondences.txt", "w") as f:

    for i, inds in enumerate(indices):

        f.write(f"{i} ")

        inds_sorted = np.sort(inds)

        last_path_id = -1

        for idx in inds_sorted:

            pid = int(path_all[idx, 3])

            if pid == last_path_id:
                continue

            f.write(f"{pid} ")

            last_path_id = pid

        f.write("-1\n")

        if i % 1000 == 0:
            print(i)

print("\nProcessing complete.")


# ============================================================
# 可视化：轨迹 + Voxel Grid 边界框
# ============================================================

plt.figure(figsize=(12, 10))

# 1. 绘制轨迹（复用之前的循环，或者直接使用 path_all 数组绘制）
# 为了保持颜色区分，这里简单用灰色细线绘制所有完整轨迹

for i in range(path_id):
    mask = path_all[:, 3] == i  # 根据 path_id 提取单条轨迹
    single_path = path_all[mask]
    plt.plot(single_path[:, 0], single_path[:, 1], color='gray', linewidth=0.5, alpha=0.7)

# 2. 提取 Voxel Grid 的边界点
voxel_corners = np.array([
    [0, offset_y * search_radius],
    [offset_x, offset_y],
    [offset_x,-offset_y],
    [0,-offset_y * search_radius]])

# 3. 绘制边界框
# 将第一个点再 append 一次以闭合多边形
box_x = np.append(voxel_corners[:,0],voxel_corners[0,0])
box_y = np.append(voxel_corners[:,1],voxel_corners[0,1])

plt.plot(box_x, box_y, color='red', linewidth=2, linestyle='--', label='Voxel Grid Boundary')

# 4. 图形美化
plt.axis("equal")
plt.grid(True)
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Trajectory Library with Voxel Grid Boundary")
plt.legend() # 显示图例

plt.show()