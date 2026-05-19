import numpy as np
import matplotlib.pyplot as plt
from collections import defaultdict


def read_ply(filename):
    """
    读取 ASCII PLY 文件
    """
    with open(filename, 'r') as f:

        lines = f.readlines()

    # 找 header 结束
    end_header_idx = 0
    vertex_num = 0

    for i, line in enumerate(lines):

        if line.startswith("element vertex"):
            vertex_num = int(line.split()[-1])

        if line.strip() == "end_header":
            end_header_idx = i
            break

    data_lines = lines[end_header_idx + 1:
                       end_header_idx + 1 + vertex_num]

    data = []

    for line in data_lines:
        vals = [float(v) for v in line.strip().split()]
        data.append(vals)

    return np.array(data)


# 读取轨迹
path_data = read_ply("/home/orbbec/autonomous_exploration_development_environment/src/local_planner/paths/paths.ply")

print("path data shape:", path_data.shape)

# 数据格式:
# x y z path_id group_id

x = path_data[:, 0]
y = path_data[:, 1]
z = path_data[:, 2]

path_ids = path_data[:, 3].astype(int)
group_ids = path_data[:, 4].astype(int)

# 按 path_id 分组
paths = defaultdict(list)

for i in range(len(path_data)):

    pid = path_ids[i]

    paths[pid].append([
        x[i],
        y[i],
        z[i],
        group_ids[i]
    ])


# 可视化
fig = plt.figure(figsize=(12, 10))
ax = fig.add_subplot(111)

# 不同 group 使用不同颜色
colors = plt.cm.jet(
    np.linspace(0, 1, len(np.unique(group_ids)))
)

group_color_map = {}

unique_groups = np.unique(group_ids)

for i, gid in enumerate(unique_groups):
    group_color_map[gid] = colors[i]


# 绘制轨迹
for pid, pts in paths.items():

    pts = np.array(pts)

    gx = pts[:, 0]
    gy = pts[:, 1]

    gid = int(pts[0, 3])

    ax.plot(
        gx,
        gy,
        color=group_color_map[gid],
        linewidth=0.8
    )

# 起点
ax.scatter(
    [0],
    [0],
    s=100,
    c='black',
    marker='o',
    label='start'
)

ax.set_aspect('equal')

ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")

ax.set_title("Trajectory Library")

plt.grid(True)
plt.legend()

plt.show()