import numpy as np
import matplotlib.pyplot as plt

def load_ply_data(filename):
    """
    读取 ASCII PLY 文件
    返回: data_array (N, dim), property_names
    """
    with open(filename, 'r') as f:
        lines = f.readlines()

    # 1. 解析头部
    header_end = 0
    vertex_count = 0
    property_names = []
    
    for i, line in enumerate(lines):
        line = line.strip()
        if line.startswith('element vertex'):
            vertex_count = int(line.split()[-1])
        elif line.startswith('property'):
            property_names.append(line.split()[-1])
        elif line == 'end_header':
            header_end = i + 1
            break

    # 2. 解析数据
    data_lines = lines[header_end:header_end+vertex_count]
    data = []
    
    for line in data_lines:
        values = line.strip().split()
        # 将字符串转换为 float
        row = [float(v) for v in values]
        data.append(row)

    return np.array(data), property_names

# ============================================================
# 主程序
# ============================================================

# 文件名
filename = "/home/orbbec/autonomous_exploration_development_environment/src/local_planner/paths/startPaths.ply"

try:
    # 加载数据
    print(f"Loading {filename}...")
    data, props = load_ply_data(filename)
    
    # 提取坐标和ID
    # 假设 PLY 格式为: x, y, z, group_id
    # 请根据实际生成的 PLY 属性顺序调整索引
    x = data[:, 0]
    y = data[:, 1]
    group_id = data[:, 3].astype(int)
    
    print(f"Loaded {len(data)} points.")
    print(f"Groups found: {np.unique(group_id)}")

    # 绘图
    plt.figure(figsize=(10, 8))
    
    # 获取唯一的组ID
    unique_groups = np.unique(group_id)
    colors = plt.cm.rainbow(np.linspace(0, 1, len(unique_groups)))

    for i, gid in enumerate(unique_groups):
        # 筛选当前组的数据
        mask = (group_id == gid)
        gx = x[mask]
        gy = y[mask]
        
        # 绘制轨迹点
        # 使用 scatter 绘制，s=10 控制点大小，alpha 控制透明度
        plt.scatter(gx, gy, c=[colors[i]], label=f'Group {gid}', s=15, alpha=0.7, edgecolors='k', linewidths=0.5)
        
        # 可选：绘制连接线，让轨迹看起来更连续
        # 注意：PLY 存储的是点云，如果点足够密，scatter 即可；如果想画线需排序
        # 这里简单起见只画点，或者可以取消下面注释画线
        # plt.plot(gx, gy, c=colors[i], linewidth=1, alpha=0.5)

    # 设置图形属性
    plt.axis('equal')  # 保持纵横比
    plt.grid(True, linestyle='--', alpha=0.6)
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.title(f'Visualization of {filename}')
    plt.legend(title="Trajectory Groups")
    
    # 添加原点标记
    plt.plot(0, 0, 'kx', markersize=15, markeredgewidth=2, label='Origin (0,0)')

    print("Showing plot...")
    plt.show()

except FileNotFoundError:
    print(f"Error: File '{filename}' not found. Please run the generation script first.")
except Exception as e:
    print(f"Error occurred: {e}")