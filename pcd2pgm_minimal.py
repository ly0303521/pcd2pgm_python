# pcd2pgm_minimal.py
import numpy as np, yaml, imageio.v2 as iio
import open3d as o3d
import argparse, os

parser = argparse.ArgumentParser()
parser.add_argument('--pcd', required=True)
parser.add_argument('--res', type=float, default=0.05, help='grid resolution (m/cell)')
parser.add_argument('--zmin', type=float, default=-0.2)
parser.add_argument('--zmax', type=float, default=0.5)
parser.add_argument('--free', type=int, default=254)   # ROS map: 0=occ, 254=free, 205=unknown(默认)
parser.add_argument('--occ', type=int, default=0)
parser.add_argument('--unk', type=int, default=205)
parser.add_argument('--out', default='map')
args = parser.parse_args()

pcd = o3d.io.read_point_cloud(args.pcd)
pts = np.asarray(pcd.points)
mask = (pts[:,2] >= args.zmin) & (pts[:,2] <= args.zmax)
pts = pts[mask][:,:2]

min_xy = pts.min(axis=0); max_xy = pts.max(axis=0)
size = ((max_xy - min_xy) / args.res).astype(int) + 1
w, h = size[0], size[1]

# 初始化为unknown
grid = np.full((h, w), args.free, dtype=np.uint8)

# 占用：把在高度窗内的投影点落格设为占用
ij = ((pts - min_xy) / args.res).astype(int)
ij[:,1] = h - 1 - ij[:,1]   # 图像坐标 y 翻转
grid[ij[:,1], ij[:,0]] = args.occ

# （可选）简单自由空间填充：膨胀占用后做距离变换阈值，这里略。
# 保存 PGM
pgm_path = args.out + '.pgm'
iio.imwrite(pgm_path, grid)

# 写 YAML（map_server 兼容）
yaml_path = args.out + '.yaml'
meta = {
  'image': os.path.basename(pgm_path),
  'resolution': float(args.res),
  'origin': [float(min_xy[0]), float(min_xy[1]), 0.0],
  'negate': 0,
  'occupied_thresh': 0.65,
  'free_thresh': 0.196
}
with open(yaml_path, 'w') as f:
    yaml.dump(meta, f, default_flow_style=False)
print('Saved:', pgm_path, yaml_path)

