import rosbag
import numpy as np
import sensor_msgs.point_cloud2 as pc2
import os
import struct

def points2pcd(points, p_path):
    PCD_FILE_PATH = p_path
    print(PCD_FILE_PATH)
    if os.path.exists(PCD_FILE_PATH):
        os.remove(PCD_FILE_PATH)
    with open(PCD_FILE_PATH, 'a') as handle:
        point_num = points.shape[0]
        handle.write(
            '# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1')
        handle.write(f'\nWIDTH {point_num}')
        handle.write('\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0')
        handle.write(f'\nPOINTS {point_num}')
        handle.write('\nDATA ascii')

        for point in points:
            handle.write(f'\n{point[0]} {point[1]} {point[2]} {point[3]}')

def points2bin(points, b_path):
    BIN_FILE_PATH = b_path
    print(BIN_FILE_PATH)
    if os.path.exists(BIN_FILE_PATH):
        os.remove(BIN_FILE_PATH)
    with open(BIN_FILE_PATH, 'wb') as handle:
        for point in points:
            handle.write(struct.pack('ffff', point[0], point[1], point[2], point[3]))

def process_bag(bag_file, output_dir, format='both'):
    with rosbag.Bag(bag_file, 'r') as bag:
        for topic, msg, t in bag.read_messages():
            if topic == '/middle/rslidar_points':
                lidar = pc2.read_points(msg)
                points = np.array(list(lidar))
                points[:,3] = points[:,3] / 255
                timestr = "%.6f" % t.to_sec()
                print("Timestr", timestr)

                if format in ['pcd', 'both']:
                    pcd_name = f"{timestr}.pcd"
                    points2pcd(points, os.path.join(output_dir, "pcds", pcd_name))

                if format in ['bin', 'both']:
                    bin_name = f"{timestr}.bin"
                    points2bin(points, os.path.join(output_dir, "bins", bin_name))

if __name__ == "__main__":
    bag_file = '/data/CenterPoint-master/2024-08-09-17-19-15.bag'
    output_dir = "/data/CenterPoint-master/BAG"

    # 确保输出目录存在
    os.makedirs(os.path.join(output_dir, "pcds"), exist_ok=True)
    os.makedirs(os.path.join(output_dir, "bins"), exist_ok=True)

    # 处理bag文件，生成pcd或bin文件或两者都   format=pcd/bin/both
    process_bag(bag_file, output_dir, format='both')