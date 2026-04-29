import pickle
import uuid
import os
import csv
import random
import numpy as np
import math

def get_bin_files(base_path):
    bin_files = []
    for root, _, files in os.walk(base_path):
        for file in files:
            if file.endswith('.csv'):
                with open(os.path.join(root,file), 'r') as f:
                    lines = f.readlines()
                    if len(lines)!=0:
                        relative_path = os.path.relpath(os.path.join(root, file), base_path)
                        bin_files.append(os.path.splitext(relative_path)[0])
                        
    return bin_files

def split_data(files, train_ratio=0.9):
    random.shuffle(files)
    split_index = int(len(files) * train_ratio)
    train_files = files[:split_index]
    val_files = files[split_index:]
    return train_files, val_files

def _fill_trainval_infos(root_path, bin_folder, nsweep):
    nuscenes_info = []

    for bin_file in bin_folder:
        token = bin_file.replace('/','_')
        lidar_path = os.path.join(root_path,'bin',f'{bin_file}.bin')
        sweeps = [{
            'lidar_path': lidar_path,
            'sample_data_token': str(uuid.uuid4()).replace('-',''),
            'transform_matrix': None,
            'time_lag': 0,
            'all_cams_from_lidar': np.array([[[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1]] for _ in range(6)], dtype=np.float32)
        } for _ in range(nsweep - 1)]  # 假设有10个sweeps，重复当前的bin文件

        info = {
            'lidar_path': lidar_path,
            'cam_front_path': '',  # 没有图片，置为空
            'cam_intrinsic': np.array([[0, 0, 0], [0, 0, 0], [0, 0, 0]],dtype=np.float32),  # 没有相机内参，置为零矩阵
            'token': token,
            'sweeps': sweeps,
            'all_cams_intrinsic': np.array([[[0, 0, 0], [0, 0, 0], [0, 0, 0]] for _ in range(6)],dtype=np.float32),  # 没有相机内参，置为零矩阵
            'all_cams_path': ['' for _ in range(6)],  # 没有图片，置为空
            'gt_boxes': [],
            'gt_names': [],
            'gt_boxes_token': [],
            'gt_boxes_velocity':[]
        }

        # 读取对应的标注文件
        label_path = os.path.join(root_path,'label', f'{bin_file}.csv')
        if os.path.exists(label_path):
            with open(label_path) as f:
                x = list(f)
                for j in range(len(x)):
                    arr = x[j].split(',')
                    label_ = float(arr[1])
                    arr_ = [float(arr[2])/100,  # x
                            float(arr[3])/100,  # y
                            float(arr[4])/100,  # z
                            float(arr[7])/100,  # 宽
                            float(arr[8])/100,  # 长
                            float(arr[9])/100,  # 高
                            3/2 * np.pi - (float(arr[6]) * math.pi / 180.0),   #航向角（kitti转nuscenes）
                            0,0  # 添加 vx 和 vy
                            ]
                    info['gt_boxes'].append(arr_)  
                    info['gt_names'].append(class_id2names_dic[str(int(label_))])
                    info['gt_boxes_token'].append(str(uuid.uuid4()).replace('-',''))
                    info['gt_boxes_velocity'].append([0,0,0])
        # 将 gt_boxes 转换为 NumPy 数组
        info['gt_boxes'] = np.array(info['gt_boxes'], dtype=np.float32)
        info['gt_names'] = np.array(info['gt_names'], dtype='<U32')
        info['gt_boxes_token'] = np.array(info['gt_boxes_token'], dtype='<U32')
        info['gt_boxes_velocity'] = np.array(info['gt_boxes_velocity'], dtype=np.float32)
        nuscenes_info.append(info)
    return nuscenes_info

if __name__ == "__main__":
    root_path = '/data/wanjidata/training'

    bin_files = get_bin_files(os.path.join(root_path,"label"))
    train_files, val_files = split_data(bin_files)

    class_id2names_dic = {'0': 'pedestrian','1':'unknown','2':'bicycle',
                            '3': 'tricycle','4':'car','5':'car','6':'truck','7':'bus',
                            '8':'traffic_cone','110':"DontCare",'11':'DontCare'}


    train_nusc_infos = _fill_trainval_infos(root_path, train_files, nsweep = 10)
    val_nusc_infos = _fill_trainval_infos(root_path, val_files, nsweep = 10)

    # 保存 nuScenes 信息文件
    print(f"train sample: {len(train_nusc_infos)}, val sample: {len(val_nusc_infos)}")
    with open(os.path.join(root_path,"infos_train_wanji.pkl") , "wb") as f:
        pickle.dump(train_nusc_infos, f)
    with open(os.path.join(root_path,"infos_val_wanji.pkl"), "wb") as f:
        pickle.dump(val_nusc_infos, f)