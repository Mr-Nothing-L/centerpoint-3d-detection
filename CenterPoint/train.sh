#python -m torch.distributed.launch --nproc_per_node=1 ./tools/train.py /data/code/pointcloud/CenterPoint/configs/nusc/voxelnet/nusc_centerpoint_voxelnet_0075voxel_fix_bn_z.py
python -m torch.distributed.launch --nproc_per_node=1 ./tools/train.py /data/code/pointcloud/CenterPoint/configs/nusc/voxelnet/wanji.py
