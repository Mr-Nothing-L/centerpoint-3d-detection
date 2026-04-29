//
// Created by root on 6/8/22.
//

/*
 * SPDX-FileCopyrightText: Copyright (c) 2021 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "./detector.h"

GridRound gridsqu[GRIDROWS][GRIDCOLS];  //GRIDROWS*25cm = 75m ; 80*25cm = 20m

int main(int argc,char** argv){
    ros::init(argc,argv,"velodyne_points");

    ros::NodeHandle nh;
    std::string node_name = ros::this_node::getName(); //获取节点名称
    std::string Model_File = "/data/code/ros/catkin_ws_pointcloud_0516/src/point_cloud/model/pointpillar.onnx";
    nh.param( "model_path", Model_File, Model_File);
    std::cout<< Model_File << std::endl;
    TestClass infer(nh,Model_File);
    infer.run();

    return 0;
}