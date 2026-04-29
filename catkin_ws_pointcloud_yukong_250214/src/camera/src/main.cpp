//
// Created by root on 8/25/22.
//
#include "trafficlight.h"


int main(int argc, char** argv)
{


    at::set_num_threads(1); // 设置cpu为单核
    torch::set_num_interop_threads(1);

    ros::init(argc, argv, "camera");
    ros::NodeHandle nh;
    std::string node_name = ros::this_node::getName(); //获取节点名称

    std::string detectorpath;
    std::string detectorconfig;
    std::string recognitionpath;
    std::string recognitionNumpath;
    nh.param(node_name + "/detectorpath", detectorpath, detectorpath);
    nh.param(node_name +"/detectorconfig",detectorconfig,detectorconfig);
    nh.param(node_name +"/recognitionpath",recognitionpath,recognitionpath);
    nh.param(node_name +"/recognitionNumpath",recognitionNumpath,recognitionNumpath);

    int INPUT_H= 96;
    int INPUT_W =32;
    int OUTPUT_SIZE =5;


//    int Num_INPUT_H= 32;
//    int Num_INPUT_W =32;
//    int Num_OUTPUT_SIZE =13;



    int Num_INPUT_H= 96;
    int Num_INPUT_W =32;
    int Num_OUTPUT_SIZE =11;
    //std::cout << recognitionpath<<std::endl;
    //std::cout << detectorconfig<<std::endl;
    //std::cout << detectorpath<<std::endl;
    trafficlight traffic_light(nh,recognitionpath,INPUT_H,INPUT_W,OUTPUT_SIZE ,recognitionNumpath,Num_INPUT_H,Num_INPUT_W,Num_OUTPUT_SIZE,detectorconfig,detectorpath);
    traffic_light.run();


}

//test.torchscript.pt
//20220829_test.torchscript.pt