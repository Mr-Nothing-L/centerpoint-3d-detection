#include <ros/ros.h>
#include "point_cloud/sensorlidar.h"
#include<std_msgs/Float32.h>
#include <iostream>
#include <vector>
#include <math.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <cmath>
#include "common_msgs/sensorobjects.h"
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <map>


class Fusion{

public:
    Fusion(ros::NodeHandle nh){

        lidar_sub = nh.subscribe( "sensorlidar2",1,&Fusion::lidarobjectCallback, this);
        image_sub = nh.subscribe( "image_detect_3dresults",1,&Fusion::imageobjectCallback, this);
        pub_lidar = nh.advertise<common_msgs::sensorobjects>("fusing0bject", 1);
    };

    ~Fusion(){};

    void object2dCallback(const point_cloud::sensorlidar::ConstPtr &tem_msg);

    void lidarobjectCallback(const common_msgs::sensorobjects::ConstPtr &msg);
    void imageobjectCallback(const common_msgs::sensorobjects::ConstPtr &msg);



    void run();


    ros::Subscriber lidar_sub;
    ros::Subscriber image_sub;
    ros::Publisher pub_lidar;
    std::vector<common_msgs::sensorobjects> m_cameraObjectsVector;
    std::vector<common_msgs::sensorobjects> m_lidarObjectsVector;
    int lidarstatus= false;
    double timestamp;
    //std::map<std::string,float> objectdistance=  };
    std::vector<float> objectdistance=  { 3,       1.5,   3.5,    1.8,        1,        1,          3.5,      2};
    //                                   "car","bicycle","bus","tricycle","person","traffic_cone","trunck","tool_vehicle"
    // {"car", "bic", "bus", "tri", "ped", "sem", "tru"};
    //std::vector<std::string> class_string = {"car","bicycle","bus","tricycle","person","traffic_cone","trunck","tool_vehicle"};
};
