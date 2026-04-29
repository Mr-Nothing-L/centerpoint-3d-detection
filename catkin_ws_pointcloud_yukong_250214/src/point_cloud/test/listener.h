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
class Show_box{

public:
    Show_box(ros::NodeHandle nh){
        text_label_array_pub = nh.advertise<visualization_msgs::MarkerArray>("lidarobjects", 1);
        //marker_array_pub_ = nh.advertise<visualization_msgs::MarkerArray>("Markercluster", 1);
        m_sub2 = nh.subscribe( "sensorlidar2",1,&Show_box::objectCallback, this);
        //m_sub = nh.subscribe( "lidarobject",1,&Show_box::object2dCallback, this);
    };
    ~Show_box(){};

    void object2dCallback(const point_cloud::sensorlidar::ConstPtr &tem_msg);
    void objectCallback(const common_msgs::sensorobjects::ConstPtr &msg);
    void publish_show();
    std::vector<std::vector<float>> rotz(float t);
    std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(std::vector<std::vector<float>> box);
    visualization_msgs::Marker vector2marker(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color);
    visualization_msgs::Marker vector2test(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color);
    void Pubpolygon_show(std::vector<std::vector<cv::Point2f>>);
    visualization_msgs::Marker Pubpolygon2marker(std::vector<cv::Point2f> box,std::size_t i);
    void publish();
    void run();

    ros::Publisher text_label_array_pub;
    ros::Subscriber m_sub;
    ros::Subscriber m_sub2;
    ros::Publisher marker_array_pub_;
    std::vector<std::vector<std::vector<float>>> corners3d;
    std::vector<std::vector<cv::Point2f>> polygonpoints;
    std::vector<int> object_label;
    std::vector<std::vector<float>> class_color = {{1.0, 0.0, 0},{0.0, 1.0, 0},{0.0, 0.0, 1.0},{1.0, 1.0, 0},{0, 1.0, 1.0},{0.5, 0.0, 1.0},{0, 0.5, 1},{0.5, 0.5, 0}};
    std::vector<std::string> class_name = {"car", "bic", "bus", "tri", "ped", "cone", "tru", "unk"};
    //std::vector<std::string> class_name = {"car", "bicycle", "bus", "tricycle", "pedestrian", "semitrailer", "truck"};


};
