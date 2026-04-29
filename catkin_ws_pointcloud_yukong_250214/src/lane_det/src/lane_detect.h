#ifndef LANE_DETECT_H
#define LANE_DETECT_H

#include <fstream>
#include <sstream>
#include <iostream>
#include <spline.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
//#include <onnxruntime_cxx_api.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_plane.h>
#include <image_transport/image_transport.h>
#include <sensor_msgs/Image.h>

#include "common_msgs/lanes.h"
#include "common_msgs/elapsedtime.h"

//#include <visualization_msgs/Marker.h>
//#include <visualization_msgs/MarkerArray.h>
#include <jsk_rviz_plugins/OverlayText.h>


#include <torch/script.h>
#include <torch/torch.h>

//#include "common_msgs/point3d.h"
//using namespace Ort;




inline std::ostream& red(std::ostream &s)
{
    //    s << "\033[0m\033[31m\033[1m"; // ok
    s << "\033[0;1;31m";
    return s;
}

inline std::ostream& reset(std::ostream& s)
{
    s << "\033[0m";
    return s;
}





class LaneDet
{
public:
    cv::Mat frame;
    pcl::PointCloud<pcl::PointXYZ> inpoints;
    //std::vector<float> coefficient={-0.00613918, -0.000178062,-0.999981, -1.95195};
    //Eigen::VectorXf coefficient(-0.00613918, -0.000178062,-0.999981, -1.95195);

    Eigen::Vector4f coefficient;
    //coefficient << -0.00613918, -0.000178062,-0.999981, -1.95195;


    ros::Subscriber sub_img, sub_cloud;
    ros::Publisher pub_cloud;
    ros::Publisher pub_cloudrviz;
    ros::Publisher pub_lines;
    ros::Publisher  pub_alltime;

    ros::Publisher m_publiserText;
    std_msgs::Header header;
    LaneDet(ros::NodeHandle nh,const char* model_path);
    ~LaneDet(){};
    void imageCallback(const sensor_msgs::ImageConstPtr& input_img);
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input_cloud);
    void detect(cv::Mat& frame, pcl::PointCloud<pcl::PointXYZ>& lane_3d);
    void ground_segment(pcl::PointCloud<pcl::PointXYZ>& inpoints);
    void run();


    bool Lane_IOU(std::vector<float>& parent_box, std::vector<float>& compared_box, float threshold);
    void lane_nmshc(std::vector<std::vector<float>>& proposals, std::vector<float>& scores, int overlap, int top_k);


private:
    //CULane数据集的原始图片大小为[590,1640]
    int oriWidth = 1640;
    int oriHeight = 590;
    //输入网络之前要先进行裁剪
    int cutHeight = 270;
    //输入的高和宽，输入形状为[-1,3,320,800] NCHW
    int inpWidth = 800;
    int inpHeight = 320;
    //输出的形状为[-1,192,78]，预测192条车道线，每条车道线的参数有78个
    int num_proposal = 192;
    int num_params = 78;
    int num_strip = 71;
    int num_offset = 72;
    int max_lanes = 4;

    float confThreshold = 0.4;
    float nmsThreshold = 50;
    bool lanedebug = false;
    int CarId=1;
    //std::vector<float> lidar2back = {-2.7 + 0.54, 0, 2.08 - 0.22}; // 雷达坐标系
    std::vector<float> lidar2backR= {0.00218153, -0.999882 ,0.0151727,
                                     0.999949 ,  0.00203079, -0.00994304,
                                     0.00991106, 0.0151936,  0.999835};
    std::vector<float> lidar2backT = {0,  0,  1};
    torch::jit::script::Module module;
    torch::DeviceType device_type = at::kCPU;
//内参:
//[1.999642697689032e+03,0,9.416027858369800e+02;
//0,2.008721991048432e+03,5.004289874666171e+02;
//0,0,1]
//畸变系数：
//径向畸变：R:
//[-0.625092704393555,0.596964124732454,-0.433806468214129]
//切向畸变：T:
//[0.001660512771424,-0.002191091175441]
//
//外参：
//0.0103418977 -0.9999359407 0.0045999524 0.04 
//0.0222207353 -0.0043692481 -0.9997435414 -0.2173 
//0.9996995969 0.0104414597 0.0321741255 0.2567




    //相机内外参
    // for car2
    // Eigen::Matrix3f rotation_matrix = (Eigen::Matrix3f() << 0.0103418977, -0.9999359407, 0.0045999524, 
    //                                                         0.0222207353, -0.0043692481, -0.9997435414,  
    //                                                         0.9996995969, 0.0104414597, 0.0321741255).finished();
    // Eigen::Vector3f translation_vector = (Eigen::Vector3f() << 0.04 , -0.2173 , 0.2567).finished();
    // Eigen::Matrix3f intrinsic_params = (Eigen::Matrix3f() << 1999.642697689032,0,941.6027858,
    //                                                          0,2008.721991,500.4289874,
    //                                                                0,          0,          1).finished();
    // for car1
    Eigen::Matrix3f rotation_matrix = (Eigen::Matrix3f() << 0.00291812, -0.99999248,  0.00255442,
                                                            -0.06605788, -0.00274162, -0.99781203,
                                                            0.99781153,  0.00274299, -0.06606539).finished();
    Eigen::Vector3f translation_vector = (Eigen::Vector3f() << -0.02014838,-0.26039947, -0.1541442).finished();

    Eigen::Matrix3f intrinsic_params = (Eigen::Matrix3f() << 1939.292634, 0, 959.500000,
                                                            0, 1939.292634, 539.500000,
                                                            0, 0, 1).finished();

    // const cv::Mat K = ( cv::Mat_<double> ( 3,3 ) << 1999.642697689032,0,941.6027858, 0.0, 2008.721991,500.4289874, 0.0, 0.0, 1.0 );
    // const cv::Mat D = ( cv::Mat_<double> ( 5,1 ) << -0.625092704393555,0.596964124732454,0.001660512771424,-0.002191091175441, -0.433806468214129);

    std::vector<float> input_image_;
    std::vector<char*> input_names;
    std::vector<char*> output_names;
    //Env env = Env(ORT_LOGGING_LEVEL_ERROR,"clrnet");
    //SessionOptions session_options;
    //Session session{nullptr};

    cv::Mat resize_image(cv::Mat srcimg);
    void normalize_(cv::Mat img);
    std::vector<std::vector<float>> lane_nms(std::vector<std::vector<float>>& nms_predictions);
    void imshow_lanes(cv::Mat& frame, std::vector<std::vector<cv::Point2i>>& lanes);
    std::vector<std::vector<cv::Point2i>> predictions_to_pred(std::vector<std::vector<float>>& nms_predictions);
    void back_projection(std::vector<std::vector<cv::Point2i>>& lanes, pcl::PointCloud<pcl::PointXYZ>& lane_3d);


    image_transport::Publisher pub_img;


};
#endif
