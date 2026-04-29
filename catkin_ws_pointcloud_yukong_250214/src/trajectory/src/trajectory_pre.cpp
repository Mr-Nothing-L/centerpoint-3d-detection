#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <cmath>
#include <map>
#include <math.h>
#include <algorithm>
#include <iomanip>
#include <map>
// 在已有的头文件后添加
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <ros/package.h>  // 添加ros package头文件
#include <torch/script.h>
#include <torch/torch.h>
#include <omp.h>

#include <time.h>
#include <dirent.h>
#include <bits/stdc++.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <pcl/point_types.h>                 //pcl点云格式头文件
#include <pcl_conversions/pcl_conversions.h> //转换
#include <pcl/point_cloud.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "common_msgs/sensorobject.h"
#include "common_msgs/sensorobjects.h"
#include "common_msgs/objectprediction.h"
#include "common_msgs/elapsedtime.h"
#include <sensor_msgs/PointCloud.h>
#include "common_msgs/sensorgps.h"
#include "common_msgs/planningmotion.h"
#include "common_msgs/roadpoint.h"
#include "trajectory.h"
// #include "timeviewer.h"
// ... existing includes ...
// #include <json.hpp>
// #include "trajectory_visualizer.h"
// #include <common_msgs/trajectory_cluster.h>  // 确保这个消息类型存在
using namespace std;
using namespace torch;
bool new_data_received = false;
bool enable_logging;
std::ofstream time_log_file;
const torch::Tensor one = torch::ones({1,1});//.to(torch::kCUDA);
const torch::Tensor zero = torch::zeros({1,1});//.to(torch::kCUDA);
const torch::Tensor b = torch::tensor(6).to(torch::kCUDA);       // 该值含义为预测未来的帧数大小，每帧500ms

const torch::Tensor zero_10 = torch::zeros({1, 10});//.to(torch::kCUDA);
const torch::Tensor zero_5 = torch::zeros({1, 5});//.to(torch::kCUDA);
const torch::Tensor zero_6 = torch::zeros({1, 6});//.to(torch::kCUDA);
const torch::Tensor zero_mart = torch::zeros({1,3,120,120});//.to(torch::kCUDA);

auto rescale_xy = torch::ones({1, 2, 1, 1});
torch::Tensor neighbor_matrix;
auto empty_tensor = torch::zeros({120, 120});

/*** 超参定义 ***/
int max_num_object;     // = 120;
int neighbor_distance;      // = 10;
int total_feature_dimension;        // "10->5"
int num_node;       // = 120;
int max_hop;        // = 2;
int history_frames;     //  = 30;        // 取历史帧数据的数量
int pra_start_ind;      // = 0;          // 取历史帧数据的第一帧索引
int pra_end_ind;        // = history_frames;
int pra_observed_last;  // = history_frames -1;  // 取历史帧数据的最后一帧观测帧的索引
int view_rfu;     // 在哪个坐标系下可视化
int view_history; // 是否可视化历史轨迹
int view_planningmotion; // 是否可视化历史轨迹
int use_angle;
int my_count = 0; // 帧号计数
int history_object_info_size;
std::string trajectory_model_path; //模型文件路径
bool DEBUG;
bool save_file;
bool static_target;
bool dynamic_target_sign;
double lon_car; //自车经纬度、航向角(与正北夹角)
double lat_car;
double lon_car_; 
double lat_car_;
float heading_car;
float heading_car_;
int angle_threshod;

// const double lon_O = 120.624638131;   // 地图文件平均参考点的经纬度
// const double lat_O = 31.4282716401;

const double lon_O = 116.29169956195207;     // 左上
const double lat_O = 40.05265217532474;

// const double lon_O = 120.615729956;     // 左下
// const double lat_O = 31.419845497;

// const double lon_O = 116.337248201;   // 北京仿真参考点经纬度
// const double lat_O = 39.9305154979;

float x_car;
float y_car;

/*** 预测结果的消息定义 ***/
common_msgs::objectprediction object_pre;
common_msgs::objectprediction object_pre_clear;
/*** 接收融合跟踪消息，并将对应目标的预测信息放入进去 ***/
common_msgs::sensorobjects sensorobjects_Pre;

/*** 历史轨迹可视化的消息定义 ***/
sensor_msgs::PointCloud2 cloud_history;
/*** 自车轨迹可视化的消息定义 ***/
sensor_msgs::PointCloud2 carself_rviz;

long curFrameStamp = 0;     // 接收消息的时间戳，并进行传递

vector<common_msgs::sensorgps> gps_msg_vector; // 存放gps信息，用于时间同步
vector<vector<float>> receive_data; // 存放一帧的数据，有对应clear()
vector<vector<float>> receive_data_tmp; // 存放一帧的数据，有对应clear()
vector<float> row1;   // 存放一个目标的信息，有对应clear()
vector<map<int, torch::Tensor>> history_object_info; // 创建空的列表，存放历史帧信息，有对应clear()
vector<map<int, torch::Tensor>> history_object_info_new; // 创建空的列表，存放历史帧信息，有对应clear()
vector<map<int, torch::Tensor>> history_object_info_filter; // 创建空的列表，存放历史帧信息，有对应clear()
vector<int> obs_id_index;  // 0,1值；0代表该目标不进行预测，1代表该目标有预测信息；只是为了与融合跟踪结果的索引保持一致
vector<int> obs_ID;  // ID
pcl::PointCloud<pcl::PointXYZI> tra_view;
pcl::PointCloud<pcl::PointXYZI> planning_view;

typedef pair<float, float> Group_Point;
vector<Group_Point> Points_group1;  // 自车规划轨迹点信息
vector<Group_Point> Points_group2;  // 障碍物的预测点信息
vector<Group_Point> Points_group3;  // 障碍物中心点信息
vector<Group_Point> Points_group4;  // 障碍物中心点信息
// 在全局变量区域添加
std::string HDmap_path;
bool use_HDmap = 0;
cv::Mat hdmap;  // HD地图图像
const double pixel_resolution = 0.1;  // 0.1米/像素的分辨率

int map_width;  // 地图宽度
int map_height; // 地图高度
// 在全局变量区域添加
std::string debug_output_dir = "/data/c_grip/debug_logs/";
std::set<int> debug_target_ids = {8035}; // 需要debug的目标ID集合
std::map<int, std::ofstream> debug_files; // 存储每个目标ID对应的文件流
// 声明全局可视化器对象
// TrajectoryVisualizer* g_visualizer = nullptr;

// 添加一个辅助函数来获取ID的后四位
int getLastFourDigits(int fullId) {
    return fullId % 10000;
}
// 在其他函数声明之前添加
void lonlat_to_xyznew(double lon, double lat, double lon0, double lat0, 
                      double& x, double& y);
int GPSToPixel(double lon_gps, double lat_gps);

float calculatesita(Group_Point p0, Group_Point p1, Group_Point p2){
    float v_10_x = p0.first - p1.first;
    float v_10_y = p0.second- p1.second;
    float v_12_x = p2.first - p1.first;
    float v_12_y = p2.second- p1.second;
    // std::cout << "<* " << v_10_x << " ; " << v_10_y << " ; " << v_12_x << " ; " << v_12_y << " ;*>" << std::endl;
    float value = ((v_10_x*v_12_x + v_10_y*v_12_y)/(sqrt((v_10_x*v_10_x)+(v_10_y*v_10_y))*sqrt((v_12_x*v_12_x)+(v_12_y*v_12_y))));
    value = min(max(value, -1.0f),1.0f);
    float cta = acos(value);
    // std::cout << "cta:::" << value << std::endl;
    return cta*= (180.0 / M_PI);
}

void printUniquePixelValues(const cv::Mat& image) {
    std::map<uchar, size_t> valueCount;
    
    // 遍历图像的所有像素并计数
    for(int y = 0; y < image.rows; ++y) {
        for(int x = 0; x < image.cols; ++x) {
            valueCount[image.at<uchar>(y, x)]++;
        }
    }
    
    // 打印结果
    std::cout << "Pixel value statistics in HDmap:" << std::endl;
    for(const auto& pair : valueCount) {
        std::cout << "Value " << std::setw(3) << static_cast<int>(pair.first) 
                  << ": " << std::setw(10) << pair.second << " pixels"
                  << " (" << std::fixed << std::setprecision(2) 
                  << (100.0 * pair.second / (image.rows * image.cols)) << "%)"
                  << std::endl;
    }
    std::cout << "Total pixels: " << (image.rows * image.cols) << std::endl;
}

/*************************************************
Function:       计算两点二维距离
*************************************************/
float calculateDistance(Group_Point a, Group_Point b) {
    float xDiff = a.first - b.first;
    float yDiff = a.second - b.second;
    return sqrt(xDiff * xDiff + yDiff * yDiff);
}
/*************************************************
Function:       寻找两组点距离最小值
*************************************************/
float findMinDistance(vector<Group_Point>& group1, vector<Group_Point>& group2) {
    // std::cout << "group1.size():::" << group1.size() << std::endl;
    float minDistance = numeric_limits<float>::max();
    for (const auto& point1 : group1) {
        for (const auto& point2 : group2) {
            float distance = calculateDistance(point1, point2);
            if (distance < minDistance) {
                minDistance = distance;
            }
        }
    }
    return minDistance;
}

/*************************************************
Function:       离线读取csv文件函数
*************************************************/
void GetFileNames(std::string path,std::vector<std::string>& filenames)
{
    DIR *pDir;
    struct dirent* ptr;
    if(!(pDir = opendir(path.c_str())))
        return;
    while((ptr = readdir(pDir))!=0) {
        if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0)
            filenames.push_back(ptr->d_name);
    }
    closedir(pDir);
    sort(filenames.begin(), filenames.end());
}

const double R_e = 6378137.0;       // 椭球体长半轴
const double R_f = 6356752.314245;  // 椭球体短半轴
const double e_1 = sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e;   // 第一偏心率

/*************************************************
Function:       局部XY坐标转经纬度
Description:    将局部坐标系下的xy坐标转换为经纬度，输入参数为参考点经纬度和局部xy坐标
*************************************************/
void XYToLatLon(const double lon_O, const double lat_O, double x, double y, double& lon, double& lat)
{
    double sin_lat1 = sin(lat_O * M_PI / 180.0);
    double cos_lat1 = cos(lat_O * M_PI / 180.0);
    double square_e = e_1 * e_1;
    double square_sin_lat1 = sin_lat1 * sin_lat1;

    double R_n = R_e / (sqrt(1 - square_e * square_sin_lat1));
    double R_m = (R_n * (1.0 - square_e)) / (1.0 - square_e * square_sin_lat1);

    // 反推经纬度
    lon = lon_O + (x / (R_n * cos_lat1)) * 180.0 / M_PI;
    lat = lat_O + (y / R_m) * 180.0 / M_PI;
}

/*************************************************
Function:		LatLonToLocalXY
Description: 	经纬度转车辆坐标系局部xy，输入参数为参考点经纬度、车辆实时经纬度坐标，计算得出车辆在参考点坐标系下的局部xy（局部绝对坐标）
*************************************************/
void LatLonToLocalXY(const double lon_O, const double lat_O, double lon_car, double lat_car, float& x, float& y)
{
	double sin_lat1 = sin(lat_O * M_PI / 180.0);     	// sin of start lat
    double cos_lat1 = cos(lat_O * M_PI / 180.0); 	    // sec of start lat
    double square_e = e_1 * e_1;
    double square_sin_lat1 = sin_lat1 * sin_lat1;

    double R_n = R_e / (sqrt(1 - square_e * square_sin_lat1));   				// 卯酉面等效曲率半径 (lon1, lat1)
    double R_m = (R_n * (1.0 - square_e)) / (1.0 - square_e * square_sin_lat1);   	// 子午面等效曲率半径 (lon1, lat1)

    x = (lon_car - lon_O) * M_PI / 180.0 * R_n * cos_lat1;
    y = (lat_car - lat_O) * M_PI / 180.0 * R_m;

	// double temp_angle = car_p.azimuth * M_PI / 180;
	// road_point.x = gx * cos(temp_angle) - gy * sin(temp_angle);
	// road_point.y = gx * sin(temp_angle) + gy * cos(temp_angle);
}

/*************************************************
Function:       相对坐标转为绝对坐标
Description:    输入目标相对车辆坐标、车辆绝对坐标、车辆航向角，返回目标绝对坐标
*************************************************/
void transformToAbsoluteCoordinates(float x, float y, float x_car, float y_car, float heading_car, float& x_obj, float& y_obj){
    x_obj = x_car + x*std::cos(heading_car) + y*std::sin(heading_car);
    y_obj = y_car - x*std::sin(heading_car) + y*std::cos(heading_car);

}

/*************************************************
Function:       绝对坐标转为相对坐标
Description:    输入目标绝对坐标、车辆绝对坐标、车辆航向角，返回目标相对车辆坐标
*************************************************/
void transformToRelativeCoordinates(float x_obj, float y_obj, float x_car, float y_car, float heading_car, float& object_pre_x, float& object_pre_y){
    object_pre_x = (x_obj - x_car)*std::cos(heading_car) - (y_obj - y_car)*std::sin(heading_car);
    object_pre_y = (x_obj - x_car)*std::sin(heading_car) + (y_obj - y_car)*std::cos(heading_car);

}

/*************************************************
Function:       将String类型转成Float类型
*************************************************/
float ToFloat(const string &str)
{
  return atof(str.c_str()); 
}

Tensor cdist_old(const Tensor& x1, const Tensor& x2, const double p = 2.0){
    torch::Tensor dist_result = torch::zeros({x1.sizes()[0], x2.sizes()[0]});
    for(int i = 0; i < x1.sizes()[0]; ++i){
        for(int j = 0; j < x2.sizes()[0]; ++j){
            dist_result[i][j] = ((x1[i][0] - x2[j][0]).pow(p) + (x1[i][1] - x2[j][1]).pow(p)).pow(1.0/p);
        }
    }
    return dist_result;
}

/*************************************************
Function:       计算两张量之间的成对欧氏距离（chatgpt对上述代码的优化版）
*************************************************/
Tensor cdist_(const Tensor& x1, const Tensor& x2, const double p = 2.0){
    torch::Tensor x1_unsqueezed = x1.unsqueeze(1);
    torch::Tensor x2_unsqueezed = x2.unsqueeze(0);
    torch::Tensor dist_result = (x1_unsqueezed - x2_unsqueezed).norm(p, 2);
    return dist_result;
}


struct Get_Adjacency
{
    torch::Tensor adjacency;
    torch::Tensor hop_dis;
};

Get_Adjacency get_adjacency(torch::Tensor A, int num_node, int max_hop) {

    Get_Adjacency results;
    torch::Tensor hop_dis = torch::full({num_node, num_node}, std::numeric_limits<float>::infinity());
    std::vector<torch::Tensor> transfer_mat(max_hop + 1);

    for (int d = 0; d <= max_hop; ++d) {
        if (d == 0)
            transfer_mat[d] = torch::eye(num_node);
        else
            transfer_mat[d] = torch::matmul(transfer_mat[d - 1], A);
    }
    
    torch::Tensor arrive_mat = torch::stack(transfer_mat).gt(0);

    for (int d = max_hop; d >= 0; --d) {
        hop_dis.index_put_({arrive_mat[d]}, d);
    }

    torch::Tensor valid_hop = torch::arange(0, max_hop + 1);
    torch::Tensor adjacency = torch::zeros({num_node, num_node});

    for (int i = 0; i < valid_hop.numel(); ++i) {
        adjacency.index_put_({hop_dis == valid_hop[i]}, 1);
    }
    
    results.adjacency = adjacency;
    results.hop_dis = hop_dis;
    return results;
}


torch::Tensor normalize_adjacency(torch::Tensor A, torch::Tensor hop_dis, int max_hop) {
    torch::Tensor Dl = torch::sum(A, 0);
    int num_node = A.size(0);
    torch::Tensor Dn = torch::zeros({num_node, num_node});

    for (int i = 0; i < num_node; ++i) {
        if (Dl[i].item<float>() > 0) {
            Dn.index_put_({i, i}, 1 / Dl[i].item<float>());
        }
    }

    torch::Tensor AD = torch::matmul(A, Dn);
    torch::Tensor valid_hop = torch::arange(0, max_hop + 1);
    torch::Tensor result = torch::zeros({valid_hop.numel(), num_node, num_node});

    for (int i = 0; i < valid_hop.numel(); ++i) {
        result.index_put_({i, hop_dis == valid_hop[i]}, AD.index({hop_dis == valid_hop[i]}));
    }

    return result;
}

/*************************************************
Function:       后处理代码
*************************************************/
struct Preprocess_Data
{
    torch::Tensor data;
    torch::Tensor ori_data;
};

Preprocess_Data preprocess_data(const torch::Tensor pra_data, const torch::Tensor pra_rescale_xy) {
    Preprocess_Data pre_datas;
    // torch::Tensor feature_id = torch::tensor({3, 4, 9, 10});
    torch::Tensor feature_id = torch::tensor({2, 3, 4, 5});

    torch::Tensor ori_data = pra_data.index({torch::indexing::Slice(), feature_id}).detach();
    torch::Tensor data = ori_data.detach().clone();

    torch::Tensor new_mask = (data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2),torch::indexing::Slice(1, torch::indexing::None)}).ne(0)) * 
    (data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2), torch::indexing::Slice(torch::indexing::None, -1)}).ne(0));
   
    data.index_put_({torch::indexing::Slice(), torch::indexing::Slice(0, 2), torch::indexing::Slice(1, torch::indexing::None)}, 
    (data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2), torch::indexing::Slice(1, torch::indexing::None)}) - 
    data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2), torch::indexing::Slice(torch::indexing::None, -1)})).to(torch::kFloat32) * new_mask.to(torch::kFloat32));
    
    data.index_put_({torch::indexing::Slice(), torch::indexing::Slice(0, 2), 0}, torch::zeros({1, 2, 120}));
    
    data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2)}) /= pra_rescale_xy;

    pre_datas.data = data;
    pre_datas.ori_data = ori_data;
    return pre_datas;
}

/*************************************************
Function:       gps话题消息处理
Description:    获取自车经纬度，自车航向角转为弧度
*************************************************/
void gps_Callback(const common_msgs::sensorgps::ConstPtr &gps_msg){
    lon_car = gps_msg->lon; //维度
    lat_car = gps_msg->lat; //经度
    heading_car_ = (gps_msg->heading) * M_PI / 180.0; //自车航向角
    // 更新可视化器中的自车信息
    // if (g_visualizer) {
    //     g_visualizer->setCarPosition(lon_car, lat_car);
    //     g_visualizer->setHeadingCar(heading_car_);
    // }
    gps_msg_vector.push_back(*gps_msg);
    if(gps_msg_vector.size() > 20){gps_msg_vector.erase(gps_msg_vector.begin());}
}

/*************************************************
Function:       可视化自车规划轨迹
Description:    接收planningmotion消息、发布显示
*************************************************/
void planning_Callback(const common_msgs::planningmotion::ConstPtr &planning_msg){
    // 是否可视化自车规划轨迹
    if(view_planningmotion){
        std::vector<std::pair<float, float>> planning_points;
        pcl::PointXYZI point2;
        for(int i = 0; i < planning_msg->points.size(); ++i){
            point2.x = (planning_msg->points[i].x)/100;
            point2.y = (planning_msg->points[i].y)/100;
            point2.z = 0;
            point2.intensity = 0;        
            planning_view.points.push_back(point2);
            Points_group1.push_back({point2.x, point2.y});
            // 存储规划轨迹点
            float x = (planning_msg->points[i].x)/100;
            float y = (planning_msg->points[i].y)/100;
            
            planning_points.push_back({x, y});
        }
        // 更新可视化器中的规划轨迹
        // if (g_visualizer) {
        //     // std::cout << "Planning Callback" << std::endl;
        //     g_visualizer->setPlanningTrajectory(planning_points);
        // }
    }
}

/*************************************************
Function:       跟踪结果话题消息处理
Description:    接收消息目标判断、目标坐标转换、预测目标类型筛选
*************************************************/
void tra_Callback(const common_msgs::sensorobjects::ConstPtr &tem_msg){
    receive_data.clear();
    // 对sensorobject消息格式的话题 sensorobjects_Pre , 将融合跟踪的信息全部放进去，后续将预测结果也一起放进去，然后进行发布
    sensorobjects_Pre.obs = tem_msg->obs;
    sensorobjects_Pre.isvalid = tem_msg->isvalid;
    sensorobjects_Pre.timestamp = tem_msg->timestamp;
    sensorobjects_Pre.gpstime = tem_msg->gpstime;

    curFrameStamp = tem_msg->timestamp;
    long receive_system_time = ros::Time::now().toSec() * 1000;
    if(time_log_file.is_open()) {       
        time_log_file << "Receive System Time: " << receive_system_time 
                        << ", msg Time: " << tem_msg->timestamp
                        << ", Time gap: " << receive_system_time - tem_msg->timestamp
                        << ", curFrameStamp: " << curFrameStamp << std::endl;  
    }
    if((tem_msg->obs.size()==0) ){
        history_object_info.clear();
        cout<<"\tWARN: FusionTracking Data is empty !\n";
        return;
    }
    // std::cout << "-----tem_msg->obs--:" << tem_msg->obs.size() << std::endl;    
    /*** TODO:应该再加一个判断，如果时间戳不连续，也clear()----待验证... 
     *   DONE:20231124
     *   CONDITION:curFrameStamp!=0 && abs(tem_msg->timestamp - curFrameStamp)>199
    ***/
    if(curFrameStamp!=0 && abs(tem_msg->timestamp - curFrameStamp)>199){
        ROS_ERROR("Tracking message timestamps are not continuous, dropping two frames.");
        if(time_log_file.is_open()) {       
            time_log_file << "Tracking message timestamps are not continuous, dropping two frames."
                         << std::endl;  
        }
        history_object_info.clear();
        curFrameStamp = tem_msg->timestamp;
        return;
    }
    
    obs_id_index.clear();
    obs_ID.clear();
    // 与gps时间同步
    int gps_msg_vectorIndex = 0;
    if (gps_msg_vector.size()>0)
    {
        for (int i = 0; i < gps_msg_vector.size(); ++i) {
            auto gps_time = gps_msg_vector[i].timestamp;
            if(gps_time  > tem_msg->gpstime )
                break;
            gps_msg_vectorIndex = i;
        }

        lon_car_ = gps_msg_vector[gps_msg_vectorIndex].lon;
        lat_car_ = gps_msg_vector[gps_msg_vectorIndex].lat;
        heading_car = (gps_msg_vector[gps_msg_vectorIndex].heading) * M_PI / 180.0;
        // std::cout << "GPS_Time:: " << gps_msg_vector[gps_msg_vectorIndex].timestamp << " ; " << "Cur_Time:: " << tem_msg->timestamp << std::endl;
    }
    else{
        lon_car_ = lon_car;
        lat_car_ = lat_car;
        heading_car = heading_car_;
    }  

    LatLonToLocalXY(lon_O, lat_O, lon_car_, lat_car_, x_car, y_car);

    row1.push_back(0); row1.push_back(0); row1.push_back(x_car);
    row1.push_back(y_car); row1.push_back(0);
    receive_data.push_back(row1);
    row1.clear();
    obs_id_index.push_back(1);  
    obs_ID.push_back(-1);   
    int object_pre_num = 0;
    // int car_pixel_value = GPSToPixel(lon_car_, lat_car_);
    // 在处理检测目标之前，清除旧的目标位置
    // 使用全局指针访问方法
    // g_visualizer->clearDetectedObjects();


    // std::cout << "car_pixel_value: " << car_pixel_value << std::endl;
    // {"car", "bic", "bus", "tri", "ped", "cone"路锥, "tru", "unk"}
    /*** 使用绝对坐标 ***/
    for(int i = 0; i < tem_msg->obs.size(); ++i){
        // 首先判断是否满足基本筛选条件
        bool basic_condition = (tem_msg->obs[i].classification == 0 || 
                              tem_msg->obs[i].classification == 1 || 
                              tem_msg->obs[i].classification == 2 || 
                              tem_msg->obs[i].classification == 3 || 
                              tem_msg->obs[i].classification == 6); //&& 
                            //   abs(tem_msg->obs[i].x) <= 100 && 
                            //   (tem_msg->obs[i].y) >= -100 && 
                            //   (tem_msg->obs[i].y) <= 100;

        if(basic_condition) {
            ++object_pre_num;
            float x_obj, y_obj;
            transformToAbsoluteCoordinates(tem_msg->obs[i].x, tem_msg->obs[i].y, 
                                         x_car, y_car, heading_car, x_obj, y_obj);
            
            double obj_lon, obj_lat;
            XYToLatLon(lon_O, lat_O, x_obj, y_obj, obj_lon, obj_lat);
            
            int pixel_value = GPSToPixel(obj_lon, obj_lat);
            if(pixel_value != 0) {
                // 满足所有条件，进行预测
                // g_visualizer->addDetectedObject(tem_msg->obs[i].x, tem_msg->obs[i].y);
                obs_id_index.push_back(1);
                obs_ID.push_back(tem_msg->obs[i].id);   
                
                row1.push_back(0); 
                row1.push_back(tem_msg->obs[i].id); 
                row1.push_back(x_obj);
                row1.push_back(y_obj); 
                row1.push_back(tem_msg->obs[i].azimuth + heading_car);
                receive_data.push_back(row1);
                row1.clear();

                if(view_history == 1){
                    pcl::PointXYZI point2;
                    point2.x = x_obj;
                    point2.y = y_obj;
                    point2.z = 0;
                    point2.intensity = 0;                
                    tra_view.points.push_back(point2);
                    if(tra_view.points.size() >= object_pre_num * 30){
                        tra_view.points.erase(tra_view.points.begin());
                    }
                }
            } else {
                // 满足基本条件但像素值为0
                obs_id_index.push_back(0);
                obs_ID.push_back(tem_msg->obs[i].id);
            }
        } else {
            // 不满足基本条件
            obs_id_index.push_back(0);
            obs_ID.push_back(tem_msg->obs[i].id);
        }

        receive_data_tmp = receive_data;
    }
    // 处理完数据后设置标志位   
    new_data_received = true;
}
/*************************************************
Function:       经纬度转局部坐标(与Python版本对应)
Description:    将GPS经纬度转换为局部坐标系坐标
Input:          lon - GPS经度
                lat - GPS纬度
                lon0 - 参考点经度
                lat0 - 参考点纬度
Output:         x - 局部坐标x
                y - 局部坐标y
Return:         void
*************************************************/
// 修改全局变量中的参考点为与toimage.py相同的值
const double lonO = 116.274197828;  // 参考点经度
const double latO = 40.057277535;   // 参考点纬度
void lonlat_to_xyznew(double lon, double lat, double lon0, double lat0, 
                      double& x, double& y) {
    const double R_e = 6378137.0;       // 椭球体长半轴
    const double R_f = 6356752.314245;  // 椭球体短半轴
    const double e_1 = sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e;  // 第一偏心率
    
    double sin_lat1 = sin(lat0 * M_PI / 180.0);
    double cos_lat1 = cos(lat0 * M_PI / 180.0);
    double square_e = e_1 * e_1;
    double square_sin_lat1 = sin_lat1 * sin_lat1;
    
    double R_n = R_e / sqrt(1 - square_e * square_sin_lat1);
    double R_m = (R_n * (1.0 - square_e)) / (1.0 - square_e * square_sin_lat1);
    
    x = (lon - lon0) * M_PI / 180.0 * R_n * cos_lat1;
    y = (lat - lat0) * M_PI / 180.0 * R_m;
}

/*************************************************
Function:       GPS坐标获取图像像素值
Description:    将GPS经纬度转换为图像中的像素值
Input:          lon_gps - GPS经度
                lat_gps - GPS纬度
Return:         int - 像素值(0-255),返回-1表示无效
*************************************************/
// 定义地图边界参数（从toimage.py获取的值）
struct MapBoundary {
    // 左上角D点作为参考点(lon_O, lat_O)
    const double lon_min = 116.274197828;  // D点经度 (lmin)
    const double lon_max = 116.302578282;  // A点经度 (rmax)
    const double lat_min = 40.032930005;   // C点纬度 (bmin)
    const double lat_max = 40.057277535;   // A点纬度 (tmax)
} map_boundary;
// 添加地图尺寸相关变量
int map_width_pixels;   // 理论图像宽度（像素）
int map_height_pixels;  // 理论图像高度（像素）
double map_width_m;     // 地图实际宽度（米）
double map_height_m;    // 地图实际高度（米）
int GPSToPixel(double lon_gps, double lat_gps) {
    if(!use_HDmap) {
        return -1;
    }
    
    // 1. 计算输入点相对于左上角(D点)的局部坐标
    double tx2, ty2;
    lonlat_to_xyznew(lon_gps, lat_gps, 
                     map_boundary.lon_min,  // D点经度
                     map_boundary.lat_max,  // D点纬度
                     tx2, ty2);
    
    // 2. 转换为图像坐标系（y轴反向）
    double x2 = tx2;
    double y2 = -ty2;
    
    // 3. 转换为像素坐标（0.1米/像素）
    int pixel_x = static_cast<int>(x2 / pixel_resolution + 0.5);
    int pixel_y = static_cast<int>(y2 / pixel_resolution + 0.5);
    
    // 调试输出
    if (DEBUG) {
        std::cout << "GPS: " << lon_gps << ", " << lat_gps << std::endl;
        std::cout << "Local coordinates(m): " << tx2 << ", " << ty2 << std::endl;
        std::cout << "Pixel coordinates: " << pixel_x << ", " << pixel_y << std::endl;
    }
    
    // 4. 检查像素坐标是否在图像范围内
    if(pixel_x >= 0 && pixel_x < hdmap.cols && 
       pixel_y >= 0 && pixel_y < hdmap.rows) {
        // 获取像素值（对于单通道图像）
        int pixel_value = static_cast<int>(hdmap.at<uchar>(pixel_y, pixel_x));
        // std::cout << "Pixel value: " << pixel_value << std::endl;
        return pixel_value;
    }
    
    if (DEBUG) {
        std::cout << "Pixel coordinates out of range" << std::endl;
    }
    return -1;
}

/*************************************************
Function:       相对坐标转GPS经纬度
Description:    将目标相对坐标转换为GPS经纬度
Input:          rel_x - 相对x坐标(车体坐标系)
                rel_y - 相对y坐标(车体坐标系)
                car_lon - 自车GPS经度
                car_lat - 自车GPS纬度
                car_heading - 自车航向角(弧度)
Output:         obj_lon - 目标GPS经度
                obj_lat - 目标GPS纬度
Return:         void
*************************************************/
void RelativeToGPS(float rel_x, float rel_y, 
                   double car_lon, double car_lat, float car_heading,
                   double& obj_lon, double& obj_lat) {
    // 1. 相对坐标转绝对坐标
    float abs_x, abs_y;
    transformToAbsoluteCoordinates(rel_x, rel_y, x_car, y_car, car_heading, abs_x, abs_y);
    
    // 2. 计算目标点相对参考点(lon_O,lat_O)的局部坐标增量
    float dx = abs_x - x_car;
    float dy = abs_y - y_car;
    
    // 3. 计算目标经纬度
    // 使用反向转换公式
    double R_n = R_e / sqrt(1 - e_1 * e_1 * sin(lat_O * M_PI / 180.0) * sin(lat_O * M_PI / 180.0));
    double R_m = R_n * (1.0 - e_1 * e_1) / (1.0 - e_1 * e_1 * sin(lat_O * M_PI / 180.0) * sin(lat_O * M_PI / 180.0));
    
    obj_lon = car_lon + (dx * cos(car_heading) - dy * sin(car_heading)) * 180.0 / (M_PI * R_n * cos(lat_O * M_PI / 180.0));
    obj_lat = car_lat + (dx * sin(car_heading) + dy * cos(car_heading)) * 180.0 / (M_PI * R_m);
}

int main(int argc, char** argv){
    
    ros::init(argc, argv, "trajectory");
    ros::NodeHandle nh;
    // 在main函数开始处添加文件初始化
    std::string mkdir_cmd = "mkdir -p " + debug_output_dir;
    system(mkdir_cmd.c_str());  
    
    // 打开日志文件
    // 从参数服务器获取enable_logging参数
    nh.param("enable_logging", enable_logging, false); // 默认为false
    // 只有在enable_logging为true时才创建和打开日志文件
    if (enable_logging) {
        // 获取trajectory包的路径
        std::string package_path = ros::package::getPath("trajectory");
        std::string log_dir = package_path + "/logs";
            // 创建日志目录(如果不存在)
        std::string mkdir_cmd = "mkdir -p " + log_dir;
        int dir_err = system(mkdir_cmd.c_str());
        if (dir_err == -1) {
            ROS_ERROR("Failed to create log directory: %s", log_dir.c_str());
                return -1;  // 如果创建目录失败，可以选择退出程序
        }   
        // 打印包路径和日志目录
        ROS_INFO("Package path: %s", package_path.c_str());
        ROS_INFO("Log directory: %s", log_dir.c_str());
        
        // 使用当前时间创建唯一的日志文件名
        auto now = std::chrono::system_clock::now();
        auto now_c = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << log_dir << "/time_log_" << std::put_time(std::localtime(&now_c), "%Y%m%d_%H%M%S") << ".txt";
        
        // 打开日志文件
        time_log_file.open(ss.str(), std::ios::out | std::ios::app);
        if(time_log_file.is_open())  {
            ROS_ERROR("Failed to open time log file at: %s", ss.str().c_str());
        } else {
            ROS_INFO("Successfully opened time log file at: %s", ss.str().c_str());
        }
    } else {
        ROS_INFO("Logging is disabled");
    }
    


    nh.param("trajectory_model_path", trajectory_model_path, trajectory_model_path);
    nh.param("HDmap_path", HDmap_path, HDmap_path);
    nh.param("history_frames", history_frames, history_frames);
    nh.param("pra_start_ind", pra_start_ind, pra_start_ind);
    nh.param("pra_end_ind", pra_end_ind, pra_end_ind);
    nh.param("pra_observed_last", pra_observed_last, pra_observed_last);
    nh.param("view_rfu", view_rfu, view_rfu);
    nh.param("view_history", view_history, view_history);
    nh.param("view_planningmotion", view_planningmotion, view_planningmotion);
    nh.param("DEBUG", DEBUG, DEBUG);
    nh.param("angle_threshod", angle_threshod, angle_threshod);
    nh.param("save_file", save_file, save_file);
    nh.param("static_target", static_target, static_target);
    nh.param("use_angle", use_angle, use_angle);
    nh.param("max_num_object", max_num_object, max_num_object);
    nh.param("neighbor_distance", neighbor_distance, neighbor_distance);
    nh.param("total_feature_dimension", total_feature_dimension, total_feature_dimension);
    nh.param("num_node", num_node, num_node);
    nh.param("max_hop", max_hop, max_hop);

    // 初始化debug文件
    for (int debug_id : debug_target_ids) {
        std::string filename = debug_output_dir + "debug_trajectory_" + std::to_string(debug_id) + ".txt";
        debug_files[debug_id].open(filename, std::ios::out | std::ios::app);
        if (!debug_files[debug_id].is_open()) {
            ROS_ERROR("Failed to open debug file for ID %d at path: %s", 
                      debug_id, filename.c_str());
        } else {
            ROS_INFO("Successfully opened debug file for ID %d at path: %s", 
                        debug_id, filename.c_str());
        }
    }   
    

    if(use_HDmap) {
        map_width = hdmap.cols;
        map_height = hdmap.rows;
    }
    if (!HDmap_path.empty()) {
        hdmap = cv::imread(HDmap_path, cv::IMREAD_GRAYSCALE);
        if (!hdmap.empty()) {
        std::cout << "Load HDmap successful! Size: " << hdmap.size() << std::endl;
        use_HDmap = 1;
        // printUniquePixelValues(hdmap);
    } else {
        std::cout << "Failed to load HDmap from: " << HDmap_path << std::endl;
        use_HDmap = 0;
    }
    } else {
        std::cout << "No HDmap path specified" << std::endl;
        use_HDmap = 0;
    }   
    /***  torch.script读取模型  ***/
    torch::jit::script::Module module = torch::jit::load(trajectory_model_path);
    module.to(torch::kCUDA);
    module.eval();
    std::cout << "load trajectory model successful!" << std::endl;
    at::set_num_threads(1); // 设置cpu为单核
    torch::set_num_interop_threads(1);
    std::cout << "Use CPU Kernel nums : " << at::get_num_threads() << std::endl;

    /***  订阅sensorgps  ***/
    ros::Subscriber gps_sub = nh.subscribe("sensorgps", 20, gps_Callback);
    /***  订阅融合跟踪结果，回调函数处理，防止后续数据处理不及时，设置20缓存  ***/
    ros::Subscriber sub = nh.subscribe("objectTrack/track_results", 20, tra_Callback);
    /***  创建发布者，发布预测结果  ***/
    ros::Publisher results_pre_pub = nh.advertise<common_msgs::sensorobjects>("trajectory_pre_results", 1);
    /***  创建发布者，发布预测轨迹点的可视化  ***/
    ros::Publisher pre_rviz = nh.advertise<sensor_msgs::PointCloud>("trajectory_pre_rviz", 1);
    /***  创建发布者，发布预测轨迹线的可视化  ***/
    ros::Publisher cloud_lines_pub = nh.advertise<visualization_msgs::MarkerArray>("trajectory_pre_lines_rviz", 1);
    /***  创建发布者，发布程序运行耗时  ***/
    ros::Publisher pre_run_time = nh.advertise<common_msgs::elapsedtime>("trajectory_pre_time", 1);
    /***  创建发布者，发布历史轨迹的可视化  ***/
    ros::Publisher tra_rviz = nh.advertise<sensor_msgs::PointCloud2>("tra_history_rviz", 1);
    /***  订阅自车规划轨迹，用于显示  ***/
    ros::Subscriber planningmotion_sub = nh.subscribe("planningmotion", 20, planning_Callback);
    /***  创建发布者，发布自车轨迹的可视化  ***/
    ros::Publisher carself_planning_rviz = nh.advertise<sensor_msgs::PointCloud2>("carself_planning_rviz", 1);
    ros::param::set("/version/trajectory_pre", "2023-11-21-3");

    /***  聚类结果可视化  ***/
    // ros::Publisher trajectory_cluster_rviz = nh.advertise<visualization_msgs::MarkerArray>("trajectory_cluster_rviz", 1);
    // ros::Subscriber trajectory_cluster = nh.subscribe("trajectory_cluster", 20, trajectoryCallback);
    // 创建可视化器实例
    // TrajectoryVisualizer visualizer(nh, view_rfu);
    // g_visualizer = &visualizer;  // 保存到全局指针
    
    // 设置参考点
    // visualizer.setReferencePoint(lonO, latO);
    
    // 添加JSON相关参数
    bool use_json_debug;
    std::string json_path;
    nh.param("use_json_debug", use_json_debug, false);
    nh.param<std::string>("json_path", json_path, "/data/c_grip/output.json");
    
    // 加载JSON文件
    if (use_json_debug) {
        ROS_INFO("JSON debug mode enabled");
        ROS_INFO("Loading JSON file from: %s", json_path.c_str());
        // if (!visualizer.loadJsonFile(json_path)) {
        //     ROS_ERROR("Failed to load JSON file, continuing without JSON visualization");
        // }
    }
    ros::Rate loop_rate(100); // *ms调用一次回调函数，可以有效降低cpu占用


    while (ros::ok()){
        ros::spinOnce();
        if (!time_log_file.is_open()) { 
            time_log_file << "new_data_received: " << new_data_received << std::endl; 
        }
        if (new_data_received) {
            // 是否可视化障碍物目标历史轨迹
            if(view_history == 1){
                auto tra_view2 = tra_view;
                for(int i = 0; i<tra_view.points.size(); ++i){
                    float x_obj_history;
                    float y_obj_history;
                    auto x_obj_ = tra_view.points[i].x;
                    auto y_obj_ = tra_view.points[i].y;
                    transformToRelativeCoordinates(x_obj_, y_obj_, x_car, y_car, heading_car, x_obj_history, y_obj_history);
                    tra_view2.points[i].x = x_obj_history;
                    tra_view2.points[i].y = y_obj_history;
                }
                // 只有当目标ID为8326时才打印历史轨迹点

                // if (!tra_view2.points.empty() && 
                //     !obs_ID.empty() && 
                //     std::find(obs_ID.begin(), obs_ID.end(), 8326) != obs_ID.end()) {
                    
                //     std::cout << "\nHistory trajectory points for ID 8326:" << std::endl;
                //     std::cout << "[";
                //     for (size_t i = 0; i < tra_view2.points.size(); ++i) {
                //         if (i > 0) std::cout << " ";
                        
                //         // 将相对坐标转换为绝对坐标
                //         float x_abs, y_abs;
                //         float x_rel = tra_view2.points[i].x;
                //         float y_rel = tra_view2.points[i].y;
                        
                //         // 使用已有函数转换为绝对坐标
                //         transformToAbsoluteCoordinates(x_rel, y_rel, x_car, y_car, heading_car, x_abs, y_abs);
                        
                //         std::cout << "p" << (i+1) << "(" 
                //                 << std::fixed << std::setprecision(2) 
                //                 << x_abs << "," 
                //                 << y_abs << ")";
                //     }
                //     std::cout << "]" << std::endl;
                //     std::cout << "Total points: " << tra_view2.points.size() << std::endl;
                // }
                pcl::toROSMsg(tra_view2, cloud_history);
                cloud_history.header.stamp = ros::Time::now();
                cloud_history.header.frame_id = "car";
                tra_rviz.publish(cloud_history);
                tra_view2.points.clear();
            }
            // 是否可视化自车规划轨迹
            if(view_planningmotion == 1){
                pcl::toROSMsg(planning_view, carself_rviz); 
                carself_rviz.header.stamp = ros::Time::now();
                carself_rviz.header.frame_id = "car";
                carself_planning_rviz.publish(carself_rviz);
                planning_view.points.clear();
            }
            // 是否可视化JSON轨迹
            // if (use_json_debug) {
            //     visualizer.visualizeJsonTrajectories();
                            
            //     // 发布所有可视化结果
            //     visualizer.publish();
            //     visualizer.clear();
            // }
            // std::cout << "-----receive_data_tmp---:" << receive_data_tmp.size() << std::endl;
            long stamp = ros::Time::now().toSec() * 1000;
            if(receive_data_tmp.size() >0){
                /***
                * Describe:二维数组data —> cuda张量
                ***/
                // long stamp = ros::Time::now().toSec() * 1000;
                torch::TensorOptions options = torch::TensorOptions().dtype(torch::kFloat32);
                torch::Tensor input_tensor = torch::zeros({receive_data_tmp.size(), receive_data_tmp[0].size()}, options); //.to(torch::kCUDA);
                for (int i = 0; i < receive_data_tmp.size(); ++i) {
                    input_tensor[i] = torch::from_blob(receive_data_tmp[i].data(), {receive_data_tmp[0].size()}, options);
                }

                torch::Tensor object_feature = input_tensor;
                object_feature.index({"...", 0}) = my_count;

                if (use_angle == 1){
                    // 以下为航向角变换（训练模型没有用到航向角信息则不需要进行处理）
                    object_feature.index({"...", 4}) = 2.0 * M_PI - (object_feature.index({"...", 4}) + heading_car);
                    object_feature.index({"...", 4}) *= (M_PI / 180.0);
                    object_feature.index({"...", 4}) = (1 * object_feature.index({"...", 4}) + 90.0);
                    // 将角度转换为以正东方向为0度，逆时针为正，顺时针为负的航向角
                    for (int i = 0; i < object_feature.sizes()[0]; i++) {
                        if (object_feature[i][4].item<float>() < 0) {
                            object_feature[i][4] += 360.0;
                            }
                        // 将航向角限制在-180到180度之间
                        if (object_feature[i][4].item<float>() > 180.0) {
                            object_feature[i][4] -= 360.0;
                            }
                    }
                    object_feature.index({"...", 4}) *= (M_PI / 180.0);
                }

                else{

                    object_feature.index({"...", 4}) *= 0;

                }           

                // 获取id
                map<int, torch::Tensor> cur_frame;
                int id_temp;
                for (int i = 0; i < receive_data_tmp.size(); ++i) {
                    id_temp = (object_feature[i][1]).item<int>();
                    cur_frame.insert(make_pair(id_temp, std::move(object_feature[i])));
                }

                receive_data_tmp.clear();
                history_object_info.push_back(cur_frame);
                my_count += 1;
                if (history_object_info.size() > history_frames){
                    history_object_info.erase(history_object_info.begin()); // history_object_info存放超过 history_frames 帧数据时，把最旧的一帧删掉
                }
                else continue;
                

                /***  以间隔500ms历史轨迹信息输入模型  
                *    TODO:每个id目标位置信息去前后共5帧平均值 20231113
                *    DONE:先判断所取那一帧id在前后各两帧是否存在，是->坐标取平均，否->不作处理 20231114
                *    ***/
                for(int i = 0; i < history_object_info.size()-1; i+=5){
                    // 最后一帧不做平均
                    // if((i+4) != history_object_info.size()-1){
                    //     for(const auto& pair :history_object_info[i+4]){
                    //         int key = pair.first;
                    //         if(history_object_info[i+2].find(key)!=history_object_info[i+2].end()
                    //         && history_object_info[i+3].find(key)!=history_object_info[i+3].end()
                    //         && history_object_info[i+5].find(key)!=history_object_info[i+5].end()
                    //         && history_object_info[i+6].find(key)!=history_object_info[i+6].end()){
                    //             history_object_info[i+4][key][2] = (history_object_info[i+2][key][2]+history_object_info[i+3][key][2]+history_object_info[i+4][key][2]+history_object_info[i+5][key][2]+history_object_info[i+6][key][2])/5;
                    //             history_object_info[i+4][key][3] = (history_object_info[i+2][key][3]+history_object_info[i+3][key][3]+history_object_info[i+4][key][3]+history_object_info[i+5][key][3]+history_object_info[i+6][key][3])/5;
                    //         }
                    //     }
                    // }
                    // 取倒数第三帧作为最后一帧
                    for(const auto& pair :history_object_info[i+2]){
                        int key = pair.first;
                        if(history_object_info[i].find(key)!=history_object_info[i].end()
                        && history_object_info[i+1].find(key)!=history_object_info[i+1].end()
                        && history_object_info[i+3].find(key)!=history_object_info[i+3].end()
                        && history_object_info[i+4].find(key)!=history_object_info[i+4].end()){
                            history_object_info[i+2][key][2] = (history_object_info[i][key][2]+history_object_info[i+1][key][2]+history_object_info[i+2][key][2]+history_object_info[i+3][key][2]+history_object_info[i+4][key][2])/5;
                            history_object_info[i+2][key][3] = (history_object_info[i][key][3]+history_object_info[i+1][key][3]+history_object_info[i+2][key][3]+history_object_info[i+3][key][3]+history_object_info[i+4][key][3])/5;
                        }
                    }
                    // history_object_info_filter.push_back(history_object_info[i+4]);
                    history_object_info_filter.emplace_back(history_object_info[i+2]);
                }
                history_object_info_new = history_object_info_filter;

                history_object_info_filter.clear();
                history_object_info_size = history_object_info_new.size();
                /***
                * Function:获取最后一帧的键即id，并存入向量
                ****/
                // 1. 首先筛选连续6帧存在且当前帧存在的目标
                std::set<int> valid_object_id_list;
                // 用于存储ID和运动学得分的映射
                std::map<int, float> motion_scores;
                for(const auto& pair :history_object_info_new[history_object_info_size-1]){
                    int key = pair.first;
                    // 自车直接加入
                    if(key == 0){
                        valid_object_id_list.insert(key);
                        continue;
                    }

                    // 检查是否连续6帧都存在
                    bool continuous_detection = true;
                    for(int i = 1; i <= 6; ++i){
                        if(history_object_info_new[history_object_info_size-i].find(key) 
                        == history_object_info_new[history_object_info_size-i].end()){
                            continuous_detection = false;
                            break;
                        }
                    }
                    
                    if(continuous_detection){
                        // 检查是否为动态目标
                        bool is_dynamic = false;
                        float motion_score = 0.0f;
                        if(!static_target){
                            Group_Point p_0(history_object_info_new[history_object_info_size-6][key][2].item<float>(),
                                        history_object_info_new[history_object_info_size-6][key][3].item<float>());
                            Group_Point p_1 (history_object_info_new[history_object_info_size-5][key][2].item<float>(),history_object_info_new[history_object_info_size-5][key][3].item<float>());
                            Group_Point p_2 (history_object_info_new[history_object_info_size-4][key][2].item<float>(),history_object_info_new[history_object_info_size-4][key][3].item<float>());
                            Group_Point p_3 (history_object_info_new[history_object_info_size-3][key][2].item<float>(),history_object_info_new[history_object_info_size-3][key][3].item<float>());
                            Group_Point p_4 (history_object_info_new[history_object_info_size-2][key][2].item<float>(),history_object_info_new[history_object_info_size-2][key][3].item<float>());
                            Group_Point p_5 (history_object_info_new[history_object_info_size-1][key][2].item<float>(),history_object_info_new[history_object_info_size-1][key][3].item<float>());
                                
                            float d1 = calculateDistance(p_0,p_1);
                            float d2 = calculateDistance(p_1,p_2);
                            float d3 = calculateDistance(p_2,p_3);
                            float d4 = calculateDistance(p_3,p_4);
                            bool distance_condition = (d1>=0.5)&&(d2>=0.5)&&(d3>=0.5)&&(d4>=0.5);                            
                            float sita_1 = calculatesita(p_0, p_1, p_2);
                            float sita_2 = calculatesita(p_1, p_2, p_3);
                            float sita_3 = calculatesita(p_2, p_3, p_4);
                            float sita_4 = calculatesita(p_3, p_4, p_5);
                            bool sita_condition = (sita_1>140.0)&&(sita_2>140.0)&&(sita_3>140.0)&&(sita_4>140.0);
                            // std::cout << "<* " << sita_1 << " ; " << sita_2 << " ; " << sita_3 << " ; " << sita_4 << " ;*>" << std::endl;
                            // 满足条件 -> 为动态目标; << 否则,为静止目标
                            is_dynamic = distance_condition && sita_condition;
                            motion_score = (d1 + d2 + d3 + d4) + (sita_1 + sita_2 + sita_3 + sita_4) * 0.01;
                        }
                        else
                        {
                            is_dynamic = true;
                            motion_score = 1.0f;
                        }

                        if(is_dynamic){
                            valid_object_id_list.insert(key);
                            motion_scores[key] = motion_score;  // 存储得分
                        }
                    }
                }
                // 在计算完所有目标后，如果数量超过120，使用已计算的得分进行筛选
                if (valid_object_id_list.size() > 120) {
                    // 将set中的元素和对应得分转换为vector以便排序
                    std::vector<std::pair<int, float>> id_scores;
                    for (int id : valid_object_id_list) {
                        if (id == 0) {
                            id_scores.push_back({id, std::numeric_limits<float>::max()}); // 自车最高分
                        } else {
                            id_scores.push_back({id, motion_scores[id]});
                        }
                    }
                    
                    // 按得分排序
                    std::sort(id_scores.begin(), id_scores.end(),
                        [](const auto& a, const auto& b) { return a.second > b.second; });
                    
                    // 创建新的valid_object_id_list，只保留前120个目标
                    std::set<int> new_valid_list;
                    for (size_t i = 0; i < 120 && i < id_scores.size(); ++i) {
                        new_valid_list.insert(id_scores[i].first);
                    }
                    
                    // 记录日志
                    if (time_log_file.is_open()) {
                        time_log_file << "Warning: Reduced valid objects from " 
                                    << valid_object_id_list.size() << " to 120 based on motion scores" << std::endl;
                    }
                    ROS_WARN("Reduced valid objects from %zu to 120 based on motion scores", 
                            valid_object_id_list.size());
                    
                    // 更新valid_object_id_list
                    valid_object_id_list = new_valid_list;
                }
                // 3. 生成特征
                int num_valid_object = valid_object_id_list.size();
                auto valid_object_value = torch::zeros({num_valid_object, 5}, torch::kFloat32);

                // 填充特征值
                int i_ = 0;
                for (const auto& pair : history_object_info_new[history_object_info_size - 1]) {
                    if (valid_object_id_list.find(pair.first) != valid_object_id_list.end()) {
                        valid_object_value[i_] = pair.second;
                        i_ += 1;
                    }
                }

                // 计算均值和邻接矩阵
                torch::Tensor xy = valid_object_value.slice(1, 2, 4);
                torch::Tensor mean_xy = zero_5;
                torch::Tensor m_xy = torch::mean(xy,0);
                mean_xy.index({"...", 2}) = m_xy[0];
                mean_xy.index({"...", 3}) = m_xy[1];

                // 生成邻接矩阵
                auto dist_xy = cdist_(xy, xy);
                neighbor_matrix = empty_tensor;
                (neighbor_matrix.slice(1,0,num_valid_object)).slice(0,0,num_valid_object) = (dist_xy < neighbor_distance);

                // 4. 生成特征列表
                torch::Tensor object_feature_list = torch::zeros({history_object_info_size - pra_start_ind, num_valid_object, total_feature_dimension});

                for (int frame_ind = 0; frame_ind < history_object_info_size; ++frame_ind) {
                    map<int, torch::Tensor> now_frame_feature_dict;
                    torch::Tensor now_frame_feature = torch::zeros({num_valid_object, total_feature_dimension});

                    for (const auto& pair : history_object_info_new[frame_ind]) {
                        if(valid_object_id_list.find(pair.first) != valid_object_id_list.end()) {
                            torch::Tensor feature_tensor = torch::cat({torch::sub(pair.second.reshape({1, 5}), mean_xy)}, -1);
                            now_frame_feature_dict[pair.first] = torch::cat({feature_tensor, one}, -1);  // 所有valid目标都是visible的
                        }
                    }

                    int ss = 0;
                    for (int object_id : valid_object_id_list) {
                        auto it = now_frame_feature_dict.find(object_id);
                        if (it != now_frame_feature_dict.end()) {
                            now_frame_feature[ss] = it->second.squeeze();
                        } else {
                            now_frame_feature[ss] = zero_6.squeeze();
                        }
                        ++ss;
                    }

                    object_feature_list[frame_ind] = now_frame_feature;
                }

                // 转换维度并填充到最终特征张量
                object_feature_list = object_feature_list.permute({1, 0, 2});
                torch::Tensor object_frame_feature = torch::zeros({max_num_object, history_object_info_size - pra_start_ind, total_feature_dimension});
                object_frame_feature.slice(0, 0, num_valid_object) = object_feature_list;
                // 打印有效目标数量
                std::cout << "\n=== Feature Dimensions Info ===\n";
                std::cout << "Valid objects count: " << valid_object_id_list.size() << std::endl;

                // 打印特征值维度
                std::cout << "valid_object_value size: [" 
                        << valid_object_value.size(0) << ", " 
                        << valid_object_value.size(1) << "]" << std::endl;

                // 打印邻接矩阵维度
                std::cout << "neighbor_matrix size: [" 
                        << neighbor_matrix.size(0) << ", " 
                        << neighbor_matrix.size(1) << "]" << std::endl;

                // 打印特征列表维度
                std::cout << "object_feature_list size: [" 
                        << object_feature_list.size(0) << ", "  // num_objects
                        << object_feature_list.size(1) << ", "  // num_frames
                        << object_feature_list.size(2) << "]"   // feature_dimension
                        << std::endl;

                // 打印最终特征维度
                std::cout << "object_frame_feature size: [" 
                        << object_frame_feature.size(0) << ", "  // max_num_object
                        << object_frame_feature.size(1) << ", "  // num_frames
                        << object_frame_feature.size(2) << "]"   // feature_dimension
                        << std::endl;

                std::cout << "=== End of Dimensions Info ===\n" << std::endl;
                /*************************************************
                Describe:       至此得到object_frame_feature; neighbor_matrix; m_xy      process_data处理完毕
                *************************************************/
                auto object_neighbor_matrix = neighbor_matrix;
                auto mean_xy_ = m_xy;                            // 区别于mean_xy, 只为形式上统一
                int num_object = 0;
                torch::Tensor all_predict;            
                if (!torch::equal(object_frame_feature, torch::zeros({max_num_object, history_object_info_size - pra_start_ind, total_feature_dimension}))){

                    auto object_feature_ = object_frame_feature.permute({2, 1, 0}).reshape({1, total_feature_dimension, -1, 120});
            
                    object_neighbor_matrix = object_neighbor_matrix.reshape({1, 120, 120});
                    mean_xy_ = mean_xy_.reshape({1, 2});
                    
                    // auto results = get_adjacency(neighbor_matrix, num_node, max_hop);
                    // auto adjacency = results.adjacency;
                    // auto hop_dis = results.hop_dis;
                    
                    // object_neighbor_matrix = normalize_adjacency(adjacency, hop_dis, max_hop).reshape({1, 3, 120, 120});
                    object_neighbor_matrix = zero_mart.reshape({1, 3, 120, 120});
                    
                    auto pre_datas = preprocess_data(object_feature_, rescale_xy);
                    
                    auto input_data = pre_datas.data.index({torch::indexing::Slice(), torch::indexing::Slice(), torch::indexing::Slice(0, history_object_info_size), torch::indexing::Slice()}).to(torch::kCUDA); 
                    auto ori_output_last_loc = pre_datas.ori_data.index({torch::indexing::Slice(), torch::indexing::Slice(0, 2), -1, torch::indexing::Slice()}).reshape({1, -1, 1, 120});//.to(torch::kCUDA);
                    auto A = object_neighbor_matrix.to(torch::kFloat32).to(torch::kCUDA);
                    // std::cout << "A:::" << A << std::endl;               
                    auto predicted = module.forward({input_data, A, b}).toTensor();
                    
                    
                    for (int ind = 1; ind < predicted.size(-2); ++ind) {
                        predicted.index_put_({torch::indexing::Slice(), torch::indexing::Slice(), ind},
                                    predicted.index({torch::indexing::Slice(), torch::indexing::Slice(), torch::indexing::Slice(ind-1, ind+1)}).sum(-2));
                    }

                    // auto predicted_slice = predicted.slice(2, 0, predicted.size(-2)-1);
                    // predicted_slice += predicted.slice(2, 1, predicted.size(-2));
                    // predicted_slice = predicted_slice.cumsum(2);
                    // predicted.slice(2, 1, predicted.size(-2)) = predicted_slice;

                    predicted = predicted.detach().cpu() + ori_output_last_loc;
                    auto now_pred = predicted;
                    auto now_mean_xy = mean_xy_.detach();
                    auto now_ori_data = object_feature_.detach();
                    auto now_mask = now_ori_data.index({torch::indexing::Slice(), -1, -1, torch::indexing::Slice()});
                    
                    now_pred = now_pred.permute({0, 2, 3, 1});
                    now_ori_data = now_ori_data.permute({0, 2, 3, 1});
                    
                    bool first_predict = true;
                    for (int batch_idx = 0; batch_idx < now_pred.size(0); ++batch_idx) {
                        
                        auto n_pred = now_pred[batch_idx];
                        auto n_mean_xy = now_mean_xy[batch_idx];
                        auto n_data = now_ori_data[batch_idx];
                        auto n_mask = now_mask[batch_idx];

                        int num_object = n_mask.sum().item<int>();

                        auto n_pre = n_pred.slice(/*dim=*/1, /*start=*/0, /*end=*/num_object);                
                        n_pre = n_pre + n_mean_xy;
                        if (first_predict) {
                            all_predict = n_pre;
                            first_predict = false;
                        } else {
                            all_predict = torch::cat({all_predict, n_pre}, /*dim=*/0);
                        }

                    }

                }
                // std::this_thread::sleep_for(std::chrono::milliseconds(30));
                float time1 = ros::Time::now().toSec() * 1000 - stamp;
                // std::cout << "ALL TIME: " << " " << time1 << "ms !" << std::endl;
                std::cout << "********************:" << curFrameStamp << std::endl;
                // std::cout << "--------------------:" << '\n' << all_predict << std::endl;

                /*** 预测轨迹点可视化结果的消息定义 ***/
                common_msgs::elapsedtime run_time;
                sensor_msgs::PointCloud cloud;
                run_time.time = time1;
                pre_run_time.publish(run_time);
            
                cloud.header.stamp = ros::Time::now();
                cloud.header.frame_id = "car";
        
                cloud.points.resize(all_predict.size(0) * all_predict.size(1));
                
                // std::cout << "all_predict.size(0)!!!" << all_predict.size(0) << std::endl; // all_predict.size(0)为预测帧数
                std::cout << "all_predict.size(1):::" << all_predict.size(1) << std::endl; // all_predict.size(1)为预测目标数
                if(time_log_file.is_open()) {   
                    time_log_file << "预测目标数量:::" << all_predict.size(1) << std::endl;
                }
                int t = 0;
                int c = 1;  //obs_id_index第一个索引为自车目标，故从1开始
                int i = 1;  //all_predict.size(1)大小为场景目标数+自车，且自车结果为第一组数据，故从1开始
                // 发布轨迹线可视化结果消息定义
                visualization_msgs::MarkerArray MarkerArray;
                // visualization_msgs::Marker text;
                std::cout << "预测目标数量:::" << all_predict.size(1) << std::endl;
                std::cout << "obs_id_index:::" << obs_id_index << std::endl;
                // std::cout << "obs_id_index:::" << obs_id_index.size() << std::endl;
                std::cout << "obs_ID_index:::" << obs_ID << std::endl;
                // 创建映射表记录obs_id_index中值为2的位置对应的i值
                std::map<int, int> index_map;
                int predict_count = 1;
                for(int idx = 1; idx < obs_id_index.size(); ++idx) {
                    if(obs_id_index[idx] == 2) {
                        index_map[idx] = predict_count++;
                    }
                }   
                // 在这里添加保存 all_predict 的代码
                std::ofstream debug_file;
                debug_file.open("/data/c_grip/debug_logs/all_predict.txt", std::ios::app);
                
                debug_file << "\n=== Timestamp: " << sensorobjects_Pre.timestamp << " ===\n";
                debug_file << "Total objects: " << all_predict.size(1) << "\n";
                
                // 保存第一个时间步的所有目标坐标
                debug_file << "First step predictions:\n";
                for(int obj = 0; obj < all_predict.size(1); ++obj) {
                    float abs_x = all_predict[0][obj][0].item<float>();
                    float abs_y = all_predict[0][obj][1].item<float>();
                    
                    // 计算相对坐标
                    float rel_x, rel_y;
                    transformToRelativeCoordinates(abs_x, abs_y, x_car, y_car, heading_car, rel_x, rel_y);
                    
                    debug_file << "Object " << obj << ": "
                            << "Absolute[" << abs_x << ", " << abs_y << "], "
                            << "Relative[" << rel_x << ", " << rel_y << "]\n";
                }
                
                debug_file.close();
                // 遍历所有有效目标(跳过索引0因为是自车)
                for(auto it = std::next(valid_object_id_list.begin()); it != valid_object_id_list.end(); ++it) {
                    int target_id = *it;
                    int i = std::distance(valid_object_id_list.begin(), it);  // 获取在预测结果中的索引
                    
                    // 定义轨迹线可视化参数
                    visualization_msgs::Marker line_list;
                    line_list.header.frame_id = "car";
                    line_list.header.stamp = ros::Time::now();
                    line_list.ns = "points_and_lines";
                    line_list.action = visualization_msgs::Marker::ADD;
                    line_list.pose.orientation.w = 1.0;
                    line_list.id = i;
                    line_list.type = visualization_msgs::Marker::LINE_LIST;
                    line_list.scale.x = 0.2;
                    line_list.color.a = 1.0;
                    line_list.color.r = 1.0;
                    line_list.color.g = 1.0;
                    line_list.color.b = 0.0;
                    line_list.lifetime = ros::Duration(0.1);

                    // 找到对应的观测目标
                    auto obs_it = std::find_if(sensorobjects_Pre.obs.begin(), sensorobjects_Pre.obs.end(),
                        [target_id](const auto& obs) { return obs.id == target_id; });
                    
                    if(obs_it == sensorobjects_Pre.obs.end()) {
                        continue;  // 如果找不到对应的观测目标，跳过
                    }
                    
                    auto& sensor_obs = *obs_it;
                    
                    // 处理预测轨迹点
                    for (int j = 0; j < all_predict.size(0); ++j) {
                        float object_pre_x, object_pre_y;
                        transformToRelativeCoordinates(
                            all_predict[j][i][0].item<float>(), 
                            all_predict[j][i][1].item<float>(), 
                            x_car, y_car, heading_car, 
                            object_pre_x, object_pre_y
                        );
                        
                        // 只处理前方目标(-10m以上)
                        // if(sensor_obs.y >= -10) {
                            // 根据view_rfu设置可视化坐标
                            if(view_rfu != 1) {
                                // 左前上坐标系
                                cloud.points[t].x = object_pre_y - 2.0;
                                cloud.points[t].y = -object_pre_x;
                                cloud.points[t].z = 0;
                                Points_group2.push_back({cloud.points[t].x, cloud.points[t].y});
                            } else {
                                // 右前上坐标系
                                cloud.points[t].x = object_pre_x;
                                cloud.points[t].y = object_pre_y;
                                cloud.points[t].z = 0;
                                Points_group2.push_back({cloud.points[t].x, cloud.points[t].y});
                            }
                            
                            // 添加轨迹线
                            if((t > 0) && (t % 6 != 0)) {
                                geometry_msgs::Point p0, p1;
                                p0.x = cloud.points[t-1].x; p0.y = cloud.points[t-1].y; p0.z = cloud.points[t-1].z;
                                p1.x = cloud.points[t].x; p1.y = cloud.points[t].y; p1.z = cloud.points[t].z;
                                line_list.points.push_back(p0);
                                line_list.points.push_back(p1);
                            }

                            // 填充预测消息
                            common_msgs::objectprediction pred_msg;
                            pred_msg.x = object_pre_x;
                            pred_msg.y = object_pre_y;
                            pred_msg.z = sensor_obs.z;

                            // 计算速度和方向
                            if (j == 0) {
                                // 第一帧预测
                                pred_msg.timestep = 0.3 * (j + 1);
                                pred_msg.absvx = (object_pre_x - sensor_obs.x) / 0.3;
                                pred_msg.absvy = (object_pre_y - sensor_obs.y) / 0.3;
                            } else {
                                // 后续帧预测
                                pred_msg.timestep = 0.3 + 0.5 * j;
                                float prev_x = sensor_obs.objectPrediction.back().x;
                                float prev_y = sensor_obs.objectPrediction.back().y;
                                pred_msg.absvx = (object_pre_x - prev_x) / 0.5;
                                pred_msg.absvy = (object_pre_y - prev_y) / 0.5;
                            }

                            // 计算航向角
                            pred_msg.azimuth = (object_pre_x > 0) ?
                                acos(pred_msg.absvy / sqrt(pred_msg.absvx * pred_msg.absvx + pred_msg.absvy * pred_msg.absvy)) :
                                2 * M_PI - acos(pred_msg.absvy / sqrt(pred_msg.absvx * pred_msg.absvx + pred_msg.absvy * pred_msg.absvy));

                            sensor_obs.objectPrediction.push_back(pred_msg);
                            t++;
                        // }
                    }

                    MarkerArray.markers.push_back(line_list);
                        /*** 
                        * Function:调试打印预测时间、距离等信息
                        * ***/
                        if(DEBUG && Points_group2.size()!=0){
                            // 计算两组点的最小距离值，TODO：该计算方法比较暴力且有误差，后续待优化
                            float minDistance = findMinDistance(Points_group1, Points_group2);

                            Points_group3.push_back({sensorobjects_Pre.obs[c-1].x, sensorobjects_Pre.obs[c-1].y});
                            float minDistance_obj = findMinDistance(Points_group1, Points_group3);
                            std::cout << "(" << " " << sensorobjects_Pre.obs[c-1].x << " " << "," << " " << sensorobjects_Pre.obs[c-1].y << " " << ")" << std::endl;
                            
                            // 预测点小于设定阈值打印当前时间戳
                            if(minDistance < 0.9 + (sensorobjects_Pre.obs[c-1].width/2) + 0.5){
                                std::cout << red << "time1::" << " " << reset << sensorobjects_Pre.timestamp <<  std::endl;
                                // 打印目标相对坐标位置
                                std::cout << "(" << " " << sensorobjects_Pre.obs[c-1].x << " " << "," << " " << sensorobjects_Pre.obs[c-1].y << " " << ")"  << " " << "切入预警！！"  << std::endl;
                            }
                            // 目标中心点小于设定阈值打印当前时间戳
                            if(minDistance_obj < 1.3 + (sensorobjects_Pre.obs[c-1].width/2)){
                                std::cout << red << "time2::" << " " << reset << sensorobjects_Pre.timestamp <<  std::endl;
                            }

                            std::cout << "minDistance_obj:::" << red << minDistance_obj << reset << std::endl;
                            std::cout << "The" << " " << sensorobjects_Pre.obs[c-1].id << "'s" << " " << "minimum distance is: " << yellow << minDistance << reset << std::endl;
                            Points_group2.clear(); // 对预测的该目标id轨迹点清空，换下一个
                            Points_group3.clear();
                        }
                }

                pre_rviz.publish(cloud);
                cloud_lines_pub.publish(MarkerArray);
                MarkerArray.markers.clear();
                // planning_view.points.clear();
                Points_group1.clear();
                obs_id_index.clear();

            }
            float time2 = ros::Time::now().toSec() * 1000 - stamp;
            std::cout << "ALL TIME: " << " " << time2 << "ms !" << std::endl;
            // 发布预测结果，当没有预测信息时，发送融合跟踪内容
            if(sensorobjects_Pre.isvalid){  
                long send_system_time = ros::Time::now().toSec() * 1000;
                if(time_log_file.is_open()) {
                    // 记录处理时间
                    time_log_file << "ALL TIME:  " << time2 << "ms !" << std::endl;
                    // 记录时间戳
                    time_log_file << "curFrameStamp :" << curFrameStamp << std::endl;
                    
                    time_log_file << "Send System Time: " << send_system_time << std::endl;   

                    time_log_file << "------------------------------- " << std::endl;  
                }
                std::cout << "Send System Time :" << send_system_time << std::endl;
                std::cout << "----------------------:" << curFrameStamp << std::endl;
                results_pre_pub.publish(sensorobjects_Pre);
                sensorobjects_Pre.isvalid = 0;
                new_data_received = false;  
                }
        }
        loop_rate.sleep();
        
    }
    // 在main函数结束前关闭所有文件
    if(time_log_file.is_open()) {
        time_log_file.close();
        ROS_INFO("Time log file closed successfully");
    }
    // 在main函数结束前关闭文件
    for (auto& file_pair : debug_files) {
        file_pair.second.close();
    }
    // 清除地图缓存
    if(!hdmap.empty()) {
        hdmap.release();
    }
    return 0;
}