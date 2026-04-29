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
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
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
#include <ros/package.h>  // 添加ros package头文件
bool use_HDmap = 0;
cv::Mat hdmap;  // HD地图图像
const double pixel_resolution = 0.1;  // 0.1米/像素的分辨率
using namespace std;
using namespace torch;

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
std::string HDmap_path;
int map_width;  // 地图宽度
int map_height; // 地图高度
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
bool enable_logging;
std::ofstream time_log_file;
// const double lon_O = 120.624638131;   // 地图文件平均参考点的经纬度
// const double lat_O = 31.4282716401;

// const double lon_O = 120.622150281;     // 左上
// const double lat_O = 31.4316607489;

// const double lon_O = 120.615729956;     // 左下
// const double lat_O = 31.419845497;

// const double lon_O = 116.337248201;   // 北京仿真参考点经纬度
// const double lat_O = 39.9305154979;

const double lon_O = 116.291793415;   // 北京
const double lat_O = 40.0515951321;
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
int GPSToPixel(double lon_gps, double lat_gps);
// 在其他函数声明之前添加
void lonlat_to_xyznew(double lon, double lat, double lon0, double lat0, 
                      double& x, double& y);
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
        pcl::PointXYZI point2;
        for(int i = 0; i < planning_msg->points.size(); ++i){
            point2.x = (planning_msg->points[i].x)/100;
            point2.y = (planning_msg->points[i].y)/100;
            point2.z = 0;
            point2.intensity = 0;        
            planning_view.points.push_back(point2);
            Points_group1.push_back({point2.x, point2.y});
        }
    }
}

/*************************************************
Function:       跟踪结果话题消息处理
Description:    接收消息目标判断、目标坐标转换、预测目标类型筛选
*************************************************/
void tra_Callback(const common_msgs::sensorobjects::ConstPtr &tem_msg){
        
    // 对sensorobject消息格式的话题 sensorobjects_Pre , 将融合跟踪的信息全部放进去，后续将预测结果也一起放进去，然后进行发布
    sensorobjects_Pre.obs = tem_msg->obs;
    sensorobjects_Pre.isvalid = tem_msg->isvalid;
    sensorobjects_Pre.timestamp = tem_msg->timestamp;
    sensorobjects_Pre.gpstime = tem_msg->gpstime;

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
    curFrameStamp = tem_msg->timestamp;
    if((tem_msg->obs.size()==0) ){
        history_object_info.clear();
        cout<<"\tWARN: FusionTracking Data is empty !\n";
        return;
    }
    long receive_system_time = ros::Time::now().toSec() * 1000;
    if(time_log_file.is_open()) {       
                time_log_file << "Receive System Time: " << receive_system_time 
                        << ", msg Time: " << tem_msg->timestamp
                        << ", Time gap: " << receive_system_time - tem_msg->timestamp
                        << ", curFrameStamp: " << curFrameStamp << std::endl;    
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
    // {"car", "bic", "bus", "tri", "ped", "cone"路锥, "tru", "unk"}
    for(int i = 0; i < tem_msg->obs.size(); ++i){   
        /*** 这里对融合跟踪后的结果进行了筛选，对汽车、卡车、大巴、三轮车类别进行了筛选；同时可以对范围进行限制；如果满足删选条件，obs_id_index放1，代表是有预测结果信息 ***/
        if((tem_msg->obs[i].classification == 0 || tem_msg->obs[i].classification == 1 || tem_msg->obs[i].classification == 2 || tem_msg->obs[i].classification == 3 || 
            tem_msg->obs[i].classification == 6) && abs(tem_msg->obs[i].x) <= 20 && (tem_msg->obs[i].y) >= -50 && (tem_msg->obs[i].y) <= 100){
            // && ((tem_msg->obs[i].id == 8170) || (tem_msg->obs[i].id == 8170) || (tem_msg->obs[i].id == 8170))){
           ++object_pre_num;
        }
    }

    /*** 使用绝对坐标 ***/
    for(int i = 0; i < tem_msg->obs.size(); ++i){
        /*** 这里对融合跟踪后的结果进行了筛选，对汽车、卡车、大巴、三轮车类别进行了筛选；同时可以对范围进行限制；如果满足删选条件，obs_id_index放1，代表是有预测结果信息 ***/
        if((tem_msg->obs[i].classification == 0 || tem_msg->obs[i].classification == 1 || tem_msg->obs[i].classification == 2 || tem_msg->obs[i].classification == 3 || 
            tem_msg->obs[i].classification == 6) && abs(tem_msg->obs[i].x) <= 20 && (tem_msg->obs[i].y) >= -50 && (tem_msg->obs[i].y) <= 100){
            // && ((tem_msg->obs[i].id == 8170) || (tem_msg->obs[i].id == 8170) || (tem_msg->obs[i].id == 8170))){
            obs_id_index.push_back(1);
            obs_ID.push_back(tem_msg->obs[i].id);   
            float x_obj;
            float y_obj;
            
            transformToAbsoluteCoordinates(tem_msg->obs[i].x, tem_msg->obs[i].y, x_car, y_car, heading_car, x_obj, y_obj);
            
            row1.push_back(0); row1.push_back(tem_msg->obs[i].id); row1.push_back(x_obj);
            row1.push_back(y_obj); row1.push_back(tem_msg->obs[i].azimuth + heading_car);
            receive_data.push_back(row1);
            row1.clear();

            // 将每个目标历史轨迹保存至 csv 文件
            // if(save_file){
            //     string file_name = "/data/c_grip/" + std::to_string(sensorobjects_Pre.timestamp) + "_"  + std::to_string(tem_msg->obs[i].id) + ".csv";
            //     std::ofstream file(file_name);
            //     file << sensorobjects_Pre.timestamp << ',' << (int)tem_msg->obs[i].id << ',' << (int)tem_msg->obs[i].classification << ',' << x_obj << ',' << y_obj << ',' << 0
            //     << ',' << tem_msg->obs[i].length << ',' << tem_msg->obs[i].width << ',' << tem_msg->obs[i].height << ',' << 0;
            //     file.close();
            // }

            pcl::PointXYZI point2;
            if(view_history == 1){
                // 为避免自车旋转导致目标历史轨迹偏差，先存绝对坐标，然后显示时再进行统一变换
                point2.x = x_obj;
                point2.y = y_obj;
                point2.z = 0;
                point2.intensity = 0;                
                tra_view.points.push_back(point2);
                if(tra_view.points.size() >= object_pre_num * 30){
                    tra_view.points.erase(tra_view.points.begin());
                }
            }        
        }

        else{    
            obs_id_index.push_back(0);
            obs_ID.push_back(tem_msg->obs[i].id);
        }
    }

}


int main(int argc, char** argv){
    
    ros::init(argc, argv, "trajectory");
    ros::NodeHandle nh;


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
        if (!time_log_file.is_open()) {
            ROS_ERROR("Failed to open time log file at: %s", ss.str().c_str());
        } else {
            ROS_INFO("Successfully opened time log file at: %s", ss.str().c_str());
        }
    } else {
        ROS_INFO("Logging is disabled");
    }
    nh.param("HDmap_path", HDmap_path, HDmap_path);
    nh.param("trajectory_model_path", trajectory_model_path, trajectory_model_path);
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
    ros::Rate loop_rate(20); // *ms调用一次回调函数，可以有效降低cpu占用
    while (ros::ok()){
        ros::spinOnce();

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
        long stamp = ros::Time::now().toSec() * 1000;

        if(receive_data.size() >0){
            /***
             * Describe:二维数组data —> cuda张量
            ***/
            torch::TensorOptions options = torch::TensorOptions().dtype(torch::kFloat32);
            torch::Tensor input_tensor = torch::zeros({receive_data.size(), receive_data[0].size()}, options); //.to(torch::kCUDA);
            for (int i = 0; i < receive_data.size(); ++i) {
                input_tensor[i] = torch::from_blob(receive_data[i].data(), {receive_data[0].size()}, options);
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
            for (int i = 0; i < receive_data.size(); ++i) {
                id_temp = (object_feature[i][1]).item<int>();
                cur_frame.insert(make_pair(id_temp, std::move(object_feature[i])));
            }

            receive_data.clear();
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
            std::set<int> visible_object_id_list;
            int gg = 0;
            // std::cout << "***1:::" << history_object_info_size << std::endl;
            for(const auto& pair :history_object_info_new[history_object_info_size-1]){
                int key = pair.first;
                // key==0 为自车，直接标志可观测，不需要进行3s条件判断
                if(key==0){
                    visible_object_id_list.insert(key);
                }
                // 如果连续3s目标id均存在 则存入可观测目标集合
                // visible_object_id_list.insert(key);
                // TODO:下列判断条件有bug << 现象:满足预测条件的目标obs_id_index索引值为0 >> 20231110 >> DONE 20231113
                else
                {
                    if ((history_object_info_new[history_object_info_size-2].find(key)!= history_object_info_new[history_object_info_size-2].end())
                        && (history_object_info_new[history_object_info_size-3].find(key)!= history_object_info_new[history_object_info_size-3].end())
                        && (history_object_info_new[history_object_info_size-4].find(key)!= history_object_info_new[history_object_info_size-4].end())
                        && (history_object_info_new[history_object_info_size-5].find(key)!= history_object_info_new[history_object_info_size-5].end())
                        && (history_object_info_new[history_object_info_size-6].find(key)!= history_object_info_new[history_object_info_size-6].end())){
                        visible_object_id_list.insert(key);

                        // TODO:通过目标轨迹点间距离过滤静止目标 << 计算时间顺序上点距离 << 至少四个距离都小于0.5m，认为是静止目标 << DONE 20231212
                        // TODO:通过目标轨迹点间角度过滤抖动目标 << 计算时间顺序上点角度 << 至少四个角度都大于140°，认为是稳定目标 << DONE 20231214
                        if(!static_target){
                            Group_Point p_0 (history_object_info_new[history_object_info_size-6][key][2].item<float>(),history_object_info_new[history_object_info_size-6][key][3].item<float>());
                            Group_Point p_1 (history_object_info_new[history_object_info_size-5][key][2].item<float>(),history_object_info_new[history_object_info_size-5][key][3].item<float>());
                            Group_Point p_2 (history_object_info_new[history_object_info_size-4][key][2].item<float>(),history_object_info_new[history_object_info_size-4][key][3].item<float>());
                            Group_Point p_3 (history_object_info_new[history_object_info_size-3][key][2].item<float>(),history_object_info_new[history_object_info_size-3][key][3].item<float>());
                            Group_Point p_4 (history_object_info_new[history_object_info_size-2][key][2].item<float>(),history_object_info_new[history_object_info_size-2][key][3].item<float>());
                            Group_Point p_5 (history_object_info_new[history_object_info_size-1][key][2].item<float>(),history_object_info_new[history_object_info_size-1][key][3].item<float>());
                            
                            float d1 = calculateDistance(p_0,p_1);
                            float d2 = calculateDistance(p_1,p_2);
                            float d3 = calculateDistance(p_2,p_3);
                            float d4 = calculateDistance(p_3,p_4);
                            // 获取目标id
                            // int ID = history_object_info_new[history_object_info_size-1][key][1].item<int>();
                            // std::cout << "classification:" << classification << std::endl;

                            // float distanceThreshold = isNonMotorized ? 0.3 : 0.5;
                            bool distance_condition = (d1>=0.5)&&(d2>=0.5)&&(d3>=0.5)&&(d4>=0.5);                            
                            float sita_1 = calculatesita(p_0, p_1, p_2);
                            float sita_2 = calculatesita(p_1, p_2, p_3);
                            float sita_3 = calculatesita(p_2, p_3, p_4);
                            float sita_4 = calculatesita(p_3, p_4, p_5);
                            bool sita_condition = (sita_1>90.0)&&(sita_2>90.0)&&(sita_3>90.0)&&(sita_4>90.0);
                            // 
                            // 满足条件 -> 为动态目标; << 否则,为静止目标
                            if(distance_condition & sita_condition){dynamic_target_sign = true;}
                            else{dynamic_target_sign = false;}
                            // if(ID == 8170){
                            // std::cout << "<* " << sita_1 << " ; " << sita_2 << " ; " << sita_3 << " ; " << sita_4 << " ;*>" << std::endl;
                            // std::cout << "<* " << d1 << " ; " << d2 << " ; " << d3 << " ; " << d4 << " ;*>" << std::endl; 
                            // std::cout << "<* " << dynamic_target_sign << " ;*>" << std::endl;
                            // }
                        }
                        else
                        {
                            dynamic_target_sign = true;
                        }
                        // std::cout << "<* " << sensorobjects_Pre.obs << " ;*>" << std::endl;
                        for(int i = gg; i < sensorobjects_Pre.obs.size(); ++i){
                            if((key == sensorobjects_Pre.obs[i].id) && dynamic_target_sign){
                                gg = i;
                                obs_id_index[i+1] = 1;
                            }
                            else{
                                obs_id_index[i+1] = 0;
                            }
                        }
                    }
                    ++gg;
                }                
            }
            // std::cout << "***2:::" << obs_id_index << std::endl;
            // int num_visible_object = history_object_info[pra_observed_last].size();
            int num_visible_object = visible_object_id_list.size();

            // compute the mean values of x and y for zero-centralization. 计算均值
            // auto visible_object_value = torch::zeros({num_visible_object, 10}, torch::kFloat32);
            auto visible_object_value = torch::zeros({num_visible_object, 5}, torch::kFloat32);
            // std::cout << "/* ***** */" << history_object_info_new << std::endl;
            
            auto i_ = 0;
            for (const auto& pair : history_object_info_new[history_object_info_size - 1]) {

                if (visible_object_id_list.find(pair.first)!=visible_object_id_list.end())
                {
                    visible_object_value[i_] = pair.second;
                    i_ += 1; 
                }    
                        
            }
            
            // torch::Tensor xy = visible_object_value.slice(1,3,5);  // 1为按列截，0为按行截, 截取第3，4列
            torch::Tensor xy = visible_object_value.slice(1, 2, 4);  // 1为按列截，0为按行截, 截取第3，4列
            // std::cout << "xy::" << xy << std::endl;
            // torch::Tensor mean_xy = torch::zeros({1, ((history_object_info[pra_observed_last]).begin()->second).sizes()[0]}).to(torch::kCUDA); //1*10
            // torch::Tensor mean_xy = zero_10; // 1*10的全零tensor
            torch::Tensor mean_xy = zero_5; // 1*5的全零tensor

            torch::Tensor m_xy = torch::mean(xy,0); //.to(torch::kCUDA); // 求取平均值
            
            // mean_xy.index({"...", 3}) = m_xy[0];
            // mean_xy.index({"...", 4}) = m_xy[1];
            mean_xy.index({"...", 2}) = m_xy[0];
            mean_xy.index({"...", 3}) = m_xy[1];
            auto dist_xy = cdist_(xy, xy);
            
            // if their distance is less than $neighbor_distance, we regard them are neighbors. 距离小于阈值，认为是相邻物体
            neighbor_matrix = empty_tensor; // 创建一个初始为零的邻居矩阵
            (neighbor_matrix.slice(1,0,num_visible_object)).slice(0,0,num_visible_object) = (dist_xy < neighbor_distance); // 将结果放入邻居矩阵中

            std::set<int> now_all_object_id;
            for(int x = pra_start_ind; x < history_object_info_size; ++x){
                for(const auto& pair :history_object_info_new[x]){
                    int key = pair.first;
                    now_all_object_id.insert(key);
                }
            }
            int num_now_all_object_id = now_all_object_id.size();

            std::set<int> non_visible_object_id_list;
            std::set_difference(now_all_object_id.begin(), now_all_object_id.end(),
                                visible_object_id_list.begin(), visible_object_id_list.end(),
                                inserter(non_visible_object_id_list, non_visible_object_id_list.begin()));

            int num_non_visible_object = non_visible_object_id_list.size();
            // std::cout << "/* history_object_info.size():: */" << history_object_info.size() << std::endl;
            // for all history frames or future frames, only choose the objects listed in visible_object_id_list
            // 判断目标 出现次数 是否满足条件
            torch::Tensor object_feature_list = torch::zeros({history_object_info_size - pra_start_ind, num_now_all_object_id, total_feature_dimension});  //
            for (int frame_ind = 0; frame_ind < history_object_info_size; ++frame_ind) {
                map<int, torch::Tensor> now_frame_feature_dict;
                torch::Tensor now_frame_feature = torch::zeros({num_now_all_object_id, total_feature_dimension}); // 

                for (const auto& pair : history_object_info_new[frame_ind]) {
                    bool is_visible = (visible_object_id_list.find(pair.first) != visible_object_id_list.end());
                    torch::Tensor feature_tensor = torch::cat({torch::sub(pair.second.reshape({1, 5}), mean_xy)}, -1); // 10->5
                    now_frame_feature_dict[pair.first] = torch::cat({feature_tensor, is_visible ? one : zero}, -1);
                }

                int ss = 0;
                for (int object_id : visible_object_id_list) {
                    auto it = now_frame_feature_dict.find(object_id);
                    if (it != now_frame_feature_dict.end()) {
                        now_frame_feature[ss] = it->second.squeeze();

                    } else {
                        now_frame_feature[ss] = zero_6.squeeze();
                    }
                    ++ss;
                }

                for (int object_id : non_visible_object_id_list) {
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
            // std::cout << "object_feature_list:::" << object_feature_list << std::endl;

            object_feature_list = object_feature_list.permute({1, 0, 2});
            // 打印num_now_all_object_id的值
            std::cout << "object_feature_list: " << object_feature_list << std::endl;
            // 可以同时打印相关维度信息以便对比
            std::cout << "now_all_object_id : " << now_all_object_id << std::endl;
         

            torch::Tensor object_frame_feature = torch::zeros({max_num_object, history_object_info_size - pra_start_ind, total_feature_dimension});
            object_frame_feature.slice(0, 0, num_now_all_object_id) = object_feature_list;        
            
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
            std::cout << "ALL TIME: " << " " << time1 << "ms !" << std::endl;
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
            
            std::cout << "all_predict.size(0)!!!" << all_predict.size(0) << std::endl; // all_predict.size(0)为预测帧数
            std::cout << "all_predict.size(1):::" << all_predict.size(1) << std::endl; // all_predict.size(1)为预测目标数

            int t = 0;
            int c = 1;  //obs_id_index第一个索引为自车目标，故从1开始
            int i = 1;  //all_predict.size(1)大小为场景目标数+自车，且自车结果为第一组数据，故从1开始
            // 发布轨迹线可视化结果消息定义
            visualization_msgs::MarkerArray MarkerArray;
            // visualization_msgs::Marker text;
            std::cout << "预测目标数量:::" << all_predict.size(1) << std::endl;
            std::cout << "obs_id_index:::" << obs_id_index << std::endl;
            std::cout << "obs_ID_index:::" << obs_ID << std::endl;

            while (c < obs_id_index.size()) {

                if (obs_id_index[c] == 1 && i < all_predict.size(1)) {

                    // 定义要画预测轨迹线的一些参数
                    visualization_msgs::Marker line_list;
                    line_list.header.frame_id  = "car";
                    line_list.header.stamp  = ros::Time::now();
                    line_list.ns = "points_and_lines";
                    // line_list.lifetime =ros::Duration();
                    line_list.action = visualization_msgs::Marker::ADD;
                    line_list.pose.orientation.w = 1.0;
                    line_list.id = i;
                    line_list.type = visualization_msgs::Marker::LINE_LIST;
                    //line width
                    line_list.scale.x = 0.2;
                    line_list.color.a = 1.0;
                    line_list.color.r = 1.0;

                    line_list.color.g = 1.0;
                    line_list.color.b = 0.0;
                    line_list.lifetime = ros::Duration(0.1);

                    auto sensor_obs = sensorobjects_Pre.obs[c-1];

                    // string file_name = "/data/data/code/c_grip/src/trajectory/DATA/231031_1-2/results/" + std::to_string(sensorobjects_Pre.timestamp) + "_"  + std::to_string(sensor_obs.id) + ".csv";
                    // std::ofstream file(file_name);

                    for (int j = 0; j < all_predict.size(0); ++j) {
                        float object_pre_x ;
                        float object_pre_y ;
                        transformToRelativeCoordinates(all_predict[j][i][0].item<float>(), all_predict[j][i][1].item<float>(), x_car, y_car, heading_car, object_pre_x, object_pre_y);                        
                        // float object_pre_x = all_predict[j][i][0].item<float>();
                        // float object_pre_y = all_predict[j][i][1].item<float>();

                        // 将预测结果保存至 csv 文件:::file.close()
                        // if(save_file && (sensor_obs.id == 8170)){
                        //     string file_name = "/data/c_grip/ID_pred/" + std::to_string(sensor_obs.id) + ".csv";
                        //     std::ofstream file(file_name);
                        //     file << 3+j*5 << ',' << (int)sensor_obs.id << ',' << (int)sensor_obs.classification << ',' << all_predict[j][i][0].item<float>() << ',' << all_predict[j][i][1].item<float>() << ',' << 0
                        //     << ',' << sensor_obs.length << ',' << sensor_obs.width << ',' << sensor_obs.height << ',' << 0;
                        //     file << "\n";
                        //     file.close();   
                        // }

                        Points_group4.push_back({sensor_obs.x, sensor_obs.y});
                        float object_pre_z = sensor_obs.z;
                        // 只对障碍物目标在自车前方的预测轨迹进行显示
                        float obj_planing_distance = findMinDistance(Points_group1, Points_group4);
                        Points_group4.clear();
                        // if(sensor_obs.y >= -5 && (obj_planing_distance >= 0 ) && (obj_planing_distance <= 8)){
                        if(sensor_obs.y >= -10){
                        
                            if (view_rfu!=1){
                                /*** rviz可视化左前上 
                                 * 只对障碍物目标在自车前方的预测轨迹进行显示
                                 * ***/
                                if(sensor_obs.x >= 0){
                                    cloud.points[t].x = object_pre_y - 2.0;
                                    cloud.points[t].y = -object_pre_x;
                                    cloud.points[t].z = 0;
                                    Points_group2.push_back({cloud.points[t].x, cloud.points[t].y}); // 预测轨迹点存入向量中，后续计算离自车规划轨迹的最近距离
                                    /*** 预测6个点，按照[0-1、1-2、2-3、... 、4-5]; [6-7、7-8、... 、10-11];...顺序存入line_list.points 
                                     *   同时只对障碍物目标在自车前方的预测轨迹进行显示
                                     * ***/
                                    if((t > 0) && (t%6 != 0)){
                                        geometry_msgs::Point p0, p1;
                                        p0.x = cloud.points[t-1].x; p0.y = cloud.points[t-1].y; p0.z = cloud.points[t-1].z;
                                        p1.x = cloud.points[t].x; p1.y = cloud.points[t].y; p1.z = cloud.points[t].z;                                                                
                                        line_list.points.push_back(p0); line_list.points.push_back(p1);
                                    }
                                }                            
                            }
                            else{
                                /*** rviz可视化右前上 
                                 * 只对障碍物目标在自车前方的预测轨迹进行显示
                                 * ***/
                                cloud.points[t].x = object_pre_x;
                                cloud.points[t].y = object_pre_y;
                                cloud.points[t].z = 0;
                                Points_group2.push_back({cloud.points[t].x, cloud.points[t].y});
                                /*** 同上 ***/
                                if((t > 0) && (t%6 != 0)){
                                    geometry_msgs::Point p0, p1;
                                    p0.x = cloud.points[t-1].x; p0.y = cloud.points[t-1].y; p0.z = cloud.points[t-1].z;
                                    p1.x = cloud.points[t].x; p1.y = cloud.points[t].y; p1.z = cloud.points[t].z;
                                    line_list.points.push_back(p0); line_list.points.push_back(p1);
                                }                                
                            }
                            object_pre.x = object_pre_x;
                            object_pre.y = object_pre_y;
                            object_pre.z = object_pre_z;                

                            /*** 预测的第一帧需要与观测的最后一帧进行计算，得到预测第一帧的绝对速度 ***/
                            if (j == 0) {
                                object_pre.timestep = 0.3 * (j + 1);
                                float sensor_obs_x = sensor_obs.x;
                                float sensor_obs_y = sensor_obs.y;

                                object_pre.absvx = (object_pre_x - sensor_obs_x) / 0.3;
                                object_pre.absvy = (object_pre_y - sensor_obs_y) / 0.3;
                                /*** 计算预测航向角 ***/
                                if (object_pre_x > 0) {
                                    object_pre.azimuth = acos((object_pre.absvy) / sqrt((object_pre.absvx) * (object_pre.absvx) + (object_pre.absvy) * (object_pre.absvy)));
                                }
                                else {
                                    object_pre.azimuth = 2 * M_PI - acos((object_pre.absvy) / sqrt((object_pre.absvx) * (object_pre.absvx) + (object_pre.absvy) * (object_pre.absvy)));
                                }
                            }
                            /*** 预测的第二帧需要与预测的第一帧进行计算，得到预测第二帧的绝对速度，以此类推 ***/
                            else {
                                object_pre.timestep = 0.3 + 0.5 * j;
                                float prev_object_pre_x = sensor_obs.objectPrediction[sensor_obs.objectPrediction.size()-1].x;
                                float prev_object_pre_y = sensor_obs.objectPrediction[sensor_obs.objectPrediction.size()-1].y;

                                object_pre.absvx = (object_pre_x - prev_object_pre_x) / 0.5;
                                object_pre.absvy = (object_pre_y - prev_object_pre_y) / 0.5;

                                if (object_pre_x > 0) {
                                    object_pre.azimuth = acos((object_pre.absvy) / sqrt((object_pre.absvx) * (object_pre.absvx) + (object_pre.absvy) * (object_pre.absvy)));
                                } 
                                else {
                                    object_pre.azimuth = 2 * M_PI - acos((object_pre.absvy) / sqrt((object_pre.absvx) * (object_pre.absvx) + (object_pre.absvy) * (object_pre.absvy)));
                                }
                            }
                            // 判断: 当障碍物目标在自车后方5m外时(y轴方向), 不填充预测消息
                            sensor_obs.objectPrediction.emplace_back(object_pre);
                        }
                        ++t;
                    }
                    // file.close();
                    sensorobjects_Pre.obs[c-1] = sensor_obs;
                    ++i;
                    /*** 
                     * TODO:把当前时刻目标中心点与预测轨迹线第一个点连起来
                     * ***/
                    // geometry_msgs::Point p_last;
                    // p_last.x = sensor_obs.y -2.0; p_last.y = -sensor_obs.x; p_last.z = sensor_obs.z;
                    // line_list.points.insert(line_list.points.begin(), line_list.points[0]);
                    // line_list.points.insert(line_list.points.begin(), p_last);

                    MarkerArray.markers.emplace_back(line_list);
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
                ++c;
            }
            
            pre_rviz.publish(cloud);
            cloud_lines_pub.publish(MarkerArray);
            MarkerArray.markers.clear();
            // planning_view.points.clear();
            Points_group1.clear();
            obs_id_index.clear();

        }
        float time2 = ros::Time::now().toSec() * 1000 - stamp;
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
            results_pre_pub.publish(sensorobjects_Pre);
            sensorobjects_Pre.isvalid = 0;
        }
        loop_rate.sleep();
        
    }

    return 0;
}