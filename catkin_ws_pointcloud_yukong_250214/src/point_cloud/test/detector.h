//
// Created by root on 3/14/22.
//

#ifndef POINTPILLARSFORTENSORRT_DETECTOR_H
#define POINTPILLARSFORTENSORRT_DETECTOR_H

#include <iostream>
#include <sstream>
#include <fstream>
#include "cuda_runtime.h"
#include <assert.h>
#include<ros/ros.h>
#include<std_msgs/Float32.h>
#include<std_msgs/Header.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointCloud.h>
#include <pcl/point_types.h>                 //pcl点云格式头文件
#include <pcl_conversions/pcl_conversions.h> //转换
#include <pcl/point_cloud.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include "point_cloud/gps.h"
#include "point_cloud/sensorlidar.h"
//#include "cluster.h"
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>

#include "common_msgs/sensorobjects.h"
#include "common_msgs/point3d.h"
#include "common_msgs/sensorstatus.h"
#include "common_msgs/elapsedtime.h"
#include "common_msgs/sensorgps.h"
#include <jsk_recognition_msgs/BoundingBox.h>
#include <jsk_recognition_msgs/BoundingBoxArray.h>
// #include <jsk_rviz_plugins/Pictogram.h>
// #include <jsk_rviz_plugins/PictogramArray.h>
#include <jsk_recognition_msgs/PolygonArray.h>
#include <visualization_msgs/MarkerArray.h>

#include "std_msgs/String.h"
//#include <xmlrpc.h>
#include <cmath>
#include "euclidean_cluster.h"
#include "grid_ground_filter.h"
#include "globaldefine.h"

/////////////////////////////
#include <stdio.h>
#include <memory>
#include <chrono>
#include <dirent.h>
#include "common.h"
#include "centerpoint.h"
#include <map>

/////////////////////////////////
/////////////////////////////////
// 新增的头文件
#include <fstream>
#include <iomanip>
#include <chrono>
#include <sstream>
/////////////////////////////////




GridRound gridsqu[GRIDROWS][GRIDCOLS];  //GRIDROWS*25cm = 75m ; 80*25cm = 20m



// #define checkCudaErrors(status)                                   \
// {                                                                 \
//   if (status != 0)                                                \
//   {                                                               \
//     std::cerr << "Cuda failure: " << cudaGetErrorString(status)   \
//               << " at line " << __LINE__                          \
//               << " in file " << __FILE__                          \
//               << " error status: " << status                      \
//               << std::endl;                                       \
//               abort();                                            \
//     }                                                             \
// }


inline std::ostream& blue(std::ostream &s)
{
    //    s << "\033[0m\033[34m\033[1m"; // ok
    s << "\033[0;1;34m";
    return s;
}

inline std::ostream& red(std::ostream &s)
{
    //    s << "\033[0m\033[31m\033[1m"; // ok
    s << "\033[0;1;31m";
    return s;
}

inline std::ostream& green(std::ostream &s)
{
    //    s << "\033[0m\033[32m\033[1m"; // ok
    s << "\033[0;1;32m";
    return s;
}

inline std::ostream& yellow(std::ostream &s)
{
    //    s << "\033[0m\033[33m\033[1m"; // ok
    s << "\033[0;1;33m";
    return s;
}

inline std::ostream& white(std::ostream &s)
{
    //    s << "\033[0m\033[37m\033[1m"; // ok
    s << "\033[0;1;37m";
    return s;
}

inline std::ostream& reset(std::ostream& s)
{
    s << "\033[0m";
    return s;
}

//struct PointXYZIring {
//    float x = 0.f;
//    float y = 0.f;
//    float z = 0.f;
//    //    unsigned char a;
//    float intensity = 0.f;
//    unsigned short ring =0;
//    //    unsigned char b;
//    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
//} EIGEN_ALIGN16;
//
//
//POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIring,// 注册点类型宏
//                                  (float,x,x)
//                                  (float,y,y)
//                                  (float,z,z)
//                                  (float,intensity,intensity)
//                                  (unsigned short ,ring,ring)
//                                  );

//const static float   ANGLE_FACTOR = 0.017453; //m_pi/180.0
//const static float   FACTOR = 57.29578; //m_pi/180.0
//struct RsPointXYZIRT {
//    PCL_ADD_POINT4D;
//    uint8_t intensity;
//    uint16_t ring = 0;
//    double timestamp = 0;
//
//    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
//} EIGEN_ALIGN16;
//POINT_CLOUD_REGISTER_POINT_STRUCT(RsPointXYZIRT,
//                                  (float, x, x)
//                                          (float, y, y)
//                                          (float, z, z)
//                                          (uint8_t, intensity, intensity)
//                                          (uint16_t, ring, ring)
//                                          (double, timestamp, timestamp))


struct Boxangle {
    double min_angle;
    double max_angle;
    double score;
};

//GridRound gridsqus[GRIDROWS][GRIDCOLS];  //GRIDROWS*25cm = 75m ; 80*25cm = 20m

class TestClass {
public:
    //TestClass(ros::NodeHandle nh, std::string Model_File);

   TestClass(ros::NodeHandle nh, std::string Model_File1,std::string Model_File2):centerpoint(Model_File1,Model_File2, true)
   {
    //std::string Data_File = "/data/code/c/PointpillarsForTensorRT/data/";
    //std::string Model_File = "../../model/pointpillar.onnx";
    //PointPillar pointpillar(Model_File, stream);


    std::string Save_Dir   = "../data/prediction/";
    centerpoint.prepare();
    // checkCudaErrors(cudaStreamCreate(&stream));
    GetDeviceInfo();
    checkCudaErrors(cudaMalloc((void **)&d_points, MAX_POINTS_NUM * params.feature_num * sizeof(float)));
    checkCudaErrors(cudaStreamCreate(&stream));

    std::string model_path;
    // nh.param("model_path", Model_File, Model_File);
    nh.param("use739", use739, use739);
    nh.param("pointsize", pointsize, pointsize);
    nh.param("angle_offset", angle_offset, angle_offset);
    nh.param("lidarmode", lidarmode, lidarmode);
    nh.param("usehotmap", usehotmap, usehotmap);
    nh.param("prepoints",prepoints,prepoints);
    nh.param("map_path", map_path, map_path);
    nh.param("lon_O", lon_O, lon_O);
    nh.param("lat_O", lat_O, lat_O);


    nh.param("CarId", CarId, CarId);
    std::string CarIdName = std::to_string(CarId);

    //日志开关
    nh.param("enable_logging", enable_logging, enable_logging); // 默认为false


    nh.param("point_cloud/limit_cluster"+ CarIdName, limit_cluster, limit_cluster);
    nh.param("point_cloud/limit_car"+ CarIdName, limit_car, limit_car);
    nh.param("point_cloud/limit_polygon"+ CarIdName, limit_polygon, limit_polygon);
    nh.param("point_cloud/limit_range"+ CarIdName, limit_range, limit_range);
    nh.param("point_cloud/lidar2backR" + CarIdName, lidar2backR, lidar2backR);
    nh.param("point_cloud/lidar2backT" + CarIdName, lidar2backT, lidar2backT);
    nh.param("point_cloud/transl" + CarIdName, transl, transl);
    nh.param("point_cloud/rotatel" + CarIdName, rotatel, rotatel);
    nh.param("point_cloud/transr" + CarIdName, transr, transr);
    nh.param("point_cloud/rotater" + CarIdName, rotater, rotater);
    nh.param("point_cloud/trans739" + CarIdName, trans739, trans739);
    nh.param("point_cloud/rotate739" + CarIdName, rotate739, rotate739);
    nh.param("point_cloud/trans739back" + CarIdName, trans739back, trans739back);
    nh.param("point_cloud/rotate739back" + CarIdName, rotate739back, rotate739back);


    Roifitergrund.reset(new pcl::PointCloud<pcl::PointXYZI>);
    Roifitergrundchuster.reset(new pcl::PointCloud<pcl::PointXYZI>);
    publiclidar.reset(new pcl::PointCloud<pcl::PointXYZI>);
    fitergrund.reset(new pcl::PointCloud<pcl::PointXYZI>);
    //cloud_pcl.reserve(pointsize);
    Roifitergrund->reserve(pointsize / 2);
    Roifitergrundchuster->reserve(pointsize / 2);
    data.reserve(pointsize * 4);
    publiclidar->reserve(pointsize);
    std::cout << green << "    " << angle_offset << std::endl;
    //nms_pred.reserve(100);
    //checkCudaErrors(cudaEventCreate(&start));
    //checkCudaErrors(cudaEventCreate(&stop));
    //checkCudaErrors(cudaStreamCreate(&stream));
    //Getinfo();
    //point_pillars_ptr_.reset(new PointPillar(Model_File, stream));



    sub_lidar_left = nh.subscribe(SUBTOPIC_LIDAR_LEFT, 1, &TestClass::SubCallback_left, this);
    sub_lidar_right = nh.subscribe(SUBTOPIC_LIDAR_RIGHT, 1, &TestClass::SubCallback_right, this);
    if (use739) {
        sub_lidar_mid = nh.subscribe("/vanjee_points739_front", 1, &TestClass::SubCallback_mid, this);
        // sub_lidar_back = nh.subscribe("/vanjee_points739_back", 1, &TestClass::SubCallback_back, this);
    } else {
        sub_lidar_mid = nh.subscribe(SUBTOPIC_LIDAR_MID, 1, &TestClass::SubCallback_mid, this);
    }
    if(usehotmap){
        sub_gps_back = nh.subscribe("/sensorgps", 1, &TestClass::GpsCallback, this);
        MapImage = cv::imread(map_path,0);
        mapheight = MapImage.rows;
        mapwidth = MapImage.cols;
    }
    pub_filergroundrviz = nh.advertise<sensor_msgs::PointCloud2>("/lidarpointsrviz", 1, true);
    // pub_filergroundrviz = nh.advertise<sensor_msgs::PointCloud2>("/lidarpointsrviz2", 1, true);
    pub_show = nh.advertise<sensor_msgs::PointCloud2>("/lidarclusterrviz", 1, true);
    pub_alltime = nh.advertise<common_msgs::elapsedtime>("/elapsedtime/perception", 1);
    pub_lidar = nh.advertise<common_msgs::sensorobjects>(PUBTOPIC_LIDAR, 1);
    pub_polygonpoints = nh.advertise<sensor_msgs::PointCloud2>("/lidarpointspolygon", 1, true);


    pub_leftlidarstatus = nh.advertise<common_msgs::sensorstatus>("left_lidar_status", 1000);
    pub_rightlidarstatus = nh.advertise<common_msgs::sensorstatus>("right_lidar_status", 1000);
    pub_midlidarstatus = nh.advertise<common_msgs::sensorstatus>("mid_lidar_status", 1000);
    pub_backlidarstatus = nh.advertise<common_msgs::sensorstatus>("back_lidar_status", 1000);
    ros::param::set("/version/pointcloud", "1.2.2.100");


    int m_minptnum=2;
    double m_minheight = 0.2;
    double m_backminheight = 0.2;
    int m_backminptnum= 2;

    grid_filter.SetData(m_minheight, m_backminheight, m_minptnum, m_backminptnum);
    euclidean_cluster.SetData(0);


}


    ~TestClass() {
        //point_pillars_ptr_.reset();

        centerpoint.perf_report();
        checkCudaErrors(cudaFree(d_points));
        checkCudaErrors(cudaStreamDestroy(stream));

        fitergrund.reset();
        m_gpsVector.clear();

    }

    void doinfer();
     
    int loadData(std::string file);

    void pclToArray();

    std::vector<std::vector<std::vector<float>>> Boxes_to_corners_3d(std::vector<Bndbox> box);

    pcl::PointCloud<pcl::PointXYZI>::Ptr get_gtpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt);

    pcl::PointCloud<pcl::PointXYZI>::Ptr get_gtpointout(pcl::PointCloud<pcl::PointXYZI>::Ptr pt,std::vector<bool> flagscluster);

    std::vector<std::vector<cv::Point2f>> get_polygonpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, std::vector<bool> &p);
//    std::vector<std::vector<cv::Point2f>> get_polygonpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, bool *p);
    std::vector<std::vector<cv::Point2f>> get_polygon(pcl::PointCloud<pcl::PointXYZI>::Ptr pt);
    void GridPoints(pcl::PointCloud<pcl::PointXYZI> &srccloud,pcl::PointCloud<pcl::PointXYZI> &descloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction=1);
    void ClearGrid(GridRound gridsqu[GRIDROWS][GRIDCOLS]);

    void loadCarparam(ros::NodeHandle nh);

    std::vector<Boxangle> convertToPolarCoordinates(const std::vector<std::vector<std::pair<double, double>>>& vertices);
    double calculateangleIoU(const Boxangle& box1, const Boxangle& box2);
    std::vector<bool> nonMaxSuppression(const std::vector<Boxangle>& polar_vertices, double threshold);

    // xt::xarray<float> pcl2xtensor(pcl::PointCloud<pcl::PointXYZI> &inpoints);

    //    void get_cluster();

    point_cloud::CloudClusterArray get_clusterold(std::vector<bool> flagscluster);

    // void dataprocess();

    void Getinfo(void);

    void saverultspcdet(std::string name_path);

    //second 角度格式
    void public_object();

    void PubMsg();

    void Pubpolygon_show(std::vector<std::vector<cv::Point2f>>);

    void Pubpolygon(std::vector<std::vector<cv::Point2f>>, std::vector<std::vector<float>>);

    void run();

    void SubCallback_left(const sensor_msgs::PointCloud2 &msg);

    void SubCallback_right(const sensor_msgs::PointCloud2 &msg);

    void SubCallback_mid(const sensor_msgs::PointCloud2 &msg);

    // void SubCallback_back(const sensor_msgs::PointCloud2 &msg);

    void GpsCallback(const common_msgs::sensorgps::ConstPtr &msg);

    void Modify_mid(sensor_msgs::PointCloud2);

    void Modify_mid739(sensor_msgs::PointCloud2);

    void Modify_right(sensor_msgs::PointCloud2);

    void Modify_left(sensor_msgs::PointCloud2);

    common_msgs::sensorgps MatchingGPS(double timestamp);

    void transformToAbsoluteCoordinates(float x, float y, float x_car, float y_car, float heading_car, float& x_obj, float& y_obj);

    void LatLonToLocalXY(double lon_car, double lat_car, float& x, float& y);

    void clear();

    void detector();

    void checklidar();

    bool startrun();

    bool InMap(float x ,float y);

    void processPointCloud(const pcl::PointCloud<pcl::PointXYZI>& cloud, const std::string& lidar_type);  //新增点云处理函数

    void processSynchronizedData(const sensor_msgs::PointCloud2& mid_msg);  // 新增时间同步函数

    bool filterPoint(const pcl::PointXYZI& pointsingle2, const pcl::PointXYZI& pointsingle);  //新增点云过滤函数

    bool hasEnding(std::string const &fullString, std::string const &ending)
    {
    if (fullString.length() >= ending.length()) {
        return (0 == fullString.compare (fullString.length() - ending.length(), ending.length(), ending));
    } else {
        return false;
    }
     }
    int getFolderFile(const char *path, std::vector<std::string>& files, const char *suffix = ".bin")
    {
       DIR *dir;
       struct dirent *ent;
       if ((dir = opendir(path)) != NULL) {
          while ((ent = readdir (dir)) != NULL) {
            std::string file = ent->d_name;
            if(hasEnding(file, suffix)){
                files.push_back(file.substr(0, file.length()-4));
            }
        }
        closedir(dir);
    } else {
        printf("No such folder: %s.", path);
        exit(EXIT_FAILURE);
    }
    return EXIT_SUCCESS;
    }
    // int loadData(const char *file);s

void GetDeviceInfo()
{
    cudaDeviceProp prop;

    int count = 0;
    cudaGetDeviceCount(&count);
    printf("\nGPU has cuda devices: %d\n", count);
    for (int i = 0; i < count; ++i) {
        cudaGetDeviceProperties(&prop, i);
        printf("----device id: %d info----\n", i);
        printf("  GPU : %s \n", prop.name);
        printf("  Capbility: %d.%d\n", prop.major, prop.minor);
        printf("  Global memory: %luMB\n", prop.totalGlobalMem >> 20);
        printf("  Const memory: %luKB\n", prop.totalConstMem  >> 10);
        printf("  SM in a block: %luKB\n", prop.sharedMemPerBlock >> 10);
        printf("  warp size: %d\n", prop.warpSize);
        printf("  threads in a block: %d\n", prop.maxThreadsPerBlock);
        printf("  block dim: (%d,%d,%d)\n", prop.maxThreadsDim[0], prop.maxThreadsDim[1], prop.maxThreadsDim[2]);
        printf("  grid dim: (%d,%d,%d)\n", prop.maxGridSize[0], prop.maxGridSize[1], prop.maxGridSize[2]);
    }
    printf("\n");
}

void dataprocess(){
    assert(length>0);
    points_num = length / (params.feature_num);
    std::cout << "find points num: " << points_num << std::endl;
    checkCudaErrors(cudaMemcpy(d_points, pc_data, length * sizeof(float), cudaMemcpyHostToDevice));
        
}


void saverultswanji(std::string name_path) {
        std::ofstream infer_res;
        infer_res.open(name_path, std::ios::out);
        for (const auto &box : centerpoint.nms_pred_) {
            //infer_res << box.x << "," << box.y << "," << box.z << ","  << box.l << "," <<  box.w << "," << box.h << ","
            //          << box.rt << "," << box.id << "," << box.score << std::endl;

            std::string a1 = "0";
            int a2 = box.id;
            float a3 = box.x*100;
            float a4 = box.y*100;
            float a5 = box.z*100;
            float a6 = 0;


            float a7= ( M_PI*1.5 - box.rt) / M_PI * 180;


            float a8 = box.l*100;
            float a9 =  box.w*100;


            float a10 = box.h*100;
            float a11= 0;
            int a12 =0;
            int a13 = 4;
            int a14 = 0;
            int a15 = 0;
            infer_res << a1 << "," << a2 << ","<< a3 << ","<< a4 << ","<< a5 << ","<< a6 << ","<< a7 << ","<< a8 << ","<< a9 << ","<< a10
            << "," << a11 << "," <<  a12 << "," << a13 << "," <<a14 << "," <<a15 << std::endl;
        }

        infer_res.close();
        centerpoint.nms_pred_.clear();
      

        // d_points = nullptr; 
        length = 0;
        pc_data = NULL;
        points_num=0;   


    }


public:
   //std::unique_ptr<PointPillar> point_pillars_ptr_;

   CenterPoint centerpoint;
   Params params;
   cudaStream_t stream = NULL;
   float *d_points = nullptr; 
   unsigned int length = 0;
   float *pc_data = NULL;
   size_t points_num;


   std::ofstream time_log_file;




   //{ "car", "bicycle",  "bus", "tricycle", "pedestrian","traffic_cone","truck",}
    //{ "pedestrian" ,"unkown ","bicycle","tricycle","car","truck","bus","traffic_cone"}
    std::map<int, int> label2label = {{0,4},
                                      {1,2},
                                      {2,7},
                                      {3,3},
                                      {4,0},
                                      {5,8},
                                      {6,6}};


    // {"car","truck", "bus","tricycle", "bicycle","pedestrian", "traffic_cone"};
    //    0      6      2     3           1         4      5       
    // {"car", "bic", "bus", "tri", "ped", "cone", "tru", "unk"};

    std::map<int, int> centerpoints2label = {{0,0},
                                             {1,6},
                                             {2,2},
                                             {3,3},
                                             {4,1},
                                             {5,4},
                                             {6,5}};

    //cudaEvent_t start, stop;
    float elapsedTime = 0.0f;
    // cudaStream_t stream = NULL;
    //Params params_;
    //size_t points_size;
    //float *points = nullptr;
    //float *points_data = nullptr;
    std::vector<Bndbox> nms_pred;
    std::vector<std::vector<std::vector<float>>> corners3d;
    pcl::PointCloud<pcl::PointXYZI> cloud_pcl;
    std_msgs::Header header;
    bool used_cluster = false;
    bool xiangzhi_msg = false;
    bool removeground = true;
    bool use739 = false;
    bool usehotmap = false;
    bool gps_is_available = false;
    bool prepoints = false;
    bool enable_logging = false;
    std::vector<float> limit_cluster = {0, -7, -2.5, 40, 7, 0.2};
    std::vector<float> limit_car = { -1, -1.2, -1.9, 1.9, 1.2, 3};  //car model x,y,z
    std::vector<float> limit_polygon = { -5, -7, -2.5, 60, 7, 0.2};
    std::vector<float> limit_range = { -5, -7, -1.58, 60, 7, 0.2};


    std::string SUBTOPIC_LIDAR_LEFT = "/left/rslidar_points";
    std::string SUBTOPIC_LIDAR_MID = "/middle/rslidar_points";
    std::string SUBTOPIC_LIDAR_RIGHT = "/right/rslidar_points";
    std::string PUBTOPIC_LIDAR = "/sensorlidar2";
    std::string map_path;


    ros::Subscriber sub_lidar_left;
    ros::Subscriber sub_lidar_right;
    ros::Subscriber sub_lidar_mid;
    ros::Subscriber sub_lidar_back;
    ros::Subscriber sub_gps_back;

    ros::Publisher pub_lidar;
    ros::Publisher   pub_show;
    ros::Publisher  pub_showpoints;
    ros::Publisher  pub_showpointsmin;
    ros::Publisher  pub_polygonpoints;
//    ros::Subscriber sub_lidar;
    //ros::Publisher pubversion;
    sensor_msgs::PointCloud2 left_points_msg;
    sensor_msgs::PointCloud2 mid_points_msg;
    sensor_msgs::PointCloud2 right_points_msg;
    sensor_msgs::PointCloud2 back_points_msg;

    // 队列相关
    static const int MAX_QUEUE_SIZE = 10;  // 最大缓存消息数量
    static constexpr double MAX_TIME_DIFF = 100.0;  // 最大允许的时间差(ms)
    std::queue<sensor_msgs::PointCloud2> left_queue;
    std::queue<sensor_msgs::PointCloud2> right_queue;
    std::queue<sensor_msgs::PointCloud2> mid_queue;
    std::mutex left_queue_mutex;
    std::mutex right_queue_mutex;
    std::mutex mid_queue_mutex;


    ros::Publisher pub_lidarobject;
    ros::Publisher pub_filerground;
    ros::Publisher pub_filergroundrviz;
    ros::Publisher marker_array_pub_;
    ros::Publisher pub_alltime;
    float CAR_LENGTH = 4.8;
    float CAR_WIDE = 1.9;
    float angle_offset = 2;
    int pointsize=259200;
    int CarId = 3;
    int lidarmode = 7;
    //xt::xarray<float> data_xarray;
    pcl::PointCloud<pcl::PointXYZI>::Ptr fitergrund;
    pcl::PointCloud<pcl::PointXYZI>::Ptr Roifitergrund;
    pcl::PointCloud<pcl::PointXYZI>::Ptr Roifitergrundchuster;
    pcl::PointCloud<pcl::PointXYZI>::Ptr publiclidar;

    std::vector<float> data;
    //////////////
    std::vector<double> transr = {-0.290001 ,-0.660001 ,-0.049999};
    std::vector<double> rotater = {-0.99934065 ,-0.02093302 , 0.02966607,
                                   0.00922902, -0.9366844  ,-0.35005308,
                                   0.03511542 ,-0.34954849 , 0.93625999};
    std::vector<double> transl = { -0.350001,0.6599990 ,-0.169999};
    std::vector<double> rotatel = { 9.99760511e-01, -8.72495231e-03 , 2.00697643e-02,
                                    8.97754005e-04 , 9.32666640e-01 , 3.60738315e-01,
                                    -2.18658242e-02, -3.60633905e-01 , 9.32451110e-01};

    std::vector<double> trans739 = {0.070001, 0.040001, -0.219999};
    std::vector<double> rotate739 = {-0.0191954,  0.99971826,  0.01396235,
                                     -0.99981373, -0.0192216,  0.00174498,
                                     0.00201287,  -0.01392626, 0.999901};

    std::vector<double> trans739back = {0.070001, 0.040001, -0.219999};
    std::vector<double> rotate739back = {-0.0191954,  0.99971826,  0.01396235,
                                     -0.99981373, -0.0192216,  0.00174498,
                                     0.00201287,  -0.01392626, 0.999901};

    //std::vector<float> lidar2back = {-2.7 + 0.54, 0, 2.08 - 0.22}; // 雷达坐标系
    std::vector<float> lidar2backR= {0.00218153, -0.999882 ,0.0151727,
                                     0.999949 ,  0.00203079, -0.00994304,
                                     0.00991106, 0.0151936,  0.999835};
    std::vector<float> lidar2backT = {0.302299,  1.69039,  1.231};

    common_msgs::sensorstatus left_lidar_status;
    common_msgs::sensorstatus right_lidar_status;
    common_msgs::sensorstatus mid_lidar_status;
    common_msgs::sensorstatus back_lidar_status;
    // common_msgs::sensorstatus front_lidar_status;
    // common_msgs::sensorstatus back_lidar_status;
    ros::Publisher pub_leftlidarstatus;
    ros::Publisher pub_rightlidarstatus;
    ros::Publisher pub_midlidarstatus;
    ros::Publisher pub_backlidarstatus;


    // ros::Publisher   pub_frontlidarstatus;
    // ros::Publisher   pub_backlidarstatus;

//    //get center
    GridGroundFilter grid_filter;        //雷达中心线类
    Euclidean   euclidean_cluster;
    double m_clusterraduis = 0.5;

    //double lon_O = 116.279401146;
    //double lat_O = 40.053995788;

    double lon_O = 108.891519029;
    double lat_O = 34.382371148;

    const double R_e = 6378137.0;       // 椭球体长半轴
    const double R_f = 6356752.314245;  // 椭球体短半轴
    const double e_1 = sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e;   // 第一偏心率
    float  carx;
    float  cary;

    std::vector<common_msgs::sensorgps> m_gpsVector;
    common_msgs::sensorgps currentgps;

    cv::Mat MapImage;

    int mapheight;
    int mapwidth;


};







#endif //POINTPILLARSFORTENSORRT_DETECTOR_H
