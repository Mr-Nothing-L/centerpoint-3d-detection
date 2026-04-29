//
// Created by root on 5/23/22.
//

#ifndef RESNET_TRAFFICLIGHT_H
#define RESNET_TRAFFICLIGHT_H

#include "NvInfer.h"

#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <vector>
#include <chrono>
#include <cmath>
// #include <opencv2/opencv.hpp>
#include <math.h>
#include <algorithm>
// #include <opencv/cv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include "recognition/src/recognition.h"
#include "detector/yolo.h"
// #include <opencv2/opencv.hpp>
#include <torch/script.h>
#include <torch/torch.h>
#include <algorithm>
#include <iostream>
#include <time.h>

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>
#include "camera/sensorcamera.h"
#include <numeric>
//int roiwidth = 720;
//int roiheight = 480;
//int topx = 0, topy = 0;
//int minarea = 160, maxarea = 5000;
//double greenscore = 0.5, redscore = 0.88;
//bool bdebug = true;

// msgs
#include "common_msgs/sensorgps.h"
#include "common_msgs/sensorcameralight.h"
#include "common_msgs/sensorcameralights.h"
#include "common_msgs/sensorstatus.h"
#include "common_msgs/actuator.h"
#include "common_msgs/app.h"
#include "common_msgs/trajectorypoints.h"

// c  header
#include <stdlib.h>
#include <pwd.h>
#include <stdio.h>
#include <yaml-cpp/yaml.h>
#include "calculatedis.h"
#include "std_msgs/String.h"
#include <unordered_map>

#define RST  "\x1B[0m"
#define KRED  "\x1B[31m"
#define KGRN  "\x1B[32m"
#define KYEL  "\x1B[33m"
#define KBLU  "\x1B[34m"
#define KMAG  "\x1B[35m"
#define KCYN  "\x1B[36m"
#define KWHT  "\x1B[37m"
#define FRED(x) KRED x RST
#define FGRN(x) KGRN x RST
#define FYEL(x) KYEL x RST
#define FBLU(x) KBLU x RST
#define FMAG(x) KMAG x RST
#define FCYN(x) KCYN x RST
#define FWHT(x) KWHT x RST
#define BOLD(x) "\x1B[1m" x RST
#define UNDL(x) "\x1B[4m" x RST


const int MAXLIGHT = 6;
const int twinkleMAXLIGHT = 14;
typedef struct LightData
{
    int start;
    int isvalid;
}LightData;



typedef struct Light
{
    int x=0;
    int y=0;
    int w=0;
    int h=0;
    int area=0;
    int lighttype=0;
    int boxtype=0;  //  horizontal 0, vertical 1
}Light;


typedef struct {
    int index;
    Light value;
} sort_st;

class MyCustom {
public:
    //重载小括号()
    bool operator()(const Light &c1, const Light &c2) const   //注意后面加个const，否则报错
    {
        return c1.x < c2.x;   //按x序排序
    }
};


class trafficlight{

public:
//    trafficlight(ros::NodeHandle nh,std::string weight_path,std::string coco_path,std::string yolo_weight);
    trafficlight(ros::NodeHandle handle, std::string weight_path, int INPUT_H ,int INPUT_W,int OUTPUT_SIZE,std::string recognitionNumpath,int Num_INPUT_H,int Num_INPUT_W,int Num_OUTPUT_SIZE,std::string coco_path,
            std::string yolo_weight);
    ~trafficlight(){};
    void imageCallback(const sensor_msgs::ImageConstPtr& tem_msg);

    std::vector<Light> get_light(std::vector<Light>,cv::Mat frame);


    void public_object(std::vector<object2d> result);
    void run();
    void boxsize(int &x,int &y);
    void gpsCallback(const common_msgs::sensorgps::ConstPtr &msg);
    void AppMsgCallback(const common_msgs::app::ConstPtr &msg);
    void actuatorCallback(const common_msgs::actuator::ConstPtr &msg);
    static bool CompareArea(sort_st a, sort_st b);
    static bool CompareX(sort_st a, sort_st b);
    static bool CompareXFromL2S(sort_st a, sort_st b);
    cv::Mat get_detector(bool Toaster);
    float calculateIoU2d(Light historylight, Light curent);
    float calculateIoU1d(Light historylight, Light curent);
    int get_recognition(cv::Mat frame){
        //auto start = std::chrono::system_clock::now();
        cv::Mat frame2 =frame.clone();
        if(city=="beijing"){
            cv::Mat dst, M;
            int w = frame2.cols;
            int h = frame2.rows;
            M = cv::getRotationMatrix2D(cv::Point2f(w / 2, h / 2), 90, 1.0);  //原来图像的中心位置，角度，图像放大缩小多少  图像旋转
            double cos1 = abs(M.at<double>(0, 0));
            double sin1 = abs(M.at<double>(0, 1));
            int nw = cos1 * w + sin1 * h;
            int nh = sin1 * w + cos1 * h;
            std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(0, 2) += (nw / 2 - w / 2);  //代表中心点水平平移的距离 正数代表右平移
            std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(1, 2) += (nh / 2 - h / 2);   //代表中心点竖直平移的距离 正数代表向下平移
            warpAffine(frame2, frame2, M, cv::Size(nw, nh), cv::INTER_LINEAR, 0);
        }
        //cv::imwrite("/data/1.png",frame2);
        //classmodel.preProcess("/data/hc/traffic/data/green/1661236176862_1.jpg");
        classmodel.preProcess(frame2);
        classmodel.doInference();
        classmodel.postProcess();
        //auto end = std::chrono::system_clock::now();
        //std::cout << "recognition Time: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
        //std::cout<< " class: "<<classmodel.classid << " scores: " << classmodel.scores<< std::endl;
        return classmodel.classid;
    };

    int get_recognitionNum(cv::Mat frame){
        //auto start = std::chrono::system_clock::now();
        cv::Mat frame2 =frame.clone();
        //cv::imwrite("/data/1.png",frame2);
        //classmodel.preProcess("/data/hc/traffic/data/green/1661236176862_1.jpg");
        classNummodel.preProcess(frame2);
        classNummodel.doInference();
        classNummodel.postProcess();
        //auto end = std::chrono::system_clock::now();
        //std::cout << "recognitionNum Time: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
        //std::cout<< " class: "<<classmodel.classid << " scores: " << classmodel.scores<< std::endl;
        return classNummodel.classid;
    };

    cv::Mat show(cv::Mat frame){
        int objectsize = light.size();
        if(objectsize <1){
            std::cout << "no object"<< std::endl;
        }
        for(int i=0;i<objectsize;i++){
            object2d object=light[i];
            cv::rectangle(frame, cv::Rect(object.x, object.y, object.w, object.h), color[object.classID], 2);
        }

        //for(int i=0;i<objectsize;i++){
        //    object2d object=light[i];
        //    std::cout << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << object.classID <<std::endl;
        //    cv::rectangle(frame, cv::Rect(object.x, object.y, object.w, object.h), cv::Scalar(0, 255, 0), 2);
        //    std::string text = object.classID + ": " + cv::format("%.2f", object.score);
        //    int lensize = text.length();
        //    cv::rectangle(frame, cv::Rect(object.x, object.y, object.w - lensize*2, 20), cv::Scalar(0, 255, 0), -1, cv::LINE_AA);  // filled
        //    cv::putText(frame,
        //                text,
        //                cv::Point(object.x + 5, object.y+18),   // Coordinates
        //                cv::FONT_HERSHEY_COMPLEX_SMALL,  // Font
        //                1.0,                             // Scale. 2.0 = 2x bigger
        //                cv::Scalar(255, 255, 255));      // BGR Color
        //}

        return frame;
    }

    void clear(){
        light.clear();
        img.release();
    }
    void GlobalPathCallback(const common_msgs::trajectorypoints::ConstPtr &msg);


public:
    int cnt=0;

    recognition classmodel;
    recognition classNummodel;
    YOLO detector;
    std::vector<object2d> light;
    //
    std::vector<cv::Scalar> color={cv::Scalar(25, 25, 25),cv::Scalar(0, 0, 255),cv::Scalar(0, 255, 0),cv::Scalar(18, 200, 255),cv::Scalar(25, 25, 25),
                                   cv::Scalar(50, 50, 50),cv::Scalar(0, 0, 125),cv::Scalar(0, 125, 0),cv::Scalar(18, 100, 255),cv::Scalar(50, 50, 50)};
    //std::vector<cv::Scalar> colors={};
    unsigned int arrayGreen[MAXLIGHT]={0};  //200ms
    unsigned int arrayRed[MAXLIGHT]={0};

    unsigned int arrayGreenL[MAXLIGHT] = {0};  //200ms
    unsigned int arrayRedL[MAXLIGHT] = {0};
    unsigned int arrayGreenM[MAXLIGHT] = {0};  //200ms
    unsigned int arrayRedM[MAXLIGHT] = {0};
    unsigned int arrayGreenR[MAXLIGHT] = {0};  //200ms
    unsigned int arrayRedR[MAXLIGHT] = {0};


    int redlight;
    int greenlight;
    int yellowlight;
    LightData lightDatas;


    int resize_w=640;
    int resize_h=480;
    int Original_w = 640;
    int Original_h = 480;
    float score_thresh = 0.4;
    float iou_thresh = 0.05;
    float AreaMul=2.5;
    bool half_=0;
    std::vector<float> pad_info;
    image_transport::Subscriber itSub;
    cv::Mat img;
    ros::Subscriber m_sub;
    ros::Publisher pub;
    ros::Publisher pubversion;
    std_msgs::Header header;
    std_msgs::Header gpsheader;

    ////////////////old///////////////////////////////////////////
    int m_runningmode;
    bool bdebug;
    std::string updatelog;
    ros::NodeHandle m_handle;
    bool restrictdis;
    image_transport::Publisher pub_camera;
    ros::Publisher    pub_light;
    ros::Publisher    pub_lights;
    long timecnt;
    int device_index;
    int image_width;
    int image_height;
    std::string frame_id;
    sFixedGpsPoint  m_FixedGpsPoint;
    common_msgs::sensorgps   m_CurrentGps;
    ros::Subscriber	sub_gps,sub_actuator,sub_app;
    ros::Subscriber sub_globalplanning;
    IplImage*       pFrameImg;
    IplImage*       pFrameIn;
    bool            offline;
    std::string     videopath;
    std::string     cnnpath;
    std::string     cam_IP;
    double          lightdis;
    int             frame_rate;
    bool            record;
    bool            cameradebug;
    int             roiwidth;
    int             roiheight;
    int             topx,topy;
    int             minarea,maxarea;
    double          greenscore,redscore,minfactor;
    LightData       stTrafficLight;
    // ros::Publisher  pub_light;
    CvVideoWriter*videowriter;
    //坐标转换
    CalculateDis calculate;
    common_msgs::sensorstatus camera_status;
    ros::Publisher   pub_camerastatus;
    common_msgs::actuator m_actuatorMsg;
    std::string filedirectory;
    std::string m_routemap;
    ////////////////old///////////////////////////////////////////


    int traffic_num = 0;
    Light last_lightM;
    Light last_lightL;
    Light last_lightR;
    int last_lightMflag = 0;
    int last_lightLflag = 0;
    int last_lightRflag = 0;
    float history_iou=0.1;
    bool Distancelimit=false;
    std::string stoppointpath;
    std::string collectionpath="/data/hc/collection/";
    std::string name;
    int turnLight=0;
    int age=4;
    int L2S = 0;

//    std::string city="beijing";
    std::string city="suzhou";
    bool savegreenlight=true;


    //////  闪烁识别   //////
    bool flagstart = 0;
    std::vector<unsigned int> twinkleblack = {0,0,0,0,0,0,0,0,0,0,0,0,0,0}; //14
    std::vector<unsigned int> twinklegreen = {0,0,0,0,0,0,0,0,0,0,0,0,0,0}; // 14
    int trigger = 0;
    bool twinkle = 0;
    bool twinklerecognition=true;
    bool abnormaldata=true;
    ros::Publisher  pub_lighttwinkle;
    //////  闪烁识别   end //////


    //////  读秒识别   //////
    ////// 优先级高于闪烁识别  //////
    bool  ReadSecondstart = 0;
    std::vector<unsigned int> ReadSecondNum = {0,0,0,0,0,0};  //200ms
    std::vector<unsigned int> ReadSecond = {0,0,0,0,0,0};  //200ms
    //std::vector<unsigned int> twinklegreen = {0,0,0,0,0,0,0,0,0,0,0,0};
    std::vector<std::string> NumClassname = {"other","1","2","3","4","5","6","7","8","9","twonum","green","back"};

    int linewidth = 3;
    int hw = 15;
    int ww = 18;
    int lefttopx = 476;
    int lefttopy = 30;
    int twowidth =8;
    std::vector<cv::Scalar> numbool ={cv::Scalar(30,30,30),cv::Scalar(150,200,10)};
    std::vector<std::vector<cv::Point>> linesets = {{cv::Point(lefttopx+linewidth,lefttopy),cv::Point(lefttopx+ww-linewidth,lefttopy)},
                                                    {cv::Point(lefttopx+ww,lefttopy+linewidth),cv::Point(lefttopx+ww,lefttopy+hw -linewidth)},
                                                    {cv::Point(lefttopx+ww,lefttopy+hw +linewidth),cv::Point(lefttopx+ww,lefttopy+ hw*2 -linewidth)},
                                                    {cv::Point(lefttopx+linewidth,lefttopy + hw*2),cv::Point(lefttopx+ww-linewidth,lefttopy+ hw*2)},
                                                    {cv::Point(lefttopx,lefttopy + hw*2-linewidth ),cv::Point(lefttopx,lefttopy+ hw+linewidth)},
                                                    {cv::Point(lefttopx,lefttopy+linewidth),cv::Point(lefttopx,lefttopy+ hw-linewidth)},
                                                    {cv::Point(lefttopx+linewidth,lefttopy+ hw),cv::Point(lefttopx+ww-linewidth,lefttopy+ hw)}};
    std::vector<std::vector<cv::Point>> linesetstwo = {{cv::Point(lefttopx-twowidth,lefttopy + hw*2-linewidth ),cv::Point(lefttopx-twowidth,lefttopy+ hw+linewidth)},
                                                       {cv::Point(lefttopx-twowidth,lefttopy+linewidth),cv::Point(lefttopx-twowidth,lefttopy+ hw-linewidth)}};

    std::vector<std::vector<int>> numbersets = {{1, 1, 1, 1, 1, 1, 0},//#0
                                                {0,1,1,0,0,0,0},  //#1
                                                {1,1,0,1,1,0,1},  //#2
                                                {1,1,1,1,0,0,1},  //#3
                                                {0,1,1,0,0,1,1},  //#4
                                                {1,0,1,1,0,1,1},  //#5
                                                {1,0,1,1,1,1,1},  //#6
                                                {1,1,1,0,0,0,0},  //#7
                                                {1,1,1,1,1,1,1},  //#8
                                                {1,1,1,1,0,1,1}}; //#9

    ////////  读秒识别   end //////


    ////////two image ///////////////////
    bool Changesize=true;


};





#endif //RESNET_TRAFFICLIGHT_H


