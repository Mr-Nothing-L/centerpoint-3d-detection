//
// Created by root on 5/23/22.
//

#include "trafficlight.h"

int majorityElement(std::vector<unsigned int>& nums) {

    int majority = 0;
    int cnt = 0;
    std::unordered_map<int, int> counts;
    for (int num : nums) {
        ++counts[num];
        if (counts[num] > cnt) {
            majority = num;
            cnt = counts[num];
        }
    }
    return majority;
}




trafficlight::trafficlight(ros::NodeHandle handle, std::string weight_path, int INPUT_H ,int INPUT_W,int OUTPUT_SIZE,
                           std::string recognitionNumpath,int Num_INPUT_H,int Num_INPUT_W,int Num_OUTPUT_SIZE,std::string coco_path,
                           std::string yolo_weight) : classmodel(weight_path,INPUT_H ,INPUT_W,OUTPUT_SIZE), classNummodel(recognitionNumpath,Num_INPUT_H, Num_INPUT_W,Num_OUTPUT_SIZE),
                           detector(coco_path, yolo_weight) {
    //构造函数初始化UDP端口
    m_runningmode = 1;
    updatelog = "null";
    bdebug = true;
    m_handle = handle;

    device_index = 0;
    image_width = 1280;//1920
    image_height = 720;//1020
    frame_id = "usbcamera0";
    roiheight = 720;
    roiwidth = 480;
    topx = 0;
    topy = 0;
    videopath = "/home/zhuxuekui/1.avi";
    record = false;
    offline = false;
    restrictdis = false;
    minarea = 160;
    maxarea = 5000;
    greenscore = 0.99;
    redscore = 0.99;
    minfactor = 0.3;

    std::string node_name = ros::this_node::getName(); //获取节点名称

    m_handle.param(node_name + "/device_index", device_index, device_index);
    m_handle.param(node_name + "/image_width", image_width, image_width);
    m_handle.param(node_name + "/image_height", image_height, image_height);
    m_handle.param(node_name + "/frame_id", frame_id, frame_id);
    m_handle.param(node_name + "/topx", topx, topx);
    m_handle.param(node_name + "/topy", topy, topy);
    m_handle.param(node_name + "/roiheight", roiheight, roiheight);
    m_handle.param(node_name + "/roiwidth", roiwidth, roiwidth);
    m_handle.param(node_name + "/minarea", minarea, minarea);
    m_handle.param(node_name + "/maxarea", maxarea, maxarea);
    m_handle.param(node_name + "/greenscore", greenscore, greenscore);
    m_handle.param(node_name + "/redscore", redscore, redscore);
    m_handle.param(node_name + "/minfactor", minfactor, minfactor);

    m_handle.param(node_name + "/offline", offline, offline);
    m_handle.param(node_name + "/record", record, record);
    m_handle.param(node_name + "/videopath", videopath, videopath);
    m_handle.param(node_name + "/cameradebug", bdebug, bdebug);
    m_handle.param(node_name + "/restrictdis", restrictdis, restrictdis);
    m_handle.param(node_name + "/Distancelimit", Distancelimit, Distancelimit);
    m_handle.param(node_name + "/stoppointpath", stoppointpath, stoppointpath);
    m_handle.param(node_name + "/collectionpath", collectionpath, collectionpath);
    m_handle.param(node_name + "/city", city, city);
    m_handle.param(node_name + "/savegreenlight", savegreenlight, savegreenlight);
    m_handle.param(node_name + "/twinklerecognition", twinklerecognition, twinklerecognition);
    m_handle.param(node_name + "/abnormaldata", abnormaldata, abnormaldata);
    m_handle.param(node_name + "/age", age, age);
    uid_t uid = geteuid();
    struct passwd *pw = getpwuid(uid);
    std::string username = "";
    std::string mapname = "";
    m_routemap = "";
    if (pw) {
        username = pw->pw_name;
    }
    if (username != "") {
        m_routemap = "/home/" + username + "/enjoydriving/mapfiles/";
    } else {
        m_routemap = "/home/buu/enjoydrving/mapfiles/";
    }
    //////////////////////start 0930 ////////////////////////////////
    //if (0 != access(collectionpath.c_str(), 0)) {
    //    std::string command1;
    //    command1 = "mkdir -p " + collectionpath +"/recognition";
    //    system(command1.c_str());
    //    std::string command2;
    //    command2 = "mkdir -p " + collectionpath +"/detector";
    //    system(command2.c_str());
    //    for(int i=0;i<NumClassname.size();i++){
    //        std::string command3;
    //        command3 = "mkdir -p " + collectionpath +"/recognitionNum/" +NumClassname[i];
    //        system(command3.c_str());
    //    }
    //}

    std::string recognitionfilepath = collectionpath +"/recognition";
    if (0 != access(recognitionfilepath.c_str(), 0)) {
        std::string command1;
        command1 = "mkdir -p " + recognitionfilepath;
        system(command1.c_str());
    }
    std::string detectorfilepath = collectionpath +"/detector";
    if (0 != access(detectorfilepath.c_str(), 0)) {
        std::string command1;
        command1 = "mkdir -p " + detectorfilepath;
        system(command1.c_str());
    }
    std::string recognitionNumfilepath = collectionpath +"/recognitionNum";
    if (0 != access(recognitionNumfilepath.c_str(), 0)) {
        std::string command1;
        command1 = "mkdir -p " + recognitionNumfilepath;
        system(command1.c_str());
    }
    //////////////////// end ///////////////////////////////////
    //获取param参数
    m_handle.param("routemap", m_routemap, m_routemap);
    filedirectory = "yuanqu1/";
    m_handle.param("filedirectory", filedirectory, filedirectory);
    //std::string fin = m_routemap + filedirectory + "param.yaml";
    std::string fin = stoppointpath;
    try {
        YAML::Node doc = YAML::LoadFile(fin);
        int traffic_num = doc["trafficnum"].as<int>();

        if (traffic_num > 0) {
            int temp_count = 0;
            for (YAML::const_iterator it = doc["traffic"].begin(); it != doc["traffic"].end(); ++it) {
                if (temp_count >= traffic_num) {
                    break;
                }
                YAML::Node tempnode = *it;
                TrafficPoint tfpoint;
                tfpoint.lon = tempnode["lon"].as<double>();
                tfpoint.lat = tempnode["lat"].as<double>();
                tfpoint.heading = tempnode["heading"].as<double>();
                tfpoint.L2S = tempnode["L2S"].as<int>();
//                std::cout << << std::endl;
                m_FixedGpsPoint.trafficpt.push_back(tfpoint);
                temp_count++;
            }
        }
    }
    catch (...) {
        std::cout << "-------------yaml is null -----------" << std::endl;
    }

    std::cout << "select point lon:  " << m_FixedGpsPoint.trafficpt.size() << " total." << std::endl;
    sub_gps = m_handle.subscribe("sensorgps", 2, &trafficlight::gpsCallback, this);
    //sub_actuator = m_handle.subscribe("actuator", 2, &trafficlight::actuatorCallback, this);
    //sub_app = m_handle.subscribe("app", 2, &trafficlight::AppMsgCallback, this);
    pub_light = m_handle.advertise<common_msgs::sensorcameralight>("cameralight", 1);
    pub_lights = m_handle.advertise<common_msgs::sensorcameralights>("cameralights", 1);
    pub_lighttwinkle = m_handle.advertise<common_msgs::sensorcameralight>("cameralighttwinkle", 1);
    pub_camerastatus = m_handle.advertise<common_msgs::sensorstatus>("usbcamera_status", 1000);
    image_transport::ImageTransport it(m_handle);
    pub_camera = it.advertise(frame_id.c_str(), 1);
    m_sub = m_handle.subscribe("/wj_camera_0", 1, &trafficlight::imageCallback, this);
    //m_sub = it.subscribe("/wj_camera_0/compressed", 1, &trafficlight::imageCallback, this);
    //m_sub = handle.subscribe( "/usbcamera0",1,&trafficlight::imageCallback, this);
    //pub = m_handle.advertise<camera::sensorcamera>("/cameraobject", 1);
    sub_globalplanning = m_handle.subscribe("/globalplanning", 2, &trafficlight::GlobalPathCallback, this);
    pubversion = m_handle.advertise <std_msgs::String>("version_5_4_0",100);// 创建发布者对象，消息队列最多缓存10条


    //paramters
    std::cout << FRED("Copyright©2022 VanJee. All rights reserved ") << std::endl;
    std::cout << FRED("version 5") << std::endl;
    std::cout << FYEL("*****usbcamera:parameters*******************") << std::endl;
    std::cout << FGRN("update_log: ") << updatelog << std::endl;
    std::cout << FGRN("output_debuginfo:") << bdebug << std::endl;
    std::cout << FGRN("device_index:") << device_index << std::endl;
    std::cout << FGRN("frame_id:") << frame_id << std::endl;
    std::cout << FYEL("*****usbcamera:parameters end***************") << std::endl;
    m_runningmode = 0;


    //cv::Mat mt = cv::imread("/data/hc/data/1.jpg");
    //std::vector <object2d> outpu;
    //auto input = detector.image_processing(mt);
    //for(int i=0;i<3;i++){
    //    detector.DoInference(input, outpu);
    //}

};

void trafficlight::imageCallback(const sensor_msgs::ImageConstPtr &tem_msg) {
    try {
        std::cout << "***********************" << std::endl;
        cv::Mat temp = cv_bridge::toCvShare(tem_msg, "bgr8")->image;
        img = temp.clone();
        //cv::resize(img,img,cv::Size(640,480));
        std::cout << "img shape: " << img.size() << std::endl;
        //cv::imwrite(collectionpath + name + + ".png", img);
        header = tem_msg->header;
        camera_status.state = 1;
        camera_status.timestamp = ros::Time::now().toSec() * 1000;
        pub_camerastatus.publish(camera_status);
        long stamp = header.stamp.toSec() * 1000;
        name = std::to_string(stamp);
    }
    catch (cv_bridge::Exception &e) {
        ROS_ERROR("Could not convert from '%s' to 'mono8'.", tem_msg->encoding.c_str());
    }
}


void trafficlight::gpsCallback(const common_msgs::sensorgps::ConstPtr &msg) {
    m_CurrentGps = *msg;
    //std::cout<<"gps lon:"<<m_CurrentGps.lon<<",lat:"<<m_CurrentGps.lat<<std::endl;
}

//接收app信息,切换园区，变换停车点，
void trafficlight::AppMsgCallback(const common_msgs::app::ConstPtr &msg) {
    int zonename = (int) msg->zonename;
    std::string s = boost::lexical_cast<std::string>(zonename);
    std::string realfile = "yuanqu" + s + "/";

    if (filedirectory != realfile && zonename > 0) {
        filedirectory = realfile;
        m_FixedGpsPoint.trafficpt.clear();
        std::string fin = m_routemap + filedirectory + "param.yaml";
        try {
            YAML::Node doc = YAML::LoadFile(fin);
            int traffic_num = doc["trafficnum"].as<int>();
            if (traffic_num > 0) {
                int temp_count = 0;
                for (YAML::const_iterator it = doc["traffic"].begin(); it != doc["traffic"].end(); ++it) {
                    if (temp_count >= traffic_num) {
                        break;
                    }
                    YAML::Node tempnode = *it;
                    TrafficPoint tfpoint;
                    tfpoint.lon = tempnode["lon"].as<double>();
                    tfpoint.lat = tempnode["lat"].as<double>();
                    tfpoint.heading = tempnode["heading"].as<double>();
                    m_FixedGpsPoint.trafficpt.push_back(tfpoint);
                    temp_count++;
                }
            }
        }
        catch (...) {
            std::cout << "-------------yaml is null -----------" << std::endl;
        }

        std::cout << "app select point lon:  " << m_FixedGpsPoint.trafficpt.size() << " total." << std::endl;
    }

}

void trafficlight::actuatorCallback(const common_msgs::actuator::ConstPtr &msg) {
    m_actuatorMsg = *msg;
}

void trafficlight::public_object(std::vector <object2d> result) {
    int objectsize = result.size();
    camera::sensorcamera objs;
    objs.header = header;
    if (objectsize < 1) {
        std::cout << "no object" << std::endl;
        objs.isvalid = 0;
    } else {
        for (int i = 0; i < objectsize; i++) {
            camera::cameraobject obj;
            object2d object = result[i];
            std::cout << object.x << " " << object.y << " " << object.w << " " << object.h << " " << object.classID
                      << " " << object.score << std::endl;
            obj.x = object.x;
            obj.y = object.y;
            obj.w = object.w;
            obj.h = object.h;
            obj.x = object.x;
            obj.id = object.id;
            obj.classID = object.classID;
            obj.score = object.score;
            objs.obj2d.push_back(obj);
        }
        objs.isvalid = 1;
    }
    pub.publish(objs);
}


bool trafficlight::CompareArea(sort_st a, sort_st b) {
    return a.value.area > b.value.area;
}

bool trafficlight::CompareXFromL2S(sort_st a, sort_st b) {
    return a.value.x > b.value.x;
}

bool trafficlight::CompareX(sort_st a, sort_st b) {
    return a.value.x < b.value.x;
}


float trafficlight::calculateIoU2d(Light historylight, Light curent) {

    int cx1 = historylight.x;
    int cy1 = historylight.y;
    int cx2 = historylight.x + historylight.w;
    int cy2 = historylight.y + historylight.h;

    int gx1 = curent.x;
    int gy1 = curent.y;
    int gx2 = curent.x + curent.w;
    int gy2 = curent.y + curent.h;

    float carea = (cx2 - cx1) * (cy2 - cy1); //C的面积
    float garea = (gx2 - gx1) * (gy2 - gy1);//G的面积

    int x1 = std::max(cx1, gx1);
    int y1 = std::max(cy1, gy1);
    int x2 = std::min(cx2, gx2);
    int y2 = std::min(cy2, gy2);
    int w = std::max(0, x2 - x1);
    int h = std::max(0, y2 - y1);
    int area = w * h;//C∩G的面积

    float iou = area / (carea + garea - area);

    return iou;
}

float trafficlight::calculateIoU1d(Light historylight, Light curent) {

    int cx1 = historylight.x;
    int cx2 = historylight.x + historylight.w;
    int gx1 = curent.x;
    int gx2 = curent.x + curent.w;
    int x1 = std::max(cx1, gx1);
    int x2 = std::min(cx2, gx2);
    float area = x2 - x1;//C∩G的面积
    float iou = area / (historylight.w + curent.w - area);
    //std::cout << "   " << iou << " " << cx1 << " " << cx2 << "s=" << historylight.area << " " << gx1 << " " << gx2
    //          << "s=" << curent.area << std::endl;
    return iou;
}
void trafficlight::boxsize(int &x,int &y)
{
    float h = resize_h; // 地图高度
    float w = resize_w; // 地图宽度
    float h_new = Original_h; // 地图高度
    float w_new = Original_w ; // 地图宽度
    x = x/w * w_new;
    y = y/h * h_new;
}

cv::Mat trafficlight::get_detector(bool Toaster = false) {

    std::vector <object2d> output;
    auto t1 = std::chrono::steady_clock::now();
    cv::Mat mt = img.clone();
    //cv::Mat mtt = img.clone();
    cv::resize(mt,mt,cv::Size(resize_w,resize_h));
    auto input = detector.image_processing(mt);
    detector.DoInference(input, output);
    auto t2 = std::chrono::steady_clock::now();
    double vox = std::chrono::duration<double, std::milli>(t2 - t1).count();
    if (Toaster) {
        return mt;
    }
    int objectsize = output.size();
    cv::Mat frame;
    bool Mflag = true;
    bool Lflag = true;
    bool Rflag = true;
    std::vector <Light> lightclassresult;
    if (bdebug) {
        printf("Detector Time %.4f ms\n", vox);
        std::cout << "####################################### " << cnt << " " << bdebug << " "<< img.size()  << std::endl;
    }

    /////////////////mid   历史帧找回/////////////////////////
    cv::Mat frameL, frameR, frameM;
    bool curlightLflag,curlightMflag,curlightRflag;
    if (last_lightMflag) {
        int y1 = std::max(0, last_lightM.y);
        int y2 = std::min(resize_h, last_lightM.y + last_lightM.h + 1);
        int x1 = std::max(0, last_lightM.x);
        //std::cout << last_lightM.y << " " << last_lightM.h << " " << last_lightM.x << " " << last_lightM.w << std::endl;
        int x2 = std::min(resize_w, last_lightM.x + last_lightM.w + 1);
//        std::cout << x1 << " " << y1 << " " << x2 << " " << y2 << std::endl;

        if(Changesize)
        {
            boxsize(x1,y1);
            boxsize(x2,y2);
        }
//        std::cout <<"last_lightM "<<  x1 << " " << y1 << " " << x2 << " " << y2 << std::endl;
        frameM = img(cv::Range(y1, y2), cv::Range(x1, x2));
        if(last_lightM.boxtype){
            cv::Mat M;
            int w = frameM.cols;
            int h = frameM.rows;
            M = cv::getRotationMatrix2D(cv::Point2f(w / 2, h / 2), 90, 1.0);  //原来图像的中心位置，角度，图像放大缩小多少  图像旋转
            double cos1 = abs(M.at<double>(0, 0));
            double sin1 = abs(M.at<double>(0, 1));
            int nw = cos1 * w + sin1 * h;
            int nh = sin1 * w + cos1 * h;
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(0, 2) += (nw / 2 - w / 2);  //代表中心点水平平移的距离 正数代表右平移
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(1, 2) += (nh / 2 - h / 2);   //代表中心点竖直平移的距离 正数代表向下平移
            warpAffine(frameM, frameM, M, cv::Size(nw, nh), cv::INTER_LINEAR, 0);
        }

    
        int classid = get_recognition(frameM);

        if (classid == 0) {
            curlightMflag = false;
            if(abnormaldata){
                cv::imwrite(collectionpath + "/recognition/"+ name + +"_M" + ".png", frameM);
            }
        }
        else{
            curlightMflag = true;
        }
        last_lightM.lighttype = classid;
        if (bdebug) {
            cv::imwrite("/data/hc/12345/" + std::to_string(cnt) + +"qM_" + std::to_string(classid) + ".png", frameM);
        }
        //std::cout << "# Mlast " << last_lightM.lighttype << " " << cnt << std::endl;
    }
    /////////////////left/////////////////////////
    if (last_lightLflag) {
        int y1 = std::max(0, last_lightL.y);
        int y2 = std::min(resize_h, last_lightL.y + last_lightL.h + 1);
        int x1 = std::max(0, last_lightL.x);
        //std::cout << object.y+object.h <<"  123456  " << object.x+object.w << std::endl;
        int x2 = std::min(resize_w, last_lightL.x + last_lightL.w + 1);
        if(Changesize)
        {
            boxsize(x1,y1);
            boxsize(x2,y2);
        }
        //std::cout << "last_lightL "<< x1 << " " << y1 << " " << x2 << " " << y2 << std::endl;
        frameL = img(cv::Range(y1, y2), cv::Range(x1, x2));

        if(last_lightL.boxtype){
            cv::Mat M;
            int w = frameL.cols;
            int h = frameL.rows;
            M = cv::getRotationMatrix2D(cv::Point2f(w / 2, h / 2), 90, 1.0);  //原来图像的中心位置，角度，图像放大缩小多少  图像旋转
            double cos1 = abs(M.at<double>(0, 0));
            double sin1 = abs(M.at<double>(0, 1));
            int nw = cos1 * w + sin1 * h;
            int nh = sin1 * w + cos1 * h;
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(0, 2) += (nw / 2 - w / 2);  //代表中心点水平平移的距离 正数代表右平移
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(1, 2) += (nh / 2 - h / 2);   //代表中心点竖直平移的距离 正数代表向下平移
            warpAffine(frameL, frameL, M, cv::Size(nw, nh), cv::INTER_LINEAR, 0);
        }


        int classid = get_recognition(frameL);
        if (classid == 0) {
            curlightLflag = false;
            if(abnormaldata){
                cv::imwrite(collectionpath + "/recognition/"+name + +"_L" + ".png", frameL);
            }
        }
        else{
            curlightLflag = true;
        }
        last_lightL.lighttype = classid;
        if (bdebug) {
            cv::imwrite("/data/hc/12345/" + std::to_string(cnt) + +"qL_" + std::to_string(classid) + ".png", frameL);
        }
        //std::cout << "# Llast " << last_lightL.lighttype << " " << cnt << std::endl;
    }
    /////////////////right/////////////////////////
    if (last_lightRflag) {
        int y1 = std::max(0, last_lightR.y);
        int y2 = std::min(resize_h, last_lightR.y + last_lightR.h + 1);
        int x1 = std::max(0, last_lightR.x);
        //std::cout << object.y+object.h <<"  123456  " << object.x+object.w << std::endl;
        int x2 = std::min(resize_w, last_lightR.x + last_lightR.w + 1);
        if(Changesize)
        {
            boxsize(x1,y1);
            boxsize(x2,y2);
        }
        //std::cout << "last_lightRflag " << x1 << " " << y1 << " " << x2 << " " << y2 << std::endl;
        frameR = img(cv::Range(y1, y2), cv::Range(x1, x2));

       if(last_lightR.boxtype){
            cv::Mat M;
            int w = frameR.cols;
            int h = frameR.rows;
            M = cv::getRotationMatrix2D(cv::Point2f(w / 2, h / 2), 90, 1.0);  //原来图像的中心位置，角度，图像放大缩小多少  图像旋转
            double cos1 = abs(M.at<double>(0, 0));
            double sin1 = abs(M.at<double>(0, 1));
            int nw = cos1 * w + sin1 * h;
            int nh = sin1 * w + cos1 * h;
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(0, 2) += (nw / 2 - w / 2);  //代表中心点水平平移的距离 正数代表右平移
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(1, 2) += (nh / 2 - h / 2);   //代表中心点竖直平移的距离 正数代表向下平移
            warpAffine(frameR, frameR, M, cv::Size(nw, nh), cv::INTER_LINEAR, 0);
        }

        int classid = get_recognition(frameR);
        if (classid == 0) {
            curlightRflag = false;
            if(abnormaldata){
                cv::imwrite(collectionpath + "/recognition/"+ name + +"_R" + ".png", frameR);
            }
        }
        else{
            curlightRflag = true;
        }
        last_lightR.lighttype = classid;
        if (bdebug) {
            cv::imwrite("/data/hc/12345/" + std::to_string(cnt) + +"qR_" + std::to_string(classid) + ".png", frameR);
        }
        //std::cout << "# Rlast " << last_lightR.lighttype << " " << cnt << std::endl;
    }
    //std::cout << "objectsize "<< objectsize << std::endl;
    float iouR = 0, iouL = 0, iouM = 0;

    for (int i = 0; i < objectsize; i++) {
       object2d object = output[i];
       int boxtype = 0;
       //if (object.classID!=9)  continue;
       if(object.h  > object.w){
           boxtype = 1;
       };
       int y1 = std::max(0, object.y);
       int y2 = std::min(resize_h, object.y + object.h + 1);
       int x1 = std::max(0, object.x);
       int x2 = std::min(resize_w, object.x + object.w + 1);
       //std::cout << "1 " << object.x << " " << object.y << " " << object.h << " " << object.w <<  " "<< object.classID <<  std::endl;
       if(Changesize)
       {
           boxsize(x1,y1);
           boxsize(x2,y2);
       }
       //std::cout <<"2 " << x1 << " " << y1 << " " << x2 << " " << y2 << std::endl;
       frame = img(cv::Range(y1, y2), cv::Range(x1, x2));

       if(boxtype){
            cv::Mat M;
            int w = frame.cols;
            int h = frame.rows;
            M = cv::getRotationMatrix2D(cv::Point2f(w / 2, h / 2), 90, 1.0);  //原来图像的中心位置，角度，图像放大缩小多少  图像旋转
            double cos1 = abs(M.at<double>(0, 0));
            double sin1 = abs(M.at<double>(0, 1));
            int nw = cos1 * w + sin1 * h;
            int nh = sin1 * w + cos1 * h;
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(0, 2) += (nw / 2 - w / 2);  //代表中心点水平平移的距离 正数代表右平移
            //std::cout << M.at<double>(0, 2) << std::endl;
            M.at<double>(1, 2) += (nh / 2 - h / 2);   //代表中心点竖直平移的距离 正数代表向下平移
            warpAffine(frame, frame, M, cv::Size(nw, nh), cv::INTER_LINEAR, 0);
        }
       int classid = get_recognition(frame);
       if (bdebug) {
           cv::imwrite(
                   "/data/hc/12345/" + std::to_string(cnt) + "_" + std::to_string(i) + "_" + std::to_string(classid) +
                   ".png", frame);
       }
       if(savegreenlight && (classid==2 || classid==4)){
           cv::imwrite(
                   "/data/hc/12345/" + std::to_string(cnt) + "_" + std::to_string(i) + "_" + std::to_string(classid) +
                   ".png", frame);
       }
       if (classid == 0) {
           if(abnormaldata){
               cv::imwrite(collectionpath + "/recognition/"+ name + "_" + std::to_string(i) + ".png", frame);
               //cv::imwrite(collectionpath + "/detector/"+ name + +"_w" + ".png", mtt);
           }
           continue;
       }
       Light temp;
       temp.x = object.x;
       temp.y = object.y;
       temp.w = object.w;
       temp.h = object.h;
       temp.area = object.h * object.w;
       temp.lighttype = classid;
       temp.boxtype = boxtype;
       lightclassresult.push_back(temp);
       object.classID = classid;
       light.push_back(object);


       if (curlightMflag) {
           iouM = calculateIoU1d(temp, last_lightM);
           //std::cout << "1234 M " << iouM << std::endl;
           if (iouM > history_iou) {
               Mflag = false;
           }
       }
       if (curlightLflag) {
           iouL = calculateIoU1d(temp, last_lightL);
           //std::cout << "1234 L " << iouM << std::endl;
           if (iouL > history_iou)
               Lflag = false;
       }
       if (curlightRflag) {
           iouR = calculateIoU1d(temp, last_lightR);
           //std::cout << "1234 R " << iouM << std::endl;
           if (iouR > history_iou)
               Rflag = false;
       }
    }

    int font_face = cv::FONT_HERSHEY_PLAIN;
    double font_scale = 1;
    int thickness = 1;

    if (Mflag && curlightMflag) {
        //std::cout << "M ***************** " << last_lightM.lighttype << std::endl;
        int y = last_lightM.y;
        lightclassresult.push_back(last_lightM);
        object2d object;
        object.x   = last_lightM.x;
        object.y   = last_lightM.y;
        object.w   = last_lightM.w;
        object.h   = last_lightM.h;
        object.classID = last_lightM.lighttype+5;
        light.push_back(object);
        if (bdebug) {
            std::string text = "M " + std::to_string(iouM);
            cv::Point origin(400, 200);
            cv::putText(mt, text, origin, font_face, font_scale, cv::Scalar(0, 255, 255), thickness, 1, 0);
        }
        //cv::rectangle(mt, cv::Rect(last_lightM.x, y, last_lightM.w, last_lightM.h), colors[last_lightM.lighttype], 2);
        //if(abnormaldata){
        //    cv::imwrite(collectionpath + "/detector/"+ name + + ".png", mtt);
        //}

    }
    if (Lflag && curlightLflag) {
        //std::cout << "L ***************** " << last_lightL.lighttype << std::endl;
        int y = last_lightL.y;
        lightclassresult.push_back(last_lightL);

        object2d object;
        object.x   = last_lightL.x;
        object.y   = last_lightL.y;
        object.w   = last_lightL.w;
        object.h   = last_lightL.h;
        object.classID = last_lightL.lighttype+5;
        light.push_back(object);


        if (bdebug) {
            std::string text = "L " + std::to_string(iouL);
            cv::Point origin(400, 250);
            cv::putText(mt, text, origin, font_face, font_scale, cv::Scalar(0, 255, 255), thickness, 1, 0);

        }
        //cv::rectangle(mt, cv::Rect(last_lightL.x, y, last_lightL.w, last_lightL.h), colors[last_lightL.lighttype], 2);
        //if(abnormaldata){
        //    cv::imwrite(collectionpath + "/detector/"+ name + + ".png", mtt);
        //}
    }
    if (Rflag && curlightRflag) {
        //std::cout << "R ***************** " << last_lightR.lighttype << std::endl;
        int y = last_lightR.y;
        lightclassresult.push_back(last_lightR);
         object2d object;
         object.x   = last_lightR.x;
         object.y   = last_lightR.y;
         object.w   = last_lightR.w;
         object.h   = last_lightR.h;
         object.classID = last_lightR.lighttype +5;
         light.push_back(object);

        if (bdebug) {
            std::string text = "R " + std::to_string(iouL);
            cv::Point origin(400, 300);
            cv::putText(mt, text, origin, font_face, font_scale, cv::Scalar(0, 255, 255), thickness, 1, 0);
        }
        //cv::rectangle(mt, cv::Rect(last_lightR.x, y, last_lightR.w, last_lightR.h), colors[last_lightR.lighttype], 2);
        //if(abnormaldata){
        //    cv::imwrite(collectionpath + "/detector/"+ name + + ".png", mtt);
        //}
    }
    std::vector <Light> result = get_light(lightclassresult, mt);
    mt = show(mt);

    //std::cout << FGRN("get_light Time: ") << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;

    if (bdebug) {
        cv::Mat datadebug ;
        cv::resize(mt,datadebug,cv::Size (320,240));
        cv::imwrite("/data/hc/data/" + std::to_string(cnt) + ".jpg", mt);
    }


    cnt++;
    frameL.release();
    frameR.release();
    frameM.release();
    //mtt.release();
    return mt;
}


void trafficlight::run() {


    int FirstToaster = 4;
    ros::Rate loop_rate(20);
    while (ros::ok()) {
        //pub.publish(msg);
        ros::spinOnce();

        //std_msgs::String msg;//先创建被发布的消息msg
        //msg.data="version 5.0.4";//可以将数据提取成字符串
        //pubversion.publish(msg);
        std::vector <object2d> output;
        if (!img.empty()) {
            /////////////////////兼容640*480和1920*1080保持图像纹理不变形 ///////
            Original_w = img.size().width;                                //
            Original_h = img.size().height;                               //
            if(img.size().width==640){                                    //
                Changesize= false;                                        //
                resize_w = 640;                                           //
                resize_h = 480;                                           //
            }                                                             //
            else{                                                         //
                Changesize= true;                                         //
                resize_w = 640;                                           //
                resize_h = 320;                                           //
            }                                                             //
            ///////////////////////////////////////////////////////////////
            //////////////////////加入GPS/////////////////////////////////////////////////////////
            double minDis = 88888.88;
            int index = 0;
            int currentindex = -1;
            int currentdirection = -1;
            int currentinterid = 0;
            int currentphaseid = 0;
            double angleErrorThre = 90;
            //std::vector<TrafficPoint>::iterator iter;
            //for (iter = m_FixedGpsPoint.trafficpt.begin(); iter != m_FixedGpsPoint.trafficpt.end(); iter++) {
            //    std::cout << "#####################" << std::endl;
            //    std::cout <<  iter->lon <<"  " <<  iter->L2S << std::endl;
            //}

            if (restrictdis) {
                std::vector<TrafficPoint>::iterator iter;
                for (iter = m_FixedGpsPoint.trafficpt.begin(); iter != m_FixedGpsPoint.trafficpt.end(); iter++) {
                    double angle = fabs(m_CurrentGps.heading - iter->heading);
                    index++;
                    if (m_CurrentGps.lon > 0) {
                        common_msgs::sensorgps tempgps;
                        tempgps.lon = iter->lon;
                        tempgps.lat = iter->lat;
                        tempgps.heading = iter->heading;
                        double dis = calculate.DisBetweenPoints(m_CurrentGps, tempgps);
                        // cout<<"real dis:"<<dis<<endl;
                        if (angle < angleErrorThre || fabs(angle - 360) < angleErrorThre) {
                            if (minDis > dis && dis > -10 && dis < 100) {
                                minDis = dis;
                                currentindex = index;
                                L2S = iter->L2S;
                            }
                        }
                    }
                }
                if(bdebug){
                    std::cout << "light dis: -------------------------" << minDis << "  " << L2S  << std::endl;
                }


            } else {
                currentindex = index;
            }
            if (currentindex == -1) {

                cv::Mat temp ;
                img.copyTo(temp);
                cv::resize(temp,temp,cv::Size(resize_w,resize_h));
                if (FirstToaster > 0) {
                    get_detector(true);
                    FirstToaster--;
                }
                cv::rectangle(temp, cv::Rect(300, 20, 150, 50), cv::Scalar(255, 255, 255), 2);
                cv::rectangle(temp, cv::Rect(300, 20, 150, 50), cv::Scalar(0, 0, 0), -1);
                cv::circle(temp, cv::Point(325, 45), 23, cv::Scalar(25, 25, 25), -1);
                cv::circle(temp, cv::Point(375, 45), 23, cv::Scalar(25, 25, 25), -1);
                cv::circle(temp, cv::Point(425, 45), 23, cv::Scalar(25, 25, 25), -1);
                cv::rectangle(temp, cv::Rect(460, 20, 50, 50), cv::Scalar(255, 255, 255), 2);
                cv::rectangle(temp, cv::Rect(460, 20, 50, 50), cv::Scalar(0, 0, 0), -1);
                cv::circle(temp, cv::Point(485, 45), 23, cv::Scalar(30, 30, 30), -1);

                //格式转换
                sensor_msgs::ImagePtr msg = cv_bridge::CvImage(header, "bgr8", temp).toImageMsg();
                //发布图像
                pub_camera.publish(msg);
                //sleep(0.05);
                common_msgs::sensorcameralight light_msg;
                light_msg.start = 0;
                light_msg.isvalid = 1;
                // light_msg.timestamp = ros::Time::now().toSec() * 1000;
                light_msg.timestamp = header.stamp.toSec()* 1000;

                pub_light.publish(light_msg);
                temp.release();
                img.release();
                //std::cout << "ssssss  " << 123456 << std::endl;
            }else{
                FirstToaster =0;
                auto start = std::chrono::system_clock::now();
                cv::Mat frame = get_detector();
                auto end = std::chrono::system_clock::now();
                std::cout << FGRN("ALL Time: ") << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
                //格式转换
                sensor_msgs::ImagePtr msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
                //发布图像
                pub_camera.publish(msg);
                frame.release();
                clear();
            }
        }
        loop_rate.sleep();
    }
}


std::vector <Light> trafficlight::get_light(std::vector <Light> lightclassresult, cv::Mat frame) {

    std::vector <sort_st> sort_array(lightclassresult.size());
    for (int i = 0; i < lightclassresult.size(); ++i) {
        sort_array[i].index = i;
        sort_array[i].value = lightclassresult[i];
    }



    sort(sort_array.begin(), sort_array.end(), CompareArea);




    std::vector<int> index;

    int lightRtype = 0;
    int lightLtype = 0;
    int lightMtype = 0;

    int lightRtypeout = 0;
    int lightLtypeout = 0;
    int lightMtypeout = 0;

    // std::cout << "12345********" << sort_array.size()<< std::endl;

    Light temp_light;
    last_lightMflag--;
    last_lightLflag--;
    last_lightRflag--;
    int light_size = 0;



    //排序选最大，再按照x从小到大排序
    if (sort_array.size() < 1) {
    } else if (sort_array.size() < 2) {
        lightMtype = sort_array[0].value.lighttype;
        last_lightMflag = age;
        last_lightM = sort_array[0].value;
        light_size = 1;
    } else if (sort_array.size() < 3) {
        if (sort_array[0].value.area > AreaMul * sort_array[1].value.area) {
            lightMtype = sort_array[0].value.lighttype;
            last_lightMflag = age;
            last_lightM = sort_array[0].value;
            light_size = 1;
        } else {
            if(L2S){
                sort(sort_array.begin(), sort_array.begin() + 2, CompareXFromL2S);
            }else{
                sort(sort_array.begin(), sort_array.begin() + 2, CompareX);
            }


            lightLtype = sort_array[0].value.lighttype;
            lightMtype = sort_array[1].value.lighttype;
            last_lightLflag = age;
            last_lightL = sort_array[0].value;
            last_lightMflag = age;
            last_lightM = sort_array[1].value;
            light_size = 2;

        }
    } else {
        if (sort_array[0].value.area > AreaMul * sort_array[1].value.area) {
            lightMtype = lightclassresult[0].lighttype;
            last_lightMflag = age;
            last_lightM = sort_array[0].value;
            light_size = 1;
        } else if (sort_array[1].value.area > AreaMul * sort_array[2].value.area) {



            if(L2S){
                sort(sort_array.begin(), sort_array.begin() + 2, CompareXFromL2S);
            }else{
                sort(sort_array.begin(), sort_array.begin() + 2, CompareX);
            }

            lightLtype = sort_array[0].value.lighttype;
            lightMtype = sort_array[1].value.lighttype;
            last_lightLflag = age;
            last_lightL = sort_array[0].value;
            last_lightMflag = age;
            last_lightM = sort_array[1].value;
            light_size = 2;
        } else {
            if(L2S){
                sort(sort_array.begin(), sort_array.begin() + 3, CompareXFromL2S);
            }else{
                sort(sort_array.begin(), sort_array.begin() + 3, CompareX);
            }

            lightLtype = sort_array[0].value.lighttype;
            lightMtype = sort_array[1].value.lighttype;
            lightRtype = sort_array[2].value.lighttype;

            last_lightLflag = age;
            last_lightL = sort_array[0].value;
            last_lightMflag = age;
            last_lightM = sort_array[1].value;
            last_lightRflag = age;
            last_lightR = sort_array[2].value;
            light_size = 3;
        }
    }


    ///////////////////////##0906#### 距离限制 ////////////////////////////

    bool Distancelimitsucceed=false;
    if (Distancelimit) {
        if (light_size > 1) {
            std::set <Light, MyCustom> ss;
            int i;
            for (i = 0; i < light_size - 1; i++) {
                for (int j = i+1; j < light_size; j++){
                    ////////////20230403///////////////////////////
                    int MaxHeightdifference = std::max(sort_array[i+1].value.h , sort_array[i].value.h);

                    if(sort_array[i].value.lighttype)
                    {
                        MaxHeightdifference = MaxHeightdifference*0.5;
                    }
                    std::cout << "gaodu: "  << MaxHeightdifference <<std::endl;
                    std::cout << "gaodu1: "<< i <<" "<< j <<"  " <<  sort_array.size()  <<std::endl;

                    ////////////////////////////////////////////////////
                    if (std::abs(float(sort_array[j].value.y) - float(sort_array[i].value.y)) < MaxHeightdifference) {
                        ss.insert(sort_array[i].value);
                        ss.insert(sort_array[j].value);
                        std::cout << "gaodu2: "<< i <<" "<< j <<std::endl;
                        Distancelimitsucceed = true;
                    }

                }
            }
            std::cout << Distancelimitsucceed <<"  " << sort_array.size() << " " << light_size <<  std::endl;
            if(!Distancelimitsucceed and sort_array.size()>light_size){
                for (i = light_size; i < sort_array.size() - 1; i++) {
                    for (int j = 0; j < light_size; j++){
                        ////////////20230403///////////////////////////
                        int MaxHeightdifference = std::max(sort_array[i+1].value.h , sort_array[i].value.h);
                        if(sort_array[i].value.lighttype)
                        {
                            MaxHeightdifference = MaxHeightdifference*0.5;
                        }
                        std::cout << "gaodu2: "  << MaxHeightdifference <<std::endl;
                        std::cout << "gaodu21: "<< i <<" "<< j <<"  " <<  sort_array.size()  <<std::endl;
                        ////////////////////////////////////////////////////
                        if (std::abs(float(sort_array[j].value.y) - float(sort_array[i].value.y)) < MaxHeightdifference) {
                            ss.insert(sort_array[i].value);
                            ss.insert(sort_array[j].value);
                            std::cout << "gaodu22: "<< i <<" "<< j <<std::endl;

                        }
                    }
                }
            }

            std::set<Light>::iterator ite1 = ss.begin();
            if (ss.size() < 1) {
            } else if (ss.size() == 1) {
            } else if (ss.size() == 2) {

                if(L2S){
                    lightMtype = ite1->lighttype;
                    last_lightM= *ite1;
                    ite1++;
                    lightLtype = ite1->lighttype;
                    last_lightL= *ite1;

                    lightRtype = 0;
                    last_lightLflag = age;
                    last_lightMflag = age;
                    last_lightRflag = 0;
                    light_size =2;
                }else{
                    lightLtype = ite1->lighttype;
                    last_lightL= *ite1;
                    ite1++;
                    lightMtype = ite1->lighttype;
                    last_lightM= *ite1;
                    lightRtype = 0;
                    last_lightLflag = age;
                    last_lightMflag = age;
                    last_lightRflag = 0;
                    light_size =2;
                }
            } else if (ss.size() == 3) {
                if(L2S){
                    lightRtype = ite1->lighttype;
                    last_lightR= *ite1;
                    ite1++;
                    lightMtype = ite1->lighttype;
                    last_lightM= *ite1;
                    ite1++;
                    lightLtype = ite1->lighttype;
                    last_lightL= *ite1;
                    last_lightLflag = age;
                    last_lightMflag = age;
                    last_lightRflag = age;
                    light_size =3;
                }
                else{
                    lightLtype = ite1->lighttype;
                    last_lightL= *ite1;
                    ite1++;
                    lightMtype = ite1->lighttype;
                    last_lightM= *ite1;
                    ite1++;
                    lightRtype = ite1->lighttype;
                    last_lightR= *ite1;
                    last_lightLflag = age;
                    last_lightMflag = age;
                    last_lightRflag = age;
                    light_size =3;
                }
            }
            //std::cout << "############################################################"<< std::endl;
            //std::cout << "### " << lightLtype << " " << lightMtype << " " << lightRtype << " " << std::endl;
        }
    }
    ///////////////////////////////////////////////////
    if(last_lightMflag<=0){
        last_lightM= temp_light;
        last_lightMflag = 0;
    }
    if(last_lightLflag<=0){
        last_lightL= temp_light;
        last_lightLflag= 0;
    }
    if(last_lightRflag<=0){
        last_lightR= temp_light;
        last_lightRflag= 0;
    }
    //左移一位
    for (int i = 0; i < MAXLIGHT - 1; ++i) {
        arrayGreenL[i] = arrayGreenL[i + 1];
        arrayRedL[i] = arrayRedL[i + 1];
        arrayGreenM[i] = arrayGreenM[i + 1];
        arrayRedM[i] = arrayRedM[i + 1];
        arrayGreenR[i] = arrayGreenR[i + 1];
        arrayRedR[i] = arrayRedR[i + 1];
    }

    //赋值最新帧
    if (lightLtype == 1 || lightLtype == 3) {
        arrayGreenL[MAXLIGHT - 1] = 0;
        arrayRedL[MAXLIGHT - 1] = 1;
    } else if (lightLtype == 2) {
        arrayGreenL[MAXLIGHT - 1] = 1;
        arrayRedL[MAXLIGHT - 1] = 0;
    } else {
        arrayGreenL[MAXLIGHT - 1] = 0;
        arrayRedL[MAXLIGHT - 1] = 0;
    }

    if (lightMtype == 1 || lightMtype == 3) {
        arrayGreenM[MAXLIGHT - 1] = 0;
        arrayRedM[MAXLIGHT - 1] = 1;
    } else if (lightMtype == 2) {
        arrayGreenM[MAXLIGHT - 1] = 1;
        arrayRedM[MAXLIGHT - 1] = 0;
    } else {
        arrayGreenM[MAXLIGHT - 1] = 0;
        arrayRedM[MAXLIGHT - 1] = 0;
    }

    if (lightRtype == 1 || lightRtype == 3) {
        arrayGreenR[MAXLIGHT - 1] = 0;
        arrayRedR[MAXLIGHT - 1] = 1;
    } else if (lightRtype == 2) {
        arrayGreenR[MAXLIGHT - 1] = 1;
        arrayRedR[MAXLIGHT - 1] = 0;
    } else {
        arrayGreenR[MAXLIGHT - 1] = 0;
        arrayRedR[MAXLIGHT - 1] = 0;
    }

    //统计最多的灯
    int sumgreenL = 0;
    int sumredL = 0;
    int sumgreenM = 0;
    int sumredM = 0;
    int sumgreenR = 0;
    int sumredR = 0;
    for (int i = 0; i < MAXLIGHT; ++i) {
        sumgreenL += arrayGreenL[i];
        sumredL += arrayRedL[i];
        sumgreenM += arrayGreenM[i];
        sumredM += arrayRedM[i];
        sumgreenR += arrayGreenR[i];
        sumredR += arrayRedR[i];
    }

    if (sumredL >= sumgreenL && sumredL > 0) {
        lightLtypeout = 1;
    } else if (sumgreenL > 0) {
        lightLtypeout = 2;
    } else {
        lightLtypeout = 0;
    }
    if (sumredM >= sumgreenM && sumredM > 0) {
        lightMtypeout = 1;
    } else if (sumgreenM > 0) {
        lightMtypeout = 2;
    } else {
        lightMtypeout = 0;
    }
    if (sumredR >= sumgreenR && sumredR > 0) {
        lightRtypeout = 1;
    } else if (sumgreenR > 0) {
        lightRtypeout = 2;
    } else {
        lightRtypeout = 0;
    }


    //////////////问题4 /////////////////////////////
    common_msgs::sensorcameralights light_msgs;
    light_msgs.timestamp = header.stamp.toSec()* 1000;

    int outlightnum = 0;
    if(lightLtypeout>0) {
        outlightnum++;
        light_msgs.leftisvalid =1;
        light_msgs.lefttype = lightLtypeout;
    }
    if(lightMtypeout>0) {
        outlightnum++;
        light_msgs.midisvalid=1;
        light_msgs.midtype = lightMtypeout;
    }
    if(lightRtypeout>0) {
        outlightnum++;
        light_msgs.rightisvalid=1;
        light_msgs.righttype = lightRtypeout;
    }
    if(light_size<outlightnum){
        light_size = outlightnum;
    }

    pub_lights.publish(light_msgs);



    ///////////////////////////////////////////

    //////  闪烁识别   //////
    int SecondNum=0;
    common_msgs::sensorcameralight lighttwinkle_msg;
    lighttwinkle_msg.start = 0;
    lighttwinkle_msg.isvalid = 1;
    lighttwinkle_msg.timestamp = ros::Time::now().toSec() * 1000;
    //cv::Mat recognitionframe = img.clone();
    cv::rectangle(frame, cv::Rect(460, 20, 50, 50), cv::Scalar(255, 255, 255), 2);
    cv::rectangle(frame, cv::Rect(460, 20, 50, 50), cv::Scalar(0, 0, 0), -1);
    cv::circle(frame, cv::Point(485, 45), 23, cv::Scalar(30, 30, 30), -1);



//    turnLight  =1;
    //auto start = std::chrono::system_clock::now();
    if(twinklerecognition){
        Light twinkle_light;
        int twinkle_lighttype = 0;
        if (turnLight == 1)     //左转
        {
            if(light_size==1){
                twinkle_lighttype = lightMtype;
                twinkle_light = last_lightM;
            }
            else{
               twinkle_lighttype = lightLtype;
               twinkle_light = last_lightL;
            }
        }
        else if (turnLight == 2)//右转，不看灯。
        {
           twinkle_lighttype = lightRtype;
           twinkle_light = last_lightR;
        }
        else                                 //直行
        {
            twinkle_lighttype = lightMtype;
            twinkle_light = last_lightM;
        }
        for (int i = 0; i < twinkleMAXLIGHT; ++i) {
            twinkleblack[i] = twinkleblack[i + 1];
            twinklegreen[i] = twinklegreen[i + 1];
        }
        if(twinkle_lighttype == 4 or twinkle_lighttype == 0){
            twinkleblack[twinkleMAXLIGHT-1] =  1;
            twinklegreen[twinkleMAXLIGHT-1]= 0;
        }
        else if(twinkle_lighttype == 2){
            twinkleblack[twinkleMAXLIGHT-1] = 0;
            twinklegreen[twinkleMAXLIGHT-1] = 1;}
        else{
            twinkleblack[twinkleMAXLIGHT-1] = 0;
            twinklegreen[twinkleMAXLIGHT-1] = 0;
        }

        int twinklegreensum = accumulate(twinklegreen.begin(),twinklegreen.end(),0);
        int twinkleblacksum= accumulate(twinkleblack.begin(),twinkleblack.end(),0);

        int twinklegreenlaster = accumulate(twinklegreen.end()-8,twinklegreen.end(),0);
        int twinklebacklaster = accumulate(twinkleblack.end()-8,twinkleblack.end(),0);


        if(twinklegreensum>twinkleMAXLIGHT-1){
            flagstart=1;
            trigger = 0;
        }
        if(twinkleblacksum>twinkleMAXLIGHT-1){
            flagstart=0;
            trigger = 0;
        }
        //////  读秒识别   //////
        ////// 优先级高于闪烁识别  //////
        for (int i = 0; i < 5; ++i) {
            ReadSecondNum[i] = ReadSecondNum[i + 1];
            ReadSecond[i] = ReadSecond[i + 1];
        }
        if(twinkle_lighttype==2){
            int y1 = std::max(0, twinkle_light.y);
            int y2 = std::min(resize_h, twinkle_light.y + twinkle_light.h + 1);
            int x1 = std::max(0, twinkle_light.x);
            //std::cout << last_lightM.y << " " << last_lightM.h << " " << last_lightM.x << " " << last_lightM.w << std::endl;
            int x2 = std::min(resize_w, twinkle_light.x + twinkle_light.w + 1);
            if(Changesize)
            {
                boxsize(x1,y1);
                boxsize(x2,y2);
            }
            
            cv::Mat  framegreen;
            if(twinkle_light.boxtype){
                int frameh = (y2-y1)/3;
                framegreen = img(cv::Range(y1+frameh, y2-frameh), cv::Range(x1-twinkle_light.w, x2+twinkle_light.w));
            }
            else{
//                int framew = (x2-x1)/3;
//                framegreen = img(cv::Range(y1, y2), cv::Range(x1+framew, x2-framew));
                  framegreen = img(cv::Range(y1, y2), cv::Range(x1, x2));
            }


            int Numtemp = get_recognitionNum(framegreen);
            //std::cout <<"############  "<<ReadSecond[5] <<"   " << Numtemp <<std::endl;
            if ((ReadSecond[5]==8 | ReadSecond[5]==7) & Numtemp==1){
                Numtemp = 7;
            }
            if ((ReadSecond[5]==10 | ReadSecond[5]==9) & Numtemp==4){
                Numtemp = 9;
            }

            ReadSecond[5]=Numtemp;






            int Num = majorityElement(ReadSecond);
            //std::cout << "1234     " <<  Num << std::endl;
            if(bdebug){
                cv::imwrite("/data/hc/1234/" + name +"_" + std::to_string(Numtemp) + ".png", framegreen);
            }
            if(abnormaldata){
                cv::imwrite(collectionpath + "/recognitionNum/"+ NumClassname[Numtemp]+"/" +name +"_" + std::to_string(Numtemp) + ".png", framegreen);
            }


            int ReadSecondNumsumtemp = accumulate(ReadSecondNum.begin(),ReadSecondNum.end(),0);
//            if (Num>=1 and Num <=9){
            if (Num>=1 and Num <=9){
                //std::cout <<"###############____________ " <<ReadSecondNumsumtemp << std::endl;
                if(ReadSecondNumsumtemp>3){
                for(int ii=0;ii<7;ii++){
                    cv::line(frame,linesets[ii][0],linesets[ii][1],numbool[numbersets[Num][ii]],linewidth);
                }}
                ReadSecondNum[5]=1;
                SecondNum = Num;
            }
            else if(Num>=10 and Num<12){
//            else if(Num>10 and Num<12){
                if(ReadSecondNumsumtemp>3){
                for(int ii=0;ii<7;ii++){
                    cv::line(frame,linesets[ii][0],linesets[ii][1],numbool[numbersets[0][ii]],linewidth);
                }
                cv::line(frame,linesetstwo[0][0],linesetstwo[0][1],numbool[1],linewidth);
                cv::line(frame,linesetstwo[1][0],linesetstwo[1][1],numbool[1],linewidth);
                }
                SecondNum = 10;
                ReadSecondNum[5]=1;
            }
            else{
                ReadSecondNum[5]=0;
            }
        }
        else{
            ReadSecondNum[5]=0;
        }
        int ReadSecondNumsum = accumulate(ReadSecondNum.begin(),ReadSecondNum.end(),0);
        if(ReadSecondNumsum>4){
            ReadSecondstart=1;
        }
        if (twinklegreensum<6 and twinkleblacksum <6){
            flagstart=0;
            trigger=0;
            ReadSecondstart =0;
        }
        if(twinklegreenlaster == twinklebacklaster and (twinklebacklaster >= 4)){
            trigger += 1;
        }
        if(!ReadSecondstart and flagstart and trigger>2)  //一个绿到黑的突变，
            twinkle =1;
        else
            twinkle =0;

        if(bdebug){
            for(int i=0;i<14;i++){
                std::cout << twinklegreen[i];
            }
            std::cout << std::endl;
            for(int i=0;i<14;i++){
                std::cout << twinkleblack[i];
            }
            std::cout << std::endl;
            std::cout <<"ReadSecondNumsum: " << ReadSecondNumsum << " trigger: "<< trigger << "  twinklegreensum: " <<
            twinklegreensum << " twinkleblacksum:  " << twinkleblacksum << " twinkle_lighttype: " << twinkle_lighttype << std::endl;
            std::cout << "------------------------------------flagstart twinkle  ReadSecondstart " << flagstart <<" " << twinkle <<" " << ReadSecondstart <<" "  << std::endl;
        }
        //bool aa = (twinklegreensum == twinkleblacksum and twinkleblacksum >= 6);
        //std::cout <<"##############################  " <<aa <<std::endl;
        if(ReadSecondstart and SecondNum>0 and ReadSecondNumsum>3){
            lighttwinkle_msg.start = SecondNum+1;}
        if(twinkle){
            lighttwinkle_msg.start = 1;
            cv::circle(frame, cv::Point(485, 45), 23, cv::Scalar(18, 200, 255), -1);
        }

        //common_msgs::sensorcameralight lighttwinkle_msg;
        //lighttwinkle_msg.start = twinkle;
        //lighttwinkle_msg.isvalid = 1;
        //lighttwinkle_msg.timestamp = ros::Time::now().toSec() * 1000;
        pub_lighttwinkle.publish(lighttwinkle_msg);
        //if(twinkle){
        //
        //}
    }



    //////  闪烁识别   end //////


    cv::Scalar lightcolorL = color[lightLtypeout];
    cv::Scalar lightcolorM = color[lightMtypeout];
    cv::Scalar lightcolorR = color[lightRtypeout];
    ////////////////////////发布结果////////////////////////////////
    common_msgs::sensorcameralight light_msg;






    light_msg.isvalid = 1;
    //light_msg.timestamp = ros::Time::now().toSec() * 1000;
    light_msg.timestamp = header.stamp.toSec()* 1000;
    //light_msg.start = lightMtypeout;
    //turnLight = m_actuatorMsg.turnLight;

    //std::cout << "____________________________" << light_msg.timestamp <<" " << m_CurrentGps.timestamp <<"  " << light_msg.timestamp -  m_CurrentGps.timestamp << std::endl;

    if (turnLight == 1)     //左转
    {
        cv::Point origin(320, 90);
        if(light_size==1){
            light_msg.start = lightMtypeout;
            cv::putText(frame, "L", origin, cv::FONT_HERSHEY_PLAIN, 1.0, lightcolorM, 2, 1, 0);
        }
        else{
            light_msg.start = lightLtypeout;
            cv::putText(frame, "L", origin, cv::FONT_HERSHEY_PLAIN, 1.0, lightcolorL, 2, 1, 0);
        }
    } else if (turnLight == 2)//右转，不看灯。
    {
        light_msg.start = lightRtypeout;
        cv::Point origin(420, 90);
        cv::putText(frame, "R", origin, cv::FONT_HERSHEY_PLAIN, 1.0, lightcolorR, 2, 1, 0);
    } else                                 //直行
    {
        light_msg.start = lightMtypeout;
        cv::Point origin(370, 90);
        cv::putText(frame, "M", origin, cv::FONT_HERSHEY_PLAIN, 1.0, lightcolorM, 2, 1, 0);
    }
    pub_light.publish(light_msg);
    /////////////////////////////// end /////////////////////////////////////////





    if (bdebug) {
        int font_face = cv::FONT_HERSHEY_PLAIN;
        double font_scale = 1;
        int thickness = 1;
        for (int i = 0; i < MAXLIGHT; ++i) {
            std::string text = "";
            text += std::to_string(arrayGreenL[i]);
            text += " ";
            text += std::to_string(arrayRedL[i]);
            text += "     ";
            text += std::to_string(arrayGreenM[i]);
            text += " ";
            text += std::to_string(arrayRedM[i]);
            text += "     ";
            text += std::to_string(arrayGreenR[i]);
            text += " ";
            text += std::to_string(arrayRedR[i]);
            cv::Point origin(10, 200 + i * 10);
            cv::putText(frame, text, origin, font_face, font_scale, cv::Scalar(0, 255, 255), thickness, 1, 0);
        }
    }



    cv::rectangle(frame, cv::Rect(300, 20, 150, 50), cv::Scalar(255, 255, 255), 2);
    cv::rectangle(frame, cv::Rect(300, 20, 150, 50), cv::Scalar(0, 0, 0), -1);
    cv::circle(frame, cv::Point(325, 45), 23, cv::Scalar(25, 25, 25), -1);
    cv::circle(frame, cv::Point(375, 45), 23, cv::Scalar(25, 25, 25), -1);
    cv::circle(frame, cv::Point(425, 45), 23, cv::Scalar(25, 25, 25), -1);
    cv::Point postion = cv::Point(425, 45);
    arrowedLine(frame, cv::Point(407, 45), cv::Point(443, 45), lightcolorR, 6, -1, 0, 0.6);
    arrowedLine(frame, cv::Point(375, 64), cv::Point(375, 25), lightcolorM, 6, -1, 0, 0.6);
    arrowedLine(frame, cv::Point(343, 45), cv::Point(307, 45), lightcolorL, 6, -1, 0, 0.6);


    //cv::Point origin(10, 200 + 10);
    //cv::putText(frame, text, origin, font_face, font_scale, cv::Scalar(0, 255, 255), thickness, 1, 0);

    return lightclassresult;
}

//
void trafficlight::GlobalPathCallback(const common_msgs::trajectorypoints::ConstPtr &msg) {

    if(msg->points.size()>0){
        turnLight =  msg->points[0].turnlight;
        //std::cout << "turnLight " << turnLight << std::endl;

    }
}

