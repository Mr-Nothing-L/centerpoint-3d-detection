#include "./detector.h"
//#include "./tracker/ObjectFusionTracking.h"




void TestClass::doinfer() {
    centerpoint.doinfer((void *)d_points, points_num, stream);
    nms_pred = centerpoint.nms_pred_;

}

int TestClass::loadData(std::string file) {
    std::fstream dataFile(file, std::ifstream::in);

    if (!dataFile.is_open()) {
        std::cout << "Can't open files: "<< file<<std::endl;
        return -1;
    }
    unsigned int len = 0;
    dataFile.seekg (0, dataFile.end);
    len = dataFile.tellg();
    dataFile.seekg (0, dataFile.beg);

    char *buffer = new char[len];
    if (buffer==NULL) {
        std::cout << "Can't malloc buffer."<<std::endl;
        dataFile.close();
        exit(EXIT_FAILURE);
    }
    dataFile.read(buffer, len);
    dataFile.close();
    pc_data = (float*)buffer;
    length = len;
 

    return 0;
}


common_msgs::sensorgps TestClass::MatchingGPS(double timestamp){
    int index=-1;
    double mind=100;
    std::cout.precision(16);
    for(int i=0;i<m_gpsVector.size();i++){
        double d = std::abs(timestamp - m_gpsVector[i].timestamp);
        if(mind>d){
            mind = d;
            index = i;
        }
    }

    common_msgs::sensorgps currentgps;

    if(index>=0){
        gps_is_available = true ;
        currentgps = m_gpsVector[index];

        double lon_car = currentgps.lon;
        double lat_car = currentgps.lat;
        LatLonToLocalXY( lon_car,  lat_car, carx, cary);

        //std::cout<<"gps lon: "<<m_CurrentGps.lon<<" lat: "<<m_CurrentGps.lat << " heading: "<< m_CurrentGps.heading <<"time: " <<m_CurrentGps.timestamp <<std::endl;
        std::cout  <<"gps_is_available  " << gps_is_available <<" " << std::abs(timestamp - m_gpsVector[index].timestamp)  << std::endl;
        m_gpsVector.erase(m_gpsVector.begin(),m_gpsVector.begin()+index+1);

    }else{
        std::cout <<"GPS timeout!!! " << m_gpsVector.size() << std::endl;
        for(int k=0; k< m_gpsVector.size();k++){

            double d = std::abs(timestamp - m_gpsVector[k].timestamp);
            std::cout<< "gpstime: " <<  m_gpsVector[k].gpstime <<" time: " << m_gpsVector[k].timestamp << " " << d << std::endl;
        }
        gps_is_available = false ;
    }
    return currentgps;
}


void TestClass::transformToAbsoluteCoordinates(float x, float y, float x_car, float y_car, float heading_car, float& x_obj, float& y_obj){
    x_obj = x_car + x*std::cos(heading_car) + y*std::sin(heading_car);
    y_obj = y_car - x*std::sin(heading_car) + y*std::cos(heading_car);

}

void TestClass::LatLonToLocalXY(double lon_car, double lat_car, float& x, float& y){
    double sin_lat1 = sin(lat_O * M_PI / 180.0);     	// sin of start lat
    double cos_lat1 = cos(lat_O * M_PI / 180.0); 	    // sec of start lat
    double square_e = e_1 * e_1;
    double square_sin_lat1 = sin_lat1 * sin_lat1;

    double R_n = R_e / (sqrt(1 - square_e * square_sin_lat1));   				// 卯酉面等效曲率半径 (lon1, lat1)
    double R_m = (R_n * (1.0 - square_e)) / (1.0 - square_e * square_sin_lat1);   	// 子午面等效曲率半径 (lon1, lat1)
    x = (lon_car - lon_O) * M_PI / 180.0 * R_n * cos_lat1;
    y = (lat_car - lat_O) * M_PI / 180.0 * R_m;

}

std::vector<std::vector<float>> rotz(float t){
    float c = cos(t);
    float s = sin(t);
    std::vector<std::vector<float>> rotate_mat = {{c,  s,  0}, {-s,  c,  0}, {0, 0,  1}};
    return rotate_mat;
}

// 回调函数，只负责数据入队
void TestClass::SubCallback_left(const sensor_msgs::PointCloud2 &msg) {
    std::lock_guard<std::mutex> lock(left_queue_mutex);
    if (left_queue.size() >= MAX_QUEUE_SIZE) {
        left_queue.pop();
    }
    left_queue.push(msg);

    long msg_timestamp = msg.header.stamp.toSec() * 1000;
    long current_timestamp = ros::Time::now().toSec() * 1000;

    left_lidar_status.state = 1;
    left_lidar_status.timestamp = current_timestamp;
    pub_leftlidarstatus.publish(left_lidar_status);
    
    if(enable_logging) {
        time_log_file << "LeftLidar Msg Time: " << msg_timestamp << std::endl;
        time_log_file << "LeftLidar Receive System Time: " << current_timestamp << std::endl;
    }
}

void TestClass::SubCallback_right(const sensor_msgs::PointCloud2 &msg) {
    std::lock_guard<std::mutex> lock(right_queue_mutex);
    if (right_queue.size() >= MAX_QUEUE_SIZE) {
        right_queue.pop();
    }
    right_queue.push(msg);

    long msg_timestamp = msg.header.stamp.toSec() * 1000;
    long current_timestamp = ros::Time::now().toSec() * 1000;

    right_lidar_status.state = 1;
    right_lidar_status.timestamp = current_timestamp;
    pub_rightlidarstatus.publish(right_lidar_status);
    
    if(enable_logging) {
        time_log_file << "RightLidar Msg Time: " << msg_timestamp << std::endl;
        time_log_file << "RightLidar Receive System Time: " << current_timestamp << std::endl;
    }
}

void TestClass::SubCallback_mid(const sensor_msgs::PointCloud2 &msg) {
    std::lock_guard<std::mutex> lock(mid_queue_mutex);
    if (mid_queue.size() >= MAX_QUEUE_SIZE) {
        mid_queue.pop();
    }
    mid_queue.push(msg);
    
    long msg_timestamp = msg.header.stamp.toSec() * 1000;
    long current_timestamp = ros::Time::now().toSec() * 1000;

    mid_lidar_status.state = 1;
    mid_lidar_status.timestamp = current_timestamp;
    pub_midlidarstatus.publish(mid_lidar_status);
    
    if(enable_logging) {
        time_log_file << "MidLidar Msg Time: " << msg_timestamp << std::endl;
        time_log_file << "MidLidar Receive System Time: " << current_timestamp << std::endl;
    }
}


// void TestClass::SubCallback_mid(const sensor_msgs::PointCloud2 &msg) {
//     //pcl::fromROSMsg(msg, mid_points);
//     mid_points_msg = msg;
//     header = msg.header;
//     mid_lidar_status.state = 1;
//     double current_timestamp = ros::Time::now().toSec() * 1000;
//     mid_lidar_status.timestamp = current_timestamp;
//     pub_midlidarstatus.publish(mid_lidar_status);
//     double timestamp =  header.stamp.toSec() * 1000;

//     ////////////////////////////////////
//     //雷达时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "MidLidar Msg Time: " << timestamp << std::endl;  
//     }
//     ///////////////////////////////////

//     ////////////////////////////////////
//     //当前时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "MidLidar Receive System Time: " << current_timestamp << std::endl;  
//     }
//     ///////////////////////////////////

//     if(usehotmap){
//         currentgps = MatchingGPS(timestamp);
//     }

//     /////////////////////////////////////////////////////////////////////////
//     pcl::PointCloud<pcl::PointXYZI> cloud2;
//     pcl::fromROSMsg(msg, cloud2);
//     pcl::PointXYZI pointsingle2;
//     pcl::PointXYZI pointsingle;
//     std::cout.precision(16);
//     std::cout << "mid  "<< timestamp << " " << cloud2.points.size() <<  std::endl;

//     for (const auto &pt : cloud2.points) {
//         if (std::isnan(pt.x)) continue;
//         // //rvizpoints转换为midpoints
//         // pointsingle.x = pt.x;
//         // pointsingle.y = pt.y;
//         // pointsingle.z = pt.z;
//         // pointsingle.intensity = pt.intensity;

//         // // 逆变换
//         // pointsingle2.x = (pointsingle.x - lidar2backT[0]) * lidar2backR[0] + (pointsingle.y - lidar2backT[1]) * lidar2backR[3] + (pointsingle.z - lidar2backT[2]) * lidar2backR[6];
//         // pointsingle2.y = (pointsingle.x - lidar2backT[0]) * lidar2backR[1] + (pointsingle.y - lidar2backT[1]) * lidar2backR[4] + (pointsingle.z - lidar2backT[2]) * lidar2backR[7];
//         // pointsingle2.z = (pointsingle.x - lidar2backT[0]) * lidar2backR[2] + (pointsingle.y - lidar2backT[1]) * lidar2backR[5] + (pointsingle.z - lidar2backT[2]) * lidar2backR[8];
//         // pointsingle2.intensity = pointsingle.intensity;
//         //坐标转换
//         if (use739) {
//             pointsingle2.x = pt.x * rotate739[0] + pt.y * rotate739[1] + pt.z * rotate739[2] + trans739[0];
//             pointsingle2.y = pt.x * rotate739[3] + pt.y * rotate739[4] + pt.z * rotate739[5] + trans739[1];
//             pointsingle2.z = pt.x * rotate739[6] + pt.y * rotate739[7] + pt.z * rotate739[8] + trans739[2];
//         } else {
//             pointsingle2.x = pt.x;
//             pointsingle2.y = pt.y;
//             pointsingle2.z = pt.z;
//         }
//         pointsingle2.intensity = pt.intensity / 255;
//         pointsingle.x =  pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + pointsingle2.z * lidar2backR[2] +  lidar2backT[0];
//         pointsingle.y =  pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + pointsingle2.z * lidar2backR[5] +  lidar2backT[1];
//         pointsingle.z =  pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + pointsingle2.z * lidar2backR[8] +  lidar2backT[2];
//         pointsingle.intensity = pointsingle2.intensity;

//         if (std::abs(pointsingle2.x) < limit_range[3] && std::abs(pointsingle2.y) < limit_range[4]) {
//             if ((pointsingle2.x <= limit_car[3] && pointsingle2.x >= limit_car[0] && fabs(pointsingle2.y) <  limit_car[4]) ||
//             fabs(pointsingle2.z) > limit_car[5] ) {
//                 continue;
//             }
//             if (pointsingle2.x > limit_cluster[0] && pointsingle2.x < limit_cluster[3] &&
//             abs(pointsingle2.y) < limit_cluster[4]  && pointsingle2.z > limit_cluster[2] && pointsingle2.z < limit_cluster[5])  {
//                 Roifitergrundchuster->points.push_back(pointsingle2);
//             }

//             if(prepoints){
//                 if(!InMap(pointsingle.x,pointsingle.y)){
//                     // std::cout << "--------------------------"<< std::endl;
//                     continue;
//                 }
//             }
//             if (pointsingle2.x > limit_polygon[0] && pointsingle2.x < limit_polygon[3] &&
//             abs(pointsingle2.y) < limit_polygon[4]) {
//                 Roifitergrund->points.push_back(pointsingle2);
//             }
//             data.push_back(pointsingle2.x);
//             data.push_back(pointsingle2.y);
//             data.push_back(pointsingle2.z);
//             data.push_back(pointsingle2.intensity);
//             data.push_back(0.0);
//             publiclidar->points.push_back(pointsingle);

//         }


//     }
    



//     //double time1 = header.stamp.toSec() * 1000;
//     //std::cout << "lidar time: " << std::setprecision(16) << time1 << std::endl;




//     /////////////////////////////////////////////////////////////////////////
// //    std::cout << "12  " <<  data.size() << " " << cloud2.size() << std::endl;
// }

// void TestClass::SubCallback_back(const sensor_msgs::PointCloud2 &msg) {
//     //pcl::fromROSMsg(msg, mid_points);
//     back_points_msg = msg;
//     back_lidar_status.state = 1;
//     back_lidar_status.timestamp = ros::Time::now().toSec() * 1000;
//     pub_backlidarstatus.publish(back_lidar_status);

//     /////////////////////////////////////////////////////////////////////////
//     pcl::PointCloud<pcl::PointXYZI> cloud2;
//     pcl::fromROSMsg(msg, cloud2);
//     pcl::PointXYZI pointsingle2;
//     pcl::PointXYZI pointsingle;
//     for (const auto &pt : cloud2.points) {
//         if (std::isnan(pt.x)) continue;
//         //坐标转换
//         pointsingle2.x = pt.x * rotate739back[0] + pt.y * rotate739back[1] + pt.z * rotate739back[2] + trans739back[0];
//         pointsingle2.y = pt.x * rotate739back[3] + pt.y * rotate739back[4] + pt.z * rotate739back[5] + trans739back[1];
//         pointsingle2.z = pt.x * rotate739back[6] + pt.y * rotate739back[7] + pt.z * rotate739back[8] + trans739back[2];
//         pointsingle2.intensity = pt.intensity / 255;
//         pointsingle.x =
//                 pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + pointsingle2.z * lidar2backR[2] +
//                 lidar2backT[0];
//         pointsingle.y =
//                 pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + pointsingle2.z * lidar2backR[5] +
//                 lidar2backT[1];
//         pointsingle.z =
//                 pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + pointsingle2.z * lidar2backR[8] +
//                 lidar2backT[2];
//         pointsingle.intensity = pointsingle2.intensity;
//         if (std::abs(pointsingle2.x) < limit_range[3] && std::abs(pointsingle2.y) < limit_range[4]) {
//             if ((pointsingle2.x <= limit_car[3] && pointsingle2.x >= limit_car[0] && fabs(pointsingle2.y) <  limit_car[4]) ||
//             fabs(pointsingle2.z) > limit_car[5]) {
//                 continue;
//             }
//             if(prepoints){
//                 if(!InMap(pointsingle.x,pointsingle.y)){
//                     continue;
//                 }
//             }
//             //cloud_pcl.points.push_back(pointsingle2);
//             data.push_back(pointsingle2.x);
//             data.push_back(pointsingle2.y);
//             data.push_back(pointsingle2.z);
//             data.push_back(pointsingle2.intensity);
//             publiclidar->points.push_back(pointsingle);
//             //std::cout << "1234567  " << std::endl;
//             //if (pointsingle2.x > -5 && pointsingle2.x < 70 && abs(pointsingle2.y) < 7) {
//             //    Roifitergrund->points.push_back(pointsingle2);
//             //}
//             //std::cout << "12  " <<  std::endl;
//         }
//     }

//     /////////////////////////////////////////////////////////////////////////
//     //    std::cout << "12  " <<  data.size() << " " << cloud2.size() << std::endl;
// }

// void TestClass::SubCallback_left(const sensor_msgs::PointCloud2 &msg) {
//     left_points_msg = msg;
//     //pcl::fromROSMsg(msg, left_points);
//     //header = msg.header;
//     left_lidar_status.state = 1;
//     double current_timestamp = ros::Time::now().toSec() * 1000;
//     left_lidar_status.timestamp = current_timestamp;
//     pub_leftlidarstatus.publish(left_lidar_status);
//     ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//     pcl::PointCloud<pcl::PointXYZI> cloud2;
//     pcl::fromROSMsg(msg, cloud2);
//     pcl::PointXYZI pointsingle2;
//     pcl::PointXYZI pointsingle;
//     double timestamp =  msg.header.stamp.toSec() * 1000;
//     std::cout.precision(16);
//     std::cout << "left  "<< timestamp << " " << cloud2.points.size() <<  std::endl;

//     ////////////////////////////////////
//     //雷达时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "LeftLidar Msg Time: " << timestamp << std::endl;  
//     }
//     ///////////////////////////////////

//     ////////////////////////////////////
//     //当前时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "LeftLidar Receive System Time: " << current_timestamp << std::endl;  
//     }
//     ///////////////////////////////////


//     for (const auto &pt : cloud2.points) {
//         if (std::isnan(pt.x))
//             continue;
//         pointsingle2.x = pt.x * rotatel[0] + pt.y * rotatel[1] + pt.z * rotatel[2] + transl[0];
//         pointsingle2.y = pt.x * rotatel[3] + pt.y * rotatel[4] + pt.z * rotatel[5] + transl[1];
//         pointsingle2.z = pt.x * rotatel[6] + pt.y * rotatel[7] + pt.z * rotatel[8] + transl[2];
//         pointsingle2.intensity = pt.intensity / 255;


//         if ((pointsingle2.x <= limit_car[3] && pointsingle2.x >= limit_car[0] && fabs(pointsingle2.y) <  limit_car[4])  ||
//         pointsingle2.z > limit_car[5]  || pointsingle2.z < limit_car[2] || std::abs(pointsingle2.x) > 40 || std::abs(pointsingle2.y) > 15) {
//             continue;
//         }

//         pointsingle.x =
//                 pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + pointsingle2.z * lidar2backR[2] +
//                 lidar2backT[0];
//         pointsingle.y =
//                 pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + pointsingle2.z * lidar2backR[5] +
//                 lidar2backT[1];
//         pointsingle.z =
//                 pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + pointsingle2.z * lidar2backR[8] +
//                 lidar2backT[2];
//         pointsingle.intensity = pointsingle2.intensity;



//         if (pointsingle2.x > limit_polygon[0] && pointsingle2.x < limit_polygon[3] &&
//         abs(pointsingle2.y) < limit_polygon[4]) {
//             Roifitergrund->points.push_back(pointsingle2);
//         }
//         if (pointsingle2.x > limit_cluster[0] && pointsingle2.x < limit_cluster[3] &&
//         abs(pointsingle2.y) < limit_cluster[4]  && pointsingle2.z > limit_cluster[2] && pointsingle2.z < limit_cluster[5])  {
//             Roifitergrundchuster->points.push_back(pointsingle2);
//         }
//         if(prepoints){
//             if(!InMap(pointsingle.x,pointsingle.y)){
//                 continue;
//             }
//         }
//         //cloud_pcl.push_back(pointsingle2);
//         data.push_back(pointsingle2.x);
//         data.push_back(pointsingle2.y);
//         data.push_back(pointsingle2.z);
//         data.push_back(pointsingle2.intensity);
//         data.push_back(0.0);
//         publiclidar->points.push_back(pointsingle);
//     }
    
//     ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// //    std::cout << "3  " <<  data.size() << " " << cloud2.size() << std::endl;
// }

// void TestClass::SubCallback_right(const sensor_msgs::PointCloud2 &msg) {
//     right_points_msg = msg;
//     //pcl::fromROSMsg(msg, right_points);
//     //header = msg.header;
//     right_lidar_status.state = 1;
//     double current_timestamp = ros::Time::now().toSec() * 1000;
//     right_lidar_status.timestamp = current_timestamp;
//     pub_rightlidarstatus.publish(right_lidar_status);
//     ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//     pcl::PointCloud<pcl::PointXYZI> cloud2;
//     pcl::fromROSMsg(msg, cloud2);
//     pcl::PointXYZI pointsingle2;
//     pcl::PointXYZI pointsingle;

//     double timestamp =  msg.header.stamp.toSec() * 1000;
//     std::cout.precision(16);
//     std::cout << "right  "<< timestamp << " " << cloud2.points.size() <<  std::endl;

//     ////////////////////////////////////
//     //雷达时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "RightLidar Msg Time: " << timestamp << std::endl;  
//     }
//     ///////////////////////////////////

//     ////////////////////////////////////
//     //当前时间戳
//     if(time_log_file.is_open()) {       
//         time_log_file << "RightLidar Receive System Time: " << current_timestamp << std::endl;  
//     }
//     ///////////////////////////////////

//     for (const auto &pt : cloud2.points) {
//         if (std::isnan(pt.x)) continue;
//         //坐标转换
//         pointsingle2.x = pt.x * rotater[0] + pt.y * rotater[1] + pt.z * rotater[2] + transr[0];
//         pointsingle2.y = pt.x * rotater[3] + pt.y * rotater[4] + pt.z * rotater[5] + transr[1];
//         pointsingle2.z = pt.x * rotater[6] + pt.y * rotater[7] + pt.z * rotater[8] + transr[2];
//         pointsingle2.intensity = pt.intensity / 255;
//         if ((pointsingle2.x <= limit_car[3] && pointsingle2.x >= limit_car[0] && fabs(pointsingle2.y) <  limit_car[4])  ||
//         pointsingle2.z > limit_car[5] || pointsingle2.z < limit_car[2] || std::abs(pointsingle2.x) > 40 || std::abs(pointsingle2.y) > 15) {
//             continue;
//         }

//         pointsingle.x =
//                 pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + pointsingle2.z * lidar2backR[2] +
//                 lidar2backT[0];
//         pointsingle.y =
//                 pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + pointsingle2.z * lidar2backR[5] +
//                 lidar2backT[1];
//         pointsingle.z =
//                 pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + pointsingle2.z * lidar2backR[8] +
//                 lidar2backT[2];
//         pointsingle.intensity = pointsingle2.intensity;



//         if(pointsingle2.x > limit_polygon[0] && pointsingle2.x < limit_polygon[3] &&
//             abs(pointsingle2.y) < limit_polygon[4]) {
//             Roifitergrund->points.push_back(pointsingle2);
//         }
//         if(pointsingle2.x > limit_cluster[0] && pointsingle2.x < limit_cluster[3] &&
//         abs(pointsingle2.y) < limit_cluster[4]  && pointsingle2.z > limit_cluster[2] && pointsingle2.z < limit_cluster[5])  {
//             Roifitergrundchuster->points.push_back(pointsingle2);
//         }

//         if(prepoints){
//             if(!InMap(pointsingle.x,pointsingle.y)){
//                 continue;
//             }
//         }

//         //cloud_pcl.points.push_back(pointsingle2);
//         data.emplace_back(pointsingle2.x);
//         data.emplace_back(pointsingle2.y);
//         data.emplace_back(pointsingle2.z);
//         data.emplace_back(pointsingle2.intensity);
//         data.emplace_back(0.0);
//         publiclidar->points.emplace_back(pointsingle);



//     }
//     ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// //    std::cout << "132  " <<  data.size() << " " << cloud2.size() << std::endl;
// }

// 添加一个私有辅助函数来处理公共的过滤逻辑
bool TestClass::filterPoint(const pcl::PointXYZI& pointsingle2, const pcl::PointXYZI& pointsingle) {
    // 车体过滤
    if ((pointsingle2.x <= limit_car[3] && pointsingle2.x >= limit_car[0] && 
         fabs(pointsingle2.y) < limit_car[4]) || fabs(pointsingle2.z) > limit_car[5]) {
        return false;
    }

    // cluster区域点云
    if (pointsingle2.x > limit_cluster[0] && pointsingle2.x < limit_cluster[3] &&
        abs(pointsingle2.y) < limit_cluster[4] && pointsingle2.z > limit_cluster[2] && 
        pointsingle2.z < limit_cluster[5]) {
        Roifitergrundchuster->points.push_back(pointsingle2);
    }

    // 预处理点云
    if (prepoints) {
        if (!InMap(pointsingle.x, pointsingle.y)) {
            return false;
        }
    }

    // polygon区域点云
    if (pointsingle2.x > limit_polygon[0] && pointsingle2.x < limit_polygon[3] &&
        abs(pointsingle2.y) < limit_polygon[4]) {
        Roifitergrund->points.push_back(pointsingle2);
    }

    return true;
}

void TestClass::processPointCloud(const pcl::PointCloud<pcl::PointXYZI>& cloud, const std::string& lidar_type) {
    pcl::PointXYZI pointsingle2;
    pcl::PointXYZI pointsingle;
    
    for (const auto& pt : cloud.points) {
        if (std::isnan(pt.x)) continue;

        if (lidar_type == "mid") {
            // 中间雷达的坐标转换
            if (use739) {
                pointsingle2.x = pt.x * rotate739[0] + pt.y * rotate739[1] + pt.z * rotate739[2] + trans739[0];
                pointsingle2.y = pt.x * rotate739[3] + pt.y * rotate739[4] + pt.z * rotate739[5] + trans739[1];
                pointsingle2.z = pt.x * rotate739[6] + pt.y * rotate739[7] + pt.z * rotate739[8] + trans739[2];
            } else {
                pointsingle2.x = pt.x;
                pointsingle2.y = pt.y;
                pointsingle2.z = pt.z;
            }
            pointsingle2.intensity = pt.intensity / 255;

            pointsingle.x = pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + 
                           pointsingle2.z * lidar2backR[2] + lidar2backT[0];
            pointsingle.y = pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + 
                           pointsingle2.z * lidar2backR[5] + lidar2backT[1];
            pointsingle.z = pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + 
                           pointsingle2.z * lidar2backR[8] + lidar2backT[2];
            pointsingle.intensity = pointsingle2.intensity;

            if (std::abs(pointsingle2.x) < limit_range[3] && std::abs(pointsingle2.y) < limit_range[4]) {
                if (filterPoint(pointsingle2, pointsingle)) {
                    data.push_back(pointsingle2.x);
                    data.push_back(pointsingle2.y);
                    data.push_back(pointsingle2.z);
                    data.push_back(pointsingle2.intensity);
                    data.push_back(0.0);
                    publiclidar->points.push_back(pointsingle);
                }
            }
        } else {
            // 左右雷达的坐标转换
            const auto& rotate = (lidar_type == "left") ? rotatel : rotater;
            const auto& trans = (lidar_type == "left") ? transl : transr;
            
            pointsingle2.x = pt.x * rotate[0] + pt.y * rotate[1] + pt.z * rotate[2] + trans[0];
            pointsingle2.y = pt.x * rotate[3] + pt.y * rotate[4] + pt.z * rotate[5] + trans[1];
            pointsingle2.z = pt.x * rotate[6] + pt.y * rotate[7] + pt.z * rotate[8] + trans[2];
            pointsingle2.intensity = pt.intensity / 255;

            // 额外的范围过滤（仅用于左右雷达）
            if (std::abs(pointsingle2.x) > 40 || std::abs(pointsingle2.y) > 15 || 
                pointsingle2.z < limit_car[2]) {
                continue;
            }

            pointsingle.x = pointsingle2.x * lidar2backR[0] + pointsingle2.y * lidar2backR[1] + 
                           pointsingle2.z * lidar2backR[2] + lidar2backT[0];
            pointsingle.y = pointsingle2.x * lidar2backR[3] + pointsingle2.y * lidar2backR[4] + 
                           pointsingle2.z * lidar2backR[5] + lidar2backT[1];
            pointsingle.z = pointsingle2.x * lidar2backR[6] + pointsingle2.y * lidar2backR[7] + 
                           pointsingle2.z * lidar2backR[8] + lidar2backT[2];
            pointsingle.intensity = pointsingle2.intensity;

            if (filterPoint(pointsingle2, pointsingle)) {
                data.push_back(pointsingle2.x);
                data.push_back(pointsingle2.y);
                data.push_back(pointsingle2.z);
                data.push_back(pointsingle2.intensity);
                data.push_back(0.0);
                publiclidar->points.push_back(pointsingle);
            }
        }
    }
}


void TestClass::GpsCallback(const common_msgs::sensorgps::ConstPtr &msg) {
    //
    common_msgs::sensorgps  m_CurrentGps;
    m_CurrentGps = *msg;
    std::cout.precision(16) ;
    std::cout<<"*gps lon: "<<m_CurrentGps.lon<<" lat: "<<m_CurrentGps.lat << " heading: "<< m_CurrentGps.heading <<"time: " <<m_CurrentGps.timestamp <<std::endl;
    std::cout<< "*gpstime: " <<m_CurrentGps.gpstime   <<" time: " <<m_CurrentGps.timestamp <<std::endl;
    m_gpsVector.emplace_back(m_CurrentGps);
    if(m_gpsVector.size()>100){
        m_gpsVector.erase(m_gpsVector.begin(),m_gpsVector.end()-100);
    }


}




void TestClass::pclToArray() {
    // points_size = data.size() / 4;
    // std::cout << "-------------- points_size: " << points_size << std::endl;

    length = data.size();
//    pcl::PointCloud<pcl::PointXYZI>::Ptr fitergrundVoxel(new pcl::PointCloud<pcl::PointXYZI>);
//    pcl::VoxelGrid<pcl::PointXYZI> filter; //体素栅格下采样对象
//    filter.setInputCloud(publiclidar);
//    filter.setLeafSize(0.1, 0.1, 0.1); // 体素大小 0.2 m
//    filter.filter(*fitergrundVoxel);
    //sensor_msgs::PointCloud2 msg;
    //pcl::toROSMsg(cloud_pcl, msg);
    //msg.header = header;
    //msg.header.frame_id = "car";
    //pub_filerground.publish(msg);
    //std::cout << "cloud_pcl:  "  << cloud_pcl.size() << std::endl;
    pc_data = data.data();
    //delete[] data;
}




std::vector<std::vector<std::vector<float>>> TestClass::Boxes_to_corners_3d(std::vector<Bndbox> box) {
    /*
     7 --------- 4
    /|      -->/ |
    6 -------- 5 .
    | |        | |
    . 3 -------- 0
    |/         |/
    2 -------- 1
    Args:
        boxes3d:  (N, 7) [x, y, z, dx, dy, dz, heading], (x, y, z) is the box center
    Returns:
    */
    std::vector<std::vector<std::vector<float>>> corners3d;
    for (std::size_t i = 0; i < box.size(); i++) {
        std::vector<std::vector<float>> box_corners;
        //std::cout << box[i][0] << ", "<< box[i][1] << ", "<<box[i][2]<< ", " <<box[i][3]<< ", " <<box[i][4]<< ", " <<box[i][5]<< ", " <<box[i][6] <<std::endl;
        float l =  box[i].l;
        float w =  box[i].w;
        float h =  box[i].h;
        //std::cout << i << " "<< box[i].x <<" "<< box[i].y << " " << box[i].z <<std::endl;
        std::vector<float> position = {box[i].x, box[i].y, box[i].z};
        std::vector<std::vector<float>> R = rotz(1.5* M_PI -box[i].rt);
        //std::vector<std::vector<float>> R = rotz(box[i].rt);
        std::vector<std::vector<float>> corners = {
                {l / 2,  w / 2,  -h / 2},
                {l / 2,  -w / 2, -h / 2},
                {-l / 2, -w / 2, -h / 2},
                {-l / 2, w / 2,  -h / 2},
                {l / 2,  w / 2,  h / 2},
                {l / 2,  -w / 2, h / 2},
                {-l / 2, -w / 2, h / 2},
                {-l / 2, w / 2,  h / 2}
        };
        for (int n = 0; n < 8; n++) {
            std::vector<float> box_corner;
            for (int m = 0; m < 3; m++) {
                float temp = R[0][m] * corners[n][0] + R[1][m] * corners[n][1] + R[2][m] * corners[n][2] + position[m];
                //std::cout << i <<" " << n << " "<< m << temp << " "<< std::endl;;
                box_corner.emplace_back(temp);
            }
            //std::cout << std::endl;
            box_corners.emplace_back(box_corner);
        }
        corners3d.emplace_back(box_corners);
    }
    return corners3d;
}


pcl::PointCloud<pcl::PointXYZI>::Ptr
TestClass::get_gtpointout(pcl::PointCloud<pcl::PointXYZI>::Ptr pt,std::vector<bool> flagscluster) {
    if (corners3d.size() <= 0) return pt;
    std::vector<std::vector<float>> thresholds;
    //std::cout << "bboxes: "<< det.size() << std::endl;
    for (int i = 0; i < corners3d.size(); i++) {
        if (flagscluster[i] && nms_pred[i].x > limit_cluster[0] - 8 && nms_pred[i].x < limit_cluster[3] + 8 &&
            abs(nms_pred[i].y) < limit_cluster[4] + 3) {
            auto point = corners3d[i];
            float minx = point[0][0];
            float miny = point[0][1];
            float minz = point[0][2];
            float maxx = point[0][0];
            float maxy = point[0][1];
            float maxz = point[0][2];
            for (int j = 1; j < 8; j++) {
                if (point[j][0] < minx) minx = point[j][0];
                if (point[j][0] > maxx) maxx = point[j][0];
                if (point[j][1] < miny) miny = point[j][1];
                if (point[j][1] > maxy) maxy = point[j][1];
                if (point[j][2] < minz) minz = point[j][2];
                if (point[j][2] > maxz) maxz = point[j][2];
            }
            minx = minx - 0.1;
            miny -= 0.1;
            maxx += 0.1;
            maxy += 0.1;
            //std::cout <<"thresholds: " << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
            //std::cout << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
            thresholds.push_back({minx, miny, minz, maxx, maxy, maxz});
        }
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr rets(new pcl::PointCloud<pcl::PointXYZI>);
    for (int i = 0; i < pt->size(); i++) {
        bool flag = true;
        for (int j = 0; j < thresholds.size(); j++) {
            if ((pt->points[i].x > thresholds[j][0]) && (pt->points[i].x < thresholds[j][3]) &&
                (pt->points[i].y > thresholds[j][1]) && (pt->points[i].y < thresholds[j][4])) {
                flag = false;
                break;
            }
        }
        if (flag) {
            //std::cout << "z:  " << pt->points[i].z <<" " << limit_range[2]<<std::endl;
            rets->points.emplace_back(pt->points[i]);
        }
    }
    //std::cout <<"rets: " << rets->size() <<"  " <<  thresholds.size() << std::endl;
    return rets;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr
TestClass::get_gtpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt) {
    if (corners3d.size() <= 0) return pt;
    std::vector<std::vector<float>> thresholds;
    //std::cout << "bboxes: "<< det.size() << std::endl;
    for (int i = 0; i < corners3d.size(); i++) {
        auto point = corners3d[i];
        float minx = point[0][0];
        float miny = point[0][1];
        float minz = point[0][2];
        float maxx = point[0][0];
        float maxy = point[0][1];
        float maxz = point[0][2];
        for (int j = 1; j < 8; j++) {
            if (point[j][0] < minx) minx = point[j][0];
            if (point[j][0] > maxx) maxx = point[j][0];
            if (point[j][1] < miny) miny = point[j][1];
            if (point[j][1] > maxy) maxy = point[j][1];
            if (point[j][2] < minz) minz = point[j][2];
            if (point[j][2] > maxz) maxz = point[j][2];
        }
        minx = minx - 0.1;
        miny -= 0.1;
        maxx += 0.1;
        maxy += 0.1;
        std::cout <<"thresholds: " << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
        thresholds.push_back({minx, miny, minz, maxx, maxy, maxz});
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr rets(new pcl::PointCloud<pcl::PointXYZI>);
    for (int i = 0; i < pt->size(); i++) {

        for (int j = 0; j < thresholds.size(); j++) {
            if ((pt->points[i].x > thresholds[j][0]) && (pt->points[i].x < thresholds[j][3]) &&
                (pt->points[i].y > thresholds[j][1]) && (pt->points[i].y < thresholds[j][4])) {
                rets->points.emplace_back(pt->points[i]);
            }
        }
    }
    //std::cout << rets.size() << std::endl;
    return rets;
}

std::vector<Boxangle>
TestClass::convertToPolarCoordinates(const std::vector<std::vector<std::pair<double, double>>> &vertices) {
    std::vector<Boxangle> polar_vertices;
    for (const auto &vertices_list : vertices) {
        double max_angle = -M_PI / 2;
        double min_angle = M_PI / 2;
        double s = 0;
        for (const auto &vertex : vertices_list) {
            double radius = std::sqrt(vertex.first * vertex.first + vertex.second * vertex.second);
            s += radius;
            double angle = std::atan2(vertex.second, vertex.first);
            if (angle > max_angle) {
                max_angle = angle;
            }
            if (angle < min_angle) {
                min_angle = angle;
            }
        }
        polar_vertices.push_back({min_angle, max_angle, (100 - s / 4) / 100});
    }

    return polar_vertices;
}

double TestClass::calculateangleIoU(const Boxangle &box1, const Boxangle &box2) {
    double intersection_p1max = std::min(box1.max_angle, box2.max_angle);
    double intersection_p2min = std::max(box1.min_angle, box2.min_angle);
    double intersection_area = intersection_p1max - intersection_p2min;
    double union_p1max = std::max(box1.max_angle, box2.max_angle);
    double union_p2min = std::min(box1.min_angle, box2.min_angle);
    double union_area = union_p1max - union_p2min;
    double iou = intersection_area / union_area;
    return iou;
}

std::vector<bool> TestClass::nonMaxSuppression(const std::vector<Boxangle> &polar_vertices, double threshold) {
    std::vector<bool> keep(polar_vertices.size());
    std::vector<int> sorted_indices(polar_vertices.size());
    for (int i = 0; i < polar_vertices.size(); i++) {
        sorted_indices[i] = i;
    }
    std::sort(sorted_indices.begin(), sorted_indices.end(), [&](int i, int j) {
        return polar_vertices[i].score > polar_vertices[j].score;
    });
    //for (int i = 0; i < polar_vertices.size(); i++) {
    //    std::cout << sorted_indices[i] << std::endl;
    //}
    while (!sorted_indices.empty()) {
        int current_index = sorted_indices[0];

        keep[current_index] = true;

        std::vector<double> ious;
        for (int i = 1; i < sorted_indices.size(); i++) {
            int index = sorted_indices[i];
            ious.emplace_back(calculateangleIoU(polar_vertices[current_index], polar_vertices[index]));
        }

        std::vector<int> indices_to_keep;
        for (int i = 0; i < ious.size(); i++) {
            //std::cout << ious[i] << std::endl;
            if (ious[i] <= threshold) {
                indices_to_keep.emplace_back(i);
            }
        }

        std::vector<int> new_sorted_indices(indices_to_keep.size());
        for (int i = 0; i < indices_to_keep.size(); i++) {
            new_sorted_indices[i] = sorted_indices[indices_to_keep[i] + 1];
        }
        sorted_indices = new_sorted_indices;
    }

    return keep;
}


std::vector<std::vector<cv::Point2f>>
TestClass::get_polygonpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, std::vector<bool> &flags) {
    std::vector<std::vector<cv::Point2f>> boxes;
    std::vector<std::vector<float>> thresholds;
    std::vector<std::vector<float>> faxian;
    //std::vector<std::vector<cv::Point2f>> res;

    int pointlenght = pt->size();
    float mminx;
    float mminy;
    float mminz;
    float mmaxx;
    float mmaxy;
    float mmaxz;
    //std::cout << nms_pred.size()  << "," <<  corners3d.size() << "," << std::endl;
    //pcl::PointCloud<pcl::PointXYZI> publiclidar;
    std::vector<std::vector<std::pair<double, double>>> vertices;
    for (int k = 0; k < nms_pred.size(); k++) {
        if (nms_pred[k].x > -5 && nms_pred[k].x < 60 && abs(nms_pred[k].y) < 6.5) {
            flags[k] = true;
            auto point = corners3d[k];
            float minx = point[0][0];
            float miny = point[0][1];
            float minz = point[0][2];
            float maxx = point[0][0];
            float maxy = point[0][1];
            float maxz = point[0][2];
            std::vector<std::pair<double, double>> onebox4 = {{point[0][0], point[0][1]},
                                                              {point[1][0], point[1][1]},
                                                              {point[2][0], point[2][1]},
                                                              {point[3][0], point[3][1]}
            };
            vertices.emplace_back(onebox4);
            for (int j = 1; j < 8; j++) {
                if (point[j][0] < minx) minx = point[j][0];
                if (point[j][0] > maxx) maxx = point[j][0];
                if (point[j][1] < miny) miny = point[j][1];
                if (point[j][1] > maxy) maxy = point[j][1];
                if (point[j][2] < minz) minz = point[j][2];
                if (point[j][2] > maxz) maxz = point[j][2];
            }
            minx = minx - 0.1;
            miny -= 0.1;
            maxx += 0.1;
            maxy += 0.1;
            maxz += 0.1;
            minz += 0.2;
            if (k == 0) {
                mminx = minx;
                mminy = miny;
                mmaxx = maxx;
                mmaxy = maxy;
                mminz = minz;
                mmaxz = maxz;
            } else {
                if (mminx > minx) mminx = minx;
                if (mminy > miny) mminy = miny;
                if (mminz > minz) mminz = minz;
                if (mmaxx < maxx) mmaxx = maxx;
                if (mmaxy < maxy) mmaxy = maxy;
                if (mmaxz < maxz) mmaxz = maxz;

            }
            std::vector<float> line_point1 = {0.0, 0.0};
            std::vector<float> line_point2 = {0.0, 0.0};
            line_point1[0] = (point[0][0] + point[1][0]) / 2;
            line_point1[1] = (point[0][1] + point[1][1]) / 2;
            line_point2[0] = (point[2][0] + point[3][0]) / 2;
            line_point2[1] = (point[2][1] + point[3][1]) / 2;
            float A = line_point2[1] - line_point1[1];
            float B = line_point1[0] - line_point2[0];
            float C = (line_point1[1] - line_point2[1]) * line_point1[0] +
                      (line_point2[0] - line_point1[0]) * line_point1[1];
            float AB = sqrt(A * A + B * B);
            faxian.push_back({A, B, C, AB, nms_pred[k].w / 2});
            //abs(A * pt->points[m].x + B * pt->points[m].y + C) / AB < nms_pred[i].l/2)
            //std::cout << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
            thresholds.push_back({minx, miny, minz, maxx, maxy, maxz});
        } else {
            flags[k] = false;
        }
    }
    // 示例输入数据
    std::vector<Boxangle> polar_vertices = convertToPolarCoordinates(vertices);
    // 进行非极大值  [ 41.05680815   1.08232245]]]抑制
    std::vector<bool> keep = nonMaxSuppression(polar_vertices, 0);
    //std::cout <<  thresholds.size() << "保留的框索引：";
    //for (int index : keep) {
    //    std::cout << index << " ";
    //}
    //std::cout << std::endl;

    // 创建用于可视化的点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr debug_cloud(new pcl::PointCloud<pcl::PointXYZI>);

    for (int j = 0; j < thresholds.size(); j++) {
        std::vector<cv::Point2f> cvpoints;
        //std::cout << "123 " << j <<std::endl;
        //std::cout << thresholds[j][0] << "," << thresholds[j][1] << "," << thresholds[j][3] << "," << thresholds[j][4] << std::endl;
        float pointzmin = 100;
        float pointzmax = -100;
        for (int m = 0; m < pointlenght;) {
            if ((pt->points[m].x > mminx) && (pt->points[m].x < mmaxx) && (pt->points[m].y > mminy) &&
                (pt->points[m].y < mmaxy) && (pt->points[m].z > mminz) &&
                (pt->points[m].z < mmaxz)) {
                if ((pt->points[m].x > thresholds[j][0]) && (pt->points[m].x < thresholds[j][3]) &&
                    (pt->points[m].y > thresholds[j][1]) && (pt->points[m].y < thresholds[j][4]) &&
                    (pt->points[m].z > thresholds[j][2]) && (pt->points[m].z < thresholds[j][5]) &&
                    abs(faxian[j][0] * pt->points[m].x + faxian[j][1] * pt->points[m].y + faxian[j][2]) / faxian[j][3] <
                    faxian[j][4]) {
                    cv::Point2f temp_pt;
                    temp_pt.x = pt->points[m].x;
                    temp_pt.y = pt->points[m].y;
                    cvpoints.emplace_back(temp_pt);
                    if (pt->points[m].z < pointzmin) pointzmin = pt->points[m].z;
                    if (pt->points[m].z > pointzmax) pointzmax = pt->points[m].z;
                    pt->points[m] = pt->points[pointlenght - 1];
                    pointlenght--;
                } else {
                    m++;
                }
            } else {
                pt->points[m] = pt->points[pointlenght - 1];
                pointlenght--;
            }
        }

        // 计算边界框中心到雷达原点的距离
        float box_center_x = (thresholds[j][0] + thresholds[j][3]) / 2;
        float box_center_y = (thresholds[j][1] + thresholds[j][4]) / 2;
        float distance_to_origin = std::sqrt(box_center_x * box_center_x + box_center_y * box_center_y);

        // 修改判断条件
        bool is_near_origin = distance_to_origin <= 15.0;  // 5m范围内
        bool height_condition = is_near_origin || (pointzmin - thresholds[j][2] <= 0.7);


        //std::cout <<j << " " << pointzmax << " pointzmin: " << pointzmin<< "  " <<  thresholds[j][2]<< "  "  <<  thresholds[j][5] <<std::endl;
        if (cvpoints.size() < 5 || (pointzmax - pointzmin) < 0.2 || (keep[j] && !height_condition)) {
        // if (cvpoints.size() < 5 || (pointzmax - pointzmin) < 0.2 ) {
            std::cout << "Box " << j << " filtered out. Reason: ";
            if (cvpoints.size() < 5) std::cout << "Too few points (" << cvpoints.size() << "). ";
            if ((pointzmax - pointzmin) < 0.2) std::cout << "Z range too small (" << pointzmax - pointzmin << "). ";
            if (keep[j] && !height_condition) {
                if (is_near_origin) {
                    std::cout << "Near origin, but other conditions not met. ";
                } else {
                    std::cout << "Bottom too high (" << pointzmin - thresholds[j][2] << ") and not near origin. ";
                }
            }
            std::cout << std::endl;
        //if (cvpoints.size() < 2 || (pointzmax - pointzmin) < 0.3) {
            //printf("---------------------------------------");
            // std::cout <<j << " " << pointzmax << " pointzmin: " << pointzmin<< "  " <<  thresholds[j][2]<< "  "  <<  thresholds[j][5] << "cv_points:"<< cvpoints.size() << std::endl;
            std::vector<cv::Point2f> hull = {cv::Point2f(0, 0)};
            boxes.emplace_back(hull);
            continue;
        }
        //std::cout <<"pointlenght " << pointlenght << std::endl;
        //nms_pred
        std::vector<cv::Point2f> hull;
        cv::convexHull(cvpoints, hull);
        //////////////////// polygonboxes ////////////////////
        boxes.emplace_back(hull);

        // 将cvpoints转换为PCL点云以便可视化
        for(const auto& point : cvpoints) {
            pcl::PointXYZI p;
            p.x = point.x * lidar2backR[0] + point.y * lidar2backR[1] + lidar2backT[0];
            p.y = point.x * lidar2backR[3] + point.y * lidar2backR[4] + lidar2backT[1];
            p.z = 0;  // 由于cvpoints是2D点，设置一个固定的z值
            p.intensity = j * 20;  // 不同目标使用不同的intensity值
            debug_cloud->points.push_back(p);
        }

    }
    // 发布调试点云
    if(!debug_cloud->empty()) {
        sensor_msgs::PointCloud2 debug_msg;
        pcl::toROSMsg(*debug_cloud, debug_msg);
        debug_msg.header = header;
        debug_msg.header.frame_id = "car";
        pub_polygonpoints.publish(debug_msg);
    }
    return boxes;
}

// std::vector<std::vector<cv::Point2f>>
// TestClass::get_polygonpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, std::vector<bool> &flags) {
// //std::vector<std::vector<cv::Point2f>>
// //TestClass::get_polygonpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, bool *flags){
//     std::vector<std::vector<cv::Point2f>> boxes;
//     std::vector<std::vector<float>> thresholds;
//     std::vector<std::vector<float>> faxian;
//     //std::vector<std::vector<cv::Point2f>> res;
//     int pointlenght = pt->size();
//     float mminx;
//     float mminy;
//     float mminz;
//     float mmaxx;
//     float mmaxy;
//     float mmaxz;
//     //std::cout << nms_pred.size()  << "," <<  corners3d.size() << "," << std::endl;
//     //pcl::PointCloud<pcl::PointXYZI> publiclidar;
//     std::vector<std::vector<std::pair<double, double>>> vertices;
//     for (int k = 0; k < nms_pred.size(); k++) {
//         if (nms_pred[k].x > -5 && nms_pred[k].x < 60 && abs(nms_pred[k].y) < 6.5) {
//             flags[k] = true;
//             auto point = corners3d[k];
//             float minx = point[0][0];
//             float miny = point[0][1];
//             float minz = point[0][2];
//             float maxx = point[0][0];
//             float maxy = point[0][1];
//             float maxz = point[0][2];
//             std::vector<std::pair<double, double>> onebox4 = {{point[0][0], point[0][1]},
//                                                               {point[1][0], point[1][1]},
//                                                               {point[2][0], point[2][1]},
//                                                               {point[3][0], point[3][1]}
//             };
//             vertices.emplace_back(onebox4);
//             for (int j = 1; j < 8; j++) {
//                 if (point[j][0] < minx) minx = point[j][0];
//                 if (point[j][0] > maxx) maxx = point[j][0];
//                 if (point[j][1] < miny) miny = point[j][1];
//                 if (point[j][1] > maxy) maxy = point[j][1];
//                 if (point[j][2] < minz) minz = point[j][2];
//                 if (point[j][2] > maxz) maxz = point[j][2];
//             }
//             minx = minx - 0.1;
//             miny -= 0.1;
//             maxx += 0.1;
//             maxy += 0.1;
//             maxz += 0.1;
//             minz += 0.2;
//             if (k == 0) {
//                 mminx = minx;
//                 mminy = miny;
//                 mmaxx = maxx;
//                 mmaxy = maxy;
//                 mminz = minz;
//                 mmaxz = maxz;
//             } else {
//                 if (mminx > minx) mminx = minx;
//                 if (mminy > miny) mminy = miny;
//                 if (mminz > minz) mminz = minz;
//                 if (mmaxx < maxx) mmaxx = maxx;
//                 if (mmaxy < maxy) mmaxy = maxy;
//                 if (mmaxz < maxz) mmaxz = maxz;

//             }
//             std::vector<float> line_point1 = {0.0, 0.0};
//             std::vector<float> line_point2 = {0.0, 0.0};
//             line_point1[0] = (point[0][0] + point[1][0]) / 2;
//             line_point1[1] = (point[0][1] + point[1][1]) / 2;
//             line_point2[0] = (point[2][0] + point[3][0]) / 2;
//             line_point2[1] = (point[2][1] + point[3][1]) / 2;
//             float A = line_point2[1] - line_point1[1];
//             float B = line_point1[0] - line_point2[0];
//             float C = (line_point1[1] - line_point2[1]) * line_point1[0] +
//                       (line_point2[0] - line_point1[0]) * line_point1[1];
//             float AB = sqrt(A * A + B * B);
//             faxian.push_back({A, B, C, AB, nms_pred[k].w / 2});
//             //abs(A * pt->points[m].x + B * pt->points[m].y + C) / AB < nms_pred[i].l/2)
//             //std::cout << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
//             thresholds.push_back({minx, miny, minz, maxx, maxy, maxz});
//         } else {
//             flags[k] = false;
//         }
//     }
//     // 示例输入数据
//     std::vector<Boxangle> polar_vertices = convertToPolarCoordinates(vertices);
//     // 进行非极大值  [ 41.05680815   1.08232245]]]抑制
//     std::vector<bool> keep = nonMaxSuppression(polar_vertices, 0);
//     //std::cout <<  thresholds.size() << "保留的框索引：";
//     //for (int index : keep) {
//     //    std::cout << index << " ";
//     //}
//     //std::cout << std::endl;
//     for (int j = 0; j < thresholds.size(); j++) {
//         std::vector<cv::Point2f> cvpoints;
//         //std::cout << "123 " << j <<std::endl;
//         //std::cout << thresholds[j][0] << "," << thresholds[j][1] << "," << thresholds[j][3] << "," << thresholds[j][4] << std::endl;
//         float pointzmin = 100;
//         float pointzmax = -100;
//         for (int m = 0; m < pointlenght;) {
//             if ((pt->points[m].x > mminx) && (pt->points[m].x < mmaxx) && (pt->points[m].y > mminy) &&
//                 (pt->points[m].y < mmaxy) && (pt->points[m].z > mminz) &&
//                 (pt->points[m].z < mmaxz)) {
//                 if ((pt->points[m].x > thresholds[j][0]) && (pt->points[m].x < thresholds[j][3]) &&
//                     (pt->points[m].y > thresholds[j][1]) && (pt->points[m].y < thresholds[j][4]) &&
//                     (pt->points[m].z > thresholds[j][2]) && (pt->points[m].z < thresholds[j][5]) &&
//                     abs(faxian[j][0] * pt->points[m].x + faxian[j][1] * pt->points[m].y + faxian[j][2]) / faxian[j][3] <
//                     faxian[j][4]) {
//                     cv::Point2f temp_pt;
//                     temp_pt.x = pt->points[m].x;
//                     temp_pt.y = pt->points[m].y;
//                     cvpoints.emplace_back(temp_pt);
//                     if (pt->points[m].z < pointzmin) pointzmin = pt->points[m].z;
//                     if (pt->points[m].z > pointzmax) pointzmax = pt->points[m].z;
//                     pt->points[m] = pt->points[pointlenght - 1];
//                     pointlenght--;
//                 } else {
//                     m++;
//                 }
//             } else {
//                 pt->points[m] = pt->points[pointlenght - 1];
//                 pointlenght--;
//             }
//         }

//         // 计算边界框中心到雷达原点的距离
//         float box_center_x = (thresholds[j][0] + thresholds[j][3]) / 2;
//         float box_center_y = (thresholds[j][1] + thresholds[j][4]) / 2;
//         float distance_to_origin = std::sqrt(box_center_x * box_center_x + box_center_y * box_center_y);

//         //std::cout <<j << " " << pointzmax << " pointzmin: " << pointzmin<< "  " <<  thresholds[j][2]<< "  "  <<  thresholds[j][5] <<std::endl;
//         // 修改判断条件
//         bool is_near_origin = distance_to_origin <= 15.0;  // 5m范围内
//         bool height_condition = is_near_origin || (pointzmin - thresholds[j][2] <= 0.7);


//         //std::cout <<j << " " << pointzmax << " pointzmin: " << pointzmin<< "  " <<  thresholds[j][2]<< "  "  <<  thresholds[j][5] <<std::endl;
//         // if (cvpoints.size() < 5 || (pointzmax - pointzmin) < 0.2 || (keep[j] && !height_condition)) {
//         if (cvpoints.size() < 5 || (pointzmax - pointzmin) < 0.2 ) {
//             std::cout << "Box " << j << " filtered out. Reason: ";
//             if (cvpoints.size() < 5) std::cout << "Too few points (" << cvpoints.size() << "). ";
//             if ((pointzmax - pointzmin) < 0.2) std::cout << "Z range too small (" << pointzmax - pointzmin << "). ";
//             // if (keep[j] && !height_condition) {
//             //     if (is_near_origin) {
//             //         std::cout << "Near origin, but other conditions not met. ";
//             //     } else {
//             //         std::cout << "Bottom too high (" << pointzmin - thresholds[j][2] << ") and not near origin. ";
//             //     }
//             // }
//             // std::cout << std::endl;
//         //if (cvpoints.size() < 2 || (pointzmax - pointzmin) < 0.3) {
//             //printf("---------------------------------------");
//             // std::cout <<j << " " << pointzmax << " pointzmin: " << pointzmin<< "  " <<  thresholds[j][2]<< "  "  <<  thresholds[j][5] << "cv_points:"<< cvpoints.size() << std::endl;
//             std::vector<cv::Point2f> hull = {cv::Point2f(0, 0)};
//             boxes.emplace_back(hull);
//             continue;
//         }
//         //std::cout <<"pointlenght " << pointlenght << std::endl;
//         //nms_pred
//         std::vector<cv::Point2f> hull;
//         cv::convexHull(cvpoints, hull);
//         //////////////////// polygonboxes ////////////////////
//         boxes.emplace_back(hull);
//     }
//     return boxes;
// }

void TestClass::GridPoints(pcl::PointCloud<pcl::PointXYZI> &srccloud, pcl::PointCloud<pcl::PointXYZI> &descloud,
                           GridRound gridsqu[GRIDROWS][GRIDCOLS], int direction) {
    grid_filter.gridPoints(srccloud, gridsqu, direction);
    grid_filter.seekObstacle(descloud, gridsqu, direction);
}

void TestClass::ClearGrid(GridRound gridsqu[GRIDROWS][GRIDCOLS]) {
    for (int i = 0; i < GRIDROWS; ++i) {
        for (int j = 0; j < GRIDCOLS; ++j) {
            gridsqu[i][j].c = 0;
            gridsqu[i][j].GridPointNum = 0;
//            if(gridsqu[i][j].minz < -2.3){
//                gridsqu[i][j].minz = 1000;
//            }
            gridsqu[i][j].minz = 1000;
            gridsqu[i][j].maxz = -1000;
        }
    }
}



point_cloud::CloudClusterArray TestClass::get_clusterold(std::vector<bool> flagscluster) {
    long procingtime = ros::Time::now().toSec() * 1000;
    pcl::PointCloud<pcl::PointXYZI> filtercloud;  //滤除地面后雷达数据
    grid_filter.m_type = 0;
    pcl::PointCloud<pcl::PointXYZI>::Ptr in_plane = get_gtpointout(Roifitergrundchuster,flagscluster);
    GridPoints(*in_plane, filtercloud, gridsqu, 1); //删格化前向点云

    //std::cout << "cludter2 TIME: "  << Roifitergrundchuster->points.size() << std::endl;
    //sensor_msgs::PointCloud2 msg4;
    //pcl::toROSMsg(*in_plane, msg4);
    //msg4.header = header;
    //msg4.header.frame_id = "car";
    //pub_show.publish(msg4);
    //pcl::PointCloud<pcl::PointXYZI> filtercloud2;  //滤除地面后雷达数据
    //pcl::PointXYZI  pointsingle1;
    //for (int i = 0; i <GRIDROWS; ++i)
    //{
    //    for(int j = 0; j < GRIDCOLS; ++j)
    //    {
    //        int n = gridsqu[i][j].GridPointNum;
    //        if ((n < 1))//20m*4
    //            {
    //            continue;
    //            }
    //        pointsingle1 = gridsqu[i][j].gridpoint[0];
    //        pointsingle1.z = gridsqu[i][j].minz-0.1;
    //        filtercloud2.points.push_back(pbox.lointsingle1);
    //    }
    //}
    //std::cout << "cludter2 TIME: "  << filtercloud.points.size() <<"  " << filtercloud2.points.size() << std::endl;
    //sensor_msgs::PointCloud2 msg5;
    //pcl::toROSMsg(filtercloud, msg5);
    //msg5.header = header;
    //msg5.header.frame_id = "car";
    //pub_showpointsmin.publish(msg5);

    //f2: 删格化后向点云
    ClearGrid(gridsqu);
    long procingtime2 = ros::Time::now().toSec() * 1000;
    float t_track3 = ros::Time::now().toSec() * 1000 - procingtime;
    //std::cout << green << "cludter2 TIME: " << reset << t_track3 << "ms ! "   << filtercloud.size() << std::endl;


    //f3:聚类并发布雷达点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr filter_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr filter2_cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_clustered_cloud_ptr(new pcl::PointCloud<pcl::PointXYZRGB>);
    point_cloud::Centroids centroids;
    point_cloud::CloudClusterArray cloud_clusters;
    jsk_recognition_msgs::BoundingBoxArray boundingbox_array;
    jsk_recognition_msgs::PolygonArray polygon_array;
    jsk_rviz_plugins::PictogramArray pictograms_array;
    // 设置最小聚类点数（根据实际情况调整）
    const int MIN_CLUSTER_SIZE = 20;  // 比如设置最小需要20个点
    const int MAX_CLUSTER_SIZE = 10000;  // 最大点数限制
    filter_cloud_ptr = filtercloud.makeShared();
//    filter_cloud_ptr = in_plane->makeShared();

    copyPointCloud(*filter_cloud_ptr, *filter2_cloud_ptr);
    euclidean_cluster.SegmentByDistance(filter2_cloud_ptr, colored_clustered_cloud_ptr, boundingbox_array,
                                        centroids,
                                        cloud_clusters, polygon_array, pictograms_array, m_clusterraduis);
    
    // 过滤小聚类
    point_cloud::CloudClusterArray filtered_clusters;
    filtered_clusters.header = cloud_clusters.header;
    
    for (const auto& cluster : cloud_clusters.clusters) {
        // 获取当前聚类的点云数量
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(cluster.cloud, *cluster_cloud);
        
        // 只保留点数足够多的聚类
        if (cluster_cloud->points.size() >= MIN_CLUSTER_SIZE && 
            cluster_cloud->points.size() <= MAX_CLUSTER_SIZE) {
            filtered_clusters.clusters.push_back(cluster);
        }
    }
    
    float t_track4 = ros::Time::now().toSec() * 1000 - procingtime;
    std::cout << green << "cludter TIME: " << reset << t_track4 << "ms !" << std::endl;


    filtercloud.clear();
    in_plane->clear();
    filter_cloud_ptr->clear();

    return filtered_clusters;
}


// void TestClass::dataprocess() {
//     size_t len = points_size * 4 * sizeof(float);
//     assert(len > 0);
//     //std::cout <<"        " << points_size << std::endl;
//     checkCudaErrors(cudaMallocManaged((void **) &points_data, len));
//     checkCudaErrors(cudaMemcpy(points_data, points, len, cudaMemcpyDefault));
//     checkCudaErrors(cudaDeviceSynchronize());
// }

void TestClass::Getinfo(void) {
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
        printf("  Const memory: %luKB\n", prop.totalConstMem >> 10);
        printf("  SM in a block: %luKB\n", prop.sharedMemPerBlock >> 10);
        printf("  warp size: %d\n", prop.warpSize);
        printf("  threads in a block: %d\n", prop.maxThreadsPerBlock);
        printf("  block dim: (%d,%d,%d)\n", prop.maxThreadsDim[0], prop.maxThreadsDim[1], prop.maxThreadsDim[2]);
        printf("  grid dim: (%d,%d,%d)\n", prop.maxGridSize[0], prop.maxGridSize[1], prop.maxGridSize[2]);
    }
    printf("\n");
}

void TestClass::saverultspcdet(std::string name_path) {
    std::ofstream infer_res;
    infer_res.open(name_path, std::ios::out);
    for (const auto &box : nms_pred) {
        infer_res << box.x << "," << box.y << "," << box.z << "," << box.w << "," << box.l << "," << box.h << ","
                  << 1.5 * M_PI - box.rt << "," << box.id << "," << box.score << std::endl;
    }
    infer_res.close();

}

//second 角度格式
void TestClass::public_object() {
    int size = nms_pred.size();
    point_cloud::sensorlidar objs;
    objs.header = header;
    objs.header.frame_id = "car";
    if (size > 0) {
        for (auto &box : nms_pred) {
            point_cloud::lidarobject obj;
            //std::cout << box.x << "," << box.y << "," << box.z << "," << box.l << "," << box.w << "," << box.h << "," <<1.5*M_PI - box.rt << "," << box.id << "," << box.score << std::endl;
            obj.x = box.x;
            obj.y = box.y;
            obj.z = box.z;
            obj.l = box.l;
            obj.w = box.w;
            obj.h = box.h;
            obj.rt = 1.5 * M_PI - box.rt;
            obj.id = 0;
            obj.classID = box.id;
            obj.score = box.score;
            objs.obs.emplace_back(obj);
        }
        objs.isvalid = 1;
    } else {
        objs.isvalid = 0;
    }
    pub_lidarobject.publish(objs);
}

void TestClass::PubMsg() {
    //show
    int size = nms_pred.size();
    common_msgs::sensorobjects lidar_obs;
    lidar_obs.isvalid = 1;

    // 体素滤波
    pcl::PointCloud<pcl::PointXYZI>::Ptr fitergrundVoxel(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::VoxelGrid<pcl::PointXYZI> filter; //体素栅格下采样对象
    filter.setInputCloud(Roifitergrund);
    filter.setLeafSize(0.02, 0.02, 0.05); // 体素大小 0.2 m
    filter.filter(*fitergrundVoxel);

    std::vector<bool> flags(nms_pred.size());
    //long stamp1 = ros::Time::now().toSec() * 1000;
    // pcl::PointCloud<pcl::PointXYZI> filtercloud;  //滤除地面后雷达数据
    pcl::PointCloud<pcl::PointXYZI> filtercloud2;
    GridPoints(*fitergrundVoxel, filtercloud2, gridsqu, 1); //删格化前向点云
    ClearGrid(gridsqu);
    pcl::PointCloud<pcl::PointXYZI>::Ptr  filter_cloud_ptr = filtercloud2.makeShared();

    // 获取多边形包围框
    std::vector<std::vector<cv::Point2f>> polygonbox = get_polygonpoint(filter_cloud_ptr, flags);
    std::vector<bool> flagscluster(nms_pred.size());

    ///////////////////////////////////////////////////////////////////
    //  Pubpolygon_show(PolygonBoxes);
    // 以下部分取消注释可关闭多边形部分
    // for (int k = 0; k < nms_pred.size(); k++) {
    //    flags[k] = false;
    // }
    ///////////////////////////////////////////////////////////////////


    //std::cout  << red << "polygonbox TIME: " << reset <<   ros::Time::now().toSec() * 1000 - stamp1 <<"ms !" << std::endl;
    int i = 0;
    int cnt = 0;
    if (size > 0) {
        for (const auto &box : nms_pred) {
            // if (flags[cnt] && polygonbox[i].size() < 2) {
            //     flagscluster[cnt] = false;
            //     i++;
            //     cnt++;
            //     continue;
            // }
            // flagscluster[cnt] = true;
            common_msgs::sensorobject lidar_ob;
            lidar_ob.id = cnt + 1;
            // 坐标转换
            lidar_ob.x = box.x * lidar2backR[0] + box.y * lidar2backR[1] + box.z * lidar2backR[2] + lidar2backT[0];
            lidar_ob.y = box.x * lidar2backR[3] + box.y * lidar2backR[4] + box.z * lidar2backR[5] + lidar2backT[1];
            lidar_ob.z = box.x * lidar2backR[6] + box.y * lidar2backR[7] + box.z * lidar2backR[8] + lidar2backT[2];
            
            lidar_ob.relspeedy = 0;
            lidar_ob.relspeedx = 0;
            lidar_ob.azimuth = angle_offset * M_PI + box.rt;     //
            lidar_ob.height = box.h; 
            lidar_ob.width = box.l;
            lidar_ob.length = box.w;
            lidar_ob.value = 2;
            lidar_ob.confidence = box.score;
            lidar_ob.classification = centerpoints2label[box.id];

            // 检查是否在地图范围内
            int Reserveflag = true;
            if(!InMap(lidar_ob.x,lidar_ob.y)){
                Reserveflag = false;
            }

            // 添加3D边界框角点
            for (const auto &corner : corners3d[cnt]) {
                common_msgs::point3d pt;
                // pt.x = corner[0]+ lidar2back[0];
                // pt.y = corner[1]+ lidar2back[1];
                // pt.z = corner[2]+ lidar2back[2];
                pt.x = corner[0] * lidar2backR[0] + corner[1] * lidar2backR[1] + corner[2] * lidar2backR[2] +
                       lidar2backT[0];
                pt.y = corner[0] * lidar2backR[3] + corner[1] * lidar2backR[4] + corner[2] * lidar2backR[5] +
                       lidar2backT[1];
                pt.z = corner[0] * lidar2backR[6] + corner[1] * lidar2backR[7] + corner[2] * lidar2backR[8] +
                       lidar2backT[2];
                lidar_ob.points.emplace_back(pt);

            }

            // 处理多边形点
            if (flags[cnt] && polygonbox[i].size() >= 2) {
                // 多边形处理成功,使用多边形点
                flagscluster[cnt] = true;
                for (const auto &point : polygonbox[i]) {
                    common_msgs::point3d pt;
                    //pt.x = point.x+ lidar2back[0];
                    //pt.y = point.y+ lidar2back[1];
                    pt.x = point.x * lidar2backR[0] + point.y * lidar2backR[1] + lidar2backT[0];
                    pt.y = point.x * lidar2backR[3] + point.y * lidar2backR[4] + lidar2backT[1];
                    pt.z = 0;
                    lidar_ob.points.emplace_back(pt);
                    if(!InMap(pt.x,pt.y)){
                        Reserveflag = false;
                    }
                }
            } else {
                // 多边形处理失败,使用原始检测框的四个角点
                flagscluster[cnt] = false;
                for (std::size_t j = 0; j < 4; ++j) {
                    //std::cout << i <<" "<< j << " " << corners3d[i][j][0]<<  " " << corners3d[i][j][1] << " " << corners3d[i][j][2] <<std::endl;
                    common_msgs::point3d pt;
                    //pt.x = corners3d[cnt][j][0]+ lidar2back[0];
                    //pt.y = corners3d[cnt][j][1]+ lidar2back[1];
                    pt.x = corners3d[cnt][j][0] * lidar2backR[0] + corners3d[cnt][j][1] * lidar2backR[1] +
                           corners3d[cnt][j][2] * lidar2backR[2] + lidar2backT[0];
                    pt.y = corners3d[cnt][j][0] * lidar2backR[3] + corners3d[cnt][j][1] * lidar2backR[4] +
                           corners3d[cnt][j][2] * lidar2backR[5] + lidar2backT[1];
                    pt.z = 0;
                    lidar_ob.points.emplace_back(pt);
                    if(!InMap(pt.x,pt.y)){
                        Reserveflag = false;
                    }
                }
            }
            if(usehotmap & !prepoints){
                if(Reserveflag){
                    lidar_obs.obs.emplace_back(lidar_ob);
                }
            }
            else{
                lidar_obs.obs.emplace_back(lidar_ob);
            }
            if (flags[cnt]) {
                i++;
            }
            cnt++;
        }
    } else {
        lidar_obs.isvalid = 0;
    }
    //std::cout << "send object num: " << lidar_obs.obs.size() << "  " << size << std::endl;
    //if (size > 0) {
    //    std::cout << nms_pred[0].x << "," << nms_pred[0].y << "," << nms_pred[0].z << "," << nms_pred[0].l << ","
    //              << nms_pred[0].w << ","
    //              << nms_pred[0].h << "," << 180 / M_PI * nms_pred[0].rt << "," << nms_pred[0].id << ","
    //              << nms_pred[0].score << std::endl;
    //}
    // 获取聚类结果
    point_cloud::CloudClusterArray cloud_clusters = get_clusterold(flagscluster);
    pcl::PointCloud <pcl::PointXYZI> temp_cloud;
    //障碍物发送
    float x = 0;
    float y = 0;
    float z = 0;
    float relspeedx = 0;
    float relspeedy = 0;
    float width = 0;
    float length = 0;
    float height = 0;
    unsigned char classification = 7;
    pcl::PointXYZI pointsingle;
    //-----------------------------------聚类后的目标-------------------------------------------------//
    for (size_t i = 0; i < cloud_clusters.clusters.size(); i++) {
        common_msgs::sensorobject lidar_ob;
        relspeedy = 0;
        relspeedx = 0;

        // std::cout << "estimated_angle: "<< cloud_clusters.clusters[i].estimated_angle << std::endl;
        //std::cout << "angle: "<< cloud_clusters.clusters[i].bounding_box.pose.orientation[2] << std::endl;
        //std::cout << "angle: "<< cloud_clusters.clusters[i].bounding_box.pose.orientation[2] << std::endl;

        width = cloud_clusters.clusters[i].dimensions.y;
        length = cloud_clusters.clusters[i].dimensions.x;
        height = cloud_clusters.clusters[i].dimensions.z;
        x = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[0] +
                cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[1] +
                cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[2] + lidar2backT[0];
        y = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[3] +
                cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[4] +
                cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[5] + lidar2backT[1];
        z = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[6] +
                cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[7] +
                cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[8] + lidar2backT[2];
        lidar_ob.id = cnt + 1;
        lidar_ob.x = x; //横坐标
        lidar_ob.y = y; //纵坐标
        lidar_ob.relspeedy = relspeedy;
        lidar_ob.relspeedx = relspeedx;
        lidar_ob.azimuth = 1.5 * M_PI - cloud_clusters.clusters[i].estimated_angle;
        lidar_ob.width = width;
        lidar_ob.height = height;
        lidar_ob.length = length;
        lidar_ob.value = 0;
        lidar_ob.classification = classification;
        lidar_ob.value = 2;
        lidar_ob.confidence = 1;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(cloud_clusters.clusters[i].cloud, *cloud_ptr);
        if (cloud_ptr->points.size()<=1){
            continue;
        }

        for (std::size_t j = 0; j < cloud_ptr->points.size(); ++j) {
            x = cloud_ptr->points[j].x * lidar2backR[0] + cloud_ptr->points[j].y * lidar2backR[1] +
                    cloud_ptr->points[j].z * lidar2backR[2] + lidar2backT[0];
            y = cloud_ptr->points[j].x * lidar2backR[3] + cloud_ptr->points[j].y * lidar2backR[4] +
                    cloud_ptr->points[j].z * lidar2backR[5] + lidar2backT[1];
            z = cloud_ptr->points[j].x * lidar2backR[6] + cloud_ptr->points[j].y * lidar2backR[7] +
                    cloud_ptr->points[j].z * lidar2backR[8] + lidar2backT[2];
            common_msgs::point3d pt;
            pt.x = x;
            pt.y = y;
            pt.z = z;
            lidar_ob.points.emplace_back(pt);
            pointsingle.x = x;
            pointsingle.y = y;
            pointsingle.z = z;
            //pointsingle.x =  cloud_ptr->points[j].x;
            //pointsingle.y =  cloud_ptr->points[j].y;
            //pointsingle.z =  cloud_ptr->points[j].z;
            pointsingle.intensity = i * 5;
            if (pointsingle.intensity > 255) {
                pointsingle.intensity = 255;
            }
            temp_cloud.points.emplace_back(pointsingle);
        }
        ////  hctest //////
        lidar_obs.obs.emplace_back(lidar_ob);
        cnt++;
    }


    //std::cout << "temp_cloud  " << temp_cloud.size() << std::endl;
    sensor_msgs::PointCloud2 msg3;
    pcl::toROSMsg(temp_cloud, msg3);
    msg3.header = header;
    msg3.header.frame_id = "car";
    pub_show.publish(msg3);


    lidar_obs.timestamp = header.stamp.toSec() * 1000;
    lidar_obs.gpstime = header.stamp.toSec() * 1000;
    pub_lidar.publish(lidar_obs);


    //delete[]flags;
    sensor_msgs::PointCloud2 msg2;
    pcl::toROSMsg(*publiclidar, msg2);
    msg2.header = header;
    msg2.header.frame_id = "car";
    pub_filergroundrviz.publish(msg2);
    flags.clear();

    // double current_timestamp = ros::Time::now().toSec() * 1000;
    // if(time_log_file.is_open()) {       
    //     time_log_file << "Results Public System Time: " << current_timestamp << std::endl;  
    // }


}

// void TestClass::PubMsg() {
//     //show
//     int size = nms_pred.size();
//     common_msgs::sensorobjects lidar_obs;
//     lidar_obs.isvalid = 1;
//     pcl::PointCloud<pcl::PointXYZI>::Ptr fitergrundVoxel(new pcl::PointCloud<pcl::PointXYZI>);
//     pcl::VoxelGrid<pcl::PointXYZI> filter; //体素栅格下采样对象
//     filter.setInputCloud(Roifitergrund);
//     filter.setLeafSize(0.02, 0.02, 0.05); // 体素大小 0.2 m
//     filter.filter(*fitergrundVoxel);
//     std::vector<bool> flags(nms_pred.size());
//     //long stamp1 = ros::Time::now().toSec() * 1000;
//     // pcl::PointCloud<pcl::PointXYZI> filtercloud;  //滤除地面后雷达数据
//     pcl::PointCloud<pcl::PointXYZI> filtercloud2;
//     GridPoints(*fitergrundVoxel, filtercloud2, gridsqu, 1); //删格化前向点云
//     ClearGrid(gridsqu);
//     pcl::PointCloud<pcl::PointXYZI>::Ptr  filter_cloud_ptr = filtercloud2.makeShared();
//     std::vector<std::vector<cv::Point2f>> polygonbox = get_polygonpoint(filter_cloud_ptr, flags);


//     std::vector<bool> flagscluster(nms_pred.size());

//     ///////////////////////////////////////////////////////////////////
//     //  Pubpolygon_show(PolygonBoxes);
//     //for (int k = 0; k < nms_pred.size(); k++) {
//     //    flags[k] = false;
//     //}
//     ///////////////////////////////////////////////////////////////////


//     //std::cout  << red << "polygonbox TIME: " << reset <<   ros::Time::now().toSec() * 1000 - stamp1 <<"ms !" << std::endl;
//     int i = 0;
//     int cnt = 0;
//     if (size > 0) {
//         for (const auto &box : nms_pred) {
//             if (flags[cnt] && polygonbox[i].size() < 2) {
//                 flagscluster[cnt] = false;
//                 i++;
//                 cnt++;
//                 continue;
//             }
//             flagscluster[cnt] = true;
//             common_msgs::sensorobject lidar_ob;
//             lidar_ob.id = cnt + 1;
//             lidar_ob.x = box.x * lidar2backR[0] + box.y * lidar2backR[1] + box.z * lidar2backR[2] + lidar2backT[0];
//             lidar_ob.y = box.x * lidar2backR[3] + box.y * lidar2backR[4] + box.z * lidar2backR[5] + lidar2backT[1];
//             lidar_ob.z = box.x * lidar2backR[6] + box.y * lidar2backR[7] + box.z * lidar2backR[8] + lidar2backT[2];
//             lidar_ob.relspeedy = 0;
//             lidar_ob.relspeedx = 0;
//             lidar_ob.azimuth = angle_offset * M_PI + box.rt;     //
//             lidar_ob.height = box.h; 
//             lidar_ob.width = box.l;
//             lidar_ob.length = box.w;
//             lidar_ob.value = 2;
//             lidar_ob.confidence = box.score;
//             lidar_ob.classification = centerpoints2label[box.id];
//             int Reserveflag = true;
//             if(!InMap(lidar_ob.x,lidar_ob.y)){
//                 Reserveflag = false;
//             }


//             for (const auto &corner : corners3d[cnt]) {
//                 common_msgs::point3d pt;
//                 // pt.x = corner[0]+ lidar2back[0];
//                 // pt.y = corner[1]+ lidar2back[1];
//                 // pt.z = corner[2]+ lidar2back[2];
//                 pt.x = corner[0] * lidar2backR[0] + corner[1] * lidar2backR[1] + corner[2] * lidar2backR[2] +
//                        lidar2backT[0];
//                 pt.y = corner[0] * lidar2backR[3] + corner[1] * lidar2backR[4] + corner[2] * lidar2backR[5] +
//                        lidar2backT[1];
//                 pt.z = corner[0] * lidar2backR[6] + corner[1] * lidar2backR[7] + corner[2] * lidar2backR[8] +
//                        lidar2backT[2];
//                 lidar_ob.points.emplace_back(pt);

//             }
//             if (flags[cnt]) {
//                 for (const auto &point : polygonbox[i]) {
//                     common_msgs::point3d pt;
//                     //pt.x = point.x+ lidar2back[0];
//                     //pt.y = point.y+ lidar2back[1];
//                     pt.x = point.x * lidar2backR[0] + point.y * lidar2backR[1] + lidar2backT[0];
//                     pt.y = point.x * lidar2backR[3] + point.y * lidar2backR[4] + lidar2backT[1];
//                     pt.z = 0;
//                     lidar_ob.points.emplace_back(pt);
//                     if(!InMap(pt.x,pt.y)){
//                         Reserveflag = false;
//                     }
//                 }
//             } else {
//                 for (std::size_t j = 0; j < 4; ++j) {
//                     //std::cout << i <<" "<< j << " " << corners3d[i][j][0]<<  " " << corners3d[i][j][1] << " " << corners3d[i][j][2] <<std::endl;
//                     common_msgs::point3d pt;
//                     //pt.x = corners3d[cnt][j][0]+ lidar2back[0];
//                     //pt.y = corners3d[cnt][j][1]+ lidar2back[1];
//                     pt.x = corners3d[cnt][j][0] * lidar2backR[0] + corners3d[cnt][j][1] * lidar2backR[1] +
//                            corners3d[cnt][j][2] * lidar2backR[2] + lidar2backT[0];
//                     pt.y = corners3d[cnt][j][0] * lidar2backR[3] + corners3d[cnt][j][1] * lidar2backR[4] +
//                            corners3d[cnt][j][2] * lidar2backR[5] + lidar2backT[1];
//                     pt.z = 0;
//                     lidar_ob.points.emplace_back(pt);
//                     if(!InMap(pt.x,pt.y)){
//                         Reserveflag = false;
//                     }
//                 }
//             }
//             if(usehotmap & !prepoints){
//                 if(Reserveflag){
//                     lidar_obs.obs.emplace_back(lidar_ob);
//                 }
//             }
//             else{
//                 lidar_obs.obs.emplace_back(lidar_ob);
//             }
//             if (flags[cnt]) {
//                 i++;
//             }
//             cnt++;
//         }
//     } else {
//         lidar_obs.isvalid = 0;
//     }
//     //std::cout << "send object num: " << lidar_obs.obs.size() << "  " << size << std::endl;
//     //if (size > 0) {
//     //    std::cout << nms_pred[0].x << "," << nms_pred[0].y << "," << nms_pred[0].z << "," << nms_pred[0].l << ","
//     //              << nms_pred[0].w << ","
//     //              << nms_pred[0].h << "," << 180 / M_PI * nms_pred[0].rt << "," << nms_pred[0].id << ","
//     //              << nms_pred[0].score << std::endl;
//     //}
//     point_cloud::CloudClusterArray cloud_clusters = get_clusterold(flagscluster);
//     pcl::PointCloud <pcl::PointXYZI> temp_cloud;
//     //障碍物发送
//     float x = 0;
//     float y = 0;
//     float z = 0;
//     float relspeedx = 0;
//     float relspeedy = 0;
//     float width = 0;
//     float length = 0;
//     float height = 0;
//     unsigned char classification = 7;
//     pcl::PointXYZI pointsingle;
//     //-----------------------------------聚类后的目标-------------------------------------------------//
//     for (size_t i = 0; i < cloud_clusters.clusters.size(); i++) {
//         common_msgs::sensorobject lidar_ob;
//         relspeedy = 0;
//         relspeedx = 0;

//         // std::cout << "estimated_angle: "<< cloud_clusters.clusters[i].estimated_angle << std::endl;
//         //std::cout << "angle: "<< cloud_clusters.clusters[i].bounding_box.pose.orientation[2] << std::endl;
//         //std::cout << "angle: "<< cloud_clusters.clusters[i].bounding_box.pose.orientation[2] << std::endl;

//         width = cloud_clusters.clusters[i].dimensions.y;
//         length = cloud_clusters.clusters[i].dimensions.x;
//         height = cloud_clusters.clusters[i].dimensions.z;
//         x = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[0] +
//                 cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[1] +
//                 cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[2] + lidar2backT[0];
//         y = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[3] +
//                 cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[4] +
//                 cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[5] + lidar2backT[1];
//         z = cloud_clusters.clusters[i].centroid_point.point.x * lidar2backR[6] +
//                 cloud_clusters.clusters[i].centroid_point.point.y * lidar2backR[7] +
//                 cloud_clusters.clusters[i].centroid_point.point.z * lidar2backR[8] + lidar2backT[2];
//         lidar_ob.id = cnt + 1;
//         lidar_ob.x = x; //横坐标
//         lidar_ob.y = y; //纵坐标
//         lidar_ob.relspeedy = relspeedy;
//         lidar_ob.relspeedx = relspeedx;
//         lidar_ob.azimuth = 1.5 * M_PI - cloud_clusters.clusters[i].estimated_angle;
//         lidar_ob.width = width;
//         lidar_ob.height = height;
//         lidar_ob.length = length;
//         lidar_ob.value = 0;
//         lidar_ob.classification = classification;
//         lidar_ob.value = 2;
//         lidar_ob.confidence = 1;
//         pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>);
//         pcl::fromROSMsg(cloud_clusters.clusters[i].cloud, *cloud_ptr);
//         if (cloud_ptr->points.size()<=1){
//             continue;
//         }

//         for (std::size_t j = 0; j < cloud_ptr->points.size(); ++j) {
//             x = cloud_ptr->points[j].x * lidar2backR[0] + cloud_ptr->points[j].y * lidar2backR[1] +
//                     cloud_ptr->points[j].z * lidar2backR[2] + lidar2backT[0];
//             y = cloud_ptr->points[j].x * lidar2backR[3] + cloud_ptr->points[j].y * lidar2backR[4] +
//                     cloud_ptr->points[j].z * lidar2backR[5] + lidar2backT[1];
//             z = cloud_ptr->points[j].x * lidar2backR[6] + cloud_ptr->points[j].y * lidar2backR[7] +
//                     cloud_ptr->points[j].z * lidar2backR[8] + lidar2backT[2];
//             common_msgs::point3d pt;
//             pt.x = x;
//             pt.y = y;
//             pt.z = z;
//             lidar_ob.points.emplace_back(pt);
//             pointsingle.x = x;
//             pointsingle.y = y;
//             pointsingle.z = z;
//             //pointsingle.x =  cloud_ptr->points[j].x;
//             //pointsingle.y =  cloud_ptr->points[j].y;
//             //pointsingle.z =  cloud_ptr->points[j].z;
//             pointsingle.intensity = i * 5;
//             if (pointsingle.intensity > 255) {
//                 pointsingle.intensity = 255;
//             }
//             temp_cloud.points.emplace_back(pointsingle);
//         }
//         ////  hctest //////
//         lidar_obs.obs.emplace_back(lidar_ob);
//         cnt++;
//     }


//     //std::cout << "temp_cloud  " << temp_cloud.size() << std::endl;
//     sensor_msgs::PointCloud2 msg3;
//     pcl::toROSMsg(temp_cloud, msg3);
//     msg3.header = header;
//     msg3.header.frame_id = "car";
//     pub_show.publish(msg3);


//     lidar_obs.timestamp = header.stamp.toSec() * 1000;
//     lidar_obs.gpstime = header.stamp.toSec() * 1000;
//     pub_lidar.publish(lidar_obs);


//     //delete[]flags;
//     sensor_msgs::PointCloud2 msg2;
//     pcl::toROSMsg(*publiclidar, msg2);
//     msg2.header = header;
//     msg2.header.frame_id = "car";
//     pub_filergroundrviz.publish(msg2);
//     flags.clear();


// }


void TestClass::clear() {
    //cloud_pcl.clear();
    fitergrund->clear();
    data.clear();
    Roifitergrund->clear();
    Roifitergrundchuster->clear();
    publiclidar->clear();

    //cudaFree(points_data);
    // points_size = 0;

    // left_points_msg.width = 0;
    // right_points_msg.width = 0;
    // mid_points_msg.width = 0;
    // back_points_msg.width = 0;

    //lidarmode = 0;
    corners3d.clear();
    nms_pred.clear();
    // points = nullptr;
    // points_data = nullptr;

}

void TestClass::detector() {
    pclToArray();
    dataprocess();
    doinfer();
    corners3d = Boxes_to_corners_3d(nms_pred);
    PubMsg();
}

void TestClass::checklidar() {
    //std::cout <<"check lidar " << std::endl;
    //b r m l
    ros::spinOnce();
    if (int(back_lidar_status.state) == 1) {
        lidarmode += 8;
    }
    if (int(right_lidar_status.state == 1)) {
        lidarmode += 4;
    }
    if (int(mid_lidar_status.state == 1)) {
        lidarmode += 2;
    }
    if (int(left_lidar_status.state == 1)) {
        lidarmode += 1;
    }
    std::cout << "l " << int(left_lidar_status.state) << " m " << int(mid_lidar_status.state) << " r "
              << int(right_lidar_status.state) << " b " << int(back_lidar_status.state) << std::endl;
    std::cout << "check lidar " << lidarmode << std::endl;
}

bool TestClass::startrun() {
    //b r m l
    bool startflag = false;
    switch (lidarmode) {
        case 1: // l
            startflag = left_points_msg.width > 0;
            break;
        case 2: // m
            startflag = mid_points_msg.width > 0;
            break;
        case 3:// m l
            startflag = mid_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 4:// r
            startflag = right_points_msg.width > 0;
            break;
        case 5://
            startflag = right_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 6:
            startflag = right_points_msg.width > 0 & mid_points_msg.width > 0;
            break;
        case 7:
            startflag = right_points_msg.width > 0 & mid_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 8://b
            startflag = back_points_msg.width > 0;
            break;
        case 9:
            startflag = back_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 10:
            startflag = back_points_msg.width > 0 & mid_points_msg.width > 0;
            break;
        case 11:
            startflag = back_points_msg.width > 0 & mid_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 12:
            startflag = back_points_msg.width > 0 & right_points_msg.width > 0;
            break;
        case 13:
            startflag = back_points_msg.width > 0 & right_points_msg.width > 0 & left_points_msg.width > 0;
            break;
        case 14:
            startflag = back_points_msg.width > 0 & right_points_msg.width > 0 & mid_points_msg.width > 0;
            break;
        case 15:
            startflag = back_points_msg.width > 0 & right_points_msg.width > 0 & mid_points_msg.width > 0 &
                        left_points_msg.width > 0;
            break;
    }
    return startflag;
}


bool TestClass::InMap(float x ,float y){
    if(gps_is_available){
        float x_obj;
        float y_obj;
        int x_img;
        int y_img;
        double heading = currentgps.heading / 180 * M_PI;
        transformToAbsoluteCoordinates(x,y,carx,cary, heading,  x_obj, y_obj);
        // to image
        y_obj = -y_obj;
        x_img = int(x_obj / 0.1 +0.5);
        y_img = int(y_obj / 0.1 +0.5);
        if(y_img <0 | x_img <0 |y_img >= mapheight | x_img>= mapwidth){
            return true;
        }
        int a = MapImage.at<uchar>(y_img,x_img);//y,x
        if(a>1){
            return true;
        }else{
            return false;
        }
    }else{
        return true;
    }
}

void TestClass::processSynchronizedData(const sensor_msgs::PointCloud2& mid_msg) {
    
    long mid_timestamp = mid_msg.header.stamp.toSec() * 1000;
    sensor_msgs::PointCloud2 left_msg, right_msg;
    bool left_found = false, right_found = false;
    
    // 查找最近的left数据
    {
        std::lock_guard<std::mutex> lock(left_queue_mutex);
        std::queue<sensor_msgs::PointCloud2> temp_queue = left_queue;
        while (!temp_queue.empty()) {
            sensor_msgs::PointCloud2 current = temp_queue.front();
            temp_queue.pop();
            
            double msg_time = current.header.stamp.toSec() * 1000;
            double time_diff = std::abs(msg_time - mid_timestamp);
            
            if (time_diff < MAX_TIME_DIFF) {
                left_msg = current;
                left_found = true;
                break;
            }
        }
    }
    
    // 查找最近的right数据
    {
        std::lock_guard<std::mutex> lock(right_queue_mutex);
        std::queue<sensor_msgs::PointCloud2> temp_queue = right_queue;
        while (!temp_queue.empty()) {
            sensor_msgs::PointCloud2 current = temp_queue.front();
            temp_queue.pop();
            
            double msg_time = current.header.stamp.toSec() * 1000;
            double time_diff = std::abs(msg_time - mid_timestamp);
            
            if (time_diff < MAX_TIME_DIFF) {
                right_msg = current;
                right_found = true;
                break;
            }
        }
    }

    // 如果找到了匹配的数据，进行处理
    
    
    
    if(enable_logging) {
        time_log_file << "Processing frame with timestamps:" << std::endl
                        << "Mid: " << mid_timestamp << std::endl;
        if(left_found){
            long left_timestamp = left_msg.header.stamp.toSec() * 1000;
            time_log_file << "Left: " << left_timestamp << std::endl;
        }
        else{
            time_log_file << "Left: Not found" << std::endl;
        }
        if(right_found){
            long right_timestamp = right_msg.header.stamp.toSec() * 1000;
            time_log_file << "Right: " << right_timestamp << std::endl;
        }
        else{
            time_log_file << "Right: Not found" << std::endl;
        }
                        
                        
    }

    header = mid_msg.header;
    if(usehotmap){
        currentgps = MatchingGPS(mid_timestamp);
    }

    // 清理之前的数据
    fitergrund->clear();
    data.clear();
    Roifitergrund->clear();
    Roifitergrundchuster->clear();
    publiclidar->clear();
    corners3d.clear();
    nms_pred.clear();

    // 处理三个雷达的数据
    pcl::PointCloud<pcl::PointXYZI> cloud_mid;
    pcl::fromROSMsg(mid_msg, cloud_mid);
    processPointCloud(cloud_mid, "mid");

    if (left_found){
        pcl::PointCloud<pcl::PointXYZI> cloud_left;
        pcl::fromROSMsg(left_msg, cloud_left);
        processPointCloud(cloud_left, "left");

    }

    if (right_found){
        pcl::PointCloud<pcl::PointXYZI> cloud_right;
        pcl::fromROSMsg(right_msg, cloud_right);
        processPointCloud(cloud_right, "right");
    }
    
    

    // 执行检测
    if (!data.empty()) {
        detector();
    }

    long current_timestamp = ros::Time::now().toSec() * 1000;
    if(enable_logging) {
        time_log_file << "Results Public System Time: " 
                        << current_timestamp << std::endl;
        time_log_file << "-------------------------------" << std::endl;
    }
    
}


void TestClass::run() {
    //int i=100;
    ros::Rate rate(100);
    if (enable_logging) {
        // 获取trajectory包的路径
        std::string package_path = ros::package::getPath("point_cloud");
        std::string log_dir = package_path + "/logs";
            // 创建日志目录(如果不存在)
        std::string mkdir_cmd = "mkdir -p " + log_dir;
        int dir_err = system(mkdir_cmd.c_str());
        if (dir_err == -1) {
            ROS_ERROR("Failed to create log directory: %s", log_dir.c_str());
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
    while (ros::ok()) {
        ros::spinOnce();
        //checklidar();
        if (lidarmode !=7) {
            if (startrun()) {
            //std::cout <<"l " << int(left_lidar_status.state) << " m " << int(mid_lidar_status.state) << " r " << int(right_lidar_status.state) << " b "<< int(back_lidar_status.state) << std::endl;
            //std::cout <<"check lidar " << lidarmode << std::endl;
            //if (mid_points_msg.width > 0) {
            long stamp = ros::Time::now().toSec() * 1000;
            detector();
            float time1 = ros::Time::now().toSec() * 1000 - stamp;
            std::cout << green << "ALL TIME: " << reset << time1 << "ms !" << std::endl;
            //std::cout << red << "ALL TIME: " << reset <<   header.stamp.toSec() * 1000 - stamp <<"ms !" << std::endl;
            common_msgs::elapsedtime alltime;
            alltime.time = time1;
            pub_alltime.publish(alltime);
            clear();
            //std::cout <<"////////////////////////////////////////////////////  " << nms_pred.size() << std::endl;
            }
            //lidarmode = 0;
            //mid_lidar_status.state = 0;
            //back_lidar_status.state = 0;
            //left_lidar_status.state = 0;
            //right_lidar_status.state = 0;
            }
        else{
            // 获取并处理一帧mid数据
            {
                
                std::lock_guard<std::mutex> lock(mid_queue_mutex);
                if (!mid_queue.empty()) {
                    long stamp = ros::Time::now().toSec() * 1000;
                    sensor_msgs::PointCloud2 mid_msg = mid_queue.front();
                    mid_queue.pop();
                    processSynchronizedData(mid_msg);
                    float time1 = ros::Time::now().toSec() * 1000 - stamp;
                    std::cout << green << "ALL TIME: " << reset << time1 << "ms !" << std::endl;
                    common_msgs::elapsedtime alltime;
                    alltime.time = time1;
                    pub_alltime.publish(alltime);
                }
                
            }
        }
        
        rate.sleep();
    }
}


int main(int argc,char** argv){

    std::string uuidone = "1423623021575";
    std::ifstream uuidFile("/sys/class/dmi/id/product_serial");
    std::string uuid;

    if (uuidFile.is_open()) {
        std::getline(uuidFile, uuid);
        uuidFile.close();
        if(uuidone==uuid){
            //std::cout << "System Authorization successful!"  << std::endl;
            ros::init(argc,argv,"velodyne_points");
            ros::NodeHandle nh;
            std::string node_name = ros::this_node::getName(); //获取节点名称

            std::string Model_File1 = "/data/CenterPoint-master/catkin_ws_pointcloud_240903/src/point_cloud/model/rpn_centerhead_sim.plan";
            std::string Model_File2 = "/data/CenterPoint-master/catkin_ws_pointcloud_240903/src/point_cloud/model/centerpoint.scn-1.onnx";

            nh.param( "model_path", Model_File1, Model_File1);
            nh.param( "model_path2", Model_File2, Model_File2);

            std::cout<< Model_File1 << std::endl;
            // TestClass infer(nh,Model_File);
            TestClass infer(nh,Model_File1,Model_File2);
            infer.run();

        }
        else{
            std::cout << "System fail error code 100 !"  << std::endl;
            return 1;
        }
    } else {
        //std::cerr << "Unable to open UUID file." << std::endl;
        std::cout << "System fail error code 101 !"  << std::endl;
        return 2;
    }

    return 0;
}

// int main(int argc,char** argv)
// {
   
//     bool verbose = true;
//     const char *data_folder  = "/data/CUDA-CenterPoint/data/test/";
//     std::string Save_Dir   = "/data/CUDA-CenterPoint/data/prediction/";
//     std::string Model_File1 = "/data/catkin_ws_pointcloud_1101_qianyingche_100/src/point_cloud/model/rpn_centerhead_sim.plan";
//     std::string Model_File2 = "/data/catkin_ws_pointcloud_1101_qianyingche_100/src/point_cloud/model/centerpoint.scn.onnx";

//     ros::init(argc,argv,"velodyne_points");
//     ros::NodeHandle nh;
//     std::string node_name = ros::this_node::getName(); //获取节点名称
//     // std::string Model_File = "/data/code/ros/catkin_ws_pointcloud_0516/src/point_cloud/model/pointpillar.onnx";
//     //nh.param( "model_path", Model_File, Model_File);
//     // std::cout<< Model_File << std::endl;
//     TestClass detector(nh,Model_File1,Model_File2);
//     // infer.run();


//     std::vector<std::string> files;
//     detector.getFolderFile(data_folder, files);
//     std::cout << "Total " << files.size() << std::endl;

//     for (const auto & file : files)
//     {
//         std::string dataFile = data_folder + file + ".bin";

//         std::cout << "\n<<<<<<<<<<<" <<std::endl;
//         std::cout << "load file: "<< dataFile <<std::endl;

//         detector.loadData(dataFile.c_str());
//         detector.dataprocess();
//         detector.doinfer();
//         std::string save_file_name = Save_Dir + file + ".csv";
//         //detector.SaveBoxPred(detector.centerpoint.nms_pred_, save_file_name);
//         detector.saverultswanji(save_file_name);

//         std::cout << ">>>>>>>>>>>" <<std::endl;
//     }
//     return 0;
// }
