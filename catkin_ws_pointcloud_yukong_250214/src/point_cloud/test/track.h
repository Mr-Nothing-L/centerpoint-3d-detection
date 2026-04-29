//
// Created by root on 4/12/22.
//

#ifndef POINT_CLOUD_TRACK_H
#define POINT_CLOUD_TRACK_H

#include <iostream>
#include <string>
#include <xtensor/xview.hpp>
#include <xtensor/xarray.hpp>
#include <xtensor/xnpy.hpp>
#include "SORT.h"
#include <xtensor-blas/xlinalg.hpp>
#include <ros/ros.h>
#include "point_cloud/sensorlidar.h"
#include<std_msgs/Float32.h>
#include <vector>
#include <math.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <cmath>

#include "common_msgs/sensorobjects.h"
#include "common_msgs/point3d.h"
#include "common_msgs/sensorgps.h"
#include <map>

class Track_sort{
public:
    Track_sort(ros::NodeHandle nh){
        m_sub = nh.subscribe("objecttopic",1,&Track_sort::object2dCallback, this);
        gps_sub = nh.subscribe("sensorgps", 1,&Track_sort::gps_Callback, this);
        //text_label_array_pub = nh.advertise<visualization_msgs::MarkerArray>("tracker", 10);
        //tracker = Sort(4,2);
        nh.param("absolutecoordinate", absolutecoordinate, absolutecoordinate);
        pub_lidarobject = nh.advertise<common_msgs::sensorobjects>("markertopic", 1);

    };
    ~Track_sort(){   }
    void object2dCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg);
    std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(std::vector<std::vector<float>> box);
    std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(xt::xarray<float> box);
    std::vector<std::vector<float>> rotz(float t);
    visualization_msgs::Marker vector2marker(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color);
    visualization_msgs::Marker vector2test(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color);
    void publish_show();
    void run();

    void gps_Callback(const common_msgs::sensorgps::ConstPtr &gps_msg);
    void LatLonToLocalXY(const double lon_O, const double lat_O, double lon_car, double lat_car, float& x, float& y);
    void transformToAbsoluteCoordinates(float x, float y, float x_car, float y_car, float heading_car, float& x_obj, float& y_obj);
    void transformToRelativeCoordinates(float x_obj, float y_obj, float x_car, float y_car, float heading_car, float& object_pre_x, float& object_pre_y);

    double lon_car; //自车经纬度、航向角(与正北夹角)
    double lat_car;
    double lon_car_; //自车经纬度、航向角(与正北夹角)
    double lat_car_;
    float heading_car_;
    float heading_car;
    float x_car;
    float y_car;
    double timestamp;
    std::vector<common_msgs::sensorgps> gps_msg_vector; // 存放gps信息，用于时间同步

    const double R_e = 6378137.0;       // 椭球体长半轴
    const double R_f = 6356752.314245;  // 椭球体短半轴
    const double e_1 = sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e;   // 第一偏心率
    const double lon_O = 120.622150281;     // 苏州经纬度参考点 左上
    const double lat_O = 31.4316607489;
    ros::Subscriber m_sub;
    ros::Subscriber gps_sub;
    std::vector<std::vector<float>> object_label;
    std::vector<float> box3d;
    std::vector<std::vector<std::vector<float>>> corners3d;
    ros::Publisher text_label_array_pub;
    ros::Publisher pub_lidarobject;

    std::vector<std::vector<float>> class_color = {{1.0, 0.0, 0},{0.0, 1.0, 0},{0.0, 0.0, 1.0},{1.0, 1.0, 0},{0, 1.0, 1.0},{0.5, 0.0, 1.0},{0, 0.5, 1},{0.5, 0.5, 0}};
    //std::vector<std::string> class_name = {"car", "bicycle", "bus", "tricycle", "pedestrian", "semitrailer", "truck"};
    std::vector<std::string> class_name = {"car", "bic", "bus", "tri", "ped", "sem", "tru"};
    Sort tracker= Sort(4,2);
    bool dataeffective = false;
    bool absolutecoordinate=false;




    std::map<int, std::vector<common_msgs::point3d>> indexpoints;
    std::vector<unsigned int> indexpointsflags;

};

/*************************************************
Function:       gps话题消息处理
Description:    获取自车经纬度，自车航向角转为弧度
*************************************************/
void Track_sort::gps_Callback(const common_msgs::sensorgps::ConstPtr &gps_msg){
    std::cout << "******" << std::endl;
    lon_car = gps_msg->lon; //维度
    lat_car = gps_msg->lat; //经度
    heading_car_ = (gps_msg->heading) * M_PI / 180.0; //自车航向角
    gps_msg_vector.push_back(*gps_msg);
    if(gps_msg_vector.size() > 20)
    {
        gps_msg_vector.erase(gps_msg_vector.begin());
    }


}

/*************************************************
Function:		LatLonToLocalXY
Description: 	经纬度转车辆坐标系局部xy，输入参数为参考点经纬度、车辆实时经纬度坐标，计算得出车辆在参考点坐标系下的局部xy（局部绝对坐标）
*************************************************/
void Track_sort::LatLonToLocalXY(const double lon_O, const double lat_O, double lon_car, double lat_car, float& x, float& y)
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
void Track_sort::transformToAbsoluteCoordinates(float x, float y, float x_car, float y_car, float heading_car, float& x_obj, float& y_obj){
    x_obj = x_car + x*std::cos(heading_car) + y*std::sin(heading_car);
    y_obj = y_car - x*std::sin(heading_car) + y*std::cos(heading_car);

}

/*************************************************
Function:       绝对坐标转为相对坐标
Description:    输入目标绝对坐标、车辆绝对坐标、车辆航向角，返回目标相对车辆坐标
*************************************************/
void Track_sort::transformToRelativeCoordinates(float x_obj, float y_obj, float x_car, float y_car, float heading_car, float& object_pre_x, float& object_pre_y){
    object_pre_x = (x_obj - x_car)*std::cos(heading_car) - (y_obj - y_car)*std::sin(heading_car);
    object_pre_y = (x_obj - x_car)*std::sin(heading_car) + (y_obj - y_car)*std::cos(heading_car);

}




//void Track_sort::object2dCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg)
//{
//    //std::vector<std::vector<float>> box3d;
//    dataeffective = tem_msg->isvalid;
//    if(dataeffective){
//        int size = tem_msg->obs.size();
//        std::cout <<"object num: " << size << std::endl;
//        std::cout <<"timestamp: " << tem_msg->timestamp << std::endl;
//        for(int i=0;i<size;i++){
//                //std::cout << tem_msg->obs[i].x << "," << tem_msg->obs[i].y << "," << tem_msg->obs[i].z << "," << tem_msg->obs[i].l << "," << tem_msg->obs[i].w << "," << tem_msg->obs[i].h << "," << tem_msg->obs[i].rt << "," << int(tem_msg->obs[i].id) << "," << tem_msg->obs[i].score << std::endl;
//                //box3d.push_back({tem_msg->obs[i].x,tem_msg->obs[i].y ,tem_msg->obs[i].z ,tem_msg->obs[i].l , tem_msg->obs[i].w , tem_msg->obs[i].h,tem_msg->obs[i].rt});
//                //x,y,l,w,yaw,z,h,label,sorces
//                box3d.push_back(tem_msg->obs[i].x);
//                box3d.push_back(tem_msg->obs[i].y);
//                box3d.push_back(tem_msg->obs[i].length);
//                box3d.push_back(tem_msg->obs[i].width);
//                box3d.push_back(tem_msg->obs[i].azimuth * 180.0 / M_PI);
//                box3d.push_back(tem_msg->obs[i].z);
//                box3d.push_back(tem_msg->obs[i].height);
//                box3d.push_back(int(tem_msg->obs[i].classification));
//                box3d.push_back(tem_msg->obs[i].confidence);
//        }
//    }
//    else{
//        std::cout <<"no object"  << std::endl;
//    }
//}

// 回调函数 接收点云检测结果
void Track_sort::object2dCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg)
{
    //std::vector<std::vector<float>> box3d;

    dataeffective = tem_msg->isvalid;

    timestamp = tem_msg->timestamp;
    if(dataeffective){
        if(absolutecoordinate){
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
            // 返回绝对坐标系下自车坐标(x_car, y_car)
            LatLonToLocalXY(lon_O, lat_O, lon_car_, lat_car_, x_car, y_car);
        }
        int size = tem_msg->obs.size();
        std::cout <<"object num: " << size << std::endl;
        for(int i = 0; i < size; i++){
            //std::cout << tem_msg->obs[i].x << "," << tem_msg->obs[i].y << "," << tem_msg->obs[i].z << "," << tem_msg->obs[i].l << "," << tem_msg->obs[i].w << "," << tem_msg->obs[i].h << "," << tem_msg->obs[i].rt << "," << int(tem_msg->obs[i].id) << "," << tem_msg->obs[i].score << std::endl;
            //box3d.push_back({tem_msg->obs[i].x,tem_msg->obs[i].y ,tem_msg->obs[i].z ,tem_msg->obs[i].l , tem_msg->obs[i].w , tem_msg->obs[i].h,tem_msg->obs[i].rt});
            //x,y,l,w,yaw,z,h,label,sorces,index
            if(absolutecoordinate){
                // 绝对坐标系下障碍物坐标(x,y)
                float x_obj;
                float y_obj;
                transformToAbsoluteCoordinates(tem_msg->obs[i].x, tem_msg->obs[i].y, x_car, y_car, heading_car, x_obj, y_obj);
                box3d.push_back(x_obj);
                box3d.push_back(y_obj);
                box3d.push_back(tem_msg->obs[i].length);
                box3d.push_back(tem_msg->obs[i].width);
                box3d.push_back((tem_msg->obs[i].azimuth + heading_car) * 180.0 / M_PI);
                // box3d.push_back(tem_msg->obs[i].azimuth * 180.0 / M_PI)
            }
            else{
                 box3d.push_back(tem_msg->obs[i].x);
                 box3d.push_back(tem_msg->obs[i].y);
                 box3d.push_back(tem_msg->obs[i].length);
                 box3d.push_back(tem_msg->obs[i].width);
                 box3d.push_back(tem_msg->obs[i].azimuth * 180.0 / M_PI);
            }
            box3d.push_back(tem_msg->obs[i].z);
            box3d.push_back(tem_msg->obs[i].height);
            box3d.push_back(int(tem_msg->obs[i].classification));
            box3d.push_back(tem_msg->obs[i].confidence);
            box3d.push_back(i);
            indexpointsflags.push_back(0);
            if(int(tem_msg->obs[i].classification)!=7){
                //std::cout <<"--------------  " << i <<"  " << tem_msg->obs[i].points.size() << std::endl;
                if(tem_msg->obs[i].points.size()>12){
                    indexpoints[i] = tem_msg->obs[i].points;
                    indexpointsflags[i]=1;
                }
            }
            else{
                indexpoints[i] = tem_msg->obs[i].points;
                indexpointsflags[i]=2;
            }
        }
        //corners3d = boxes_to_corners_3d(box3d);
    }
    else{
        std::cout <<"no object"  << std::endl;
    }
}



std::vector<std::vector<std::vector<float>>> Track_sort::boxes_to_corners_3d(std::vector<std::vector<float>> box){
    /*
     7 -------- 4
    /|         / |
    6 -------- 5 .
    | |        | |
    . 3 -------- 0
    |/         |/
    2 -------- 1
    Args:
        boxes3d:  (N, 7) [x, y, z, dx, dy, dz, heading], (x, y, z) is the box center
    Returns:
    */
    for(std::size_t i=0;i<box.size();i++)
    {
        std::vector<std::vector<float>> box_corners;
        //std::cout << box[i][0] << ", "<< box[i][1] << ", "<<box[i][2]<< ", " <<box[i][3]<< ", " <<box[i][4]<< ", " <<box[i][5]<< ", " <<box[i][6] <<std::endl;
        float l = box[i][4];
        float w = box[i][3];
        float h = box[i][5];
        std::vector<float> position = {box[i][0],box[i][1],box[i][2]};
        std::vector<std::vector<float>> R = rotz( 1.5*M_PI - box[i][6]);
        std::vector<std::vector<float>> corners = {
                {l/2,  w/2,   -h/2},
                {l/2,  -w/2,  -h/2},
                {-l/2, -w/2,  -h/2},
                {-l/2, w/2,   -h/2},
                { l/2 , w/2,   h/2},
                { l/2, -w/2,   h/2},
                {-l/2, -w/2,   h/2},
                {-l/2,  w/2,   h/2}
        };
        for(int n=0;n<8;n++){
            std::vector<float> box_corner;
            for(int m=0;m<3;m++){
                float temp = R[0][m] * corners[n][0] + R[1][m] * corners[n][1] +R[2][m] * corners[n][2] + position[m];
                //std::cout << temp << " ";
                box_corner.push_back(temp);
            }
            //std::cout << std::endl;
            box_corners.push_back(box_corner);
        }
        corners3d.push_back(box_corners);
    }
    return corners3d;
}
std::vector<std::vector<std::vector<float>>> Track_sort::boxes_to_corners_3d(xt::xarray<float> box){
    /*
     7 -------- 4
    /|         / |
    6 -------- 5 .
    | |        | |
    . 3 -------- 0
    |/         |/
    2 -------- 1
    Args:
        boxes3d:  (N, 7) [x, y, z, dx, dy, dz, heading], (x, y, z) is the box center
    Returns:
    */

    for(std::size_t i=0;i< box.size()/12; i++)
    {
        std::vector<std::vector<float>> box_corners;
        //std::cout << box[i][0] << ", "<< box[i][1] << ", "<<box[i][2]<< ", " <<box[i][3]<< ", " <<box[i][4]<< ", " <<box[i][5]<< ", " <<box[i][6] <<std::endl;
        float l = box(i,4);
        float w = box(i,3);
        float h = box(i,5);

        //label,speed,id,sorces
        object_label.push_back({box(i,7),box(i,8),box(i,9),box(i,10)});
        //std::vector<float> position={box(i,0),box(i,1),box(i,2)};
        //std::vector<std::vector<float>> R = rotz( 1.5*M_PI - box(i,6));
        std::vector<float> position;
        std::vector<std::vector<float>> R;
        if(absolutecoordinate){
            float object_pre_x ;
            float object_pre_y ;
            transformToRelativeCoordinates(box(i,0), box(i,1), x_car, y_car, heading_car, object_pre_x, object_pre_y);
            position={object_pre_x, object_pre_y, box(i,2)};
            R = rotz( 0.5*M_PI - (box(i,6) - heading_car) );
        }else{
            position={box(i,0),box(i,1),box(i,2)};
            R = rotz( 0.5*M_PI - box(i,6));
        }
        //std::vector<std::vector<float>> R = rotz( 0.5*M_PI - box(i,6));
        std::vector<std::vector<float>> corners = {
                {l/2,  w/2,   -h/2},
                {l/2,  -w/2,  -h/2},
                {-l/2, -w/2,  -h/2},
                {-l/2, w/2,   -h/2},
                { l/2 , w/2,   h/2},
                { l/2, -w/2,   h/2},
                {-l/2, -w/2,   h/2},
                {-l/2,  w/2,   h/2}
        };
        for(int n=0;n<8;n++){
            std::vector<float> box_corner;
            for(int m=0;m<3;m++){
                float temp = R[0][m] * corners[n][0] + R[1][m] * corners[n][1] +R[2][m] * corners[n][2] + position[m];
                //std::cout << temp << " ";
                box_corner.push_back(temp);
            }
            //std::cout << std::endl;
            box_corners.push_back(box_corner);
        }
        corners3d.push_back(box_corners);
    }
    return corners3d;
}

std::vector<std::vector<float>> Track_sort::rotz(float t){
    float c = cos(t);
    float s = sin(t);
    std::vector<std::vector<float>> rotate_mat = {{c,  s,  0}, {-s,  c,  0}, {0, 0,  1}};
    return rotate_mat;
}
void Track_sort::publish_show(){
    visualization_msgs::MarkerArray MarkerArray;
    visualization_msgs::Marker markertemp;
    markertemp.action=visualization_msgs::Marker::DELETEALL;
    markertemp.header.frame_id = "/car";
    markertemp.header.stamp = ros::Time::now();
    MarkerArray.markers.push_back(markertemp);
    for(std::size_t box_index=0;box_index<corners3d.size();box_index++){
        //std::cout <<"#: " << object_label[box_index][2]  << std::endl;
        std::vector<float> color = class_color[int(object_label[box_index][0])];
        //std::cout <<"######################: " << color[0]  << std::endl;
        visualization_msgs::Marker line_list = vector2marker(corners3d[box_index],box_index,color);
        visualization_msgs::Marker text = vector2test(corners3d[box_index],box_index,color);
        MarkerArray.markers.push_back(line_list);
        MarkerArray.markers.push_back(text);
    }
    //std::cout <<"######################: " <<MarkerArray.markers.size() << " " << corners3d.size() << std::endl;
    text_label_array_pub.publish(MarkerArray);
    MarkerArray.markers.clear();
    corners3d.clear();
    object_label.clear();
}


visualization_msgs::Marker Track_sort::vector2marker(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color){
    visualization_msgs::Marker line_list;
    line_list.header.frame_id  = "/car";
    line_list.header.stamp  = ros::Time::now();
    line_list.ns = "points_and_lines";
    line_list.lifetime =ros::Duration();
    line_list.action = visualization_msgs::Marker::ADD;
    line_list.pose.orientation.w = 1.0;
    line_list.id = i;
    line_list.type = visualization_msgs::Marker::LINE_LIST;
    //line width
    line_list.scale.x = 0.2;
    //line_list.scale.y = 0.1;
    //line_list.scale.z = 0.1;
    //color green
    line_list.color.a = 1;
    line_list.color.r = color[0];
    line_list.color.g = color[1];
    line_list.color.b = color[2];

    geometry_msgs::Point p0, p1, p2, p3;
    geometry_msgs::Point p4, p5, p6, p7;

    p0.x = box_one[0][0]; p0.y = box_one[0][1] ; p0.z = box_one[0][2];
    p1.x = box_one[1][0]; p1.y = box_one[1][1] ; p1.z = box_one[1][2];
    p2.x = box_one[2][0]; p2.y = box_one[2][1] ; p2.z = box_one[2][2];
    p3.x = box_one[3][0]; p3.y = box_one[3][1] ; p3.z = box_one[3][2];
    p4.x = box_one[4][0]; p4.y = box_one[4][1] ; p4.z = box_one[4][2];
    p5.x = box_one[5][0]; p5.y = box_one[5][1] ; p5.z = box_one[5][2];
    p6.x = box_one[6][0]; p6.y = box_one[6][1] ; p6.z = box_one[6][2];
    p7.x = box_one[7][0]; p7.y = box_one[7][1] ; p7.z = box_one[7][2];

    //bottom
    line_list.points.push_back(p0); line_list.points.push_back(p1);
    line_list.points.push_back(p1); line_list.points.push_back(p2);
    line_list.points.push_back(p2); line_list.points.push_back(p3);
    line_list.points.push_back(p3); line_list.points.push_back(p0);
    //top
    line_list.points.push_back(p4); line_list.points.push_back(p5);
    line_list.points.push_back(p5); line_list.points.push_back(p6);
    line_list.points.push_back(p6); line_list.points.push_back(p7);
    line_list.points.push_back(p7); line_list.points.push_back(p4);
    //side
    line_list.points.push_back(p0); line_list.points.push_back(p4);
    line_list.points.push_back(p1); line_list.points.push_back(p5);
    line_list.points.push_back(p2); line_list.points.push_back(p6);
    line_list.points.push_back(p3); line_list.points.push_back(p7);

    //direction
    // line_list.points.push_back(p0); line_list.points.push_back(p5);
    // line_list.points.push_back(p1); line_list.points.push_back(p4);
    {
        geometry_msgs::Point p_temp;
        p_temp.x = (box_one[4][0] + box_one[5][0])/2;
        p_temp.y = (box_one[4][1] + box_one[5][1])/2;
        p_temp.z =box_one[4][2];
        geometry_msgs::Point p_temp2;
        p_temp2.x = (box_one[4][0]*3 + box_one[7][0])/4;
        p_temp2.y = (box_one[4][1]*3 + box_one[7][1])/4;
        p_temp2.z =box_one[4][2];
        line_list.points.push_back(p_temp);
        line_list.points.push_back(p_temp2);

        geometry_msgs::Point p_temp3;
        p_temp3.x = (box_one[5][0]*3 + box_one[6][0])/4;
        p_temp3.y = (box_one[5][1]*3 + box_one[6][1])/4;
        p_temp3.z =box_one[6][2];
        line_list.points.push_back(p_temp);
        line_list.points.push_back(p_temp3);

        geometry_msgs::Point p_temp4;
        p_temp4.x = (box_one[5][0] + box_one[4][0] + box_one[7][0] + box_one[6][0])/4;
        p_temp4.y = (box_one[5][1] + box_one[4][1] + box_one[7][1] + box_one[6][1])/4;
        p_temp4.z =box_one[4][2];
        line_list.points.push_back(p_temp);
        line_list.points.push_back(p_temp4);
    }




    return line_list;
}
visualization_msgs::Marker Track_sort::vector2test(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color)
{
    visualization_msgs::Marker text;
    text.header.frame_id = "/car";
    text.header.stamp = ros::Time::now();
    text.ns = "basic_shapes";
    text.action = visualization_msgs::Marker::ADD;
    text.lifetime =ros::Duration();
    text.pose.orientation.w = 1;
    text.pose.position.x = box_one[5][0]+0.3*(box_one[5][0]-box_one[4][0]);
    text.pose.position.y = box_one[5][1]+0.3*(box_one[5][1]-box_one[4][1]);
    text.pose.position.z = box_one[5][2]+0.3*(box_one[5][2]-box_one[4][2]);
    text.id = i;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.scale.z = 1.4;

    text.color.a = 1;
    text.color.r = 1;
    text.color.g =1;
    text.color.b =0;
    //label,speed,id,sorces

    std::string speed = std::to_string(int(object_label[i][1]*100));
    switch (speed.size()) {
        case 1:speed="0.0" + speed;break;
        case 2:speed="0." + speed;break;
        default: speed.insert(speed.end()-2,'.');
    }
    // text.text = class_name[int(object_label[i][0])] + "-" + std::to_string(int(object_label[i][2])) + "-" + speed;
    text.text = std::to_string(int(object_label[i][2]));

    return text;

}


void Track_sort::run(){

    ros::Rate rate(30);
    while (ros::ok()) {
        ros::spinOnce();
        if(dataeffective){
            long stamp = ros::Time::now().toSec() * 1000;
            std::vector<std::size_t> shape = {box3d.size() / 10, 10};  //x,y,l,w,yaw,z,h,label,sorces,index
            xt::xarray<float> box3d_xtensor = xt::adapt(box3d, shape);
            std::cout<<"object angle "<<xt::view(box3d_xtensor, xt::all(), 4) <<"\n";
            auto tracker_out = tracker.update(box3d_xtensor);
            std::cout <<"out: " << xt::adapt(tracker_out.shape()) <<  std::endl;
            // x,y,l,w,yaw,h,z,label,speed,id,sorces,hits, currentindex
            // 0 1 2 3  4  5  6   7     8    9   10    11   12
            std::vector<int> index2 = {0, 1, 5, 2, 3, 6, 4, 7, 8, 9, 10, 12};
            xt::xarray<float> tracker_sort = xt::zeros<float>({int(tracker_out.shape(0)), 12});
            for (std::size_t j = 0; j < index2.size(); ++j) {
                xt::view(tracker_sort, xt::all(), j) = xt::view(tracker_out , xt::all(), index2[j]);
            }
            // x,y,z,l, w, z,yaw,label,speed,id,sorces, currentindex
            // 0 1 2 3  4  5  6   7     8    9   10    11
            xt::view(tracker_sort, xt::all(), 6) = xt::view(tracker_sort, xt::all(), 6) *M_PI/180.0;
            std::cout<<"Sort tracker angle "<<xt::view(tracker_sort, xt::all(), 11)<<"\n";
            std::cout<<"Sort tracker angle "<<xt::view(tracker_sort, xt::all(), 9)<<"\n";
            corners3d = boxes_to_corners_3d(tracker_sort);
            common_msgs::sensorobjects lidar_obs;
            lidar_obs.timestamp = timestamp;
            lidar_obs.gpstime = timestamp;
            lidar_obs.isvalid = 1;
            for(std::size_t i=0;i< tracker_sort.size()/12; i++)
            {
                std::vector<std::vector<float>> box_corners;
                // x,y,z,l, w, z,yaw,label,speed,id,sorces, currentindex
                // 0 1 2 3  4  5  6   7     8    9   10    11
                int currentindex = tracker_sort(i,11);
                common_msgs::sensorobject lidar_ob;
                lidar_ob.id = tracker_sort(i,9);
                lidar_ob.x = tracker_sort(i,0);
                lidar_ob.y = tracker_sort(i,1);
                lidar_ob.z = tracker_sort(i,2);
                lidar_ob.relspeedy = 0;
                lidar_ob.relspeedx = 0;
                lidar_ob.azimuth = tracker_sort(i,6);     //
                lidar_ob.width = tracker_sort(i,3);
                lidar_ob.height = tracker_sort(i,5);
                lidar_ob.length = tracker_sort(i,4);
                lidar_ob.value = 2;
                lidar_ob.confidence = tracker_sort(i,10);
                lidar_ob.classification = tracker_sort(i,7);
                for (const auto &corner : corners3d[i]) {
                    common_msgs::point3d pt;
                    pt.x = corner[0];
                    pt.y = corner[1];
                    pt.z = corner[2];
                    lidar_ob.points.push_back(pt);
                }
                if (currentindex>0 & indexpointsflags[currentindex]) {
                    int a=0 ;
                    if(indexpointsflags[currentindex]==1){
                        a=8;
                    }
                    for(int j=a;j<indexpoints[currentindex].size();j++){
                        common_msgs::point3d pt;
                        pt.x = indexpoints[currentindex][j].x ;
                        pt.y = indexpoints[currentindex][j].y ;
                        pt.z = 0;
                        lidar_ob.points.push_back(pt);
                    }
                }
                else {
                    for (std::size_t j = 0; j < 4; ++j) {
                        //std::cout << i <<" "<< j << " " << corners3d[i][j][0]<<  " " << corners3d[i][j][1] << " " << corners3d[i][j][2] <<std::endl;
                        common_msgs::point3d pt;
                        //pt.x = corners3d[cnt][j][0]+ lidar2back[0];
                        //pt.y = corners3d[cnt][j][1]+ lidar2back[1];
                        pt.x = corners3d[i][j][0];
                        pt.y = corners3d[i][j][1];
                        pt.z = 0;
                        lidar_ob.points.push_back(pt);
                    }
                }

                lidar_obs.obs.push_back(lidar_ob);
            }


            pub_lidarobject.publish(lidar_obs);


            // std::cout << tracker_sort.size() << std::endl;
            // std::cout << xt::adapt(tracker_sort.shape()) << std::endl;
//            publish_show();

            box3d.clear();
            indexpoints.clear();
            indexpointsflags.clear();
            corners3d.clear();
            object_label.clear();


            dataeffective= false;
            float time1 = ros::Time::now().toSec() * 1000 - stamp;
            std::cout  << "ALL TRACKER TIME: "  << time1 << "ms !" << std::endl;
        }
        rate.sleep();
    }


}



#endif //POINT_CLOUD_TRACK_H
