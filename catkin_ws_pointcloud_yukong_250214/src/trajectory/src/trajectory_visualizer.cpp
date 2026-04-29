#include "trajectory_visualizer.h"
#include <fstream>  // 添加头文件以支持文件操作

TrajectoryVisualizer::TrajectoryVisualizer(ros::NodeHandle& nh, bool view_rfu) 
    : marker_id_(0), view_rfu_(view_rfu), current_frame_index_(0), json_loaded_(false) {
    marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>("trajectory_cluster_rviz", 1);
}

bool TrajectoryVisualizer::loadJsonFile(const std::string& json_path) {
    try {
        std::ifstream file(json_path);
        if (!file.is_open()) {
            ROS_ERROR("Failed to open JSON file: %s", json_path.c_str());
            return false;
        }
        file >> json_data_;
        json_loaded_ = true;
        return true;
    } catch (const std::exception& e) {
        ROS_ERROR("Error loading JSON file: %s", e.what());
        return false;
    }
}
/*************************************************
Function:       绝对坐标转为相对坐标
Description:    输入目标绝对坐标、车辆绝对坐标、车辆航向角，返回目标相对车辆坐标
*************************************************/
void transformToRelativeCoordinates(float x_obj, float y_obj, float x_car, float y_car, float heading_car, float& object_pre_x, float& object_pre_y){
    object_pre_x = (x_obj - x_car)*std::cos(heading_car) - (y_obj - y_car)*std::sin(heading_car);
    object_pre_y = (x_obj - x_car)*std::sin(heading_car) + (y_obj - y_car)*std::cos(heading_car);

}
void TrajectoryVisualizer::visualizeJsonTrajectories() {
    if (!json_loaded_ || json_data_["c001"].empty()) return;
    
    // 控制是否保存JSON文件
    const int save_json = 0;  // 设为1时保存，设为0时不保存

    // 新的JSON对象用于存储符合条件的轨迹
    nlohmann::json filtered_trajectories;
    
    // 首先发送一个清除所有旧轨迹的命令
    visualization_msgs::Marker delete_marker;
    delete_marker.header.frame_id = "car";
    delete_marker.header.stamp = ros::Time::now();
    delete_marker.ns = "json_trajectories";
    delete_marker.action = visualization_msgs::Marker::DELETEALL;
    marker_array_.markers.push_back(delete_marker);
    
    size_t marker_id = 0;
    bool found_valid_trajectory = false;
    const float PROBABILITY_THRESHOLD = 0.1;

    // 获取自车位置的绝对坐标
    double x_car, y_car;
    lonlatToXY(lon_car_, lat_car_, x_car, y_car);
    
    for (const auto& frame : json_data_["c001"]) {
        if (!frame.contains("trajectoryList")) continue;
        
        for (const auto& trajectory : frame["trajectoryList"]) {
            if (trajectory["pointList"].empty()) continue;
            
            // 检查轨迹概率
            if (!trajectory.contains("probability") || 
                trajectory["probability"].get<float>() <= PROBABILITY_THRESHOLD) {
                continue;
            }
            
            // 转换轨迹点到相对坐标
            std::vector<geometry_msgs::Point> transformed_points;
            transformed_points.reserve(trajectory["pointList"].size());
            
            for (const auto& point : trajectory["pointList"]) {
                double x_obj, y_obj;
                lonlatToXY(point["longitude"].get<double>(), 
                          point["latitude"].get<double>(), 
                          x_obj, y_obj);
                
                float x_obj_relative, y_obj_relative;
                transformToRelativeCoordinates(x_obj, y_obj, x_car, y_car, heading_car_, 
                                             x_obj_relative, y_obj_relative);
                
                geometry_msgs::Point p;
                if (!view_rfu_) {
                    p.x = y_obj_relative - 2.0;
                    p.y = -x_obj_relative;
                } else {
                    p.x = x_obj_relative;
                    p.y = y_obj_relative;
                }
                p.z = 0;
                
                transformed_points.push_back(p);
            }
            
            // 检查轨迹是否与规划路径相交
            if (!isTrajectoryIntersectingWithPlanning(transformed_points)) {
                continue;
            }
            
            found_valid_trajectory = true;
            
            // 将符合条件的轨迹添加到新的JSON对象中
            filtered_trajectories["c001"].push_back(trajectory);

            // 创建轨迹marker
            visualization_msgs::Marker line_strip;
            line_strip.header.frame_id = "car";
            line_strip.header.stamp = ros::Time::now();
            line_strip.ns = "json_trajectories";
            line_strip.id = marker_id++;
            line_strip.type = visualization_msgs::Marker::LINE_STRIP;
            line_strip.action = visualization_msgs::Marker::ADD;
            line_strip.scale.x = 1;
            line_strip.lifetime = ros::Duration(0.1);  // 设置marker的生命周期为0.1秒
            
            line_strip.pose.orientation.w = 1.0;
            line_strip.color.r = 1;
            line_strip.color.g = 0;
            line_strip.color.b = 0;
            line_strip.color.a = 0.5;
            
            line_strip.points = transformed_points;
            marker_array_.markers.push_back(std::move(line_strip));
            
            // ROS_INFO("Added trajectory with probability: %.3f", 
            //          trajectory["probability"].get<float>());
        }
    }
    
    if (!found_valid_trajectory) {
        ROS_INFO("No valid trajectories found (probability > %.1f and intersecting with planning path)", 
                 PROBABILITY_THRESHOLD);
    } else {
        ROS_INFO("Added %zu valid trajectories", marker_array_.markers.size() - 1);  // -1 for delete marker
    }

    // 如果需要保存JSON文件
    if (save_json == 1 && !filtered_trajectories.empty()) {
        std::ofstream file("/data/c_grip/trj_filter.json");
        if (file.is_open()) {
            file << filtered_trajectories.dump(4);  // 格式化输出
            file.close();
            ROS_INFO("Filtered trajectories saved to trj_filter.json");
        } else {
            ROS_ERROR("Failed to open file for writing: trj_filter.json");
        }
    }
}

// 在类中添加publish方法（如果还没有的话）
void TrajectoryVisualizer::publish() {
    if (!marker_array_.markers.empty()) {
        marker_pub_.publish(marker_array_);
        marker_array_.markers.clear();  // 发布后立即清空
    }
}


// 不再需要clear函数，因为在visualizeJsonTrajectories开始时就清除了
// 添加HSV转RGB的辅助函数
void TrajectoryVisualizer::hsvToRgb(float h, float s, float v, float& r, float& g, float& b) {
    float c = v * s;
    float x = c * (1 - std::abs(std::fmod(h * 6, 2) - 1));
    float m = v - c;
    
    if (h < 1.0/6.0) {
        r = c; g = x; b = 0;
    } else if (h < 2.0/6.0) {
        r = x; g = c; b = 0;
    } else if (h < 3.0/6.0) {
        r = 0; g = c; b = x;
    } else if (h < 4.0/6.0) {
        r = 0; g = x; b = c;
    } else if (h < 5.0/6.0) {
        r = x; g = 0; b = c;
    } else {
        r = c; g = 0; b = x;
    }
    
    r += m;
    g += m;
    b += m;
}

void TrajectoryVisualizer::visualizePredictedTrajectory(
    const std::vector<geometry_msgs::Point>& trajectory_points,
    const common_msgs::sensorobject& sensor_obs) {
    
    visualization_msgs::Marker line_strip;
    line_strip.header.frame_id = "car";
    line_strip.header.stamp = ros::Time::now();
    line_strip.ns = "predicted_trajectories";
    line_strip.id = marker_id_++;
    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    line_strip.action = visualization_msgs::Marker::ADD;
    line_strip.scale.x = 0.1;
    
    // 预测轨迹使用红色
    line_strip.color.r = 1.0;
    line_strip.color.g = 0.0;
    line_strip.color.b = 0.0;
    line_strip.color.a = 1.0;
    
    for (const auto& point : trajectory_points) {
        line_strip.points.push_back(point);
    }
    
    marker_array_.markers.push_back(line_strip);
}

// void TrajectoryVisualizer::publish() {
//     if (!marker_array_.markers.empty()) {
//         marker_pub_.publish(marker_array_);
//     }
// }

void TrajectoryVisualizer::clear() {
    marker_array_.markers.clear();
    marker_id_ = 0;
}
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

void TrajectoryVisualizer::lonlatToXY(double lon, double lat, double& x, double& y) {
    // 使用你现有的经纬度转换函数
    lonlat_to_xyznew(lon, lat, lon_O_, lat_O_, x, y);
};
