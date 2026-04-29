#ifndef TRAJECTORY_VISUALIZER_H
#define TRAJECTORY_VISUALIZER_H

#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>
#include <common_msgs/sensorobject.h>
#include <json.hpp>
#include <fstream>

class TrajectoryVisualizer {
public:
    TrajectoryVisualizer(ros::NodeHandle& nh, bool view_rfu);
    // 添加新的方法声明
    void addDetectedObject(float x_relative, float y_relative) {
        detected_objects_.emplace_back(x_relative, y_relative);
    }
    void setPlanningTrajectory(const std::vector<std::pair<float, float>>& trajectory) {
        planning_trajectory_ = trajectory;
    }    // 判断两条线段是否相交
    bool doSegmentsIntersect(float x1, float y1, float x2, float y2,
                            float x3, float y3, float x4, float y4) const {
        float denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
        if (denominator == 0) return false;  // 平行或重合

        float t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denominator;
        float u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denominator;

        return (t >= 0 && t <= 1 && u >= 0 && u <= 1);
    }    // 判断轨迹是否与规划路径相交
    bool isTrajectoryIntersectingWithPlanning(const std::vector<geometry_msgs::Point>& trajectory_points) const {
        if (planning_trajectory_.empty() || trajectory_points.size() < 2) return false;

        // 遍历轨迹的每个线段
        for (size_t i = 0; i < trajectory_points.size() - 1; i++) {
            float x1 = trajectory_points[i].x;
            float y1 = trajectory_points[i].y;
            float x2 = trajectory_points[i + 1].x;
            float y2 = trajectory_points[i + 1].y;

            // 遍历规划轨迹的每个线段
            for (size_t j = 0; j < planning_trajectory_.size() - 1; j++) {
                float x3 = planning_trajectory_[j].first;
                float y3 = planning_trajectory_[j].second;
                float x4 = planning_trajectory_[j + 1].first;
                float y4 = planning_trajectory_[j + 1].second;

                if (doSegmentsIntersect(x1, y1, x2, y2, x3, y3, x4, y4)) {
                    return true;
                }
            }
        }
        return false;
    }
    void clearDetectedObjects() {
        detected_objects_.clear();
    }
    // 获取检测目标数量（用于调试）
    size_t getDetectedObjectCount() const {
        return detected_objects_.size();
    }

    // 检查点是否在任何检测目标附近
    bool isNearAnyDetectedObject(float x, float y, float threshold = 1.0) const {
        for (const auto& obj : detected_objects_) {
            float dx = x - obj.x;
            float dy = y - obj.y;
            float distance = std::sqrt(dx*dx + dy*dy);
            if (distance <= threshold) {
                return true;
            }
        }
        return false;
    }   

    bool loadJsonFile(const std::string& json_path);
    void visualizeJsonTrajectories();
    void visualizePredictedTrajectory(
        const std::vector<geometry_msgs::Point>& trajectory_points,
        const common_msgs::sensorobject& sensor_obs);
    void publish();
    void clear();
    void lonlatToXY(double lon, double lat, double& x, double& y);
    // 添加设置自车位置的函数
    void setCarPosition(double lon, double lat) {
        lon_car_ = lon;
        lat_car_ = lat;
    }
    // 添加设置函数
    void setReferencePoint(double lon, double lat) {
        lon_O_ = lon;
        lat_O_ = lat;
    }
    
    // 添加设置航向角的函数
    void setHeadingCar(float heading) {
        heading_car_ = heading;
    }

private:
    // 添加HSV转RGB的辅助函数声明
    void hsvToRgb(float h, float s, float v, float& r, float& g, float& b);
    std::vector<std::pair<float, float>> planning_trajectory_;  // 存储规划轨迹点

    // 添加成员变量存储检测目标的相对位置
    struct DetectedObject {
        float x;
        float y;
        DetectedObject(float x_, float y_) : x(x_), y(y_) {}
    };
    std::vector<DetectedObject> detected_objects_;
    ros::Publisher marker_pub_;
    visualization_msgs::MarkerArray marker_array_;
    int marker_id_;
    bool view_rfu_;
    size_t current_frame_index_;
    bool json_loaded_;
    nlohmann::json json_data_;
    
    // 参考点经纬度
    double lon_O_;
    double lat_O_;
    
    // 自车位置
    double lon_car_;
    double lat_car_;
    float heading_car_;
};

#endif // TRAJECTORY_VISUALIZER_H