#ifndef SENSOROBJECTSVIEWER_H
#define SENSOROBJECTSVIEWER_H

#include <ros/ros.h>

#include <visualization_msgs/MarkerArray.h>
#include <common_msgs/sensorobjects.h>

class SensorObjectsViewer
{
public:
	SensorObjectsViewer(ros::NodeHandle nh, ros::NodeHandle privt_nh);
	~SensorObjectsViewer();

	void Display();
private:
	void cb_sensorobjects(const common_msgs::sensorobjects::ConstPtr& msg);

	ros::Subscriber sub_objects;
	ros::Publisher  pub_objectsMarker;
	std::string myframe      = "car";
	std::string marker_color = "white";
	bool marker_reverse = true;
	//std::vector<std::vector<float>> class_color = {{1.0, 0.0, 0},{0.0, 1.0, 0},{0.0, 0.0, 1.0},{1.0, 1.0, 0},{0, 1.0, 1.0},{0.5, 0.0, 1.0},{0, 0.5, 1},{0.5, 0.5, 0},{0.5,0,0}};
	std::vector<std::vector<float>> class_color = {{1.0, 0.0, 0},{0.0, 1.0, 0},{0.0, 0.0, 1.0},{1.0, 1.0, 0},{0, 1.0, 1.0},{0.5, 0.0, 1.0},{0, 0.5, 1},{0.5, 0.5, 0},{1,0,0}};
	std::vector<std::string> class_name = {"car", "bic", "bus", "tri", "ped", "cone", "tru", "unk","img"};
	
};

#endif