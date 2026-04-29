#pragma once

#include <ros/ros.h>

#include "common_msgs/elapsedtime.h"
#include <jsk_rviz_plugins/OverlayText.h>

#include <mutex>

class TimeViewer
{
public:
  TimeViewer(ros::NodeHandle nh);
  ~TimeViewer();
  bool init(void);
  void run();  

private:
  void SubCallback_perception(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_decisionplan(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_control(const common_msgs::elapsedtime::ConstPtr& msg);
  void SubCallback_controllat(const common_msgs::elapsedtime::ConstPtr& msg);
  void SubCallback_interaction(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_fusion(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_track(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_light(const common_msgs::elapsedtime::ConstPtr &msg);
  void SubCallback_traPre(const common_msgs::elapsedtime::ConstPtr &msg);
private: 
    ros::Subscriber sub_perception;
    ros::Subscriber sub_decisionplan;
    ros::Subscriber sub_control;
    ros::Subscriber sub_controllat;
    ros::Subscriber sub_interaction;
    ros::Subscriber sub_fusion;
    ros::Subscriber sub_track;
    ros::Subscriber sub_light;
    ros::Subscriber sub_tra_pre;
    common_msgs::elapsedtime m_currenttimePerception;
    common_msgs::elapsedtime m_currenttimeDecisionPlanning;
    common_msgs::elapsedtime m_currenttimeControl;
    common_msgs::elapsedtime m_currenttimeControllat;
    common_msgs::elapsedtime m_currenttimeInteraction;
    common_msgs::elapsedtime m_currenttimeFusion;
    common_msgs::elapsedtime m_currenttimeTrack;
    common_msgs::elapsedtime m_currenttimeLight;
    common_msgs::elapsedtime m_trajectory_pre_time;

    std::mutex m_currenttimePerceptionMutex;
    std::mutex m_currenttimeDecisionPlanningMutex;
    std::mutex m_currenttimeControlMutex;
    std::mutex m_currenttimeControllatMutex;
    std::mutex m_currenttimeInteractionMutex;
    std::mutex m_currenttimeFusionMutex;
    std::mutex m_currenttimeTrackMutex;
    std::mutex m_currenttimeLightMutex;
    std::mutex m_trajectoryPreTimeMutex;

    std::string   m_timePerception       = "elapsedtime/perception";
	  std::string   m_timeDecisionPlanning = "elapsedtime/decision_planning";
    std::string   m_timeControl          = "elapsedtime/controllon";
    std::string   m_timeControllat       = "elapsedtime/controllat";
    std::string   m_timeInteraction      = "elapsedtime/interaction";
    std::string   m_timeFusion           = "objectfusion/elapsedtime";
    std::string   m_timeTrack            = "objectTrack/elapsedtime";  
    std::string   m_timeLight            = "/elapsedtime/trafficlight";  
    std::string   m_timeTrajectory       = "trajectory_pre_time"; 
    jsk_rviz_plugins::OverlayText m_text;
	  ros::Publisher m_publiserText;  
};
