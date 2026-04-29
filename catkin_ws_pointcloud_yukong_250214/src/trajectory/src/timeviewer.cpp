#include "timeviewer.h"

#include <iostream>


TimeViewer::TimeViewer(ros::NodeHandle nh)
{
    std::cout << "TimeViewer constructor." << std::endl;
 
    sub_perception   = nh.subscribe(m_timePerception, 2, &TimeViewer::SubCallback_perception, this);
    sub_decisionplan = nh.subscribe(m_timeDecisionPlanning, 2, &TimeViewer::SubCallback_decisionplan, this);
    sub_control      = nh.subscribe(m_timeControl, 2, &TimeViewer::SubCallback_control, this);
    sub_controllat   = nh.subscribe(m_timeControllat, 2, &TimeViewer::SubCallback_controllat, this);
    sub_interaction  = nh.subscribe(m_timeInteraction, 2, &TimeViewer::SubCallback_interaction, this);
	sub_fusion       = nh.subscribe(m_timeFusion, 2, &TimeViewer::SubCallback_fusion, this);
    sub_track        = nh.subscribe(m_timeTrack, 2, &TimeViewer::SubCallback_track, this);
    sub_light        = nh.subscribe(m_timeLight, 2, &TimeViewer::SubCallback_light, this);
    sub_tra_pre        = nh.subscribe(m_timeTrajectory, 2, &TimeViewer::SubCallback_light, this);
    m_publiserText = nh.advertise<jsk_rviz_plugins::OverlayText>("elapsedtime", 1, true);

    m_text.action = jsk_rviz_plugins::OverlayText::ADD;
    m_text.width  = 300;
    m_text.height = 150;

    m_text.left = 10;
    m_text.top  = 630;
    m_text.text_size = 12;
    m_text.line_width = 2;
    m_text.font = "DejaVu Sans Mono";

    std_msgs::ColorRGBA fgColor;
    fgColor.r = 25 / 255.0;
    fgColor.g = 1;
    fgColor.b = 240.0 / 255.0;
    fgColor.a = 1;
    
    std_msgs::ColorRGBA bgColor;
    bgColor.r = 0;
    bgColor.g = 0;
    bgColor.b = 0;
    bgColor.a = 0.2;

    m_text.fg_color = fgColor;
    m_text.bg_color = bgColor;
}

TimeViewer::~TimeViewer()
{
    std::cout << "TimeViewer deconstructor start." << std::endl;

    std::cout << "TimeViewer deconstructor end." << std::endl;
}


void TimeViewer::run()
{
    ros::Rate rate(10);

    std::string head = "elapsed time";

    while (ros::ok())
    {
        ros::spinOnce();

        common_msgs::elapsedtime l_currenttimePerception;
        common_msgs::elapsedtime l_currenttimeDecisionPlanning;
        common_msgs::elapsedtime l_currenttimeControl;
        common_msgs::elapsedtime l_currenttimeControllat;
        common_msgs::elapsedtime l_currenttimeInteraction;
        common_msgs::elapsedtime l_currenttimeFusion;
        common_msgs::elapsedtime l_currenttimeTrack;
        common_msgs::elapsedtime l_currenttimeLight;
        common_msgs::elapsedtime l_pre_time;
        {
            std::unique_lock<std::mutex> lk(m_currenttimePerceptionMutex);
            l_currenttimePerception = m_currenttimePerception;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeDecisionPlanningMutex);
            l_currenttimeDecisionPlanning = m_currenttimeDecisionPlanning;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeControlMutex);
            l_currenttimeControl = m_currenttimeControl;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeControllatMutex);
            l_currenttimeControllat = m_currenttimeControllat;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeInteractionMutex);
            l_currenttimeInteraction = m_currenttimeInteraction;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeFusionMutex);
            l_currenttimeFusion = m_currenttimeFusion;
        }
        {
            std::unique_lock<std::mutex> lk(m_currenttimeTrackMutex);
            l_currenttimeTrack = m_currenttimeTrack; 
        }

        {
            std::unique_lock<std::mutex> lk(m_currenttimeLightMutex);
            l_currenttimeLight = m_currenttimeLight;
        }

        {
            std::unique_lock<std::mutex> lk(m_trajectoryPreTimeMutex);
            l_pre_time = m_trajectory_pre_time;
        }
        std::string t_perception       = std::to_string(l_currenttimePerception.time);
        std::string t_decision_planing = std::to_string(l_currenttimeDecisionPlanning.time);
        std::string t_objectFusion     = std::to_string(l_currenttimeFusion.time);
        std::string t_objectTrack      = std::to_string(l_currenttimeTrack.time);
        std::string t_control          = std::to_string(l_currenttimeControl.time);
        std::string t_controllat       = std::to_string(l_currenttimeControllat.time);
        std::string t_interaction      = std::to_string(l_currenttimeInteraction.time);
        std::string t_light            = std::to_string(l_currenttimeLight.time);
        std::string t_trajectory_pre_time           = std::to_string(l_pre_time.time);

        m_text.text = head
            + "\n- perception: " + t_perception
            + "\n- fusion: " + t_objectFusion
            + "\n- track: " + t_objectTrack
            + "\n- decision_planing: " + t_decision_planing
            + "\n- controllon: " + t_control
            + "\n- controllat: " + t_controllat
            + "\n- interaction: " + t_interaction
            + "\n- light: " + t_light
            + "\n- trajectory_pre_time: " + t_trajectory_pre_time;

        m_publiserText.publish(m_text);

        std::cout<< m_text.text<<std::endl;
        rate.sleep();
    }
}





void TimeViewer::SubCallback_perception(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimePerceptionMutex);
    m_currenttimePerception= *msg;
}

void TimeViewer::SubCallback_decisionplan(const common_msgs::elapsedtime::ConstPtr &msg)
{  
    std::unique_lock<std::mutex> lk(m_currenttimeDecisionPlanningMutex);   
    m_currenttimeDecisionPlanning= *msg;
}

void TimeViewer::SubCallback_control(const common_msgs::elapsedtime::ConstPtr& msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeControlMutex);
    m_currenttimeControl = *msg;
}

void TimeViewer::SubCallback_controllat(const common_msgs::elapsedtime::ConstPtr& msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeControllatMutex);
    m_currenttimeControllat = *msg;
}

void TimeViewer::SubCallback_interaction(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeInteractionMutex);
    m_currenttimeInteraction = *msg;
}

void TimeViewer::SubCallback_fusion(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeFusionMutex);
    m_currenttimeFusion = *msg;
}

void TimeViewer::SubCallback_track(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeTrackMutex);
    m_currenttimeTrack = *msg; 
}


void TimeViewer::SubCallback_light(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_currenttimeLightMutex);
    m_currenttimeLight = *msg; 
}

void TimeViewer::SubCallback_traPre(const common_msgs::elapsedtime::ConstPtr &msg)
{
    std::unique_lock<std::mutex> lk(m_trajectoryPreTimeMutex);
    m_trajectory_pre_time = *msg; 
}

 int main(int argc, char** argv)
{
    ros::init(argc,argv,"TimeViewer");
    ros::NodeHandle nh;

    TimeViewer node_(nh);
    node_.run();

    return 0;
}