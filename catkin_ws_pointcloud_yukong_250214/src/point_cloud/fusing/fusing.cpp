#include "fusing.h"





void Fusion::lidarobjectCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg)
{

    double timestamp = tem_msg->timestamp;
    int index=-1;
    double mind=200;
    common_msgs::sensorobjects lidar_obs = *tem_msg;
    lidarstatus = true;
    m_lidarObjectsVector.push_back(lidar_obs);



    std::cout.precision(16);
    for(int i=0;i<m_cameraObjectsVector.size();i++){
        double d = std::abs(timestamp - m_cameraObjectsVector[i].timestamp);
        if(mind>d){
            mind = d;
            index = i;
        }
    }
    //std::cout <<index <<"  "  << timestamp <<"   " <<  m_cameraObjectsVector[0].timestamp << std::endl;
    if(index>=0){
        std::cout <<index <<"  "  <<timestamp << " " <<    m_cameraObjectsVector[index].timestamp  <<" " << std::abs(timestamp - m_cameraObjectsVector[index].timestamp)  << std::endl;
    }
    if(index>=0){
        std::vector<int> indexfusing;
        std::cout <<"################" << lidar_obs.obs.size() << std::endl;
        for(int i=0;i<m_cameraObjectsVector[index].obs.size();i++){
            float mindistanece = 1000;
            for(int j=0;j<lidar_obs.obs.size();j++){
                float dx = m_cameraObjectsVector[index].obs[i].x  - lidar_obs.obs[j].x ;
                float dy = m_cameraObjectsVector[index].obs[i].y - lidar_obs.obs[j].y  ;
                float distanece =  std::sqrt( dx*dx + dy*dy);
                if (mindistanece > distanece){
                    mindistanece = distanece;
                }
            }
            if(mindistanece < 900 & mindistanece > objectdistance[m_cameraObjectsVector[index].obs[i].classification] ){
                    indexfusing.push_back(i);
           }
        }
        std::cout <<"################" << lidar_obs.obs.size() << std::endl;
        pub_lidar.publish(lidar_obs);
        m_cameraObjectsVector.erase(m_cameraObjectsVector.begin(),m_cameraObjectsVector.begin()+index+1);
    }else{
        std::cout <<"Camera data timeout!!! " << m_cameraObjectsVector.size() << std::endl;
        //std::cout << timestamp <<"   "  <<  m_cameraObjectsVector[m_cameraObjectsVector.size()-1].timestamp << std::endl;
        //for(int i=0;i < m_cameraObjectsVector.size();i++){
        //    double d = std::abs(timestamp - m_cameraObjectsVector[i].timestamp);
        //    std::cout <<"--" <<i <<"  "  <<timestamp << " " <<    m_cameraObjectsVector[i].timestamp  <<" " << d  << std::endl;
        //}

        pub_lidar.publish(lidar_obs);


    }








}


void Fusion::imageobjectCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg)
{
    common_msgs::sensorobjects temp =  *tem_msg;
    m_cameraObjectsVector.push_back(temp);
    std::cout <<"------------------  "  << m_cameraObjectsVector.size() << std::endl;


    double timestamp = tem_msg->timestamp;
    int index=-1;
    double mind=200;
    common_msgs::sensorobjects lidar_obs = *tem_msg;
    m_lidarObjectsVector.push_back(lidar_obs);


    if(!lidarstatus){
        std::cout <<"################" << lidar_obs.obs.size() << std::endl;
        pub_lidar.publish(lidar_obs);
        m_cameraObjectsVector.erase(m_cameraObjectsVector.begin(),m_cameraObjectsVector.begin()+1);
    }
}




void Fusion::run(){

    ros::Rate loop_rate(15);
    while (ros::ok()) {
        ros::spinOnce();
        loop_rate.sleep();
        }
    }





int main(int argc, char** argv)
{
    ros::init(argc, argv, "points_and_lines");
    ros::NodeHandle nh;
    Fusion showbox(nh);
    showbox.run();
}
