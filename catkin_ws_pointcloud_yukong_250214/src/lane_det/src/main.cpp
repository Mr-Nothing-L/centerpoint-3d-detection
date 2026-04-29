#include <lane_detect.h>

//using namespace std;
//using namespace cv;

int main(int argc, char** argv)
{
    ros::init(argc, argv, "lane_det");
    ros::NodeHandle nh;
    std::string node_name = ros::this_node::getName();
    std::string  model_path1 ;
    nh.param(node_name +"/model_path",model_path1,model_path1);
    const char*  model_path=model_path1.c_str();
    //std::cout <<"$$$$$$$$$$$  " << node_name <<std::endl;




    LaneDet lane_detection(nh, model_path);
    lane_detection.run();
}

