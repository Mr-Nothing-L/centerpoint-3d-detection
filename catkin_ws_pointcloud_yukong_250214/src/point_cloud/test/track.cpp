//
// Created by chenxiangyang on 3/1/21.
//

#include "track.h"



int main(int argc, char** argv)
{
    ros::init(argc, argv, "track");
    ros::NodeHandle nh;
    //ros::NodeHandle privt_nh("~");
    Track_sort tracksort(nh);
    tracksort.run();
}