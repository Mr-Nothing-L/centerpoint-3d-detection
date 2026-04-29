#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <cmath>
#include <map>
#include <math.h>
#include <algorithm>

#include <torch/script.h>
#include <torch/torch.h>
#include <time.h>
#include <chrono>
#include <dirent.h>
#include <bits/stdc++.h>
#include <ros/ros.h>
#include <std_msgs/String.h>


/*************************************************
Function:       改变cout输出字体颜色
*************************************************/
inline std::ostream& yellow(std::ostream &s)
{
    //    s << "\033[0m\033[33m\033[1m"; // ok
    s << "\033[0;1;33m";
    return s;
}
inline std::ostream& red(std::ostream &s)
{
    //    s << "\033[0m\033[31m\033[1m"; // ok
    s << "\033[0;1;31m";
    return s;
}
inline std::ostream& reset(std::ostream& s)
{
    s << "\033[0m";
    return s;
}

class trajectory
{
private:
    /* data */
public:
    trajectory(/* args */);
    ~trajectory();
};

trajectory::trajectory(/* args */)
{
}

trajectory::~trajectory()
{
}
