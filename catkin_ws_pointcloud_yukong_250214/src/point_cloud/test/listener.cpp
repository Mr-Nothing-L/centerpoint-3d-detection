#include "listener.h"

std::vector<std::vector<float>> Show_box::rotz(float t){
    float c = cos(t);
    float s = sin(t);
    std::vector<std::vector<float>> rotate_mat = {{c,  s,  0}, {-s,  c,  0}, {0, 0,  1}};
    return rotate_mat;
}
std::vector<std::vector<std::vector<float>>> Show_box::boxes_to_corners_3d(std::vector<std::vector<float>> box){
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
        std::vector<float> position={box[i][0],box[i][1],box[i][2]};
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

visualization_msgs::Marker Show_box::vector2marker(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color){
    visualization_msgs::Marker line_list;
    line_list.header.frame_id  = "car";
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
    line_list.points.push_back(p0); line_list.points.push_back(p5);
    line_list.points.push_back(p1); line_list.points.push_back(p4);

    return line_list;
}

visualization_msgs::Marker Show_box::vector2test(std::vector<std::vector<float>> box_one,std::size_t i,std::vector<float> color)
{
    visualization_msgs::Marker text;
    text.header.frame_id = "car";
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

    text.text = class_name[int(object_label[i])];
    return text;

}

visualization_msgs::Marker Show_box::Pubpolygon2marker(std::vector<cv::Point2f> box, std::size_t i) {

    visualization_msgs::Marker marker;
    //pcl::getMinMax3D(*cluster, min, max);
    //marker.header = ros_pc2_in->header;
    marker.header.stamp = ros::Time::now();
    marker.header.frame_id = "car";
    marker.ns = "clustering";
    marker.id = i;
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.2;
    marker.color.a = 1.0;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.5;
    //marker.lifetime = ros::Duration(0.1);
    marker.lifetime =ros::Duration();
    //geometry_msgs::Point::Ptr p(new geometry_msgs::Point[7]);
    std::vector<geometry_msgs::Point> p;
    //std::cout << "np.array([" << std::endl;
    for (int j = 0; j < box.size(); j++) {
        //std::cout << "[" << box[i][j].x << " ," << box[i][j].y << "]," << std::endl;
        geometry_msgs::Point p_temp;
        p_temp.x = box[j].x;
        p_temp.y = box[j].y;
        p_temp.z = -1.5;
        marker.points.push_back(p_temp);
        geometry_msgs::Point p_temp2;
        p_temp2.x = box[j].x;
        p_temp2.y = box[j].y;
        p_temp2.z = 0.5;
        marker.points.push_back(p_temp2);
    }

    for (int j = 0; j < box.size() - 1; j++) {
        geometry_msgs::Point p_temp;
        p_temp.x = box[j].x;
        p_temp.y = box[j].y;
        p_temp.z = -1.5;
        marker.points.push_back(p_temp);
        geometry_msgs::Point p_temp2;
        p_temp2.x = box[j + 1].x;
        p_temp2.y = box[j + 1].y;
        p_temp2.z = -1.5;
        marker.points.push_back(p_temp2);
    }
    {
        geometry_msgs::Point p_temp;
        p_temp.x = box[box.size() - 1].x;
        p_temp.y = box[box.size() - 1].y;
        p_temp.z = -1.5;
        marker.points.push_back(p_temp);
        geometry_msgs::Point p_temp2;
        p_temp2.x = box[0].x;
        p_temp2.y = box[0].y;
        p_temp2.z = -1.5;
        marker.points.push_back(p_temp2);
    }

    for (int j = 0; j < box.size() - 1; j++) {
        geometry_msgs::Point p_temp;
        p_temp.x = box[j].x;
        p_temp.y = box[j].y;
        p_temp.z = 0.5;
        marker.points.push_back(p_temp);
        geometry_msgs::Point p_temp2;
        p_temp2.x = box[j + 1].x;
        p_temp2.y = box[j + 1].y;
        p_temp2.z = 0.5;
        marker.points.push_back(p_temp2);
    }
    {
        geometry_msgs::Point p_temp;
        p_temp.x = box[box.size() - 1].x;
        p_temp.y = box[box.size() - 1].y;
        p_temp.z = 0.5;
        marker.points.push_back(p_temp);
        geometry_msgs::Point p_temp2;
        p_temp2.x = box[0].x;
        p_temp2.y = box[0].y;
        p_temp2.z = 0.5;
        marker.points.push_back(p_temp2);
        //std::cout << "[" << box[i][0].x << " ," << box[i][0].y << "]" << std::endl;
    }
    return marker;


}

void Show_box::publish_show(){

    visualization_msgs::MarkerArray MarkerArray;
    visualization_msgs::Marker text;

    visualization_msgs::Marker marker;
    marker.action=visualization_msgs::Marker::DELETEALL;
    MarkerArray.markers.emplace_back(marker);
//    text.markers.emplace_back(marker);

    for(std::size_t box_index=0;box_index<corners3d.size();box_index++){
        std::cout <<"######################: " <<box_index  << std::endl;
        std::vector<float> color = class_color[int(object_label[box_index])];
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

void Show_box::Pubpolygon_show(std::vector<std::vector<cv::Point2f>> box) {
    visualization_msgs::MarkerArray marker_array;

    for (int i = 0; i < box.size(); i++) {
        visualization_msgs::Marker marker;
        //pcl::getMinMax3D(*cluster, min, max);
        //marker.header = ros_pc2_in->header;
        marker.header.stamp = ros::Time::now();

        marker.header.frame_id = "car";
        marker.ns = "clustering";
        marker.id = i;
        marker.type = visualization_msgs::Marker::LINE_LIST;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.2;
        marker.color.a = 1.0;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.5;
        //marker.lifetime = ros::Duration(0.1);
        marker.lifetime =ros::Duration();
        //geometry_msgs::Point::Ptr p(new geometry_msgs::Point[7]);
        std::vector<geometry_msgs::Point> p;
        //std::cout << "np.array([" << std::endl;
        for (int j = 0; j < box[i].size(); j++) {
            //std::cout << "[" << box[i][j].x << " ," << box[i][j].y << "]," << std::endl;
            geometry_msgs::Point p_temp;
            p_temp.x = box[i][j].x;
            p_temp.y = box[i][j].y;
            p_temp.z = -1.5;
            marker.points.push_back(p_temp);
            geometry_msgs::Point p_temp2;
            p_temp2.x = box[i][j].x;
            p_temp2.y = box[i][j].y;
            p_temp2.z = 0.5;
            marker.points.push_back(p_temp2);
        }

        for (int j = 0; j < box[i].size() - 1; j++) {
            geometry_msgs::Point p_temp;
            p_temp.x = box[i][j].x;
            p_temp.y = box[i][j].y;
            p_temp.z = -1.5;
            marker.points.push_back(p_temp);
            geometry_msgs::Point p_temp2;
            p_temp2.x = box[i][j + 1].x;
            p_temp2.y = box[i][j + 1].y;
            p_temp2.z = -1.5;
            marker.points.push_back(p_temp2);
        }
        {
            geometry_msgs::Point p_temp;
            p_temp.x = box[i][box[i].size() - 1].x;
            p_temp.y = box[i][box[i].size() - 1].y;
            p_temp.z = -1.5;
            marker.points.push_back(p_temp);
            geometry_msgs::Point p_temp2;
            p_temp2.x = box[i][0].x;
            p_temp2.y = box[i][0].y;
            p_temp2.z = -1.5;
            marker.points.push_back(p_temp2);
        }

        for (int j = 0; j < box[i].size() - 1; j++) {
            geometry_msgs::Point p_temp;
            p_temp.x = box[i][j].x;
            p_temp.y = box[i][j].y;
            p_temp.z = 0.5;
            marker.points.push_back(p_temp);
            geometry_msgs::Point p_temp2;
            p_temp2.x = box[i][j + 1].x;
            p_temp2.y = box[i][j + 1].y;
            p_temp2.z = 0.5;
            marker.points.push_back(p_temp2);
        }
        {
            geometry_msgs::Point p_temp;
            p_temp.x = box[i][box[i].size() - 1].x;
            p_temp.y = box[i][box[i].size() - 1].y;
            p_temp.z = 0.5;
            marker.points.push_back(p_temp);
            geometry_msgs::Point p_temp2;
            p_temp2.x = box[i][0].x;
            p_temp2.y = box[i][0].y;
            p_temp2.z = 0.5;
            marker.points.push_back(p_temp2);
            //std::cout << "[" << box[i][0].x << " ," << box[i][0].y << "]" << std::endl;
        }
        marker_array.markers.push_back(marker);
        //std::cout << "])" << std::endl;
    }
    if (marker_array.markers.size()) {
        marker_array_pub_.publish(marker_array);
    }

}


void Show_box::publish(){

    visualization_msgs::MarkerArray MarkerArray;
    visualization_msgs::Marker text;

    visualization_msgs::Marker markertemp;
    markertemp.action=visualization_msgs::Marker::DELETEALL;
    MarkerArray.markers.emplace_back(markertemp);
    //text.markers.emplace_back(markertemp);

    int box3dsize=corners3d.size();
    for(std::size_t box_index=0;box_index< box3dsize;box_index++){
        std::cout <<"######################: " <<box_index  << std::endl;
        std::vector<float> color = class_color[int(object_label[box_index])];
        visualization_msgs::Marker line_list = vector2marker(corners3d[box_index],box_index,color);
        visualization_msgs::Marker text = vector2test(corners3d[box_index],box_index,color);
        MarkerArray.markers.push_back(line_list);
        MarkerArray.markers.push_back(text);
    }

    for(std::size_t box_index=0;box_index< polygonpoints.size();box_index++){
        visualization_msgs::Marker line_list = Pubpolygon2marker(polygonpoints[box_index],box_index+box3dsize);
        MarkerArray.markers.push_back(line_list);
    }
    //std::cout <<"######################: " <<MarkerArray.markers.size() << " " << corners3d.size() << std::endl;
    text_label_array_pub.publish(MarkerArray);
    //Pubpolygon_show(polygonpoints);
    MarkerArray.markers.clear();
    corners3d.clear();
    object_label.clear();
    polygonpoints.clear();
}


void Show_box::objectCallback(const common_msgs::sensorobjects::ConstPtr &tem_msg)
{
    //std::cout << "################################                  ################################" <<tem_msg->isvalid <<std::endl;
    //common_msgs::sensorobjects lidar_obs;
    //std::cout << "################################   123               ###############################" <<tem_msg->isvalid <<std::endl;
    std::vector<std::vector<float>> box3d;
    bool nobject= tem_msg->isvalid;
    if(nobject){
        int size = tem_msg->obs.size();
        std::cout <<"object num: " << size << std::endl;
        std::vector<std::vector<float>> box3d;
        for(int i=0;i<size;i++){

            int classification = tem_msg->obs[i].classification;
            //std::cout << i  << " " << tem_msg->obs[i].x <<  " " << tem_msg->obs[i].y << " " << tem_msg->obs[i].z <<std::endl;
            if(classification!=7){
                std::vector<std::vector<float>> conrner8;
                for (std::size_t j = 0; j < 8; ++j) {
                    //std::cout << i <<" "<< j << " " << corners3d[i][j][0] <<std::endl;
                    conrner8.push_back({tem_msg->obs[i].points[j].x,tem_msg->obs[i].points[j].y,tem_msg->obs[i].points[j].z});
                }
                 //box3d.push_back({tem_msg->obs[i].x,tem_msg->obs[i].y ,tem_msg->obs[i].z ,tem_msg->obs[i].length , tem_msg->obs[i].width , tem_msg->obs[i].height,tem_msg->obs[i].azimuth});
                 corners3d.push_back(conrner8);
                 object_label.push_back(int(classification));
            }
            else{
                std::vector<cv::Point2f> points;
                for (std::size_t j = 0; j < tem_msg->obs[i].points.size(); ++j) {
                    points.push_back({tem_msg->obs[i].points[j].x,tem_msg->obs[i].points[j].y});
                    std::cout << i <<"  " << j<<std::endl;
                }
                polygonpoints.push_back(points);
            }
        }
        //corners3d = boxes_to_corners_3d(box3d);
    }
    else{
        std::cout <<"no object"  << std::endl;
    }

}



void Show_box::object2dCallback(const point_cloud::sensorlidar::ConstPtr &tem_msg)
{
      //std::cout << "################################   123               ###############################" <<tem_msg->isvalid <<std::endl;
      std::vector<std::vector<float>> box3d;
      bool nobject= tem_msg->isvalid;
      if(nobject){
          int size = tem_msg->obs.size();
          std::cout <<"object num: " << size << std::endl;
          for(int i=0;i<size;i++){
              //std::cout << tem_msg->obs[i].x << "," << tem_msg->obs[i].y << "," << tem_msg->obs[i].z << "," << tem_msg->obs[i].l << "," << tem_msg->obs[i].w << "," << tem_msg->obs[i].h << "," << tem_msg->obs[i].rt << "," << int(tem_msg->obs[i].id) << "," << tem_msg->obs[i].score << std::endl;
              box3d.push_back({tem_msg->obs[i].x,tem_msg->obs[i].y ,tem_msg->obs[i].z ,tem_msg->obs[i].l , tem_msg->obs[i].w , tem_msg->obs[i].h,tem_msg->obs[i].rt});
              object_label.push_back(int(tem_msg->obs[i].classID));
          }
          corners3d = boxes_to_corners_3d(box3d);
          //std::cout << "########################################################" <<std::endl;
          //for(std::size_t m=0;m< corners3d.size() ;m++)
          //    for(int k=0;k<8;k++)
          //        std::cout << corners3d[m][k][0] << ", "<< corners3d[m][k][1] << ", " << corners3d[m][k][2] <<std::endl;
      }
      else{
          std::cout <<"no object"  << std::endl;
      }
}
 

void Show_box::run(){
    ros::Rate loop_rate(20);
    while (ros::ok()) {
        ros::spinOnce();
        if(corners3d.size()>0){
            //publish_show();
            publish();
            //pub.publish(msg);
            loop_rate.sleep();
        }
    }


}




int main(int argc, char** argv)
{


    ros::init(argc, argv, "points_and_lines");
    ros::NodeHandle nh;
    Show_box showbox(nh);
    showbox.run();
}
