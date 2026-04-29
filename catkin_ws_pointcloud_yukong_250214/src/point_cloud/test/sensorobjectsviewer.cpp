#include "sensorobjectsviewer.h"

SensorObjectsViewer::SensorObjectsViewer(ros::NodeHandle nh, ros::NodeHandle privt_nh) 
{
	sub_objects       = nh.subscribe("objecttopic", 10, &SensorObjectsViewer::cb_sensorobjects, this);
	pub_objectsMarker = nh.advertise<visualization_msgs::MarkerArray>("markertopic", 10, true);	

	privt_nh.param("markercolor", marker_color, marker_color);
	privt_nh.param("markerreverse", marker_reverse, marker_reverse);
	privt_nh.param("myframe", myframe, myframe);

	std::cout << "marker_color: " << marker_color << std::endl;

	if(marker_reverse)
	{
		std::cout << "marker_reverse true." << std::endl;
	}
	else
	{
		std::cout << "marker_reverse false." << std::endl;				
	}

	std::cout << "frame tf: " << myframe << std::endl;
}

SensorObjectsViewer::~SensorObjectsViewer() 
{

}
//void SensorObjectsViewer::cb_sensorobjects(const common_msgs::sensorobjects::ConstPtr& msg)
//{
//    //清空操作
//    visualization_msgs::MarkerArray l_empty;
//    visualization_msgs::Marker markertemp;
//    markertemp.header.frame_id = myframe;
//    markertemp.id = 0;
//    markertemp.action=visualization_msgs::Marker::DELETEALL;
//    l_empty.markers.emplace_back(markertemp);
//    pub_objectsMarker.publish(l_empty);
//    //std::cout << "object num: " << (*msg).obs.size() << std::endl;
//    visualization_msgs::MarkerArray objects_all;
//    int num =0;
//    for (auto iter1 = (*msg).obs.begin(); iter1 != (*msg).obs.end(); iter1++)
//    {
//        if((*iter1).classification!=7){
//            num+=1;
//        }
//    }
//    objects_all.markers.resize(num*2);
//
//    common_msgs::sensorobjects temp_msg = *msg;
//    std::vector<common_msgs::sensorobject>::const_iterator iter = temp_msg.obs.begin();
//    std::vector<visualization_msgs::Marker>::iterator iterm = objects_all.markers.begin();
//    int i = 1;
//    for (; iter != temp_msg.obs.end(); iter++)
//    {
//        // if( abs((*iter).y) < 1000)
//        //	        std::cout << int((*iter).classification) <<"  "  << (*iter).id << std::endl;
//        //std::cout <<" class " <<  int((*iter).classification)  << std::endl;
//        if((*iter).classification!=7)
//        {
//            std::vector<float> color = class_color[int((*iter).classification)];
//            (*iterm).header.frame_id = myframe;
//            (*iterm).header.stamp = ros::Time::now();
//            (*iterm).ns = "objects";
//            (*iterm).id = i;
//            (*iterm).type = visualization_msgs::Marker::LINE_LIST;
//            (*iterm).lifetime = ros::Duration();
//            (*iterm).action = visualization_msgs::Marker::ADD;
//            (*iterm).scale.x = 0.1;
//            // 融合目标为白色
//            (*iterm).color.r = color[0];
//            (*iterm).color.g = color[1];
//            (*iterm).color.b = color[2];
//            (*iterm).color.a = 1;
//            (*iterm).pose.orientation.w = 1.0;
//            geometry_msgs::Point frame_points[8];
//            for(int j=0; j< 8; j++)
//            {
//                if(marker_reverse)
//                {
//                    frame_points[j].x = (*iter).points[j].y;
//                    frame_points[j].y = -(*iter).points[j].x;
//                }
//                else
//                {
//                    frame_points[j].x = (*iter).points[j].x;
//                    frame_points[j].y = (*iter).points[j].y;
//                }
//                frame_points[j].z = (*iter).points[j].z;
//            }
//
//
//            (*iterm).points.push_back(frame_points[0]);
//            (*iterm).points.push_back(frame_points[1]);
//
//            (*iterm).points.push_back(frame_points[1]);
//            (*iterm).points.push_back(frame_points[2]);
//            (*iterm).points.push_back(frame_points[2]);
//            (*iterm).points.push_back(frame_points[3]);
//            (*iterm).points.push_back(frame_points[3]);
//            (*iterm).points.push_back(frame_points[0]);
//            (*iterm).points.push_back(frame_points[4]);
//            (*iterm).points.push_back(frame_points[5]);
//            (*iterm).points.push_back(frame_points[5]);
//            (*iterm).points.push_back(frame_points[6]);
//            (*iterm).points.push_back(frame_points[6]);
//            (*iterm).points.push_back(frame_points[7]);
//            (*iterm).points.push_back(frame_points[7]);
//            (*iterm).points.push_back(frame_points[4]);
//            (*iterm).points.push_back(frame_points[0]);
//            (*iterm).points.push_back(frame_points[4]);
//            (*iterm).points.push_back(frame_points[3]);
//            (*iterm).points.push_back(frame_points[7]);
//            (*iterm).points.push_back(frame_points[2]);
//            (*iterm).points.push_back(frame_points[6]);
//            (*iterm).points.push_back(frame_points[1]);
//            (*iterm).points.push_back(frame_points[5]);
//            //direction
//            //(*iterm).points.push_back(frame_points[0]); (*iterm).points.push_back(frame_points[5]);
//            //(*iterm).points.push_back(frame_points[1]); (*iterm).points.push_back(frame_points[4]);
//            geometry_msgs::Point  p_temp;
//            p_temp.x = (frame_points[4].x + frame_points[5].x)/2;
//            p_temp.y = (frame_points[4].y + frame_points[5].y)/2;
//            p_temp.z =  frame_points[4].z;
//            geometry_msgs::Point p_temp2;
//            p_temp2.x = (frame_points[4].x*3 + frame_points[7].x)/4;
//            p_temp2.y = (frame_points[4].y*3 + frame_points[7].y)/4;
//            p_temp2.z =frame_points[4].z;
//            (*iterm).points.push_back(p_temp);
//            (*iterm).points.push_back(p_temp2);
//
//            geometry_msgs::Point p_temp3;
//            p_temp3.x = (frame_points[5].x*3 + frame_points[6].x)/4;
//            p_temp3.y = (frame_points[5].y*3 + frame_points[6].y)/4;
//            p_temp3.z =frame_points[6].z;
//            (*iterm).points.push_back(p_temp);
//            (*iterm).points.push_back(p_temp3);
//
//            geometry_msgs::Point p_temp4;
//            p_temp4.x = (frame_points[5].x + frame_points[4].x+ frame_points[7].x + frame_points[6].x)/4;
//            p_temp4.y = (frame_points[5].y + frame_points[4].y + frame_points[7].y + frame_points[6].y)/4;
//            p_temp4.z =frame_points[4].z;
//            (*iterm).points.push_back(p_temp);
//            (*iterm).points.push_back(p_temp4);
//
//
//            iterm++;
//            i++;
//            (*iterm).header.frame_id = myframe;
//            (*iterm).header.stamp = ros::Time::now();
//            (*iterm).ns = "basic_shapes";
//            (*iterm).id = i;
//            (*iterm).type = visualization_msgs::Marker::TEXT_VIEW_FACING;
//            (*iterm).lifetime = ros::Duration();
//            (*iterm).action = visualization_msgs::Marker::ADD;
//
//            (*iterm).pose.orientation.w = 1;
//            //(*iterm).pose.position.x = frame_points[5].x+0.3*(frame_points[5].x-frame_points[4].x);
//            //(*iterm).pose.position.y = frame_points[5].y+0.3*(frame_points[5].y-frame_points[4].y);
//            //(*iterm).pose.position.z = frame_points[5].z+0.3*(frame_points[5].z-frame_points[4].z);
//            (*iterm).pose.position.x = p_temp.x + 0.3*(frame_points[5].y-frame_points[4].y) ;
//            (*iterm).pose.position.y = p_temp.y + 0.3*(frame_points[5].y-frame_points[4].y);
//            (*iterm).pose.position.z = p_temp.z + 0.4*(frame_points[5].z-frame_points[4].z);
//            (*iterm).scale.z = 2.4;
//            (*iterm).color.a = 1;
//            (*iterm).color.r = 1;
//            (*iterm).color.g =1;
//            (*iterm).color.b =0;
//            (*iterm).text = std::to_string(int((*iter).id)%10000);
//            iterm++;
//            i++;
//        }
//
//
//
//
//    }
//
//    if (objects_all.markers.size() > 0)
//    {
//        pub_objectsMarker.publish(objects_all);
//    }
//
//
//}

void SensorObjectsViewer::cb_sensorobjects(const common_msgs::sensorobjects::ConstPtr& msg) 
{
	//清空操作
	visualization_msgs::MarkerArray l_empty;
    visualization_msgs::Marker markertemp;
    markertemp.header.frame_id = myframe;
    markertemp.id = 0;
    markertemp.action=visualization_msgs::Marker::DELETEALL;
    l_empty.markers.emplace_back(markertemp);
	pub_objectsMarker.publish(l_empty);
	//std::cout << "object num: " << (*msg).obs.size() << std::endl;
	visualization_msgs::MarkerArray objects_all;
	int num =0;
	for (auto iter1 = (*msg).obs.begin(); iter1 != (*msg).obs.end(); iter1++)
	{
	    if((*iter1).classification!=7){
	        num+=1;
	    }
	}
	objects_all.markers.resize(num*2);
    common_msgs::sensorobjects temp_msg = *msg;
    std::vector<common_msgs::sensorobject>::const_iterator iter = temp_msg.obs.begin();
	std::vector<visualization_msgs::Marker>::iterator iterm = objects_all.markers.begin();
	int i = 1;
	for (; iter != temp_msg.obs.end(); iter++)
	{
	        // if( abs((*iter).y) < 1000)
//	        std::cout << int((*iter).classification) <<"  "  << (*iter).id << std::endl;
	        std::cout <<" class " <<  int((*iter).classification)  << std::endl;
	        if((*iter).classification!=7)
	        {
	            std::vector<float> color = class_color[int((*iter).classification)];
	            (*iterm).header.frame_id = myframe;
	            (*iterm).header.stamp = ros::Time::now();
	            (*iterm).ns = "objects";
	            (*iterm).id = i;
	            (*iterm).type = visualization_msgs::Marker::LINE_LIST;
	            (*iterm).lifetime = ros::Duration();
	            (*iterm).action = visualization_msgs::Marker::ADD;
	            (*iterm).scale.x = 0.1;
	            // 融合目标为白色
	            (*iterm).color.r = color[0];
	            (*iterm).color.g = color[1];
	            (*iterm).color.b = color[2];
	            (*iterm).color.a = 1;
	            (*iterm).pose.orientation.w = 1.0;
	            geometry_msgs::Point frame_points[8];
	            std::vector<geometry_msgs::Point> box;

	            float ath =  (*iter).azimuth *180.0 /M_PI;
	            for(int j=0; j< 8; j++)
	            {
	                if(marker_reverse)
	                {
	                    frame_points[j].x = (*iter).points[j].y;
	                    frame_points[j].y = -(*iter).points[j].x;
	                }
	                else
	                {
	                    frame_points[j].x = (*iter).points[j].x;
	                    frame_points[j].y = (*iter).points[j].y;
	                }
	                frame_points[j].z = (*iter).points[j].z;
	            }
	            for(int j=8; j< (*iter).points.size(); j++)
	            {
	                geometry_msgs::Point temp;
	                temp.x = (*iter).points[j].x;
	                temp.y = (*iter).points[j].y;
	                temp.z = (*iter).points[j].z;
	                box.push_back(temp);
	            }
	            std::cout << (*iter).points.size() <<"   " << box.size() << std::endl;
	            float minz = frame_points[0].z;
	            float maxz = frame_points[4].z;
	            for (int j = 0; j < box.size(); j++) {
	                //std::cout << "[" << box[i][j].x << " ," << box[i][j].y << "]," << std::endl;
	                geometry_msgs::Point p_temp;
	                p_temp.x = box[j].x;
	                p_temp.y = box[j].y;
	                p_temp.z = minz;
	                (*iterm).points.push_back(p_temp);
	                geometry_msgs::Point p_temp2;
	                p_temp2.x = box[j].x;
	                p_temp2.y = box[j].y;
	                p_temp2.z =maxz;
	                (*iterm).points.push_back(p_temp2);
	            }

	            for (int j = 0; j < box.size() - 1; j++) {
	                geometry_msgs::Point p_temp;
	                p_temp.x = box[j].x;
	                p_temp.y = box[j].y;
	                p_temp.z = minz;
	                (*iterm).points.push_back(p_temp);
	                geometry_msgs::Point p_temp2;
	                p_temp2.x = box[j + 1].x;
	                p_temp2.y = box[j + 1].y;
	                p_temp2.z = minz;
	                (*iterm).points.push_back(p_temp2);
	            }
	            {
	                geometry_msgs::Point p_temp;
	                p_temp.x = box[box.size() - 1].x;
	                p_temp.y = box[box.size() - 1].y;
	                p_temp.z = minz;
	                (*iterm).points.push_back(p_temp);
	                geometry_msgs::Point p_temp2;
	                p_temp2.x = box[0].x;
	                p_temp2.y = box[0].y;
	                p_temp2.z = minz;
	                (*iterm).points.push_back(p_temp2);
	            }

	            for (int j = 0; j < box.size() - 1; j++) {
	                geometry_msgs::Point p_temp;
	                p_temp.x = box[j].x;
	                p_temp.y = box[j].y;
	                p_temp.z = maxz;
	                (*iterm).points.push_back(p_temp);
	                geometry_msgs::Point p_temp2;
	                p_temp2.x = box[j + 1].x;
	                p_temp2.y = box[j + 1].y;
	                p_temp2.z = maxz;
	                (*iterm).points.push_back(p_temp2);
	            }
	            {
	                geometry_msgs::Point p_temp;
	                p_temp.x = box[box.size() - 1].x;
	                p_temp.y = box[box.size() - 1].y;
	                p_temp.z = maxz;
	                (*iterm).points.push_back(p_temp);
	                geometry_msgs::Point p_temp2;
	                p_temp2.x = box[0].x;
	                p_temp2.y = box[0].y;
	                p_temp2.z = maxz;
	                (*iterm).points.push_back(p_temp2);
	                //        std::cout << "[" << box[i][0].x << " ," << box[i][0].y << "]" << std::endl;
	            }






//	            (*iterm).points.push_back(frame_points[0]);
//	            (*iterm).points.push_back(frame_points[1]);
//	            (*iterm).points.push_back(frame_points[1]);
//	            (*iterm).points.push_back(frame_points[2]);
//	            (*iterm).points.push_back(frame_points[2]);
//	            (*iterm).points.push_back(frame_points[3]);
//	            (*iterm).points.push_back(frame_points[3]);
//	            (*iterm).points.push_back(frame_points[0]);
//	            (*iterm).points.push_back(frame_points[4]);
//	            (*iterm).points.push_back(frame_points[5]);
//	            (*iterm).points.push_back(frame_points[5]);
//	            (*iterm).points.push_back(frame_points[6]);
//	            (*iterm).points.push_back(frame_points[6]);
//	            (*iterm).points.push_back(frame_points[7]);
//	            (*iterm).points.push_back(frame_points[7]);
//	            (*iterm).points.push_back(frame_points[4]);
//	            (*iterm).points.push_back(frame_points[0]);
//	            (*iterm).points.push_back(frame_points[4]);
//	            (*iterm).points.push_back(frame_points[3]);
//	            (*iterm).points.push_back(frame_points[7]);
//	            (*iterm).points.push_back(frame_points[2]);
//	            (*iterm).points.push_back(frame_points[6]);
//	            (*iterm).points.push_back(frame_points[1]);
//	            (*iterm).points.push_back(frame_points[5]);





	            //direction
	            //(*iterm).points.push_back(frame_points[0]); (*iterm).points.push_back(frame_points[5]);
	            //(*iterm).points.push_back(frame_points[1]); (*iterm).points.push_back(frame_points[4]);

	            //////////////////////////////////////
	            geometry_msgs::Point  p_temp;
	            p_temp.x = (frame_points[4].x + frame_points[5].x)/2;
	            p_temp.y = (frame_points[4].y + frame_points[5].y)/2;
	            p_temp.z =  frame_points[4].z;
	            geometry_msgs::Point p_temp2;
	            p_temp2.x = (frame_points[4].x*3 + frame_points[7].x)/4;
	            p_temp2.y = (frame_points[4].y*3 + frame_points[7].y)/4;
	            p_temp2.z =frame_points[4].z;
	            (*iterm).points.push_back(p_temp);
	            (*iterm).points.push_back(p_temp2);

	            geometry_msgs::Point p_temp3;
	            p_temp3.x = (frame_points[5].x*3 + frame_points[6].x)/4;
	            p_temp3.y = (frame_points[5].y*3 + frame_points[6].y)/4;
	            p_temp3.z =frame_points[6].z;
	            (*iterm).points.push_back(p_temp);
	            (*iterm).points.push_back(p_temp3);

	            geometry_msgs::Point p_temp4;
	            p_temp4.x = (frame_points[5].x + frame_points[4].x+ frame_points[7].x + frame_points[6].x)/4;
	            p_temp4.y = (frame_points[5].y + frame_points[4].y + frame_points[7].y + frame_points[6].y)/4;
	            p_temp4.z =frame_points[4].z;
	            (*iterm).points.push_back(p_temp);
	            (*iterm).points.push_back(p_temp4);
	            /////////////////////////////////////////
	            iterm++;
	            i++;





	            (*iterm).header.frame_id = myframe;
	            (*iterm).header.stamp = ros::Time::now();
	            (*iterm).ns = "basic_shapes";
	            (*iterm).id = i;
	            (*iterm).type = visualization_msgs::Marker::TEXT_VIEW_FACING;
	            (*iterm).lifetime = ros::Duration();
	            (*iterm).action = visualization_msgs::Marker::ADD;

	            (*iterm).pose.orientation.w = 1;
	            //(*iterm).pose.position.x = frame_points[5].x+0.3*(frame_points[5].x-frame_points[4].x);
	            //(*iterm).pose.position.y = frame_points[5].y+0.3*(frame_points[5].y-frame_points[4].y);
	            //(*iterm).pose.position.z = frame_points[5].z+0.3*(frame_points[5].z-frame_points[4].z);
	            (*iterm).pose.position.x = p_temp.x + 0.3*(frame_points[5].y-frame_points[4].y) ;
	            (*iterm).pose.position.y = p_temp.y + 0.3*(frame_points[5].y-frame_points[4].y);
	            (*iterm).pose.position.z = p_temp.z + 0.4*(frame_points[5].z-frame_points[4].z);
	            (*iterm).scale.z = 2.4;
	            (*iterm).color.a = 1;
	            (*iterm).color.r = 1;
	            (*iterm).color.g =1;
	            (*iterm).color.b =0;


	            //(*iterm).text = std::to_string(int((*iter).id)%10000);
	            //(*iterm).text = std::to_string(ath);
				(*iterm).text = class_name[int((*iter).classification)];
				
	            iterm++;
	            i++;
	        }




	}
	std::cout << (*msg).obs.size()<< " num: " <<num<< " i:  " <<  i-1 << std::endl;
	if (objects_all.markers.size() > 0) 
	{
		pub_objectsMarker.publish(objects_all);
	}
}

void SensorObjectsViewer::Display() 
{
	ros::spin();
}

int main(int argc, char** argv)
{
	ros::init(argc,argv,"sensorobjectsviewer");
	ros::NodeHandle nh;
	ros::NodeHandle privt_nh("~");

	SensorObjectsViewer node(nh, privt_nh);
	node.Display();

	return 0;
}
