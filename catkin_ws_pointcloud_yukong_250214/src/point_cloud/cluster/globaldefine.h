


#ifndef GLOBALDEFINE_H
#define GLOBALDEFINE_H

// Ros lib
#include "ros/ros.h"
#include "ros/time.h"
#include "pthread.h"
#include "std_msgs/String.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Float32MultiArray.h"
#include "std_msgs/Float64MultiArray.h"
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointCloud.h>
#include <geometry_msgs/Point32.h>

//c++ lib
#include <sstream>
#include <iostream>
#include <fstream>
#include <stdlib.h>
#include <string>
#include<memory.h>
#include <vector>
#include <math.h>
#include <algorithm>

//third part header
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/search.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/conditional_euclidean_clustering.h>
#include <pcl/io/pcd_io.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/time.h>

#include <jsk_recognition_msgs/BoundingBox.h>
#include <jsk_recognition_msgs/PolygonArray.h>
#include <jsk_rviz_plugins/PictogramArray.h>

#include <Eigen/Core>
#include <Eigen/Eigen>
//#include <opencv/cv.h>
//#include <opencv/highgui.h>
#include <opencv2/core/core.hpp>  
#include <opencv2/highgui/highgui.hpp>  
#include <opencv2/imgproc/imgproc.hpp> 

//user header

#include "common_msgs/trajectorypoints.h"
#include "common_msgs/roadpoint.h"
#include "common_msgs/sensorgps.h"
#include "common_msgs/sensorobjects.h"
#include "common_msgs/sensorobject.h"
#include "common_msgs/sensorstatus.h"


#include "point_cloud/CloudCluster.h"
#include "point_cloud/Centroids.h"
#include "point_cloud/CloudClusterArray.h"
#include "point_cloud/DetectedObject.h"
#include "point_cloud/DetectedObjectArray.h"


#include <jsk_recognition_msgs/BoundingBox.h>
#include <jsk_recognition_msgs/BoundingBoxArray.h>
#include <jsk_rviz_plugins/Pictogram.h>
#include <jsk_rviz_plugins/PictogramArray.h>
#include <tf/tf.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_listener.h>
//user header

#include "common_msgs/actuator.h"
#include "common_msgs/point3d.h"

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

//自动标定
#include <pcl/registration/ndt.h>
#include <pcl_ros/transforms.h>
#include <pcl/io/io.h>

/////////////////////////////////////////////////////////
#include <cfloat>
#include <map>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <ros/package.h>

#define  GRIDROWS 300
#define  GRIDCOLS 200

  typedef struct Float2D
  {
    float x;
    float y;
  }Float2D;

  typedef struct Point2D
  {
    int x;
    int y;
  }Point2D;
    //中心线提取
  typedef struct GridRound                 //珊格类
  {
      char c;//该珊格是否为障碍珊格
      pcl::PointXYZI gridpoint[200];
      unsigned int GridPointNum;
      float minz;
      float maxz;
      
  } GridRound;

struct RsPointXYZIRT
{
  PCL_ADD_POINT4D;
  uint8_t intensity;
  uint16_t ring = 0;
  double timestamp = 0;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(RsPointXYZIRT, (float, x, x)(float, y, y)(float, z, z)(uint8_t, intensity, intensity)(uint16_t, ring, ring)(double, timestamp, timestamp))



// typedef pcl::PointCloud<pcl::PointXYZI> PointCloud;
// typedef pcl::PointXYZI PointT;

typedef pcl::PointCloud<pcl::PointXYZI> PointCloud;
typedef pcl::PointXYZI PointT;


#endif //RVIZ_H
