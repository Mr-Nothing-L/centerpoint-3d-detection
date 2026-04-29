/*
 * Cluster.cpp
 *
 *  Created on: Oct 19, 2016
 *      Author: Ne0
 */

#include "cluster.h"

Cluster::Cluster()
{
  valid_cluster_ = true;
}


geometry_msgs::PolygonStamped Cluster::GetPolygon()
{
  return polygon_;
}

jsk_recognition_msgs::BoundingBox Cluster::GetBoundingBox()
{
  return bounding_box_;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr Cluster::GetCloud()
{
  return pointcloud_;
}

pcl::PointXYZ Cluster::GetMinPoint()
{
  return min_point_;
}

pcl::PointXYZ Cluster::GetMaxPoint()
{
  return max_point_;
}

pcl::PointXYZ Cluster::GetCentroid()
{
  return centroid_;
}

pcl::PointXYZ Cluster::GetAveragePoint()
{
  return average_point_;
}

double Cluster::GetOrientationAngle()
{
  return orientation_angle_;
}

Eigen::Matrix3f Cluster::GetEigenVectors()
{
  return eigen_vectors_;
}

Eigen::Vector3f Cluster::GetEigenValues()
{
  return eigen_values_;
}

void Cluster::ToRosMessage(std_msgs::Header in_ros_header, point_cloud::CloudCluster& out_cluster_message)
{
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(*(this->GetCloud()), cloud_msg);
  cloud_msg.header = in_ros_header;

  out_cluster_message.header = in_ros_header;

  out_cluster_message.cloud = cloud_msg;
  out_cluster_message.min_point.header = in_ros_header;
  out_cluster_message.min_point.point.x = this->GetMinPoint().x;
  out_cluster_message.min_point.point.y = this->GetMinPoint().y;
  out_cluster_message.min_point.point.z = this->GetMinPoint().z;

  out_cluster_message.max_point.header = in_ros_header;
  out_cluster_message.max_point.point.x = this->GetMaxPoint().x;
  out_cluster_message.max_point.point.y = this->GetMaxPoint().y;
  out_cluster_message.max_point.point.z = this->GetMaxPoint().z;

  out_cluster_message.avg_point.header = in_ros_header;
  out_cluster_message.avg_point.point.x = this->GetAveragePoint().x;
  out_cluster_message.avg_point.point.y = this->GetAveragePoint().y;
  out_cluster_message.avg_point.point.z = this->GetAveragePoint().z;

  out_cluster_message.centroid_point.header = in_ros_header;
  out_cluster_message.centroid_point.point.x = this->GetCentroid().x;
  out_cluster_message.centroid_point.point.y = this->GetCentroid().y;
  out_cluster_message.centroid_point.point.z = this->GetCentroid().z;

  out_cluster_message.estimated_angle = this->GetOrientationAngle();

  out_cluster_message.dimensions = this->GetBoundingBox().dimensions;

  out_cluster_message.bounding_box = this->GetBoundingBox();

  out_cluster_message.convex_hull = this->GetPolygon();

  Eigen::Vector3f eigen_values = this->GetEigenValues();
  out_cluster_message.eigen_values.x = eigen_values.x();
  out_cluster_message.eigen_values.y = eigen_values.y();
  out_cluster_message.eigen_values.z = eigen_values.z();

  Eigen::Matrix3f eigen_vectors = this->GetEigenVectors();
  for (unsigned int i = 0; i < 3; i++)
  {
    geometry_msgs::Vector3 eigen_vector;
    eigen_vector.x = eigen_vectors(i, 0);
    eigen_vector.y = eigen_vectors(i, 1);
    eigen_vector.z = eigen_vectors(i, 2);
    out_cluster_message.eigen_vectors.push_back(eigen_vector);
  }
}

void Cluster::SetGrid(std::vector<std::vector<Point2D> > contours,int index,GridRound gridsqu[302][162], std_msgs::Header in_ros_header, bool in_estimate_pose)
{

  // extract pointcloud using the indices
  // calculate min and max points
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr current_cluster(new pcl::PointCloud<pcl::PointXYZRGB>);
  float min_x = std::numeric_limits<float>::max();
  float max_x = -std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_y = -std::numeric_limits<float>::max();
  float min_z = std::numeric_limits<float>::max();
  float max_z = -std::numeric_limits<float>::max();
  float average_x = 0, average_y = 0, average_z = 0;
  
  int len = contours[index].size();
  for (int j = 0; j < len; ++j)
  {
    // fill new colored cluster point by point
    Point2D pt = contours[index][j];//存储 行列
    pcl::PointXYZRGB p;
    p.x = gridsqu[pt.x][pt.y].gridpoint[0].x;
    p.y = gridsqu[pt.x][pt.y].gridpoint[0].y;
    p.z = gridsqu[pt.x][pt.y].gridpoint[0].z;
    // p.r = in_r;
    // p.g = in_g;
    // p.b = in_b;

    average_x += p.x;
    average_y += p.y;
    average_z += p.z;
    centroid_.x += p.x;
    centroid_.y += p.y;
    centroid_.z += p.z;
    current_cluster->points.push_back(p);

    if (p.x < min_x)
      min_x = p.x;
    if (p.y < min_y)
      min_y = p.y;
    if (p.z < min_z)
      min_z = p.z;
    if (p.x > max_x)
      max_x = p.x;
    if (p.y > max_y)
      max_y = p.y;
    if (p.z > max_z)
      max_z = p.z;
  }
  // min, max points
  min_point_.x = min_x;
  min_point_.y = min_y;
  min_point_.z = min_z;

  max_point_.x = max_x;
  max_point_.y = max_y;
  max_point_.z = max_z;

  // calculate centroid, average
  if (len > 0)
  {
    centroid_.x /= len;
    centroid_.y /= len;
    centroid_.z /= len;


    average_x /= len;
    average_y /= len;
    average_z /= len;
  }

  average_point_.x = average_x;
  average_point_.y = average_y;
  average_point_.z = average_z;

  // calculate bounding box
  length_ = max_point_.x - min_point_.x;
  width_ = max_point_.y - min_point_.y;
  height_ = max_point_.z;// - min_point_.z;

  bounding_box_.header = in_ros_header;

  bounding_box_.pose.position.x = min_point_.x + length_ / 2;
  bounding_box_.pose.position.y = min_point_.y + width_ / 2;
  bounding_box_.pose.position.z = min_point_.z + height_ / 2;

  bounding_box_.dimensions.x = ((length_ < 0) ? -1 * length_ : length_);
  bounding_box_.dimensions.y = ((width_ < 0) ? -1 * width_ : width_);
  bounding_box_.dimensions.z = ((height_ < 0) ? -1 * height_ : height_);

  // pose estimation
  double rz = 0;

  std::vector<cv::Point2f> points;
  for (unsigned int i = 0; i < current_cluster->points.size(); i++)
  {
    cv::Point2f pt;
    pt.x = current_cluster->points[i].x;
    pt.y = current_cluster->points[i].y;
    points.push_back(pt);
  }

  std::vector<cv::Point2f> hull;
  cv::convexHull(points, hull);


  if (in_estimate_pose)
  {
    cv::RotatedRect box = minAreaRect(hull);
    rz = box.angle * 3.14 / 180;
    std::cout << "angle2: "<< rz << std::endl;
    orientation_angle_ = rz;
    bounding_box_.pose.position.x = box.center.x;
    bounding_box_.pose.position.y = box.center.y;
    bounding_box_.dimensions.x = box.size.width;
    bounding_box_.dimensions.y = box.size.height;
    if(fabs(bounding_box_.dimensions.x)<0.1) bounding_box_.dimensions.x = 0.1;
    if(fabs(bounding_box_.dimensions.y)<0.1) bounding_box_.dimensions.y = 0.1;
  }


  // set bounding box direction
  tf::Quaternion quat = tf::createQuaternionFromRPY(0.0, 0.0, rz);
  tf::quaternionTFToMsg(quat, bounding_box_.pose.orientation);

  current_cluster->width = current_cluster->points.size();
  current_cluster->height = 1;
  current_cluster->is_dense = true;

  valid_cluster_ = true;
  pointcloud_ = current_cluster;
}



void Cluster::SetCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr in_origin_cloud_ptr,
                       const std::vector<int>& in_cluster_indices, std_msgs::Header in_ros_header, bool in_estimate_pose)
{

  // extract pointcloud using the indices
  // calculate min and max points
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr current_cluster(new pcl::PointCloud<pcl::PointXYZRGB>);
  float min_x = std::numeric_limits<float>::max();
  float max_x = -std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_y = -std::numeric_limits<float>::max();
  float min_z = std::numeric_limits<float>::max();
  float max_z = -std::numeric_limits<float>::max();
  float average_x = 0, average_y = 0, average_z = 0;
  
		//根据y去筛选,寻找 y 最小的值

	// int cc = 0;
	// float y = 10000;
  // int i = 0;
  for (auto pit = in_cluster_indices.begin(); pit != in_cluster_indices.end(); ++pit)
  {
    // fill new colored cluster point by point
    pcl::PointXYZRGB p;
    p.x = in_origin_cloud_ptr->points[*pit].x;
    p.y = in_origin_cloud_ptr->points[*pit].y;
    p.z = in_origin_cloud_ptr->points[*pit].z;
    // p.r = in_r;
    // p.g = in_g;
    // p.b = in_b;

    average_x += p.x;
    average_y += p.y;
    average_z += p.z;
    centroid_.x += p.x;
    centroid_.y += p.y;
    centroid_.z += p.z;
    current_cluster->points.push_back(p);

    if (p.x < min_x)
      min_x = p.x;
    if (p.y < min_y)
      min_y = p.y;
    if (p.z < min_z)
      min_z = p.z;
    if (p.x > max_x)
      max_x = p.x;
    if (p.y > max_y)
      max_y = p.y;
    if (p.z > max_z)
      max_z = p.z;
  }
  // min, max points
  min_point_.x = min_x;
  min_point_.y = min_y;
  min_point_.z = min_z;

  max_point_.x = max_x;
  max_point_.y = max_y;
  max_point_.z = max_z;

  // calculate centroid, average
  if (in_cluster_indices.size() > 0)
  {
    centroid_.x /= in_cluster_indices.size();
    centroid_.y /= in_cluster_indices.size();
    centroid_.z /= in_cluster_indices.size();

    // centroid_.x = in_origin_cloud_ptr->points[cc].x;
		// centroid_.y = in_origin_cloud_ptr->points[cc].y;
		// centroid_.z = in_origin_cloud_ptr->points[cc].z;


    average_x /= in_cluster_indices.size();
    average_y /= in_cluster_indices.size();
    average_z /= in_cluster_indices.size();
  }

  average_point_.x = average_x;
  average_point_.y = average_y;
  average_point_.z = average_z;

  // calculate bounding box
  length_ = max_point_.x - min_point_.x;
  width_ = max_point_.y - min_point_.y;
  height_ = max_point_.z;// - min_point_.z;

  bounding_box_.header = in_ros_header;

  bounding_box_.pose.position.x = min_point_.x + length_ / 2;
  bounding_box_.pose.position.y = min_point_.y + width_ / 2;
  bounding_box_.pose.position.z = min_point_.z + height_ / 2;

  bounding_box_.dimensions.x = ((length_ < 0) ? -1 * length_ : length_);
  bounding_box_.dimensions.y = ((width_ < 0) ? -1 * width_ : width_);
  bounding_box_.dimensions.z = ((height_ < 0) ? -1 * height_ : height_);

  // pose estimation
  double rz = 0;

  std::vector<cv::Point2f> points;
  for (unsigned int i = 0; i < current_cluster->points.size(); i++)
  {
    cv::Point2f pt;
    pt.x = current_cluster->points[i].x;
    pt.y = current_cluster->points[i].y;
    points.push_back(pt);
  }

  std::vector<cv::Point2f> hull;
  cv::convexHull(points, hull);


  if (in_estimate_pose)
  {
    cv::RotatedRect box = minAreaRect(hull);
    rz = box.angle * 3.14 / 180;

    //std::cout << "angle: "<< rz << std::endl;
    orientation_angle_ = rz;
    bounding_box_.pose.position.x = box.center.x;
    bounding_box_.pose.position.y = box.center.y;
    bounding_box_.dimensions.x = box.size.width;
    bounding_box_.dimensions.y = box.size.height;
    if(fabs(bounding_box_.dimensions.x)<0.1) bounding_box_.dimensions.x = 0.1;
    if(fabs(bounding_box_.dimensions.y)<0.1) bounding_box_.dimensions.y = 0.1;
  }


  // set bounding box direction
  tf::Quaternion quat = tf::createQuaternionFromRPY(0.0, 0.0, rz);
  tf::quaternionTFToMsg(quat, bounding_box_.pose.orientation);

  current_cluster->width = current_cluster->points.size();
  current_cluster->height = 1;
  current_cluster->is_dense = true;

  valid_cluster_ = true;
  pointcloud_ = current_cluster;
}


bool Cluster::IsValid()
{
  return valid_cluster_;
}

void Cluster::SetValidity(bool in_valid)
{
  valid_cluster_ = in_valid;
}

int Cluster::GetId()
{
  return id_;
}

Cluster::~Cluster()
{
  // TODO Auto-generated destructor stub
}
