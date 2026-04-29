/*
 * euclidean_cluster.cpp
 *
 *  Created on: Oct 19, 2021
 *      Author: zhu xue kui
 */

#include "euclidean_cluster.h"

//是否使用多阈值
const bool _use_multiple_thres = true;
std::vector<double> _clustering_distances={1.3,1.5,1.8,2.1,2.5};
std::vector<double> _clustering_ranges={15,30,45,60};

//合并的距离
const float _cluster_merge_threshold = 0.5;

const int _cluster_size_max = 10000;
const bool _pose_estimation = true;


Euclidean::Euclidean()
{
   _velodyne_header.frame_id = "/car";
   m_removegroudmethod = 0;
}


Euclidean::~Euclidean()
{
  // TODO Auto-generated destructor stub
}

void Euclidean::SetData(int removegroudmethod)
{
  m_removegroudmethod = removegroudmethod;
}

void Euclidean::PublishCloud(const ros::Publisher* in_publisher, const pcl::PointCloud<pcl::PointXYZI>::Ptr in_cloud_to_publish_ptr)
{
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(*in_cloud_to_publish_ptr, cloud_msg);
  cloud_msg.header.frame_id = "car";
  in_publisher->publish(cloud_msg);
}


//调用欧几里得距离进行聚类，clusterAndColor()。聚类结果存储到all_clusters中，
// 查看聚类中是否有可以聚合到一起的目标，如果有，则调用checkAllForMerge----> final_clusters。
void Euclidean::SegmentByDistance(const pcl::PointCloud<pcl::PointXYZ>::Ptr in_cloud_ptr,
                       pcl::PointCloud<pcl::PointXYZRGB>::Ptr out_cloud_ptr,
                       jsk_recognition_msgs::BoundingBoxArray& in_out_boundingbox_array,
                       point_cloud::Centroids& in_out_centroids, point_cloud::CloudClusterArray& in_out_clusters,
                       jsk_recognition_msgs::PolygonArray& in_out_polygon_array,
                       jsk_rviz_plugins::PictogramArray& in_out_pictogram_array,float _clustering_distance)
{
  std::vector<ClusterPtr> all_clusters;
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>);
#pragma omp for
	for (unsigned int i = 0; i < in_cloud_ptr->points.size(); i++)
	{
		pcl::PointXYZ current_point;
		current_point.x = in_cloud_ptr->points[i].x;
		current_point.y = in_cloud_ptr->points[i].y;
		current_point.z = in_cloud_ptr->points[i].z;
		cloud_ptr->points.push_back(current_point);
	}
	//std::cout << "ClusterAndColor: " << cloud_ptr->points.size() << std::endl;
	all_clusters = ClusterAndColor(cloud_ptr, out_cloud_ptr, in_out_boundingbox_array, in_out_centroids, _clustering_distance);

  // Clusters can be merged or checked in here
  //....
  // check for mergable clusters
  std::vector<ClusterPtr> mid_clusters;
  std::vector<ClusterPtr> final_clusters;

  if (all_clusters.size() > 0)
    CheckAllForMerge(all_clusters, mid_clusters, _cluster_merge_threshold);
  else
    mid_clusters = all_clusters;

  if (mid_clusters.size() > 0)
    CheckAllForMerge(mid_clusters, final_clusters, _cluster_merge_threshold);
  else
    final_clusters = mid_clusters;





  // Get final PointCloud to be published
  in_out_polygon_array.header.frame_id = "/car";
  in_out_pictogram_array.header.frame_id = "/car";
#pragma omp for  
  for (unsigned int i = 0; i < final_clusters.size(); i++)
  {
    *out_cloud_ptr = *out_cloud_ptr + *(final_clusters[i]->GetCloud());
    //得到障碍物形状 
    jsk_recognition_msgs::BoundingBox bounding_box = final_clusters[i]->GetBoundingBox();
    geometry_msgs::PolygonStamped polygon = final_clusters[i]->GetPolygon();
    jsk_rviz_plugins::Pictogram pictogram_cluster;
    pictogram_cluster.header.frame_id = "/car";

    // PICTO
    pictogram_cluster.mode = pictogram_cluster.STRING_MODE;
    pictogram_cluster.pose.position.x = final_clusters[i]->GetMaxPoint().x;
    pictogram_cluster.pose.position.y = final_clusters[i]->GetMaxPoint().y;
    pictogram_cluster.pose.position.z = final_clusters[i]->GetMaxPoint().z;
    tf::Quaternion quat(0.0, -0.7, 0.0, 0.7);
    tf::quaternionTFToMsg(quat, pictogram_cluster.pose.orientation);
    pictogram_cluster.size = 4;
    std_msgs::ColorRGBA color;
    color.a = 1;
    color.r = 1;
    color.g = 1;
    color.b = 1;
    pictogram_cluster.color = color;
    pictogram_cluster.character = std::to_string(i);
    // PICTO

    pcl::PointXYZ center_point = final_clusters[i]->GetCentroid();
    geometry_msgs::Point centroid;
    centroid.x = center_point.x;
    centroid.y = center_point.y;
    centroid.z = center_point.z;
    bounding_box.header.frame_id = "/car";
    polygon.header.frame_id = "/car";

    if (final_clusters[i]->IsValid())
    {
      in_out_boundingbox_array.boxes.push_back(bounding_box);
      in_out_centroids.points.push_back(centroid);

      in_out_polygon_array.polygons.push_back(polygon);
      in_out_pictogram_array.pictograms.push_back(pictogram_cluster);
      
	  //格式转换
      point_cloud::CloudCluster cloud_cluster;
      final_clusters[i]->ToRosMessage(_velodyne_header, cloud_cluster);
      in_out_clusters.clusters.push_back(cloud_cluster);
    }
  }

  for (size_t i = 0; i < in_out_polygon_array.polygons.size(); i++)
  {
    in_out_polygon_array.labels.push_back(i);
  }
}


// 将点云投影到xy平面。构建KDTree，tree的输入为投影到xy的点云。使用欧几里得聚类，搜索方法用kdtree。
// 调用cluster的SetCloud计算每个聚类点云的若干属性，
// 如边框，凸边形，最大，最小点等，并为每个聚类的点着色。将所有聚类保存在cluster的向量中。

std::vector<ClusterPtr> Euclidean::ClusterAndColor(const pcl::PointCloud<pcl::PointXYZ>::Ptr in_cloud_ptr,
                                        pcl::PointCloud<pcl::PointXYZRGB>::Ptr out_cloud_ptr,
                                        jsk_recognition_msgs::BoundingBoxArray& in_out_boundingbox_array,
                                        point_cloud::Centroids& in_out_centroids,
                                        double in_max_cluster_distance)
{
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);

  // create 2d pc
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_2d(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::copyPointCloud(*in_cloud_ptr, *cloud_2d);
  // make it flat
  for (size_t i = 0; i < cloud_2d->points.size(); i++)
  {
    cloud_2d->points[i].z = 0;
  }

  if (cloud_2d->points.size() > 0)
    tree->setInputCloud(cloud_2d);

  std::vector<pcl::PointIndices> cluster_indices;

  // perform clustering on 2d cloud
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
  ec.setClusterTolerance(in_max_cluster_distance);  //先进行聚类，然后在合并
 
  if(m_removegroudmethod == 1)
  {
	   ec.setMinClusterSize(4);
  }
  else
  {
	   ec.setMinClusterSize(1);
  }
  
  ec.setMaxClusterSize(_cluster_size_max);
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud_2d);
  ec.extract(cluster_indices);

  /////////////////////////////////
  //Color clustered points
  /////////////////////////////////
  unsigned int k = 0;
  // pcl::PointCloud<pcl::PointXYZRGB>::Ptr final_cluster (new pcl::PointCloud<pcl::PointXYZRGB>);

  std::vector<ClusterPtr> clusters;
  // pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_cluster (new pcl::PointCloud<pcl::PointXYZRGB>);//coord + color
  // cluster
 
  for (auto it = cluster_indices.begin(); it != cluster_indices.end(); ++it)
  {
    ClusterPtr cluster(new Cluster());
    cluster->SetCloud(in_cloud_ptr, it->indices, _velodyne_header, _pose_estimation);
    clusters.push_back(cluster);

    k+= it->indices.size();
  }
   //std::cout << "Clusters: " << k << std::endl;
  return clusters;
}

void Euclidean::CheckClusterMerge(size_t in_cluster_id, std::vector<ClusterPtr>& in_clusters,
                       std::vector<bool>& in_out_visited_clusters, std::vector<size_t>& out_merge_indices,
                       double in_merge_threshold)
{
  pcl::PointXYZ point_a = in_clusters[in_cluster_id]->GetCentroid();

  for (size_t i = 0; i < in_clusters.size(); i++)
  {
    if (i != in_cluster_id && !in_out_visited_clusters[i])
    {
      pcl::PointXYZ point_b = in_clusters[i]->GetCentroid();
      
	  float distance = 0;
	  float origin_distance = 0;
      if(!_use_multiple_thres)
	  {
      distance = sqrt(pow(point_b.x - point_a.x, 2) + pow(point_b.y - point_a.y, 2));

      if ((distance <= in_merge_threshold))
      {
        in_out_visited_clusters[i] = true;
        out_merge_indices.push_back(i);//需要合并的项
        // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
        CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
      }
	  }
	  else
	  {
        // 0 => 0-15m d=0.5
        // 1 => 15-30 d=1
        // 2 => 30-45 d=1.6
        // 3 => 45-60 d=2.1
        // 4 => >60   d=2.6		  
        origin_distance = fabs(point_a.x);
        distance = sqrt(pow(point_b.x - point_a.x, 2) + pow(point_b.y - point_a.y, 2));
        if (origin_distance < _clustering_ranges[0])
        {
          if ((distance <= _clustering_distances[0]))
          {
            in_out_visited_clusters[i] = true;
            out_merge_indices.push_back(i);
            // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
            CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
          }
        }
        else if (origin_distance < _clustering_ranges[1])
        {
          if ((distance <= _clustering_distances[1]))
          {
            in_out_visited_clusters[i] = true;
            out_merge_indices.push_back(i);
            // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
            CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
          }
        }
        else if (origin_distance < _clustering_ranges[2])
        {
          if ((distance <= _clustering_distances[2]))
          {
            in_out_visited_clusters[i] = true;
            out_merge_indices.push_back(i);
            // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
            CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
          }
        }
        else if (origin_distance < _clustering_ranges[3])
        {
          if ((distance <= _clustering_distances[3]))
          {
            in_out_visited_clusters[i] = true;
            out_merge_indices.push_back(i);
            // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
            CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
          }
        }
        else
        {
          if ((distance <= _clustering_distances[4]))
          {
            in_out_visited_clusters[i] = true;
            out_merge_indices.push_back(i);
            // std::cout << "Merging " << in_cluster_id << " with " << i << " dist:" << distance << std::endl;
            CheckClusterMerge(i, in_clusters, in_out_visited_clusters, out_merge_indices, in_merge_threshold);
          }
        }
      }
    }
  }
}



// 将可以融合的目标的点云存储再同一个pointcloud中，将可融合的目标标志位置1，
// 便于最后区分已被融合的目标和独立目标。
// 融合后重新调用SetCloud计算目标的边框，凸边形等属性，并着色。加入到out_cluster中。

void Euclidean::MergeClusters(const std::vector<ClusterPtr>& in_clusters, std::vector<ClusterPtr>& out_clusters,
                   std::vector<size_t> in_merge_indices, const size_t& current_index,
                   std::vector<bool>& in_out_merged_clusters)
{
  // std::cout << "mergeClusters:" << in_merge_indices.size() << std::endl;
  pcl::PointCloud<pcl::PointXYZRGB> sum_cloud;
  pcl::PointCloud<pcl::PointXYZ> mono_cloud;
  ClusterPtr merged_cluster(new Cluster());
  for (size_t i = 0; i < in_merge_indices.size(); i++)
  {
    sum_cloud += *(in_clusters[in_merge_indices[i]]->GetCloud());
    in_out_merged_clusters[in_merge_indices[i]] = true;
  }
  std::vector<int> indices(sum_cloud.points.size(), 0);
  for (size_t i = 0; i < sum_cloud.points.size(); i++)
  {
    indices[i] = i;
  }

  if (sum_cloud.points.size() > 0)
  {
    pcl::copyPointCloud(sum_cloud, mono_cloud);

    merged_cluster->SetCloud(mono_cloud.makeShared(), indices, _velodyne_header, _pose_estimation);
    out_clusters.push_back(merged_cluster);
  }
}

//进行合并操作
// checkAllForMerge() 调用checClusterMerge() 和 mergeClusters() ，
// 将能够融合的目标融合。最后将融合后的目标和独立目标统一存入out_clusters。
void Euclidean::CheckAllForMerge(std::vector<ClusterPtr>& in_clusters, std::vector<ClusterPtr>& out_clusters,
                      float in_merge_threshold)
{
  // std::cout << "checkAllForMerge" << std::endl;
  std::vector<bool> visited_clusters(in_clusters.size(), false);
  std::vector<bool> merged_clusters(in_clusters.size(), false);
  size_t current_index = 0;
  for (size_t i = 0; i < in_clusters.size(); i++)
  {
    if (!visited_clusters[i])
    {
      visited_clusters[i] = true;
      std::vector<size_t> merge_indices;
      CheckClusterMerge(i, in_clusters, visited_clusters, merge_indices, in_merge_threshold);
      MergeClusters(in_clusters, out_clusters, merge_indices, current_index++, merged_clusters);
    }
  }
  for (size_t i = 0; i < in_clusters.size(); i++)
  {
    // check for clusters not merged, add them to the output
    if (!merged_clusters[i])
    {
      out_clusters.push_back(in_clusters[i]);
    }
  }
}



void Euclidean::PublishColorCloud(const ros::Publisher* in_publisher,
                       const pcl::PointCloud<pcl::PointXYZRGB>::Ptr in_cloud_to_publish_ptr)
{
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(*in_cloud_to_publish_ptr, cloud_msg);
  cloud_msg.header = _velodyne_header;
  in_publisher->publish(cloud_msg);
}


void Euclidean::PublishBoundingBoxArray(const ros::Publisher* in_publisher,
                             const jsk_recognition_msgs::BoundingBoxArray& in_boundingbox_array,
                             const std::string& in_target_frame, const std_msgs::Header& in_header)
{
    in_publisher->publish(in_boundingbox_array);
}

void Euclidean::PublishCentroids(const ros::Publisher* in_publisher, const point_cloud::Centroids& in_centroids,
                      const std::string& in_target_frame, const std_msgs::Header& in_header)
{
  if (in_target_frame != in_header.frame_id)
  {
    point_cloud::Centroids centroids_transformed;
    centroids_transformed.header = in_header;
    centroids_transformed.header.frame_id = in_target_frame;
    for (auto i = centroids_transformed.points.begin(); i != centroids_transformed.points.end(); i++)
    {
      geometry_msgs::PointStamped centroid_in, centroid_out;
      centroid_in.header = in_header;
      centroid_in.point = *i;
      try
      {
        centroids_transformed.points.push_back(centroid_in.point);
      }
      catch (tf::TransformException& ex)
      {
        ROS_ERROR("publishCentroids: %s", ex.what());
      }
    }
    in_publisher->publish(centroids_transformed);
  }
  else
  {
    in_publisher->publish(in_centroids);
  }
}

