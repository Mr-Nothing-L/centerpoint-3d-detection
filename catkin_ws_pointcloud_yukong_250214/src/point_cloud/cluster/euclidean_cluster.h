

#ifndef EUCLIDEAN_CLUSTER_H_
#define EUCLIDEAN_CLUSTER_H_


#include"cluster.h"

class Euclidean
{
public:

    std_msgs::Header _velodyne_header;
    int m_removegroudmethod;
public:

  Euclidean();
   virtual ~Euclidean();
   
   void SetData(int removegroudmethod);
     /***the Function of Publishing data***/
   void PublishCloud(const ros::Publisher* in_publisher,const pcl::PointCloud<pcl::PointXYZI>::Ptr in_cloud_to_publish_ptr);
  
   //根据距离进行目标分割
   void SegmentByDistance(const pcl::PointCloud<pcl::PointXYZ>::Ptr in_cloud_ptr,
                       pcl::PointCloud<pcl::PointXYZRGB>::Ptr out_cloud_ptr,
                       jsk_recognition_msgs::BoundingBoxArray& in_out_boundingbox_array,
                       point_cloud::Centroids& in_out_centroids, point_cloud::CloudClusterArray& in_out_clusters,
                       jsk_recognition_msgs::PolygonArray& in_out_polygon_array,
                       jsk_rviz_plugins::PictogramArray& in_out_pictogram_array,float _clustering_distance = 0.8);
  //聚类和着色
  std::vector<ClusterPtr> ClusterAndColor(const pcl::PointCloud<pcl::PointXYZ>::Ptr in_cloud_ptr,
                                        pcl::PointCloud<pcl::PointXYZRGB>::Ptr out_cloud_ptr,
                                        jsk_recognition_msgs::BoundingBoxArray& in_out_boundingbox_array,
                                        point_cloud::Centroids& in_out_centroids,
                                        double in_max_cluster_distance = 0.5);
  //根据距离检查所有障碍物是否可以合并
  void CheckClusterMerge(size_t in_cluster_id, std::vector<ClusterPtr>& in_clusters,
                       std::vector<bool>& in_out_visited_clusters, std::vector<size_t>& out_merge_indices,
                       double in_merge_threshold);     
 
  //障碍物合并
  void MergeClusters(const std::vector<ClusterPtr>& in_clusters, std::vector<ClusterPtr>& out_clusters,
                   std::vector<size_t> in_merge_indices, const size_t& current_index,
                   std::vector<bool>& in_out_merged_clusters);   
  
  
  //根据距离检查单个障碍物是否可以合并
  void CheckAllForMerge(std::vector<ClusterPtr>& in_clusters, std::vector<ClusterPtr>& out_clusters,
                      float in_merge_threshold); 
  
  //发布中心点
  void PublishCentroids(const ros::Publisher* in_publisher, const point_cloud::Centroids& in_centroids,
                      const std::string& in_target_frame, const std_msgs::Header& in_header);   
  
  //发布bounding box
  void PublishBoundingBoxArray(const ros::Publisher* in_publisher,
                             const jsk_recognition_msgs::BoundingBoxArray& in_boundingbox_array,
                             const std::string& in_target_frame, const std_msgs::Header& in_header); 

  //可视化点云
  void PublishColorCloud(const ros::Publisher* in_publisher,
                       const pcl::PointCloud<pcl::PointXYZRGB>::Ptr in_cloud_to_publish_ptr);  
};

// typedef boost::shared_ptr<Euclidean> EuclideanPtr;

#endif /* Euclidean_H_ */
