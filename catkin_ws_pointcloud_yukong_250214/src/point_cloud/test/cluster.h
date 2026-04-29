//
// Created by root on 5/13/22.
//
#ifndef DBSCAN_CLUSTER_H
#define DBSCAN_CLUSTER_H

#include <stdio.h>
#include <iostream>
#include <set>
#include <string>
#include <vector>
#include <pcl/PointIndices.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/kdtree.hpp>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/conditional_euclidean_clustering.h>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <xtensor/xview.hpp>
#include <xtensor/xnpy.hpp>
#include <xtensor/xsort.hpp>
#include <xtensor/xarray.hpp>
#include <xtensor-blas/xlinalg.hpp>
#include<algorithm>
//std::vector<std::vector<float>>
std::vector<std::vector<cv::Point2f>>
get_clustrs(pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr, Eigen::aligned_allocator<pcl::PointCloud<pcl::PointXYZ>::Ptr>> &clusters2,std::vector<std::vector<float>> &BroundingBoxes);

std::vector<std::vector<float>> rotz(float t);

std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(std::vector<std::vector<float>> box);

std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(xt::xarray<float> box);

xt::xarray<float> pclToxtensor(pcl::PointCloud<pcl::PointXYZI> inpoints);


pcl::PointCloud<pcl::PointXYZI>::Ptr xtensortopcl(xt::xarray<float> data_xarray);









//template<class T>
//pcl::PointCloud<pcl::PointXYZI>::Ptr get_gtpoint(pcl::PointCloud<pcl::PointXYZI>::Ptr pt, T box) {
//    if (box.size() <= 0) return pt;
//    auto det = boxes_to_corners_3d(box);
//    std::vector<float> limit_range = {-5, -5, -2, 10, 5, 1};
//    std::vector<std::vector<float>> thresholds;
//    std::cout << "bboxes: "<< det.size() << std::endl;
//    for (int i = 0; i < det.size(); i++) {
//        auto point = det[i];
//        float minx = point[0][0];
//        float miny = point[0][1];
//        float minz = point[0][2];
//        float maxx = point[0][0];
//        float maxy = point[0][1];
//        float maxz = point[0][2];
//        for (int j = 1; j < 8; j++) {
//            if (point[j][0] < minx) minx = point[j][0];
//            if (point[j][0] > maxx) maxx = point[j][0];
//            if (point[j][1] < miny) miny = point[j][1];
//            if (point[j][1] > maxy) maxy = point[j][1];
//            if (point[j][2] < minz) minz = point[j][2];
//            if (point[j][2] > maxz) maxz = point[j][2];
//        }
//
//        minx = minx-0.1;
//        miny-=0.1;
//        maxx+=0.1;
//        maxy+=0.1;
//        //std::cout << minx << "," << miny << "," << minz << "," << maxx<<","<< maxy<< ","<< maxz << std::endl;
//        thresholds.push_back({minx, miny, minz, maxx, maxy, maxz});
//    }
//    pcl::PointCloud<pcl::PointXYZI>::Ptr rets(new pcl::PointCloud<pcl::PointXYZI>);
//    for (int i = 0; i < pt->size(); i++) {
//        if ((pt->points[i].x >= limit_range[0]) && (pt->points[i].x <= limit_range[3]) &&
//            (pt->points[i].y >= limit_range[1]) && (pt->points[i].y <= limit_range[4]) &&
//            (pt->points[i].z >= limit_range[2]) && (pt->points[i].z <= limit_range[5]))
//        {
//
//
//            bool flag = true;
//            for (int j = 0; j < thresholds.size(); j++) {
//                if ((pt->points[i].x > thresholds[j][0]) && (pt->points[i].x < thresholds[j][3]) &&
//                (pt->points[i].y > thresholds[j][1]) && (pt->points[i].y < thresholds[j][4])) {
//                    flag = false;
//                    break;
//                }
//            }
//            if (flag){
//                rets->points.push_back(pt->points[i]);
//            }
//        }
//    }
//    //std::cout << rets.size() << std::endl;
//    return rets;
//}

// 背景滤波
std::pair<xt::xarray<float>, xt::xarray<float>>
fused_back(xt::xarray<float> &backdata, int grid_size_small, int grid_size_big);

// 过滤　与fused_back配合使用, pair中：first（非地面）；second（地面）
std::pair<xt::xarray<float>, xt::xarray<float>> fused_crop_back(xt::xarray<float> &img_small,
                                                                xt::xarray<float> &img_big,
                                                                xt::xarray<float> &PC_data,
                                                                int grid_size_small,
                                                                int grid_size_big,
                                                                float thresh_small,
                                                                float thresh_big,
                                                                float h_thresh_x,
                                                                float h_thresh_y,
                                                                float dis_thresh);





inline std::ostream& blue(std::ostream &s)
{
    //    s << "\033[0m\033[34m\033[1m"; // ok
    s << "\033[0;1;34m";
    return s;
}

inline std::ostream& red(std::ostream &s)
{
    //    s << "\033[0m\033[31m\033[1m"; // ok
    s << "\033[0;1;31m";
    return s;
}

inline std::ostream& green(std::ostream &s)
{
    //    s << "\033[0m\033[32m\033[1m"; // ok
    s << "\033[0;1;32m";
    return s;
}

inline std::ostream& yellow(std::ostream &s)
{
    //    s << "\033[0m\033[33m\033[1m"; // ok
    s << "\033[0;1;33m";
    return s;
}

inline std::ostream& white(std::ostream &s)
{
    //    s << "\033[0m\033[37m\033[1m"; // ok
    s << "\033[0;1;37m";
    return s;
}

inline std::ostream& reset(std::ostream& s)
{
    s << "\033[0m";
    return s;
}








#endif //DBSCAN_CLUSTER_H