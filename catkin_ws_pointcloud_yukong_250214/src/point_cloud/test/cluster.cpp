//
// Created by root on 5/13/22.
//
#include "cluster.h"
std::vector<std::vector<cv::Point2f>>
get_clustrs(pcl::PointCloud<pcl::PointXYZI>::Ptr cloud,std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr, Eigen::aligned_allocator<pcl::PointCloud<pcl::PointXYZ>::Ptr>> &clusters2,std::vector<std::vector<float>> &BroundingBoxes){

    float in_max_cluster_distance = 0.5;
    float _cluster_size_max=10000;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    // create 2d pc
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_2d(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*cloud, *cloud_2d);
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
    ec.setClusterTolerance(in_max_cluster_distance);  //
    ec.setMinClusterSize(3);
    ec.setMaxClusterSize(_cluster_size_max);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud_2d);
    ec.extract(cluster_indices);
    // use indices on 3d cloud
    /////////////////////////////////
    //Color clustered points
    /////////////////////////////////
    unsigned int k = 0;

    for (auto it = cluster_indices.begin();it != cluster_indices.end(); it++) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster2(new pcl::PointCloud<pcl::PointXYZ>);
        //pcl::PointCloud<pcl::PointXYZI>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZI>);
        k +=1;
        for (auto pit = it->indices.begin(); pit != it->indices.end(); ++pit) {
            //cluster->points.push_back(pcl_pc_in->points[*pit]);
            pcl::PointXYZ temp;
            temp.x = cloud->points[*pit].x;
            temp.y = cloud->points[*pit].y;
            temp.z = cloud->points[*pit].z;
            cluster2->points.push_back(temp);
        }
        cluster2->width = cluster2->size();
        cluster2->height = 1;
        cluster2->is_dense = true;
        clusters2.push_back(cluster2);
    }
    //std::cout << "k: "<< k<<std::endl;
    float min_z = 1000;
    float max_z = -1000;
    std::vector<std::vector<cv::Point2f>> boxes;
    for(auto current_cluster:clusters2){
        double average_z=0;
        std::vector<cv::Point2f> points;
        for (unsigned int i = 0; i < current_cluster->points.size(); i++)
        {
            cv::Point2f pt;
            pt.x = current_cluster->points[i].x;
            pt.y = current_cluster->points[i].y;
            points.push_back(pt);
            average_z += current_cluster->points[i].z;
            if(current_cluster->points[i].z < min_z){
                min_z = current_cluster->points[i].z;
            }
            if(current_cluster->points[i].z > max_z){
                max_z = current_cluster->points[i].z;
            }
        }
        average_z/=current_cluster->points.size();
        std::vector<cv::Point2f> hull;
        cv::convexHull(points, hull);
        //////////////////// polygonboxes ////////////////////
        boxes.push_back(hull);
        ////////////////////////////////////////////////////////////////////////
        ////////////////////  boundingboxes  ///////////////////////////////////////////////////////
        cv::RotatedRect box = minAreaRect(hull);
        float rz = box.angle * M_PI / 180;
        float x = box.center.x;
        float y = box.center.y;
        float z = average_z;
        float dimensions_x = std::fmax(box.size.width,0.1);
        float dimensions_y = std::fmax(box.size.height,0.1);
        float dimensions_z = std::fmax(max_z - min_z,0.1);
        //std::cout << hull.size() << " [" << x << "," << y << "," << z << ","<< dimensions_x << "," <<dimensions_y << "," << dimensions_z << "," << -rz << "],"<< std::endl;
        BroundingBoxes.push_back({x ,y ,z ,dimensions_x ,dimensions_y ,dimensions_z ,-rz});
        ////////////////////////////////////////////////////////////////////////

    }
    return boxes;


}

std::vector<std::vector<float>> rotz(float t){
    float c = cos(t);
    float s = sin(t);
    std::vector<std::vector<float>> rotate_mat = {{c,  s,  0}, {-s,  c,  0}, {0, 0,  1}};
    return rotate_mat;
}
std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(std::vector<std::vector<float>> box){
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
    std::vector<std::vector<std::vector<float>>> corners3d;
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

std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(xt::xarray<float> box){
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
    std::vector<std::vector<std::vector<float>>> corners3d;
    int num = box.shape()[0];
    std::cout << "num: "<< num<< std::endl;
    for(std::size_t i=0;i<num;i++)
    {
        std::vector<std::vector<float>> box_corners;
        //std::cout << box[i][0] << ", "<< box[i][1] << ", "<<box[i][2]<< ", " <<box[i][3]<< ", " <<box[i][4]<< ", " <<box[i][5]<< ", " <<box[i][6] <<std::endl;
        float l = box(i,4);
        float w = box(i,3);
        float h = box(i,5);
        std::vector<float> position={box(i,0),box(i,1),box(i,2)};
        std::vector<std::vector<float>> R = rotz( 1.5*M_PI - box(i,6));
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



//std::vector<std::vector<std::vector<float>>> boxes_to_corners_3d(std::vector<Bndbox> box){
//    /*
//     7 -------- 4
//    /|         / |
//    6 -------- 5 .
//    | |        | |
//    . 3 -------- 0
//    |/         |/
//    2 -------- 1
//    Args:
//        boxes3d:  (N, 7) [x, y, z, dx, dy, dz, heading], (x, y, z) is the box center
//    Returns:
//    */
//    std::vector<std::vector<std::vector<float>>> corners3d;
//    for(std::size_t i=0;i<box.size();i++)
//    {
//        std::vector<std::vector<float>> box_corners;
//        //std::cout << box[i][0] << ", "<< box[i][1] << ", "<<box[i][2]<< ", " <<box[i][3]<< ", " <<box[i][4]<< ", " <<box[i][5]<< ", " <<box[i][6] <<std::endl;
//        float l = box[i].l;
//        float w = box[i].w;
//        float h = box[i].h;
//        std::vector<float> position={box[i].x,box[i].y,box[i].z};
//        std::vector<std::vector<float>> R = rotz(box[i].rt);
//        std::vector<std::vector<float>> corners = {
//                {l/2,  w/2,   -h/2},
//                {l/2,  -w/2,  -h/2},
//                {-l/2, -w/2,  -h/2},
//                {-l/2, w/2,   -h/2},
//                { l/2 , w/2,   h/2},
//                { l/2, -w/2,   h/2},
//                {-l/2, -w/2,   h/2},
//                {-l/2,  w/2,   h/2}
//        };
//        for(int n=0;n<8;n++){
//            std::vector<float> box_corner;
//            for(int m=0;m<3;m++){
//                float temp = R[0][m] * corners[n][0] + R[1][m] * corners[n][1] +R[2][m] * corners[n][2] + position[m];
//                //std::cout << temp << " ";
//                box_corner.push_back(temp);
//            }
//            //std::cout << std::endl;
//            box_corners.push_back(box_corner);
//        }
//        corners3d.push_back(box_corners);
//    }
//    return corners3d;
//}





// 背景滤波
std::pair<xt::xarray<float>,xt::xarray<float>> fused_back(xt::xarray<float> &backdata, int grid_size_small, int grid_size_big){
    double grid_small_inv = 1.0 / grid_size_small;
    int im_size_small = std::round(200 * grid_small_inv);
    double grid_big_inv = double (1.0 / double (grid_size_big));
    //    double grid_big_inv = 0.2;
    int im_size_big = std::round(200.0 * grid_big_inv);
    double min_x = -100.0;
    double min_y = -100.0;
    xt::xarray<float> img_small = xt::zeros<float>({im_size_small, im_size_small, 4});
    xt::xarray<float> img_big = xt::zeros<float>({im_size_big, im_size_big, 4});
    int point_num = backdata.shape(0);
    if (point_num == 0)
        printf("there is no data\n");
    for (int i = 0; i < point_num; ++i) {
        int tempx_small = floor((double (backdata(i, 0)) - min_x) * grid_small_inv);
        int tempy_small = floor((double (backdata(i, 1)) - min_y) * grid_small_inv);
        int tempx_big = floor((double (backdata(i, 0)) - min_x) * grid_big_inv);
        int tempy_big = floor((double (backdata(i, 1)) - min_y) * grid_big_inv);
        float tempz = backdata(i,2);
        if ((tempx_small > im_size_small-1) or (tempx_small<0) or (tempy_small > im_size_small-1) or (tempy_small<0)){
            continue;
        }
        else if(tempz < img_small(tempx_small, tempy_small, 3)){
            img_small(tempx_small, tempy_small, 3) = tempz;
        }
        else if (tempz < img_big(tempx_big, tempy_big, 3)){
            img_big(tempx_big, tempy_big, 3) = tempz;
        }
    }
    return {img_small, img_big};
}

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
                                                                           float dis_thresh){
    double grid_small_inv = 1.0 / grid_size_small;
    int im_size_small = std::round(200 * grid_small_inv);

    double grid_big_inv = 1.0 / grid_size_big;

    double min_x = -100.0, min_y = -100.0;
    int point_num = PC_data.shape(0);
    xt::xarray<float> in_points = xt::zeros<float>({point_num, 4});
    xt::xarray<float> out_points = xt::zeros<float>({point_num, 4});

    int count_in = 0, count_out = 0;
    if (point_num == 0)
        printf("there is no data\n");

    for (int i = 0; i < point_num; ++i) {
        int tempx_small = floor((double (PC_data(i, 0)) - min_x) * grid_small_inv);
        int tempy_small = floor((double (PC_data(i, 1)) - min_y) * grid_small_inv);

        int tempx_big = floor((double (PC_data(i, 0)) - min_x) * grid_big_inv);
        int tempy_big = floor((double (PC_data(i, 1)) - min_y) * grid_big_inv);

        if ((tempx_small > im_size_small -1) or (tempx_small < 0) or (tempy_small > im_size_small - 1) or (tempy_small < 0)){
            continue;
        }
        else if ((PC_data(i, 2) - img_small(tempx_small, tempy_small, 3)) > thresh_small){
            in_points(count_in, 0) = PC_data(i, 0);
            in_points(count_in, 1) = PC_data(i, 1);
            in_points(count_in, 2) = PC_data(i, 2);
            in_points(count_in, 3) = PC_data(i, 3);
            count_in += 1;
        }
        else if (std::abs(PC_data(i,0)) < dis_thresh and std::abs(PC_data(i,1)) < dis_thresh){
            if ((PC_data(i,2) - img_big(tempx_big, tempy_big, 3)) > thresh_big){
                in_points(count_in, 0) = PC_data(i, 0);
                in_points(count_in, 1) = PC_data(i, 1);
                in_points(count_in, 2) = PC_data(i, 2);
                in_points(count_in, 3) = PC_data(i, 3);
                count_in += 1;
            }
            else if (PC_data(i, 2) > h_thresh_x){
                in_points(count_in, 0) = PC_data(i, 0);
                in_points(count_in, 1) = PC_data(i, 1);
                in_points(count_in, 2) = PC_data(i, 2);
                in_points(count_in, 3) = PC_data(i, 3);
                count_in += 1;
            }
            else{
                out_points(count_out, 0) = PC_data(i, 0);
                out_points(count_out, 1) = PC_data(i, 1);
                out_points(count_out, 2) = PC_data(i, 2);
                out_points(count_out, 3) = PC_data(i, 3);
                count_out += 1;
            }

        }
        else if (std::abs(PC_data(i, 0)) > dis_thresh){
            if (PC_data(i, 2) > h_thresh_x){
                in_points(count_in, 0) = PC_data(i, 0);
                in_points(count_in, 1) = PC_data(i, 1);
                in_points(count_in, 2) = PC_data(i, 2);
                in_points(count_in, 3) = PC_data(i, 3);
                count_in += 1;
            }
            else {
                out_points(count_out, 0) = PC_data(i, 0);
                out_points(count_out, 1) = PC_data(i, 1);
                out_points(count_out, 2) = PC_data(i, 2);
                out_points(count_out, 3) = PC_data(i, 3);
                count_out += 1;
            }
        }
        else if (std::abs(PC_data(i, 1)) > dis_thresh){
            if (PC_data(i, 2) > h_thresh_y){
                in_points(count_in, 0) = PC_data(i, 0);
                in_points(count_in, 1) = PC_data(i, 1);
                in_points(count_in, 2) = PC_data(i, 2);
                in_points(count_in, 3) = PC_data(i, 3);
                count_in += 1;
            }
            else {
                out_points(count_out, 0) = PC_data(i, 0);
                out_points(count_out, 1) = PC_data(i, 1);
                out_points(count_out, 2) = PC_data(i, 2);
                out_points(count_out, 3) = PC_data(i, 3);
                count_out += 1;
            }
        }
        else{
            out_points(count_in, 0) = PC_data(i, 0);
            out_points(count_in, 1) = PC_data(i, 1);
            out_points(count_in, 2) = PC_data(i, 2);
            out_points(count_in, 3) = PC_data(i, 3);
            count_out += 1;
        }
    }
    in_points = xt::view(in_points, xt::range(0, count_in));
    out_points = xt::view(out_points, xt::range(0, count_out));
    return {in_points, out_points};
}



pcl::PointCloud<pcl::PointXYZI>::Ptr xtensortopcl(xt::xarray<float> data_xarray) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr inpoints(new pcl::PointCloud<pcl::PointXYZI>);
    //xt::xarray<float> data_xarray = xt::zeros<float>({int(inpoints.size()), 4});
    int num = data_xarray.shape()[0];
    for (size_t i = 0; i < num; ++i) {
        pcl::PointXYZI point ;
        point.x  = data_xarray(i,0);
        point.y          =  data_xarray(i,1)     ;
        point.z          =  data_xarray(i,2)     ;
        point.intensity  =  data_xarray(i,3)     ;

        if (point.x >= -2.8 && point.x <= 2 && fabs(point.y) < 1.9 / 2)
            continue;



        inpoints->push_back(point);
    }
    return inpoints;
}

xt::xarray<float> pclToxtensor(pcl::PointCloud<pcl::PointXYZI> inpoints) {
    std::cout << "inpoints :" << inpoints.size() << std::endl;
    xt::xarray<float> data_xarray = xt::zeros<float>({int(inpoints.size()), 4});
        for (size_t i = 0; i < inpoints.size(); ++i) {
            pcl::PointXYZI point = inpoints[i];

            data_xarray(i,0)   = point.x;
            data_xarray(i,1) = point.y;
            data_xarray(i,2) = point.z;
            data_xarray(i,3) = point.intensity;
        }
    return data_xarray;
}