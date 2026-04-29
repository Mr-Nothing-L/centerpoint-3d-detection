
#include "grid_ground_filter.h"


bool cmpz(pcl::PointXYZI a, pcl::PointXYZI b);

GridGroundFilter::GridGroundFilter()
{
   m_height = 0.3;
   m_backheight = 0.3;
   m_ptnum = 2;
   m_backptnum = 6;
   m_pitch = 0;
   m_type = 0;
}

GridGroundFilter::~GridGroundFilter()
{
   
}

	/*************************************************
	Function:       SetData
	Description:    设置参数
	Input:          前面点云高度差值，后面点云高度差值，前面点云栅格中点的数量，后面点云栅格中点的数量
	Output:         无
	Return:         无
	*************************************************/	
void GridGroundFilter::SetData(float frontheight,float backheight,int num,int backnum)
{
   m_height = frontheight; //0.4
   m_backheight = backheight; //0.2
   m_ptnum = num;
   m_backptnum = backnum;
}

//	/*************************************************
//	Function:       gridPoints
//	Description:    栅格化点云
//	Input:          原始点云，栅格，方向
//	Output:         无
//	Return:         无
//	*************************************************/
//void GridGroundFilter::gridPoints(pcl::PointCloud<pcl::PointXYZI> &cloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction)
//{
//	float x = 0;
//	float y = 0;
//	float z = 0;
//	int intensity = 0;
//	int m = 0;
//	int n = 0;
//	pcl::PointXYZI  pointsingle;
//#pragma omp for
//    for(std::size_t i=0;i<cloud.points.size();i++)
//	{
//        x = -cloud.points[i].y;//笛卡尔系
//		y = cloud.points[i].x;
//		z = cloud.points[i].z;
//        intensity = cloud.points[i].intensity;
//		if((direction==1) || (direction==2)) //表示前向点云数据
//		{
//			if(direction == 1)
//			{
//				if(y < 20)
//				{
//					m =(int)(x*5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/0.25=4
//					m = 80 + m;
//					n = (int)(y*5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 30)
//				{
//					m =(int)(x*4);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*4);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 40)
//				{
//					m =(int)(x*3);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*3);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 50)
//				{
//					m =(int)(x*3);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*3);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 60)
//				{
//					m =(int)(x*3);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*3);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else
//				{
//					m =(int)(x*3);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*3);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//
//				if(m_type == 2 || m_type == 3 || m_type == 4 || m_type == 8)
//				{
//					m =(int)(x*2);  //x坐标是有正负的，且右边为负，左为正   100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//				}
//			}
//			else if(direction==2)
//			{
//				y = -y;
//
//				if(y < 20)
//				{
//					m =(int)(x*5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/0.25=4
//					m = 80 + m;
//					n = (int)(y*5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 30)
//				{
//					m =(int)(x*4);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*4);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 40)
//				{
//					m =(int)(x*3);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*3);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 50)
//				{
//					m =(int)(x*2.5);  //x坐标是有正负的，且右边为负，左为正  100cm/25cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*2.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else if(y < 60)
//				{
//					m =(int)(x*2.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*2.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//				else
//				{
//					m =(int)(x*2);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
//					m = 80 + m;
//					n = (int)(y*2);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
//				}
//			}
//
//
//			if (((n >= 0)&&(n < GRIDROWS)) && ((m >= 0) && (m < GRIDCOLS)))
//			{
//				if(gridsqu[n][m].GridPointNum >= GRIDPOINTNUM - 1)
//				{
//				    //std::cout <<"zhende " << std::endl;
//				    continue;
//				}
//				//std::cout <<"zhende " << gridsqu[n][m].GridPointNum  << std::endl;
//
//				gridsqu[n][m].gridpoint[gridsqu[n][m].GridPointNum] = cloud.points[i];//ROS坐标系
//				gridsqu[n][m].GridPointNum++;
//				gridsqu[n][m].c = 0; //bug  不置0 ，导致车头有障碍物点。
//				if(gridsqu[n][m].minz >= z) //bug 不用sort可以节省 10ms
//				{
//					gridsqu[n][m].minz = z;
//
//				}
//				if(gridsqu[n][m].maxz <= z)
//				{
//					gridsqu[n][m].maxz = z;
//				}
//
//			}
//		}
//	}
//}



/*************************************************
Function:       gridPoints
Description:    栅格化点云
Input:          原始点云，栅格，方向
Output:         无
Return:         无
*************************************************/
void GridGroundFilter::gridPoints(pcl::PointCloud<pcl::PointXYZI> &cloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction)
{
    float x = 0;
    float y = 0;
    float z = 0;
    int intensity = 0;
    int m = 0;
    int n = 0;
    pcl::PointXYZI  pointsingle;

    int basex = 75 ;
#pragma omp for
    for(std::size_t i=0;i<cloud.points.size();i++)
    {
        x = cloud.points[i].x;//笛卡尔系
        y = cloud.points[i].y;
        z = cloud.points[i].z;

        if(x < 0)          //300 * 200
        {
            m = 80 + (int)(y*5 + 0.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/0.25=4
            n = basex+  (int)(x*3 + 0.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
        }
        else if(x < 20)          //300 * 200
        {
            m = 80 + (int)(y*5 + 0.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/0.25=4
            n = basex+  (int)(x*5 + 0.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
        }
        else if(x < 30)
        {
            m =80 + (int)(y*4 + 0.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
            n = basex+100 +  (int)((x-20)*4 + 0.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
        }else if(x < 40)
        {
            m = 80 + (int)(y*3+0.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
            n = basex+140 + (int)((x-30)*3 + 0.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
        }
        else
        {
            m = 80 + (int)(y*2+0.5);  //x坐标是有正负的，且右边为负，左为正  100cm/20cm    100cm/50cm  1/1.33=0.75
            n = basex+ 170+(int)((x-40)*2+ 0.5);  //前方75m / 25cm一个格子 left: 10m right:10m. left and down is coordinate
        }
        if (((n >= 0)&&(n < GRIDROWS)) && ((m >= 0) && (m < GRIDCOLS)))
        {
            if(gridsqu[n][m].GridPointNum < GRIDPOINTNUM )
            {
                gridsqu[n][m].gridpoint[gridsqu[n][m].GridPointNum] = cloud.points[i];//ROS坐标系
                gridsqu[n][m].GridPointNum++;
            }
            gridsqu[n][m].c = 0; //bug  不置0 ，导致车头有障碍物点。
            if(gridsqu[n][m].minz >= z) //bug 不用sort可以节省 10ms
            {
                gridsqu[n][m].minz = z;
            }
            if(gridsqu[n][m].maxz <= z)
            {
                gridsqu[n][m].maxz = z;
            }

        }
    }
}



	/*************************************************
	Function:       seekObstacle
	Description:    遍历栅格，搜索障碍物。
	Input:          输出点云，栅格，方向
	Output:         无
	Return:         无
	*************************************************/	
void GridGroundFilter::seekObstacle(pcl::PointCloud<pcl::PointXYZI> &filtercloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction)
{
    //寻找差值
	pcl::PointXYZI  pointsingle1;
#pragma omp for
	for (int i = 0; i <GRIDROWS; ++i)
	{
		for(int j = 0; j < GRIDCOLS; ++j)
		{
			int n = gridsqu[i][j].GridPointNum;
			if ((n < 2))//20m*4
			{
				continue;
			}
			for(int k = 0; k < n; k++)
			{
				pointsingle1 = gridsqu[i][j].gridpoint[k];
				if(pointsingle1.z - gridsqu[i][j].minz >= 0.2 | pointsingle1.z >= -1.2){
				    filtercloud.points.push_back(pointsingle1);
				    gridsqu[i][j].c = 1;
				}
//				else if( (pointsingle1.z >= -2 && fabs(pointsingle1.x) < 30 && fabs(pointsingle1.y)<5)   ||
//                    (pointsingle1.z >= -2.1 &&  (fabs(pointsingle1.x) < 15) && (fabs(pointsingle1.y)<3))  ||
//                    ((pointsingle1.z >= -2.1 && (fabs(pointsingle1.x) < 4) && (fabs(pointsingle1.y)<3))))
//				{
//    					filtercloud.points.push_back(pointsingle1);
//    					gridsqu[i][j].c = 1;
//    			}
			}
		}
	}



    //障碍物滤波,大幅度提高计算速度。
//	if(direction == 2)
//	{
//        //down sampling
//		PointCloud::Ptr src_cloud_ptr (new PointCloud);
//		PointCloud::Ptr cloud_ptr (new PointCloud);
//		src_cloud_ptr = filtercloud.makeShared();
//
//		pcl::VoxelGrid<pcl::PointXYZI> filter; //体素栅格下采样对象
//		filter.setInputCloud(src_cloud_ptr);
//		filter.setLeafSize(0.2,0.2,0.2); // 体素大小 0.15m
//		filter.filter(*cloud_ptr);
//
//		filtercloud.clear();//VS filtercloud.points.clear();
//		filtercloud = *cloud_ptr;
//	}



	if(direction == 1)
	{
	    //down sampling
	    PointCloud::Ptr src_cloud_ptr (new PointCloud);
	    PointCloud::Ptr cloud_ptr (new PointCloud);
	    src_cloud_ptr = filtercloud.makeShared();
	    pcl::VoxelGrid<pcl::PointXYZI> filter; //体素栅格下采样对象
	    filter.setInputCloud(src_cloud_ptr);
	    filter.setLeafSize(0.2,0.2,1); // 体素大小 0.15m
//	    filter.setLeafSize(0.1,0.1,0.2); // 体素大小 0.15m
	    filter.filter(*cloud_ptr);
	    filtercloud.clear();//VS filtercloud.points.clear();
	    filtercloud = *cloud_ptr;
	}






}





bool cmpz(pcl::PointXYZI a, pcl::PointXYZI b)
{
	return a.z > b.z;//z降序排列   
}
