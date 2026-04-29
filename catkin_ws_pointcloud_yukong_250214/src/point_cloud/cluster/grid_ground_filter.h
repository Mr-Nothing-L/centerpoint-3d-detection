

#ifndef GRID_H
#define GRID_H

#include"globaldefine.h"



const static float wheellen = 6.32;
const static float wheeldis = -25;

const static int GRIDPOINTNUM = 200;

//将删格图扩大到40m

class GridGroundFilter
{
	public:
	GridGroundFilter();
	~GridGroundFilter();

	/*************************************************
	Function:       SetData
	Description:    设置参数
	Input:          前面点云高度差值，后面点云高度差值，前面点云栅格中点的数量，后面点云栅格中点的数量
	Output:         无
	Return:         无
	*************************************************/	
    void SetData(float frontheight,float backheight,int num,int backnum);

	/*************************************************
	Function:       gridPoints
	Description:    栅格化点云
	Input:          原始点云，栅格，方向
	Output:         无
	Return:         无
	*************************************************/	
	void gridPoints(pcl::PointCloud<pcl::PointXYZI> &cloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction=1);//25cm*80=20m

	/*************************************************
	Function:       seekObstacle
	Description:    遍历栅格，搜索障碍物。
	Input:          输出点云，栅格，方向
	Output:         无
	Return:         无
	*************************************************/	  
    void seekObstacle(pcl::PointCloud<pcl::PointXYZI> &filtercloud,GridRound gridsqu[GRIDROWS][GRIDCOLS],int direction=1);
    public:
    
    //参数列表
    float m_height;
    float m_backheight;
    int   m_ptnum;
    int   m_backptnum;
    float m_pitch;
    int   m_type;
};


#endif