

/*
 * Copyright (c) 2015-2020 Beijing XiangZhi Inc.
 * website: www.enjoydriver.com
 * Author: zhuxuekui
 * 工具类：主要用于 局部坐标和全局坐标的转换。 
 * * *************************************************************************
 * */


#ifndef CALCULATEDIS_H
#define CALCULATEDIS_H
#include "common_msgs/sensorgps.h"

typedef struct Point2D
{
    double x;
    double y;
    double lat;
    double lon;
    int count;
    double azimuth;
} Point2D;

 typedef struct TrafficPoint
 {
   double lon;
   double lat;
   double heading;
   int direction;
   int interid;
   int phaseid;
   int L2S;
 }TrafficPoint;

typedef struct sFixedGpsPoint{
    std::vector<TrafficPoint> trafficpt;
}sFixedGpsPoint;



class CalculateDis
{
  public:
    CalculateDis();
    ~CalculateDis();
    /*** calculate the distance between two gps points***/
    double DisBetweenPoints(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps);

     /*** calculate the abs distance between two gps points***/
    double AbsDisBetweenPoints(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps);

    /*** calculate the distance between two 2D points ***/
    double GetDist2(Point2D p1, Point2D p2);
    /*** calculate the angle between two gps points and real North ***/
    double GetAngle(double lon1, double lat1, double lon2, double lat2);
    /*** angle to radian***/
    double AngToRad(double angle_d);

    double GetL0InDegree(double dLIn);
    //坐标系转换，经纬度坐标转换为大地坐标
    Point2D BLH2XYZ(double B, double L, double H);

    Point2D ConvertDisToLngLat(double dis,double lng,double lat,double angle);

    //利用坐标推算出该点的经纬度
    Point2D GenerateNewPoint(double x,double y,double angle,double lon,double lat,double heading);
    //得到当前坐标系下的横纵向坐标
    Point2D change(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps);
      
    //根据dis和方向得到经纬度
    Point2D GeneratePoint2D(Point2D& endpoint,double heading,int direction,double changedis);
    double londis;
    double latdis;
    /*** 将WSG84坐标转成车体坐标***/
    Point2D LONLAT2XYZ(common_msgs::sensorgps currentgps, Point2D endgps);
    /*** 将车体坐标转成WSG84坐标***/
    Point2D XYZ2LONLAT(common_msgs::sensorgps currentgps, Point2D curpoint);
};

#endif
