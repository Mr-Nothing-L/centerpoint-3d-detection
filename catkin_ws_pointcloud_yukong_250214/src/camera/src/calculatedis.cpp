#include "calculatedis.h"

CalculateDis::CalculateDis():londis(1000),latdis(1000)
{

}

CalculateDis::~CalculateDis()
{

}

/*** calculate the distance between two gps points***/
double CalculateDis::DisBetweenPoints(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps)
{
    Point2D nowPosition = BLH2XYZ(currentgps.lat, currentgps.lon, 0);
    Point2D tempPosition;
    Point2D temp;
    double distance;
    double angle;
    double x;
    double y;
    tempPosition = BLH2XYZ(endgps.lat, endgps.lon, 0);
    distance = GetDist2(nowPosition, tempPosition);
    angle = GetAngle(currentgps.lon, currentgps.lat, endgps.lon, endgps.lat);
    angle = angle - currentgps.heading;
    x = distance * sin(angle * 3.1415926 / 180.0);
    y = distance * cos(angle * 3.1415926 / 180.0);
    latdis = fabs(x);
    if (fabs(x) > 10)
    {
        londis = 1000;
    }
    else
    {
        londis=y;
    }
    return londis;
}

double CalculateDis::AbsDisBetweenPoints(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps)
{
    Point2D nowPosition = BLH2XYZ(currentgps.lat, currentgps.lon, 0);
    Point2D tempPosition;
    Point2D temp;
    double distance;
    double angle;
    double x;
    double y;
    tempPosition = BLH2XYZ(endgps.lat, endgps.lon, 0);
    distance = GetDist2(nowPosition, tempPosition);
    return distance;
}
/*** calculate the distance between two 2D points ***/
double CalculateDis::GetDist2(Point2D p1, Point2D p2)
{
    return sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y));
}

/*** calculate the angle between two gps points and real North ***/
double CalculateDis::GetAngle(double lon1, double lat1, double lon2, double lat2)
{
    double angle;
    double averageLat = (lat1 + lat2) / 2;
    if (fabs(lat1 - lat2) <= 1e-6)
    {
        angle = 90;
        if (lon1 > lon2)
        {
            angle = angle + 180;
        }
    }
    else
    {
        angle = atan((lon1 - lon2) * cos(AngToRad(averageLat)) / (lat1 - lat2)) * 180 / M_PI;
        if (lat1 > lat2)
        {
            angle = angle + 180;
        }
        if (angle < 0)
        {
            angle = 360 + angle;
        }
    }
    return angle;
}

/*** angle to radian***/
double CalculateDis::AngToRad(double angle_d)
{
    double Pi = 3.1415926535898;
    double rad;
    rad = angle_d * Pi / 180;
    return rad;
}

double CalculateDis::GetL0InDegree(double dLIn)
{
    double L = dLIn;
    double L_ddd_Style = L;
    double ZoneNumber = (int)((L_ddd_Style - 1.5) / 3.0) + 1;
    double L0 = ZoneNumber * 3.0;
    return L0;
}

//坐标系转换，经纬度坐标转换为大地坐标
Point2D CalculateDis::BLH2XYZ(double B, double L, double H)
{
    Point2D pt2d;
    double B2 = B / 180 * M_PI;
    double L2 = L / 180 * M_PI;
    double N, E, h;
    double L0 = GetL0InDegree(L);
    double a = 6378245.0;
    double F = 298.257223563;
    double iPI = 0.0174532925199433;

    double f = 1 / F;
    double b = a * (1 - f);
    double ee = (a * a - b * b) / (a * a);
    double e2 = (a * a - b * b) / (b * b);
    double n = (a - b) / (a + b), n2 = (n * n), n3 = (n2 * n), n4 = (n2 * n2), n5 = (n4 * n);
    double al = (a + b) * (1 + n2 / 4 + n4 / 64) / 2;
    double bt = -3 * n / 2 + 9 * n3 / 16 - 3 * n5 / 32;
    double gm = 15 * n2 / 16 - 15 * n4 / 32;
    double dt = -35 * n3 / 48 + 105 * n5 / 256;
    double ep = 315 * n4 / 512;

    B = B * iPI;
    L = L * iPI;
    L0 = L0 * iPI;

    double l = L - L0, cl = (cos(B) * l), cl2 = (cl * cl), cl3 = (cl2 * cl), cl4 = (cl2 * cl2), cl5 = (cl4 * cl), cl6 = (cl5 * cl), cl7 = (cl6 * cl), cl8 = (cl4 * cl4);
    double lB = al * (B + bt * sin(2 * B) + gm * sin(4 * B) + dt * sin(6 * B) + ep * sin(8 * B));
    double t = tan(B), t2 = (t * t), t4 = (t2 * t2), t6 = (t4 * t2);
    double Nn = a / sqrt(1 - ee * sin(B) * sin(B));
    double yt = e2 * cos(B) * cos(B);
    N = lB;
    N += t * Nn * cl2 / 2;
    N += t * Nn * cl4 * (5 - t2 + 9 * yt + 4 * yt * yt) / 24;
    N += t * Nn * cl6 * (61 - 58 * t2 + t4 + 270 * yt - 330 * t2 * yt) / 720;
    N += t * Nn * cl8 * (1385 - 3111 * t2 + 543 * t4 - t6) / 40320;

    E = Nn * cl;
    E += Nn * cl3 * (1 - t2 + yt) / 6;
    E += Nn * cl5 * (5 - 18 * t2 + t4 + 14 * yt - 58 * t2 * yt) / 120;
    E += Nn * cl7 * (61 - 479 * t2 + 179 * t4 - t6) / 5040;

    E += 500000;
    N = 0.9999 * N;
    E = 0.9999 * (E - 500000.0) + 250000.0; //Get y

    pt2d.x = E;
    pt2d.y = N;
    h = H;

    return pt2d;
}

 //经纬点移动
Point2D CalculateDis::ConvertDisToLngLat(double dis,double lng,double lat,double angle)
{
    Point2D p;
	memset(&p,0,sizeof(p));
	p.lon=lng+(dis*sin(angle*M_PI/180.0))/(111000*cos(lat*M_PI/180.0));
	//将距离转换成经度的计算公式
    p.lat = lat + (dis * cos(angle * M_PI / 180)) / 111000;//将距离转换成纬度的计算公式
	return p;
}
/*
//（x,y）坐标系下的坐标　angle　两点与真北形成的夹角 lon,lat,heading坐标原点的经纬度和航向角
*/
Point2D CalculateDis::GenerateNewPoint(double x,double y,double angle,double lon,double lat,double heading)
{
   
    if(x>0)
    {
        if(y<0)
        {
            angle=180+angle;
        }
        else
        {
          
        }
    }
    else
    {
        if(y<0)
        {
            angle=180+angle;
        }
        else
        {
           
        }
    }

     double new_heading=heading+angle;

      if(new_heading>360)
    {
        new_heading=new_heading-360;
    }
    else if(new_heading<0)
    {
        new_heading=new_heading+360;
    }

    double dis=sqrt(x*x+y*y);
    //std::cout<<"new_heading:"<<new_heading<<",dis:"<<dis<<std::endl;
     Point2D p=ConvertDisToLngLat(dis,lon,lat,new_heading);
     return p;
}

/*** calculate the distance between two gps points***/
Point2D CalculateDis::change(common_msgs::sensorgps currentgps, common_msgs::sensorgps endgps)
{
    Point2D nowPosition = BLH2XYZ(currentgps.lat, currentgps.lon, 0);
    Point2D tempPosition;
    Point2D temp;
    double distance;
    double angle;
    double x;
    double y;
    tempPosition = BLH2XYZ(endgps.lat, endgps.lon, 0);
    distance = GetDist2(nowPosition, tempPosition);
    angle = GetAngle(currentgps.lon, currentgps.lat, endgps.lon, endgps.lat);
    angle = angle - currentgps.heading;
    x = distance * sin(angle * 3.1415926 / 180.0);
    y = distance * cos(angle * 3.1415926 / 180.0);
    temp.x=x;
    temp.y=y;
   
    return temp;
}

//direction 1 ２分别代表两侧
Point2D CalculateDis::GeneratePoint2D(Point2D& endpoint,double heading,int direction,double changedis)
{
    Point2D endpoint1;
    double new_heading1=0;
    if(direction==1)
    {
        new_heading1=heading-90;
    }
    else if(direction==2)
    {
        new_heading1=heading+90;
    }
    if(new_heading1<0)
    {
        new_heading1=new_heading1+360;
    }
    else if(new_heading1>360)
    {
        new_heading1=new_heading1-360;
    }
    endpoint1=ConvertDisToLngLat(fabs(changedis),endpoint.lon,endpoint.lat,new_heading1);
    endpoint1.azimuth=heading;
    return endpoint1;
}


 /*
 **author:zhuxuekui
 **date:2020.11.1
 **datails: lon lat transfor xyz
 **/
Point2D CalculateDis::LONLAT2XYZ(common_msgs::sensorgps currentgps, Point2D endgps)
{
    Point2D nowPosition = BLH2XYZ(currentgps.lat, currentgps.lon, 0);
    Point2D tempPosition;
    Point2D temp;
    double distance;
    double angle;
    double x;
    double y;
    tempPosition = BLH2XYZ(endgps.lat, endgps.lon, 0);
    distance = GetDist2(nowPosition, tempPosition);
    angle = GetAngle(currentgps.lon, currentgps.lat, endgps.lon, endgps.lat);
    angle = angle - currentgps.heading;
    x = distance * sin(angle * 3.1415926 / 180.0);
    y = distance * cos(angle * 3.1415926 / 180.0);
    temp.x = x;
    temp.y = y;
    temp.azimuth = angle;
    return temp;
}

 /*
 **author:zhuxuekui
 **date:2020.11.1
 **datails: xyz transfor lon lat
 **/
Point2D CalculateDis::XYZ2LONLAT(common_msgs::sensorgps currentgps, Point2D curpoint)
{
    double leftRotateAngle = 0;
    double backangle = 0;
    Point2D midp,despoint;
    double latdis,londis;

    leftRotateAngle = currentgps.heading - 90;

    if(leftRotateAngle < 0)
    {
       leftRotateAngle = leftRotateAngle + 360;
    }

    backangle = currentgps.heading - 180;
    if(backangle < 0)
    {
    backangle = backangle + 360;
    }


    midp = ConvertDisToLngLat(curpoint.x,currentgps.lon,currentgps.lat,leftRotateAngle);
    despoint = ConvertDisToLngLat(curpoint.y,midp.lon,midp.lat,backangle);
    
    despoint.azimuth = -curpoint.azimuth + currentgps.heading;
    
    if(despoint.azimuth>360) despoint.azimuth -= 360;
    if(despoint.azimuth<0)   despoint.azimuth += 360;

    // std::cout <<fixed<< setprecision(10)<<despoint.lon<<" ,"<<despoint.lat<<" ,"<< std::despoint.azimuth<<endl;

    return despoint;
}