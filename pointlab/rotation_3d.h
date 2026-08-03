#pragma once
#ifndef __ROTATION_3D_H__
#define __ROTATION_3D_H__

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>

#define M_PI 3.14159265358979323846

using namespace cv;
using namespace std;

float calc_rot_angle(Point3f normal)
{
    float lea_normal = sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    float dian = normal.z;
    float theta = acos(dian / (lea_normal * 1.0)) / M_PI * 180.0f;
    return theta;
}

Point3f CrossProduct(Point3f a, Point3f b)
{
    Point3f c;

    c.x = a.y * b.z - a.z * b.y;
    c.y = a.z * b.x - a.x * b.z;
    c.z = a.x * b.y - a.y * b.x;

    float lea = sqrt(c.x * c.x + c.y * c.y + c.z * c.z);
    c.x = 1.0f / lea * c.x;
    c.y = 1.0f / lea * c.y;
    c.z = 1.0f / lea * c.z;

    return c;
}

// 点绕任意向量旋转，右手系
// 输入参数old_x，old_y，old_z为旋转前空间点的坐标
// vx，vy，vz为旋转轴向量
// theta为旋转角度角度制，范围在-180到180
// 返回值为旋转后坐标点
Point3f RotateByVector(Point3f point_3d, Point3f cross, float theta)
{
    float old_x = point_3d.x;
    float old_y = point_3d.y;
    float old_z = point_3d.z;
    float vx = cross.x;
    float vy = cross.y;
    float vz = cross.z;
    float r = theta * M_PI / 180.0f;
    float c = cos(r);
    float s = sin(r);
    float new_x =
        (vx * vx * (1 - c) + c) * old_x + (vx * vy * (1 - c) - vz * s) * old_y + (vx * vz * (1 - c) + vy * s) * old_z;
    float new_y =
        (vy * vx * (1 - c) + vz * s) * old_x + (vy * vy * (1 - c) + c) * old_y + (vy * vz * (1 - c) - vx * s) * old_z;
    float new_z =
        (vx * vz * (1 - c) - vy * s) * old_x + (vy * vz * (1 - c) + vx * s) * old_y + (vz * vz * (1 - c) + c) * old_z;
    return Point3f(new_x, new_y, new_z);
}

vector<Point3f> rotation_3d(vector<Point3f> points_3d, Point3f cross, float theta)
{
    vector<Point3f> points_3d_rotated;
    for (int i = 0; i < points_3d.size(); i++)
    {
        Point3f point_3d_rotated = RotateByVector(points_3d[i], cross, theta);
        points_3d_rotated.push_back(point_3d_rotated);
    }
    return points_3d_rotated;
};

void find_bbox_2d(vector<Point2f> points_uv, float &left, float &top, float &right, float &bottom)
{
    // 通过引用改变num的值
    for (int i = 0; i < points_uv.size(); i++)
    {
        if (points_uv[i].x < left)
        {
            left = points_uv[i].x;
        }
        if (points_uv[i].x > right)
        {
            right = points_uv[i].x;
        }
        if (points_uv[i].y < top)
        {
            top = points_uv[i].y;
        }
        if (points_uv[i].y > bottom)
        {
            bottom = points_uv[i].y;
        }
    }
}

void find_bbox_3d(vector<Point3f> points_3d, float &left, float &top, float &right, float &bottom)
{
    // 通过引用改变num的值
    for (int i = 0; i < points_3d.size(); i++)
    {
        if (points_3d[i].x < left)
        {
            left = points_3d[i].x;
        }
        if (points_3d[i].x > right)
        {
            right = points_3d[i].x;
        }
        if (points_3d[i].y < top)
        {
            top = points_3d[i].y;
        }
        if (points_3d[i].y > bottom)
        {
            bottom = points_3d[i].y;
        }
    }
}

void find_bbox_3d_2(vector<Point3f> points_3d, float &left, float &top, float &right, float &bottom, float &near,
                    float &far)
{
    // 通过引用改变num的值
    for (int i = 0; i < points_3d.size(); i++)
    {
        if (points_3d[i].x < left)
        {
            left = points_3d[i].x;
        }
        if (points_3d[i].x > right)
        {
            right = points_3d[i].x;
        }
        if (points_3d[i].y < top)
        {
            top = points_3d[i].y;
        }
        if (points_3d[i].y > bottom)
        {
            bottom = points_3d[i].y;
        }
        if (points_3d[i].z < near)
        {
            near = points_3d[i].z;
        }
        if (points_3d[i].z > far)
        {
            far = points_3d[i].z;
        }
    }
}

vector<Point> points_3d_rotated_resize(vector<Point3f> points_3d_rotated, float left, float top, float factor)
{
    vector<Point> dst;
    // 通过引用改变num的值
    for (int i = 0; i < points_3d_rotated.size(); i++)
    {
        Point dst_point;
        dst_point.x = (points_3d_rotated[i].x - left) * factor;
        dst_point.y = (points_3d_rotated[i].y - top) * factor;
        dst.push_back(dst_point);
    }
    return dst;
}


Point2f find_uv(Point3f pt_3d, Point2f point_uv_ref, Point3f point_3d_ref)
{
    Point2f dst;

    float offsetY = point_uv_ref.y + point_3d_ref.x * 1000;
    float offsetX = point_uv_ref.x - point_3d_ref.y * 1000;

    dst.x = offsetX + pt_3d.y * 1000;
    dst.y = offsetY - pt_3d.x * 1000;
    return dst;
}

#if 0
Point2f find_uv(Point3f pt_3d, float points_uv_left, float points_uv_right, float points_uv_top, float points_uv_bottom,
                float points_3d_left, float points_3d_right, float points_3d_top, float points_3d_bottom)
{
    Point2f dst;
    float factor_x = (pt_3d.x - points_3d_left) / (points_3d_right - points_3d_left);
    float factor_y = (pt_3d.y - points_3d_top) / (points_3d_bottom - points_3d_top);
    dst.x = points_uv_left + factor_x * (points_uv_right - points_uv_left);
    dst.y = points_uv_top + factor_y * (points_uv_bottom - points_uv_top);
    return dst;
}
#endif

#endif
