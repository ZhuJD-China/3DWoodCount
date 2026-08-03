#pragma once
#ifndef __CYLINDE_FINAL_H__
#define __CYLINDE_FINAL_H__

#include "find_mask1_by_range.h"
#include "hungarian_algorithm.h"
#include "utile.h"
#include <fstream>
#include <iostream>
#include <iterator>
#include <math.h>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <time.h>
#include <typeinfo>
#include <vector>

#define _CRT_SECURE_NO_WARNINGS
#define _USE_MATH_DEFINES

#define INF 0x3f3f3f3f
#define M_PI 3.14159265358979323846

using namespace std;
using namespace cv;

vector<int> get_wood_vector_wo(WOOD &wood)
{
    vector<Point3f> wood_points_3d = wood.wood_points_3d;
    double x_3d_all = 0, y_3d_all = 0, z_3d_all = 0;
    for (int i = 0; i < wood_points_3d.size(); i++)
    {
        x_3d_all += wood_points_3d[i].x;
        y_3d_all += wood_points_3d[i].y;
        z_3d_all += wood_points_3d[i].z;
    }
    double center_x = x_3d_all / wood_points_3d.size(), center_y = y_3d_all / wood_points_3d.size(), r_3d_all = 0;
    for (int i = 0; i < wood_points_3d.size(); i++)
    {
        r_3d_all += pow(pow(wood_points_3d[i].x - center_x, 2) + pow(wood_points_3d[i].y - center_y, 2), 0.5);
    }
    int x_3d = center_x;
    int y_3d = center_y;
    int z_3d = z_3d_all / wood_points_3d.size();
    int r_3d = r_3d_all / wood_points_3d.size();
    vector<int> wood_vector = {x_3d, y_3d, r_3d, 0, wood.wood_index, z_3d};
    return wood_vector;
}

vector<int> get_wood_vector_wi(WOOD &wood)
{
    vector<Point3f> wood_points_3d = wood.wood_points_3d_calib;
    double x_3d_all = 0, y_3d_all = 0, z_3d_all = 0;
    for (int i = 0; i < wood_points_3d.size(); i++)
    {
        x_3d_all += wood_points_3d[i].x;
        y_3d_all += wood_points_3d[i].y;
        z_3d_all += wood_points_3d[i].z;
    }
    double center_x = x_3d_all / wood_points_3d.size(), center_y = y_3d_all / wood_points_3d.size(), r_3d_all = 0;
    for (int i = 0; i < wood_points_3d.size(); i++)
    {
        r_3d_all += pow(pow(wood_points_3d[i].x - center_x, 2) + pow(wood_points_3d[i].y - center_y, 2), 0.5);
    }
    int x_3d = center_x;
    int y_3d = center_y;
    int z_3d = z_3d_all / wood_points_3d.size();
    int r_3d = r_3d_all / wood_points_3d.size();
    vector<int> wood_vector = {x_3d, y_3d, r_3d, 0, wood.wood_index, z_3d};
    return wood_vector;
}

vector<int> get_wood_vector_2d(WOOD &wood)
{
    vector<Point2f> wood_points_2d = wood.wood_points_uv;
    double x_2d_all = 0, y_2d_all = 0, r_2d_all = 0;
    for (int i = 0; i < wood_points_2d.size(); i++)
    {
        x_2d_all += wood_points_2d[i].x;
        y_2d_all += wood_points_2d[i].y;
    }
    double center_x = x_2d_all / wood_points_2d.size(), center_y = y_2d_all / wood_points_2d.size();
    for (int i = 0; i < wood_points_2d.size(); i++)
    {
        r_2d_all += pow(pow(wood_points_2d[i].x - center_x, 2) + pow(wood_points_2d[i].y - center_y, 2), 0.5);
    }
    int x_2d = center_x;
    int y_2d = center_y;
    int r_2d = r_2d_all / wood_points_2d.size();
    vector<int> wood_vector = {x_2d, y_2d, r_2d};
    return wood_vector;
}

void wood_vector_scale_adjust(vector<vector<int>> &for_array, vector<vector<int>> &back_array, double a, double b,
                              double c)
{
    if (for_array.size() != back_array.size())
        return;
    for (int i = 0; i < for_array.size(); i++)
    {
        for_array[i][0] = for_array[i][0] * a + b;
        for_array[i][1] = for_array[i][1] * a + c;
        for_array[i][2] = for_array[i][2] * a;
        for_array[i][5] = for_array[i][5] * a;
        back_array[i][0] = back_array[i][0] * a + b;
        back_array[i][1] = back_array[i][1] * a + c;
        back_array[i][2] = back_array[i][2] * a;
        back_array[i][5] = back_array[i][5] * a;
    }
}

void auto_calibration(vector<vector<int>> &for_array, vector<vector<int>> &back_array)
{
    float avg_z_forward = 0;
    float avg_z_backward = 0;
    for (int i = 0; i < for_array.size(); i++)
    {
        avg_z_forward += for_array[i][5];
    }
    for (int i = 0; i < back_array.size(); i++)
    {
        avg_z_backward += back_array[i][5];
    }
    avg_z_forward = avg_z_forward / for_array.size();
    avg_z_backward = avg_z_backward / back_array.size();
    float avg_z_backward_calib = avg_z_forward - 400;

    vector<float> vec_all_for = {0, 0, 0};
    vector<float> vec_all_back = {0, 0, 0};
    for (int i = 0; i < back_array.size(); i++)
    {
        back_array[i][5] = avg_z_backward_calib - (back_array[i][5] - avg_z_backward);
        back_array[i][0] = -back_array[i][0];
        vec_all_back[0] += back_array[i][0];
        vec_all_back[1] += back_array[i][1];
        vec_all_back[2] += back_array[i][5];
    }
    for (int i = 0; i < for_array.size(); i++)
    {
        vec_all_for[0] += for_array[i][0];
        vec_all_for[1] += for_array[i][1];
        vec_all_for[2] += for_array[i][5];
    }
    vec_all_for[0] = vec_all_for[0] / for_array.size();
    vec_all_for[1] = vec_all_for[1] / for_array.size();
    vec_all_for[2] = vec_all_for[2] / for_array.size();
    vec_all_back[0] = vec_all_back[0] / back_array.size();
    vec_all_back[1] = vec_all_back[1] / back_array.size();
    vec_all_back[2] = vec_all_back[2] / back_array.size();
    float l = pow(pow(vec_all_for[0] - vec_all_back[0], 2) + pow(vec_all_for[1] - vec_all_back[1], 2) +
                      pow(vec_all_for[2] - vec_all_back[2], 2),
                  0.5);
    for (int i = 0; i < for_array.size(); i++)
    {
        for_array[i][0] -= vec_all_for[0];
        for_array[i][1] -= vec_all_for[1];
        for_array[i][5] -= vec_all_for[2];
    }
    for (int i = 0; i < back_array.size(); i++)
    {
        back_array[i][0] -= vec_all_back[0];
        back_array[i][1] -= vec_all_back[1];
        back_array[i][5] -= vec_all_back[2] + l;
    }
}

vector<vector<int>> a_prepare(vector<vector<int>> a, vector<vector<int>> b, int round, int w, int h);
int max_all2(vector<vector<int>> a, int m, vector<vector<int>> b, int n, bool add);
int min_all2(vector<vector<int>> a, int m, vector<vector<int>> b, int n, bool add);
vector<vector<int>> norm(vector<vector<int>> a, vector<vector<int>> b);

template <class T> void print(T vet)
{
    cout << vet;
}
template <class T> void print(vector<T> vet)
{
    cout << '{';
    for (int i = 0; i < vet.size(); i++)
    {
        print(vet[i]);
        if (i < vet.size() - 1)
        {
            cout << ',';
        }
    }
    cout << '}';
}
template <class T> void print(vector<vector<T>> vet)
{
    cout << '{';
    for (int i = 0; i < vet.size(); i++)
    {
        print(vet[i]);
        if (i < vet.size() - 1)
        {
            cout << ',';
        }
    }
    cout << '}' << endl;
}
float l, ds_k;
int w, h;

template <class T> inline T min_v2(vector<vector<T>> a, int m)
{
    vector<int> tmp;
    for (int i = 0; i < a.size(); i++)
    {
        tmp.push_back(a[i][m]);
    }
    return min_all(tmp);
}
vector<vector<int>> combinations(int size)
{
    vector<vector<int>> tuples;
    for (int i = 0; i < size; i++)
    {
        for (int j = i + 1; j < size; j++)
        {
            vector<int> tuple;
            tuple.push_back(i);
            tuple.push_back(j);
            tuples.push_back(tuple);
        }
    }
    return tuples;
}

float cross_area(float x1, float y1, float x2, float y2, float r1, float r2)
{
    float k = (pow((x1 - x2), 2) + pow((y1 - y2), 2));
    if (k >= pow((r1 + r2), 2))
    {
        return 0;
    }
    else if (k <= pow((r1 - r2), 2))
    {
        return M_PI * pow(min(r1, r2), 2);
    }
    else
    {
        float r_min = min(r1, r2);
        float r_max = max(r1, r2);
        float d = pow(k, 0.5);
        float ang1_t = max(min((r_min * r_min + d * d - r_max * r_max) / (2 * r_min * d), float(1)), float(-1));
        float ang2_t = max(min((r_max * r_max + d * d - r_min * r_min) / (2 * r_max * d), float(1)), float(-1));
        float ang1 = acos(ang1_t);
        float ang2 = acos(ang2_t);
        return ang1 * r_min * r_min + ang2 * r_max * r_max - r_min * d * sin(ang1);
    }
}

template <class T> vector<vector<T>> delete_vector(vector<vector<T>> matrix, int x, int y)
{
    vector<vector<T>> a(matrix);
    a.erase(a.begin() + x);
    for (int i = 0; i < a.size(); i++)
    {
        a[i].erase(a[i].begin() + y);
    }
    return a;
}

vector<int> seek_best(vector<vector<float>> matrix)
{
    int l = matrix.size();
    vector<int> new_g(l);
    if (l > 2)
    {
        float tmp_t = INF;
        int tmp_i = 0;
        vector<int> tmp_g;
        for (int i = 0; i < l; i++)
        {
            float t = matrix[0][i];
            vector<vector<float>> matrix2 = delete_vector(matrix, 0, i);
            vector<int> g = seek_best(matrix2);
            for (int j = 0; j < l - 1; j++)
                t += matrix2[j][g[j]];
            if (t < tmp_t)
            {
                tmp_t = t;
                tmp_i = i;
                tmp_g = g;
            }
        }
        new_g[0] = tmp_i;
        for (int i = 0; i < l - 1; i++)
        {
            if (tmp_g[i] >= tmp_i)
                new_g[i + 1] = tmp_g[i] + 1;
            else
                new_g[i + 1] = tmp_g[i];
        }
    }
    else if (l == 2)
    {
        float t1 = matrix[0][0] + matrix[1][1];
        float t2 = matrix[0][1] + matrix[1][0];
        if (t1 <= t2)
        {
            new_g[0] = 0;
            new_g[1] = 1;
        }
        else
        {
            new_g[0] = 1;
            new_g[1] = 0;
        }
    }
    return new_g;
}

void cost_3d_single(float ldsk, vector<vector<float>> for_array, vector<vector<float>> back_array, float &cost_all,
                    vector<float> &cost_single)
{
    cost_all = 0;
    cost_single.clear();
    int lens = for_array.size();
    vector<vector<int>> tuples = combinations(lens);
    for (int i = 0; i < lens; i++)
    {
        cost_single.emplace_back(0);
    }
    int l = ldsk;
    for (int z = 0; z < l; z++)
    {
        vector<float> xc_array, yc_array, r_array;
        for (int id = 0; id < lens; id++)
        {
            xc_array.emplace_back((back_array[id][0] - for_array[id][0]) * z / l + for_array[id][0]);
            yc_array.emplace_back((back_array[id][1] - for_array[id][1]) * z / l + for_array[id][1]);
            r_array.emplace_back((back_array[id][2] - for_array[id][2]) * z / l + for_array[id][2]);
        }
        for (int i = 0; i < tuples.size(); i++)
        {
            vector<int> tuple = tuples[i];
            float cost = cross_area(xc_array[tuple[0]], yc_array[tuple[0]], xc_array[tuple[1]], yc_array[tuple[1]],
                                    r_array[tuple[0]], r_array[tuple[1]]);
            if (cost != 0)
            {
                cost_all += cost;
                cost_single[tuple[0]] += cost;
                cost_single[tuple[1]] += cost;
            }
        }
    }
}

vector<vector<float>> mulply_vector2(vector<vector<int>> vec, float a)
{
    vector<vector<float>> vec_o;
    vector<float> vec_oi;
    for (int i = 0; i < vec.size(); i++)
    {
        for (int j = 0; j < vec[i].size(); j++)
        {
            vec_oi.emplace_back(vec[i][j] * a);
        }
        vec_o.push_back(vec_oi);
        vec_oi.clear();
    }
    return vec_o;
}

template <typename T> std::vector<int> findItems(std::vector<T> const &v, T target)
{
    std::vector<int> indices;
    auto it = v.begin();
    while ((it = std::find_if(it, v.end(), [&](T const &e) { return e == target; })) != v.end())
    {
        indices.push_back(std::distance(v.begin(), it));
        it++;
    }
    return indices;
}

vector<vector<int>> re_pairing(vector<vector<int>> a, vector<int> tuple_double)
{
    vector<vector<int>> a_pair = a;
    a_pair[tuple_double[0]] = a[tuple_double[1]];
    a_pair[tuple_double[1]] = a[tuple_double[0]];
    return a_pair;
}

template <class T> vector<T> push_vector(vector<T> a, vector<T> b)
{
    for (auto i : b)
    {
        a.push_back(i);
    }
    return a;
}

vector<vector<int>> Precision(vector<vector<int>> for_array, vector<vector<int>> a_0)
{
    vector<vector<int>> for_array_Precision = for_array;
    for (int i = 0; i < for_array.size(); i++)
    {
        for (int j = 0; j < a_0.size(); j++)
        {
            if (pow((pow((a_0[j][0] - for_array[i][0]), 2) + pow((a_0[j][1] - for_array[i][1]), 2)), 0.5) <
                for_array[i][2])
            {
                for_array_Precision[i] = a_0[j];
            }
        }
    }
    return for_array_Precision;
}

void rotate_array(vector<vector<int>> &for_array, vector<vector<int>> &back_array, int sita_a, int sita_b, int &w,
                  int &h)
{
    vector<vector<int>> for_array_0(for_array);
    vector<vector<int>> back_array_0(back_array);
    for (int i = 0; i < for_array_0.size(); i++)
    {
        for_array[i][1] = (float(for_array_0[i][1]) - h / 2) * cos(sita_a * M_PI / 180) +
                          (float(for_array_0[i][0]) - w / 2) * sin(sita_a * M_PI / 180) + h / 2;
        for_array[i][0] = (float(for_array_0[i][0]) - w / 2) * cos(sita_a * M_PI / 180) -
                          (float(for_array_0[i][1]) - h / 2) * sin(sita_a * M_PI / 180) + w / 2;
        back_array[i][1] = (float(back_array_0[i][1]) - h / 2) * cos(sita_b * M_PI / 180) +
                           (float(back_array_0[i][0]) - w / 2) * sin(sita_b * M_PI / 180) + h / 2;
        back_array[i][0] = (float(back_array_0[i][0]) - w / 2) * cos(sita_b * M_PI / 180) -
                           (float(back_array_0[i][1]) - h / 2) * sin(sita_b * M_PI / 180) + w / 2;
    }
}

void rows_detection(vector<vector<int>> for_array, vector<vector<int>> back_array, int w, int h, vector<int> &a_count0,
                    vector<int> &b_count0, int &differ)
{
    float sum_a = 0;
    float sum_b = 0;
    double a_row_max = -DBL_MAX, a_row_min = DBL_MAX, b_row_max = -DBL_MAX, b_row_min = DBL_MAX;
    double a_row, b_row;

    for (int i = 0; i < for_array.size(); i++)
    {
        sum_a += for_array[i][2];
        sum_b += back_array[i][2];
        a_row = for_array[i][1] + for_array[i][2];
        b_row = back_array[i][1] + back_array[i][2];
        if (a_row > a_row_max)
            a_row_max = a_row;
        if (b_row > b_row_max)
            b_row_max = b_row;
        a_row = for_array[i][1] - for_array[i][2];
        b_row = back_array[i][1] - back_array[i][2];
        if (a_row < a_row_min)
            a_row_min = a_row;
        if (b_row < b_row_min)
            b_row_min = b_row;
    }
    float d = (sum_a + sum_b) / for_array.size();
    int rows_num = max(ceil((a_row_max - a_row_min) / d), ceil((b_row_max - b_row_min) / d)) + 1;
    for_array = a_prepare(for_array, back_array, -1, w, h);

    vector<int> a_count(rows_num);
    vector<int> b_count(rows_num);
    differ = 0;
    for (int j = 0; j < rows_num; j++)
    {
        for (int i = 0; i < for_array.size(); i++)
        {
            if (for_array[i][1] > j * (a_row_max - a_row_min) / rows_num + a_row_min &&
                for_array[i][1] <= (j + 1) * (a_row_max - a_row_min) / rows_num + a_row_min)
            {
                a_count[j] += 1;
            }
            if (back_array[i][1] > j * (b_row_max - b_row_min) / rows_num + b_row_min &&
                back_array[i][1] <= (j + 1) * (b_row_max - b_row_min) / rows_num + b_row_min)
            {
                b_count[j] += 1;
            }
        }
        differ += abs(a_count[j] - b_count[j]);
    }
    a_count0 = a_count;
    b_count0 = b_count;
}

void column_detection(vector<vector<int>> for_array, vector<vector<int>> back_array, int w, int h,
                      vector<int> &a_count0, vector<int> &b_count0, int &differ)
{
    float sum_a = 0;
    float sum_b = 0;
    double a_column_max = -DBL_MAX, a_column_min = DBL_MAX, b_column_max = -DBL_MAX, b_column_min = DBL_MAX;
    double a_column, b_column;

    for (int i = 0; i < for_array.size(); i++)
    {
        sum_a += for_array[i][2];
        sum_b += back_array[i][2];
        a_column = for_array[i][0] + for_array[i][2];
        b_column = back_array[i][0] + back_array[i][2];
        if (a_column > a_column_max)
            a_column_max = a_column;
        if (b_column > b_column_max)
            b_column_max = b_column;
        a_column = for_array[i][0] - for_array[i][2];
        b_column = back_array[i][0] - back_array[i][2];
        if (a_column < a_column_min)
            a_column_min = a_column;
        if (b_column < b_column_min)
            b_column_min = b_column;
    }
    float d = (sum_a + sum_b) / for_array.size();
    int column_num = max(floor((a_column_max - a_column_min) / d), floor((b_column_max - b_column_min) / d));
    for_array = a_prepare(for_array, back_array, 0, w, h);

    vector<int> a_count(column_num);
    vector<int> b_count(column_num);
    differ = 0;

    for (int j = 0; j < column_num; j++)
    {
        for (int i = 0; i < for_array.size(); i++)
        {
            if (for_array[i][0] > j * (a_column_max - a_column_min) / column_num + a_column_min &&
                for_array[i][0] <= (j + 1) * (a_column_max - a_column_min) / column_num + a_column_min)
            {
                a_count[j] += 1;
            }
            if (back_array[i][0] > j * (b_column_max - b_column_min) / column_num + b_column_min &&
                back_array[i][0] <= (j + 1) * (b_column_max - b_column_min) / column_num + b_column_min)
            {
                b_count[j] += 1;
            }
        }
        differ += abs(a_count[j] - b_count[j]);
    }
    a_count0 = a_count;
    b_count0 = b_count;
}
template <class T> T getsum(vector<vector<T>> as, int n)
{
    T sum_all = 0;
    for (auto a : as)
    {
        sum_all += a[n];
    }
    return sum_all;
}
template <class T> T getsum(vector<T> as)
{
    T sum_all = 0;
    for (auto a : as)
    {
        sum_all += a;
    }
    return sum_all;
}

void ranks_auto_rotate(vector<vector<int>> &for_array, vector<vector<int>> back_array, int round, int w, int h)
{
    vector<vector<int>> for_array_0(for_array);
    vector<vector<int>> back_array_0(back_array);
    vector<vector<int>> for_array_1(for_array);
    vector<vector<int>> back_array_1(back_array);

    int sita_best_a = 0;
    float cross_max = 0;

    float cross_all = 0;
    float cross = 0;
    rotate_array(for_array_0, back_array_0, -90, 0, w, h);
    for (int sita_a = -90; sita_a < 90; sita_a += 5)
    {
        cross_all = 0;
        for (int i = 0; i < for_array.size(); i++)
        {
            for (int j = 0; j < back_array.size(); j++)
            {
                cross = cross_area(for_array_0[i][0], for_array_0[i][1], back_array_0[j][0], back_array_0[j][1],
                                   for_array_0[i][2], back_array_0[j][2]);
                cross_all += cross;
            }
        }

        if (cross_all > cross_max)
        {
            cross_max = cross_all;
            sita_best_a = sita_a;
        }
        rotate_array(for_array_0, back_array_0, 5, 0, w, h);
    }
    rotate_array(for_array_1, back_array_1, sita_best_a - 90, -90, w, h);

    int sita_best = 0;
    int rows_min = INT_MAX;
    int column_min = INT_MAX;
    int rows_differ;
    int column_differ;
    vector<int> a_rows_count, b_rows_count, a_column_count, b_column_count;

    for (int sita = -90; sita < 90; sita += 5)
    {
        rows_detection(for_array_1, back_array_1, w, h, a_rows_count, b_rows_count, rows_differ);
        column_detection(for_array_1, back_array_1, w, h, a_column_count, b_column_count, column_differ);
        if (rows_differ < rows_min)
        {
            sita_best = sita;
            rows_min = rows_differ;
            column_min = column_differ;
            for_array = for_array_1;
            back_array = back_array_1;
        }
        else if (rows_differ == rows_min)
        {
            if (column_differ < column_min)
            {
                sita_best = sita;
                rows_min = rows_differ;
                column_min = column_differ;
                for_array = for_array_1;
                back_array = back_array_1;
            }
        }
        rotate_array(for_array_1, back_array_1, 5, 5, w, h);
    }
    back_array = norm(for_array, back_array);
    int a_row_max = max_all2(for_array, 1, for_array, 2, true);
    int a_row_min = min_all2(for_array, 1, for_array, 2, false);
    int b_row_max = max_all2(back_array, 1, back_array, 2, true);
    int b_row_min = min_all2(back_array, 1, back_array, 2, false);
    float d = getsum(for_array, 2) / for_array.size() + getsum(back_array, 2) / back_array.size();
    int rows_num = max(ceil((a_row_max - a_row_min) / d), ceil((b_row_max - b_row_min) / d)) + 1;
    for_array = a_prepare(for_array, back_array, -1, w, h);
    vector<vector<int>> a_list(for_array.size());
    vector<vector<int>> A, B;
    vector<int> ID;

    for (int j = 0; j < rows_num; j++)
    {
        A.clear();
        B.clear();
        ID.clear();
        for (int i = 0; i < for_array.size(); i++)
        {
            if (for_array[i][1] > j * (a_row_max - a_row_min) / rows_num + a_row_min &&
                for_array[i][1] <= (j + 1) * (a_row_max - a_row_min) / rows_num + a_row_min)
            {
                A.emplace_back(for_array[i]);
                B.emplace_back(back_array[i]);
                ID.emplace_back(i);
            }
        }
        A = a_prepare(A, B, 0, w, h);
        for (int k = 0; k < ID.size(); k++)
        {
            a_list[ID[k]] = A[k];
        }
    }
    rotate_array(a_list, back_array, -sita_best, -sita_best, w, h);
    rotate_array(a_list, back_array, -1 * sita_best_a, 0, w, h);
    for_array = a_list;
}

vector<int> get_sort_id(vector<vector<int>> a, int round)
{
    int n = a.size();
    vector<float> length_list(n);
    vector<int> sort_id(n);
    if (round == 0)
    {
        for (int i = 0; i < n; i++)
        {
            length_list[i] = a[i][0] * 1.001 + a[i][1] * 0.0009;
        }
    }
    else if (round == 1)
    {
        for (int i = 0; i < n; i++)
        {
            length_list[i] = a[i][0] * 0.001 + a[i][1] * 1.0009;
        }
    }
    else if (round == 2)
    {
        for (int i = 0; i < n; i++)
        {
            length_list[i] = a[i][0] * 1.0011 + a[i][1] * 0.998;
        }
    }
    else if (round == 3)
    {
        for (int i = 0; i < n; i++)
        {
            length_list[i] = a[i][0] * 1.0011 - a[i][1] * 0.999;
        }
    }
    vector<float> length_sort = length_list;
    sort(length_sort.begin(), length_sort.end());
    for (int i = 0; i < n; i++)
    {
        sort_id[i] = find(length_sort.begin(), length_sort.end(), length_list[i]) - length_sort.begin();
    }
    return sort_id;
}

void xy_sort(vector<vector<int>> &a, vector<vector<int>> b, int round)
{
    vector<int> sort_id_a = get_sort_id(a, round);
    vector<int> sort_id_b = get_sort_id(b, round);
    vector<vector<int>> a_sort = a;
    if (a.size() == 0)
    {
    }
    else if (a[0].size() == 4)
    {
        for (int i = 0; i < sort_id_b.size(); i++)
        {
            a_sort[i] = a[find(sort_id_a.begin(), sort_id_a.end(), sort_id_b[i]) - sort_id_a.begin()];
        }
        a = a_sort;
    }
    else
    {
        for (int i = 0; i < sort_id_b.size(); i++)
        {
            int tmp = find(sort_id_a.begin(), sort_id_a.end(), sort_id_b[i]) - sort_id_a.begin();
            a_sort[i][0] = a[tmp][0];
            a_sort[i][1] = a[tmp][1];
            a_sort[i][2] = a[tmp][2];
            a_sort[i][3] = a[tmp][3];
        }
        a = a_sort;
    }
}

void ranks_length_Hungarian(vector<vector<int>> &a, vector<vector<int>> b, int round, int w, int h)
{
    vector<vector<int>> a_rank(a);
    vector<vector<float>> length_matrix(a.size(), vector<float>(b.size()));
    // vector<vector<double>>x = find_hungary_idx(a,b);
    for (int i = 0; i < a.size(); i++)
    {
        for (int j = 0; j < b.size(); j++)
        {
            length_matrix[i][j] = pow((pow((a[i][0] - b[j][0]), 2) + pow((a[i][1] - b[j][1]), 2)), 0.5);
        }
    }
    int *result = hungary(length_matrix);
    for (int i = 0; i < a.size(); i++)
        a_rank[result[i]] = a[i];
    a = a_rank;
}

void ranks_rotate_by_length_Hungarian(vector<vector<int>> &a, vector<vector<int>> b, int round, int w, int h)
{
    vector<vector<int>> a_0(a);
    vector<vector<int>> b_0(b);
    vector<vector<float>> length_matrix(a.size(), vector<float>(b.size()));
    int sita_best_a = 0;

    float length_cost;
    float length_cost_best = INF;
    rotate_array(a_0, b_0, -90, 0, w, h);
    for (int sita_a = -90; sita_a < 90; sita_a += 5)
    {
        length_cost = 0;

        for (int i = 0; i < a.size(); i++)
        {
            for (int j = 0; j < b.size(); j++)
            {
                length_matrix[i][j] = pow((pow((a_0[i][0] - b_0[j][0]), 2) + pow((a_0[i][1] - b_0[j][1]), 2)), 0.5);
            }
        }
        int *col_ind = hungary(length_matrix);

        for (int i = 0; i < a.size(); i++)
            length_cost += length_matrix[i][col_ind[i]];
        // cout << length_cost<<endl;
        if (length_cost < length_cost_best)
        {
            length_cost_best = length_cost;
            sita_best_a = sita_a;
        }
        rotate_array(a_0, b_0, 5, 0, w, h);
    }
    rotate_array(a, b, sita_best_a, 0, w, h);
    b = norm(a, b);
    vector<vector<int>> a_rank = a;
    for (int i = 0; i < a.size(); i++)
    {
        for (int j = 0; j < b.size(); j++)
        {
            length_matrix[i][j] = pow((pow((a[i][0] - b[j][0]), 2) + pow((a[i][1] - b[j][1]), 2)), 0.5);
        }
    }
    int *col_ind2 = hungary(length_matrix);
    for (int i = 0; i < a.size(); i++)
        a_rank[col_ind2[i]] = a[i];
    rotate_array(a_rank, b, -1 * sita_best_a, 0, w, h);
    a = a_rank;
}

vector<vector<int>> a_prepare(vector<vector<int>> a, vector<vector<int>> b, int round, int w, int h)
{
    // cout << "prepare round: " << round << endl;
    if (round <= 0)
        xy_sort(a, b, -round);
    else if (round == 1)
        ranks_auto_rotate(a, b, round, w, h);
    else if (round == 2)
        ranks_length_Hungarian(a, b, round, w, h);
    else
        ranks_rotate_by_length_Hungarian(a, b, round, w, h);
    return a;
}

void find_all_best_from_single_just_s(vector<vector<int>> for_array, vector<vector<int>> back_array, int rounds,
                                      int pre, vector<vector<int>> &for_best, float &cost_best,
                                      vector<int> &final_round)
{
    int batches = 10000;
    cost_best = INF;
    srand(0);
    for_best = for_array;
    int lens = for_array.size();
    vector<vector<int>> repair_tuples = combinations(lens);
    // clock_t time_start = clock();
    float cost_all;
    vector<float> cost_single;
    vector<float> cost_sort_tuples;
    vector<float> cost_round_tuples;
    vector<vector<int>> for_round;
    // print(mulply_vector2(for_array, ds_k));
    // exit(0);
    for (int i = 0; i < rounds; i++)
    {
        // cout << i << endl;
        if (pre)
        {
            vector<vector<int>> a_b(for_array.begin(), for_array.begin() + lens);
            vector<vector<int>> b_s(back_array.begin(), back_array.begin() + lens);
            vector<vector<int>> a_s(for_array.begin() + lens, for_array.end());
            vector<vector<int>> b_b(back_array.begin() + lens, back_array.end());
            cout << a_b.size() << " " << b_s.size() << " " << a_s.size() << " " << b_b.size() << endl;
            if (a_b.size() != 0 && a_s.size() != 0)
            {
                vector<vector<int>> for_array1 = a_prepare(a_b, b_s, i + 1, w, h);
                vector<vector<int>> for_array2 = a_prepare(a_s, b_b, i + 1, w, h);
                for_array1 = Precision(for_array1, a_b);
                for_array2 = Precision(for_array2, a_s);
                for_array = push_vector(for_array1, for_array2);
            }
            else if (a_b.size() != 0)
            {
                for_array = a_prepare(a_b, b_s, i + 1, w, h);
                for_array = Precision(for_array, a_b);
            }
            else if (a_s.size() != 0)
            {
                for_array = a_prepare(a_s, b_b, i + 1, w, h);
                for_array = Precision(for_array, a_s);
            }
        }
        int num_pass = 0;
        float cost_round = INF;
        for (int j = 0; j < batches; j++)
        {
            cost_3d_single(l * ds_k, mulply_vector2(for_array, ds_k), mulply_vector2(back_array, ds_k), cost_all,
                           cost_single);
            if (cost_all < cost_round)
            {
                vector<float> cost_tuples(repair_tuples.size());
                for (int m = 0; m < repair_tuples.size(); m++)
                {
                    cost_tuples[m] += cost_single[repair_tuples[m][0]] + cost_single[repair_tuples[m][1]] +
                                      float(rand() % 100) / 1000;
                }
                num_pass = 0;
                cost_round_tuples = cost_tuples;
                for_round = for_array;
                cost_round = cost_all;

                if (cost_round < cost_best)
                {
                    final_round.clear();
                    final_round.emplace_back(i + 1);
                    for_best = for_round;
                    cost_best = cost_round;
                }
                else if (cost_round == cost_best)
                {
                    final_round.emplace_back(i + 1);
                }
                cost_sort_tuples = cost_round_tuples;
                sort(cost_sort_tuples.rbegin(), cost_sort_tuples.rend());
            }
            else
                num_pass += 1;
            if (num_pass >= repair_tuples.size())
                break;
            if (num_pass >= 1)
            {
                if (num_pass >= repair_tuples.size() / 2 &&
                    ((cost_sort_tuples[num_pass - 1] - cost_sort_tuples[num_pass] > 0.1) ||
                     cost_sort_tuples[num_pass] < 0.1))
                    break;
            }
            vector<int> repair_tuple = repair_tuples[findItems(cost_round_tuples, cost_sort_tuples[num_pass])[0]];
            for_array = re_pairing(for_round, repair_tuple);
        }
    }
}

/*
template<class T>
bool isVector(T vet)
{
    string str = typeid(vet).name();
    if ((int)str.find("vector") == -1)
        return false;
    else
        return true;
}
*/

// make sure equidistant size of a and b .
int min_all2(vector<vector<int>> a, int m, vector<vector<int>> b, int n, bool add)
{
    vector<int> tmp;
    if (add)
    {
        for (int i = 0; i < a.size(); i++)
        {
            tmp.push_back(a[i][m] + b[i][n]);
        }
    }
    else
    {
        for (int i = 0; i < a.size(); i++)
        {
            tmp.push_back(a[i][m] - b[i][n]);
        }
    }
    return min_all(tmp);
}

int max_all2(vector<vector<int>> a, int m, vector<vector<int>> b, int n, bool add)
{
    vector<int> tmp;
    if (add)
    {
        for (int i = 0; i < a.size(); i++)
        {
            tmp.push_back(a[i][m] + b[i][n]);
        }
    }
    else
    {
        for (int i = 0; i < a.size(); i++)
        {
            tmp.push_back(a[i][m] - b[i][n]);
        }
    }
    return max_all(tmp);
}

vector<vector<int>> norm(vector<vector<int>> a, vector<vector<int>> b)
{
    if (a.size() <= 1)
        return b;
    vector<vector<int>> b_new = b;
    int a_left = min_all2(a, 0, a, 2, false);
    int a_right = max_all2(a, 0, a, 2, true);
    int a_top = min_all2(a, 1, a, 2, false);
    int a_bottom = max_all2(a, 1, a, 2, true);
    int a_size = a_right + a_bottom - a_left - a_top;

    int b_left = min_all2(b, 0, b, 2, false);
    int b_right = max_all2(b, 0, b, 2, true);
    int b_top = min_all2(b, 1, b, 2, false);
    int b_bottom = max_all2(b, 1, b, 2, true);
    int b_size = b_right + b_bottom - b_left - b_top;

    for (int i = 0; i < b_new.size(); i++)
    {
        b_new[i][0] = (b[i][0] - (b_left + b_right) / 2) * a_size / b_size + (a_left + a_right) / 2;
        b_new[i][1] = (b[i][1] - (b_top + b_bottom) / 2) * a_size / b_size + (a_top + a_bottom) / 2;
        b_new[i][2] = b_new[i][2] * a_size / b_size;
    }
    return b_new;
}

vector<vector<vector<int>>> find_mask1_by_similarity_3_change(vector<vector<int>> &masks_list_1,
                                                              vector<vector<int>> &masks_list_2)
{
    vector<double> vec_all = {0, 0, 0}, vec1 = {0, 0, 0};
    for (int i = 0; i < masks_list_1.size(); i++)
    {
        vec_all[0] += (masks_list_1[i][0] - masks_list_2[i][0]);
        vec_all[1] += (masks_list_1[i][1] - masks_list_2[i][1]);
        vec_all[2] += (masks_list_1[i][5] - masks_list_2[i][5]);
    }
    vec_all[0] = vec_all[0] / masks_list_1.size();
    vec_all[1] = vec_all[1] / masks_list_1.size();
    vec_all[2] = vec_all[2] / masks_list_1.size();
    double len_vec_all = pow(pow(vec_all[0], 2) + pow(vec_all[1], 2) + pow(vec_all[2], 2), 0.5);
    double len_weight = 0.5, angle_weight = 1.5;
    vector<vector<double>> angle_similarity_3_matrix, angle_similarity_3_matrix_change;
    vector<double> angle_similarity_3_line;
    double len1, len_similarity;
    for (int i = 0; i < masks_list_1.size(); i++)
    {
        angle_similarity_3_line = {};
        for (int j = 0; j < masks_list_2.size(); j++)
        {
            vec1[0] = masks_list_1[i][0] - masks_list_2[j][0];
            vec1[1] = masks_list_1[i][1] - masks_list_2[j][1];
            vec1[2] = masks_list_1[i][5] - masks_list_2[j][5];
            len1 = pow(pow(vec1[0], 2) + pow(vec1[1], 2) + pow(vec1[2], 2), 0.5);
            len_similarity = 1 - abs(len1 - len_vec_all) / len_vec_all;
            angle_similarity_3_line.push_back(3 -
                                              (vec_all[0] * vec1[0] + vec_all[1] * vec1[1] + vec_all[2] * vec1[2]) /
                                                  len1 / len_vec_all * angle_weight -
                                              len_similarity * len_weight);
        }
        angle_similarity_3_matrix.push_back(angle_similarity_3_line);
    }
    int *col_ind = hungary_2(angle_similarity_3_matrix);
    vector<int> row = {};
    vector<vector<int>> masks_list_1_angle_similarity_3_empty(masks_list_1.size(), row);
    vector<vector<vector<int>>> all_masks_list_1_angle_similarity_3 = {};
    vector<vector<int>> masks_list_1_angle_similarity_3 = masks_list_1_angle_similarity_3_empty;
    for (int i = 0; i < masks_list_1.size(); i++)
    {
        masks_list_1_angle_similarity_3[col_ind[i]] = masks_list_1[i];
    }
    all_masks_list_1_angle_similarity_3.push_back(masks_list_1_angle_similarity_3);

    // n\D6ֱ\E4\CC\E5
    int *col_ind_new;
    for (int i = 0; i < masks_list_1.size(); i++)
    {
        masks_list_1_angle_similarity_3 = masks_list_1_angle_similarity_3_empty;
        angle_similarity_3_matrix_change = angle_similarity_3_matrix;
        angle_similarity_3_matrix_change[i][col_ind[i]] = 3;
        col_ind_new = hungary_2(angle_similarity_3_matrix_change);
        for (int j = 0; j < masks_list_1.size(); j++)
        {
            masks_list_1_angle_similarity_3[col_ind_new[j]] = masks_list_1[j];
        }
        all_masks_list_1_angle_similarity_3.push_back(masks_list_1_angle_similarity_3);
    }
    return all_masks_list_1_angle_similarity_3;
}

vector<vector<WOOD>> main_cylinde_final_wo(vector<vector<WOOD>> &data_input, int h, int w)
{
    vector<vector<WOOD>> data_output = data_input;
    vector<WOOD> data_1 = data_input[0], data_2 = data_input[1];

    if (data_1.size() != data_2.size())
    {
        // cout << "\B8ó\A1\BE\B0\D5\FD\B7\B4\C3\E6ľ\B2\C4\CA\FD\C1\BF\B2\BBһ\D6£\A1ƥ\C5\E4\B3\CC\D0\F2\B2\BBִ\D0\D0" << endl;
        return data_output;
    }
    if (data_1.size() <= 1)
    {
        return data_output;
    }

    // \C9\FA\B3\C9\D5\FD\B7\B4\C3\E6\CA\FD\BE\DD
    vector<vector<int>> for_array, back_array, for_array_2d;
    for (int i = 0; i < data_1.size(); i++)
    {
        WOOD wood_1 = data_1[i], wood_2 = data_2[i];
        for_array.push_back(get_wood_vector_wo(wood_1));
        back_array.push_back(get_wood_vector_wo(wood_2));
        for_array_2d.push_back(get_wood_vector_2d(wood_1));
    }

    auto_calibration(for_array, back_array);

    // \BC\C6\CB\E3\D5\FD\B7\B4\C3\E6\C8\FDά\D7\F8\B1\EA\B7\C5\CB\F5\B1\C8\C0\FD
    if (for_array.size() == for_array_2d.size())
    {
        vector<int> left_2d = {INF, 0}, left_3d = {INF, 0}, right_2d = {-INF, 0}, right_3d = {-INF, 0};
        for (int i = 0; i < for_array.size(); i++)
        {
            vector<int> point2d = for_array_2d[i];
            vector<int> point3d = for_array[i];
            if (point2d[0] - point2d[2] <= left_2d[0])
                left_2d = {point2d[0] - point2d[2], point2d[1]};
            if (point3d[0] - point3d[2] <= left_3d[0])
                left_3d = {point3d[0] - point3d[2], point3d[1]};
            if (point2d[0] + point2d[2] >= right_2d[0])
                right_2d = {point2d[0] + point2d[2], point2d[1]};
            if (point3d[0] + point3d[2] >= right_3d[0])
                right_3d = {point3d[0] + point3d[2], point3d[1]};
        }
        double a = pow(pow(right_2d[0] - left_2d[0], 2) + pow(right_2d[1] - left_2d[1], 2), 0.5) /
                   pow(pow(right_3d[0] - left_3d[0], 2) + pow(right_3d[1] - left_3d[1], 2), 0.5);
        double b = left_2d[0] - a * left_3d[0];
        double c = left_2d[1] - a * left_3d[1];

        // cout << a << " " << b << " " << c << endl;
        wood_vector_scale_adjust(for_array, back_array, a, b, c);
    }

    vector<vector<int>> back_array_norm = norm(for_array, back_array);
    vector<vector<int>> for_best = for_array;
    // \B6\CB\C3\E6ƥ\C5\E4
    l = getsum(for_array, 2) / for_array.size() * 7;
    ds_k = min(0.1, (2.5 / min_v2(for_array, 2)));
    float cost_best;
    vector<int> final_round;

    bool range_pass = false;

    if (for_array.size() <= 8)
    {
        // ----------------------------------\CC\E5\BB\FD\BD\BB\BB\BB-----------------------------------//
        // cout << "\CC\E5\BB\FD\BD\BB\BB\BB\BF\AAʼ" << endl;
        // clock_t start_swap = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ
        find_all_best_from_single_just_s(for_array, back_array, 3, 1, for_best, cost_best, final_round);

        // cout << "\CC\E5\BB\FD\BD\BB\BB\BB\BD\E1\CA\F8" << endl;
        /*---------------------------------\BC\AB\B2\EE\CB\D1\CB\F7------------------------------------*/
        // cout << "\BC\AB\B2\EE\CB\D1\CB\F7\BF\AAʼ" << endl;
        // clock_t start_range = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ

        vector<vector<int>> for_array_range, for_best_range;
        float cost_range, cost_best_range = INF;
        vector<float> cost_single;

        vector<vector<vector<int>>> masks_list_1_range_by_length =
            find_masks_list_1_range(for_array, back_array, 300, back_array_norm);

        if (int(masks_list_1_range_by_length.size()) == 0)
            range_pass = true;
        else
        {

            // clock_t start_cost = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ

            for (int i = 0; i < masks_list_1_range_by_length.size(); i++)
            {
                for_array_range = masks_list_1_range_by_length[i];
                cost_3d_single(l * ds_k, mulply_vector2(for_array_range, ds_k), mulply_vector2(back_array, ds_k),
                               cost_range, cost_single);
                if (cost_range < cost_best_range)
                {
                    for_best_range = for_array_range;
                    cost_best_range = cost_range;
                }
            }

            // clock_t end_cost = clock(); //\B3\CC\D0\F2\BD\E1\CA\F8\D3\C3ʱ
            // cout << "\BC\AB\B2\EE\CB\D1\CB\F7\BD\E1\CA\F8" << endl;

            // double endtime_swap = (double)(start_range - start_swap) / CLOCKS_PER_SEC;
            // double endtime_range = (double)(start_cost - start_range) / CLOCKS_PER_SEC;
            // double endtime_cost = (double)(end_cost - start_cost) / CLOCKS_PER_SEC;
            // cout << "\CC\E5\BB\FD\BD\BB\BB\BBtime\A3\BA" << endtime_swap * 1000 << "ms,
            // \BC\AB\B2\EE\CB\D1\CB\F7time\A3\BA" << endtime_range * 1000 << "ms, \CC\E5\BB\FD\BC\C6\CB\E3 time:" <<
            // endtime_cost * 1000 << "ms" << endl; //msΪ\B5\A5λ

            /*-------------------------------\C1\AA\BAϱȽ\CF---------------------------------------*/
            if (for_best.size() <= 10)
            {
                if (cost_best > 20 || cost_best_range < 100)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else if (for_best.size() <= 15)
            {
                if (cost_best < 50 && cost_best_range < 50)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (cost_best > 20 && cost_best_range < 700)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (cost_best > 10 && cost_best_range < 300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else if (for_best.size() <= 20)
            {
                if (cost_best > 30 && cost_best_range < 2500)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (25 > cost_best && cost_best > 20 && cost_best_range < 1300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else
            {
                if (cost_best > 30 && cost_best_range < 2500)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (25 > cost_best && cost_best > 20 && cost_best_range < 1300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
        }
    }
    if (range_pass || for_array.size() > 8)
    {
        // cout << "angle_similarity match begin" << endl;
        // clock_t start_similarity = clock();
        vector<vector<int>> for_array_angle_similarity_3_best, for_array_angle_similarity_3;
        vector<vector<vector<int>>> all_masks_list_1_angle_similarity_3 =
            find_mask1_by_similarity_3_change(for_array, back_array);
        float cost_similarity_3_min = INF, cost_similarity_3;
        vector<float> cost_single;
        // clock_t end_find = clock();
        for (int i = 0; i < all_masks_list_1_angle_similarity_3.size(); i++)
        {
            for_array_angle_similarity_3 = all_masks_list_1_angle_similarity_3[i];
            cost_3d_single(l * ds_k, mulply_vector2(for_array_angle_similarity_3, ds_k),
                           mulply_vector2(back_array, ds_k), cost_similarity_3, cost_single);
            if (cost_similarity_3 < cost_similarity_3_min)
            {
                cost_similarity_3_min = cost_similarity_3;
                for_array_angle_similarity_3_best = for_array_angle_similarity_3;
            }
        }
        // print(for_array_angle_similarity_3_best);
        // cout << cost_similarity_3_min<<endl;
        find_all_best_from_single_just_s(for_array_angle_similarity_3_best, back_array, 1, 0, for_best, cost_best,
                                         final_round);
        // clock_t end_similarity = clock();
        // double endtime_similarity = (double)(end_find - start_similarity) / CLOCKS_PER_SEC;
        // double endtime_cost = (double)(end_similarity - end_find) / CLOCKS_PER_SEC;

        // cout << "find by angle_similarity\A3\BA" << endtime_similarity * 1000 << "ms, Volume exchange:" <<
        // endtime_cost * 1000 << "ms" << endl; //msΪ\B5\A5λ
    }

    // \D7\EE\D6ս\E1\B9\FB\B4\A6\C0\ED
    for (int i = 0; i < data_1.size(); i++)
    {
        for (int j = 0; j < for_best.size(); j++)
        {
            if (data_1[i].wood_index == for_best[j][4])
            {
                data_output[0][j] = data_1[i];
                break;
            }
        }
        for (int j = 0; j < back_array.size(); j++)
        {
            if (data_2[i].wood_index == back_array[j][4])
            {
                data_output[1][j] = data_2[i];
                break;
            }
        }
    }
    return data_output;
}

vector<vector<WOOD>> main_cylinde_final_wi(vector<vector<WOOD>> &data_input, int h, int w)
{
    vector<vector<WOOD>> data_output = data_input;
    vector<WOOD> data_1 = data_input[0], data_2 = data_input[1];

    if (data_1.size() != data_2.size())
    {
        // cout << "\B8ó\A1\BE\B0\D5\FD\B7\B4\C3\E6ľ\B2\C4\CA\FD\C1\BF\B2\BBһ\D6£\A1ƥ\C5\E4\B3\CC\D0\F2\B2\BBִ\D0\D0" << endl;
        return data_output;
    }
    if (data_1.size() <= 1)
    {
        return data_output;
    }

    // \C9\FA\B3\C9\D5\FD\B7\B4\C3\E6\CA\FD\BE\DD
    vector<vector<int>> for_array, back_array, for_array_2d;
    for (int i = 0; i < data_1.size(); i++)
    {
        WOOD wood_1 = data_1[i], wood_2 = data_2[i];
        for_array.push_back(get_wood_vector_wi(wood_1));
        back_array.push_back(get_wood_vector_wi(wood_2));
        for_array_2d.push_back(get_wood_vector_2d(wood_1));
    }

    // \BC\C6\CB\E3\D5\FD\B7\B4\C3\E6\C8\FDά\D7\F8\B1\EA\B7\C5\CB\F5\B1\C8\C0\FD
    if (for_array.size() == for_array_2d.size())
    {
        vector<int> left_2d = {INF, 0}, left_3d = {INF, 0}, right_2d = {-INF, 0}, right_3d = {-INF, 0};
        for (int i = 0; i < for_array.size(); i++)
        {
            vector<int> point2d = for_array_2d[i];
            vector<int> point3d = for_array[i];
            if (point2d[0] - point2d[2] <= left_2d[0])
                left_2d = {point2d[0] - point2d[2], point2d[1]};
            if (point3d[0] - point3d[2] <= left_3d[0])
                left_3d = {point3d[0] - point3d[2], point3d[1]};
            if (point2d[0] + point2d[2] >= right_2d[0])
                right_2d = {point2d[0] + point2d[2], point2d[1]};
            if (point3d[0] + point3d[2] >= right_3d[0])
                right_3d = {point3d[0] + point3d[2], point3d[1]};
        }
        double a = pow(pow(right_2d[0] - left_2d[0], 2) + pow(right_2d[1] - left_2d[1], 2), 0.5) /
                   pow(pow(right_3d[0] - left_3d[0], 2) + pow(right_3d[1] - left_3d[1], 2), 0.5);
        double b = left_2d[0] - a * left_3d[0];
        double c = left_2d[1] - a * left_3d[1];

        // cout << a << " " << b << " " << c << endl;
        wood_vector_scale_adjust(for_array, back_array, a, b, c);
    }

    vector<vector<int>> back_array_norm = norm(for_array, back_array);
    vector<vector<int>> for_best = for_array;
    // \B6\CB\C3\E6ƥ\C5\E4
    l = getsum(for_array, 2) / for_array.size() * 7;
    ds_k = min(0.1, (2.5 / min_v2(for_array, 2)));
    float cost_best;
    vector<int> final_round;

    bool range_pass = false;

    if (for_array.size() <= 8)
    {
        // ----------------------------------\CC\E5\BB\FD\BD\BB\BB\BB-----------------------------------//
        // cout << "\CC\E5\BB\FD\BD\BB\BB\BB\BF\AAʼ" << endl;
        // clock_t start_swap = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ
        find_all_best_from_single_just_s(for_array, back_array, 3, 1, for_best, cost_best, final_round);

        // cout << "\CC\E5\BB\FD\BD\BB\BB\BB\BD\E1\CA\F8" << endl;
        /*---------------------------------\BC\AB\B2\EE\CB\D1\CB\F7------------------------------------*/
        // cout << "\BC\AB\B2\EE\CB\D1\CB\F7\BF\AAʼ" << endl;
        // clock_t start_range = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ

        vector<vector<int>> for_array_range, for_best_range;
        float cost_range, cost_best_range = INF;
        vector<float> cost_single;

        vector<vector<vector<int>>> masks_list_1_range_by_length =
            find_masks_list_1_range(for_array, back_array, 300, back_array_norm);

        if (int(masks_list_1_range_by_length.size()) == 0)
            range_pass = true;
        else
        {

            // clock_t start_cost = clock(); //\B3\CC\D0\F2\BF\AAʼ\BC\C6ʱ

            for (int i = 0; i < masks_list_1_range_by_length.size(); i++)
            {
                for_array_range = masks_list_1_range_by_length[i];
                cost_3d_single(l * ds_k, mulply_vector2(for_array_range, ds_k), mulply_vector2(back_array, ds_k),
                               cost_range, cost_single);
                if (cost_range < cost_best_range)
                {
                    for_best_range = for_array_range;
                    cost_best_range = cost_range;
                }
            }

            // clock_t end_cost = clock(); //\B3\CC\D0\F2\BD\E1\CA\F8\D3\C3ʱ
            // cout << "\BC\AB\B2\EE\CB\D1\CB\F7\BD\E1\CA\F8" << endl;

            // double endtime_swap = (double)(start_range - start_swap) / CLOCKS_PER_SEC;
            // double endtime_range = (double)(start_cost - start_range) / CLOCKS_PER_SEC;
            // double endtime_cost = (double)(end_cost - start_cost) / CLOCKS_PER_SEC;
            // cout << "\CC\E5\BB\FD\BD\BB\BB\BBtime\A3\BA" << endtime_swap * 1000 << "ms,
            // \BC\AB\B2\EE\CB\D1\CB\F7time\A3\BA" << endtime_range * 1000 << "ms, \CC\E5\BB\FD\BC\C6\CB\E3 time:" <<
            // endtime_cost * 1000 << "ms" << endl; //msΪ\B5\A5λ

            /*-------------------------------\C1\AA\BAϱȽ\CF---------------------------------------*/
            if (for_best.size() <= 10)
            {
                if (cost_best > 20 || cost_best_range < 100)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else if (for_best.size() <= 15)
            {
                if (cost_best < 50 && cost_best_range < 50)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (cost_best > 20 && cost_best_range < 700)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (cost_best > 10 && cost_best_range < 300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else if (for_best.size() <= 20)
            {
                if (cost_best > 30 && cost_best_range < 2500)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (25 > cost_best && cost_best > 20 && cost_best_range < 1300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
            else
            {
                if (cost_best > 30 && cost_best_range < 2500)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
                if (25 > cost_best && cost_best > 20 && cost_best_range < 1300)
                {
                    for_best = for_best_range;
                    cost_best = cost_best_range;
                }
            }
        }
    }
    if (range_pass || for_array.size() > 8)
    {
        // cout << "angle_similarity match begin" << endl;
        // clock_t start_similarity = clock();
        vector<vector<int>> for_array_angle_similarity_3_best, for_array_angle_similarity_3;
        vector<vector<vector<int>>> all_masks_list_1_angle_similarity_3 =
            find_mask1_by_similarity_3_change(for_array, back_array);
        float cost_similarity_3_min = INF, cost_similarity_3;
        vector<float> cost_single;
        // clock_t end_find = clock();
        for (int i = 0; i < all_masks_list_1_angle_similarity_3.size(); i++)
        {
            for_array_angle_similarity_3 = all_masks_list_1_angle_similarity_3[i];
            cost_3d_single(l * ds_k, mulply_vector2(for_array_angle_similarity_3, ds_k),
                           mulply_vector2(back_array, ds_k), cost_similarity_3, cost_single);
            if (cost_similarity_3 < cost_similarity_3_min)
            {
                cost_similarity_3_min = cost_similarity_3;
                for_array_angle_similarity_3_best = for_array_angle_similarity_3;
            }
        }
        // print(for_array_angle_similarity_3_best);
        // cout << cost_similarity_3_min<<endl;
        find_all_best_from_single_just_s(for_array_angle_similarity_3_best, back_array, 1, 0, for_best, cost_best,
                                         final_round);
        // clock_t end_similarity = clock();
        // double endtime_similarity = (double)(end_find - start_similarity) / CLOCKS_PER_SEC;
        // double endtime_cost = (double)(end_similarity - end_find) / CLOCKS_PER_SEC;

        // cout << "find by angle_similarity\A3\BA" << endtime_similarity * 1000 << "ms, Volume exchange:" <<
        // endtime_cost * 1000 << "ms" << endl; //msΪ\B5\A5λ
    }

    // \D7\EE\D6ս\E1\B9\FB\B4\A6\C0\ED
    for (int i = 0; i < data_1.size(); i++)
    {
        for (int j = 0; j < for_best.size(); j++)
        {
            if (data_1[i].wood_index == for_best[j][4])
            {
                data_output[0][j] = data_1[i];
                break;
            }
        }
        for (int j = 0; j < back_array.size(); j++)
        {
            if (data_2[i].wood_index == back_array[j][4])
            {
                data_output[1][j] = data_2[i];
                break;
            }
        }
    }
    return data_output;
}

#endif
