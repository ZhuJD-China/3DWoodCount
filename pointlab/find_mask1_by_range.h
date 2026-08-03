#pragma once

#include "wpp_def.h"
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iterator>
#include <math.h>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <time.h>
#include <vector>
using namespace Eigen;
using namespace std;
using namespace cv;

bool time_out_bool = false;

void quickSort(vector<vector<double>> &length_matrix, int begin, int end, int idx)
{
    if (begin >= end)
        return;
    int left = begin;
    int right = end;
    vector<double> temp = length_matrix[left];

    while (left < right)
    {
        // 从后往前找比他小的放前面，从前往后找比它大的放后面
        // 以第一个数为基准，必须先从后往前走，再从前往后走
        while (left < right && length_matrix[right][idx] >= temp[idx])
        {
            right--;
        } // 跳出此循环，代表right找到了比temp小的数字，所以此时arr[left]=arr[right]
        if (left < right)
        {
            length_matrix[left] = length_matrix[right];
        }
        while (left < right && length_matrix[left][idx] <= temp[idx])
        {
            left++;
        } // 同理
        if (left < right)
        {
            length_matrix[right] = length_matrix[left];
        }
        if (left == right)
        {
            length_matrix[left] = temp;
        }
    }
    quickSort(length_matrix, begin, left - 1, idx);
    quickSort(length_matrix, left + 1, end, idx);
}

void quitSort_by_len(vector<vector<vector<double>>> &length_matrix, int begin, int end)
{
    if (begin >= end)
        return;
    int left = begin;
    int right = end;
    vector<vector<double>> temp = length_matrix[left];

    while (left < right)
    {
        // 从后往前找比他小的放前面，从前往后找比它大的放后面
        // 以第一个数为基准，必须先从后往前走，再从前往后走
        while (left < right && length_matrix[right].size() >= temp.size())
        {
            right--;
        } // 跳出此循环，代表right找到了比temp小的数字，所以此时arr[left]=arr[right]
        if (left < right)
        {
            length_matrix[left] = length_matrix[right];
        }
        while (left < right && length_matrix[left].size() <= temp.size())
        {
            left++;
        } // 同理
        if (left < right)
        {
            length_matrix[right] = length_matrix[left];
        }
        if (left == right)
        {
            length_matrix[left] = temp;
        }
    }
    quitSort_by_len(length_matrix, begin, left - 1);
    quitSort_by_len(length_matrix, left + 1, end);
}

void quickSort_single(vector<double> &length_list, int begin, int end)
{
    if (begin >= end)
        return;
    int left = begin;
    int right = end;
    double temp = length_list[left];

    while (left < right)
    {
        // 从后往前找比他小的放前面，从前往后找比它大的放后面
        // 以第一个数为基准，必须先从后往前走，再从前往后走
        while (left < right && length_list[right] >= temp)
        {
            right--;
        } // 跳出此循环，代表right找到了比temp小的数字，所以此时arr[left]=arr[right]
        if (left < right)
        {
            length_list[left] = length_list[right];
        }
        while (left < right && length_list[left] <= temp)
        {
            left++;
        } // 同理
        if (left < right)
        {
            length_list[right] = length_list[left];
        }
        if (left == right)
        {
            length_list[left] = temp;
        }
    }
    quickSort_single(length_list, begin, left - 1);
    quickSort_single(length_list, left + 1, end);
}

vector<vector<vector<double>>> grow(vector<vector<vector<double>>> &list_bef, vector<vector<double>> &list2continue)
{
    double time_out;
    clock_t start_grow = clock();

    vector<vector<vector<double>>> list_aft = {};
    vector<double> len_lists_0, len_lists_1;
    for (int i = 0; i < list_bef.size(); i++)
    {
        for (int j = 0; j < list2continue.size(); j++)
        {
            if (find(list_bef[i][0].begin(), list_bef[i][0].end(), list2continue[j][1]) == list_bef[i][0].end() &&
                find(list_bef[i][1].begin(), list_bef[i][1].end(), list2continue[j][2]) == list_bef[i][1].end())
            {
                len_lists_0 = list_bef[i][0];
                len_lists_1 = list_bef[i][1];
                len_lists_0.push_back(list2continue[j][1]);
                len_lists_1.push_back(list2continue[j][2]);
                list_aft.push_back({len_lists_0, len_lists_1});
            }
        }
        clock_t end_grow = clock();
        time_out = (double)(end_grow - start_grow) / CLOCKS_PER_SEC;
        if (time_out >= 0.5)
        {
            time_out_bool = true;
            break;
        }
    }
    return list_aft;
}

vector<vector<vector<double>>> find_all_length_final(vector<vector<int>> &masks_list_1,
                                                     vector<vector<int>> &masks_list_2, int range_num_final)
{
    vector<vector<double>> length_matrix;
    vector<double> length_list;
    vector<int> mask_1, mask_2;
    int num = masks_list_1.size();
    for (int i = 0; i < num; i++)
    {
        for (int j = 0; j < num; j++)
        {
            mask_1 = masks_list_1[i];
            mask_2 = masks_list_2[j];
            length_list = {pow(pow(double(mask_1[0] - mask_2[0]), 2) + pow(double(mask_1[1] - mask_2[1]), 2) +
                                   pow(double(mask_1[5] - mask_2[5]), 2),
                               0.5),
                           double(i), double(j)};
            length_matrix.push_back(length_list);
        }
    }
    quickSort(length_matrix, 0, length_matrix.size() - 1, 0);

    vector<vector<double>> a_all = length_matrix;
    double range_max = 50;
    double range_interval = 1;
    int range_max_id = 0;
    bool range_max_end = false;

    vector<vector<vector<double>>> all_length_final;
    vector<vector<vector<double>>> length_final_now;
    vector<vector<vector<double>>> list_bef;
    double max;
    double max_last;
    vector<double> imin;
    vector<double> a_new;
    vector<vector<double>> a_test;
    vector<vector<double>> a_test_new;
    // 初始化对象创建
    vector<vector<double>> row = {};
    vector<vector<vector<double>>> a_test_rows_empty(num, row);
    vector<vector<vector<double>>> a_test_rows = a_test_rows_empty;
    Matrix<double, Dynamic, Dynamic> a_test_rows_matrix;
    MatrixXd::Zero(num, num);
    a_test_rows_matrix.setZero(num, num);

    double time_out_range;
    clock_t start_range = clock();

    while (all_length_final.size() < range_num_final && !range_max_end)
    {
        if (range_max_id == 0)
        {
            length_final_now = {};
            for (int idx_min = 0; idx_min < a_all.size(); idx_min++)
            {
                imin = a_all[idx_min];
                max = imin[0] + range_max;
                a_test = {};
                for (int i = idx_min + 1; i < a_all.size(); i++)
                {
                    if (a_all[i][0] <= max && a_all[i][1] != imin[1] && a_all[i][2] != imin[2])
                        a_test.push_back(a_all[i]);
                    else if (a_all[i][0] > max)
                        break;
                }
                a_test_rows_matrix.setZero(num, num);
                a_test_rows = a_test_rows_empty;
                // 起始点
                a_test_rows[imin[1]].push_back(imin);
                a_test_rows_matrix(int(imin[1]), int(imin[2])) = 1 + (rand() % (100000)) / 99999.0;
                // 其余点
                for (int i = 0; i < a_test.size(); i++)
                {
                    a_test_rows[a_test[i][1]].push_back(a_test[i]);
                    a_test_rows_matrix(int(a_test[i][1]), int(a_test[i][2])) = 1 + (rand() % (100000)) / 99999.0;
                }
                JacobiSVD<Eigen::MatrixXd> svd(a_test_rows_matrix);
                if (svd.rank() != num)
                    continue;
                quitSort_by_len(a_test_rows, 0, a_test_rows.size() - 1);
                list_bef = {};
                for (int i = 0; i < a_test_rows[0].size(); i++)
                {
                    list_bef.push_back({{a_test_rows[0][i][1]}, {a_test_rows[0][i][2]}});
                }
                for (int i = 1; i < num; i++)
                {
                    list_bef = grow(list_bef, a_test_rows[i]);
                    clock_t end_range = clock();
                    time_out_range = (double)(end_range - start_range) / CLOCKS_PER_SEC;
                    if (time_out_range >= 0.5)
                    {
                        time_out_bool = true;
                    }
                    if (list_bef.size() == 0 || time_out_bool)
                        break;
                }
                if (time_out_bool)
                    break;
                length_final_now.insert(length_final_now.end(), list_bef.begin(), list_bef.end());
            }
        }
        else
        {
            length_final_now = {};
            for (int idx_min = 0; idx_min < a_all.size(); idx_min++)
            {
                imin = a_all[idx_min];
                max = imin[0] + range_max;
                max_last = imin[0] + range_max - range_interval;
                a_test = {};
                a_test_new = {};
                for (int i = idx_min + 1; i < a_all.size(); i++)
                {
                    if (a_all[i][0] <= max_last && a_all[i][1] != imin[1] && a_all[i][2] != imin[2])
                        a_test.push_back(a_all[i]);
                    else if (a_all[i][0] <= max && a_all[i][1] != imin[1] && a_all[i][2] != imin[2])
                        a_test_new.push_back(a_all[i]);
                    else if (a_all[i][0] > max)
                        break;
                }
                for (int idx_a_new = 0; idx_a_new < a_test_new.size(); idx_a_new++)
                {
                    a_new = a_test_new[idx_a_new];
                    if (a_new[1] == imin[1] || a_new[2] == imin[2])
                        continue;
                    a_test_rows_matrix.setZero(num, num);
                    a_test_rows = a_test_rows_empty;
                    // 起始固定点
                    a_test_rows[imin[1]].push_back(imin);
                    a_test_rows_matrix(int(imin[1]), int(imin[2])) = 1 + (rand() % (100000)) / 99999.0;
                    // 新增固定点
                    a_test_rows[a_new[1]].push_back(a_new);
                    a_test_rows_matrix(int(a_new[1]), int(a_new[2])) = 1 + (rand() % (100000)) / 99999.0;
                    // 其余点
                    for (int i = 0; i < a_test.size(); i++)
                    {
                        if (a_test[i][1] != a_new[1] && a_test[i][2] != a_new[2])
                        {
                            a_test_rows[a_test[i][1]].push_back(a_test[i]);
                            a_test_rows_matrix(int(a_test[i][1]), int(a_test[i][2])) =
                                1 + (rand() % (100000)) / 99999.0;
                        }
                    }
                    for (int idx_a = idx_a_new + 1; idx_a < a_test_new.size(); idx_a++)
                    {
                        if (a_test_new[idx_a][1] != a_new[1] && a_test_new[idx_a][2] != a_new[2])
                        {
                            a_test_rows[a_test_new[idx_a][1]].push_back(a_test_new[idx_a]);
                            a_test_rows_matrix(int(a_test_new[idx_a][1]), int(a_test_new[idx_a][2])) =
                                1 + (rand() % (100000)) / 99999.0;
                        }
                    }
                    JacobiSVD<Eigen::MatrixXd> svd(a_test_rows_matrix);
                    if (svd.rank() != num)
                        continue;
                    quitSort_by_len(a_test_rows, 0, a_test_rows.size() - 1);
                    list_bef = {};
                    for (int i = 0; i < a_test_rows[0].size(); i++)
                    {
                        list_bef.push_back({{a_test_rows[0][i][1]}, {a_test_rows[0][i][2]}});
                    }
                    for (int i = 1; i < num; i++)
                    {
                        list_bef = grow(list_bef, a_test_rows[i]);
                        clock_t end_range = clock();
                        time_out_range = (double)(end_range - start_range) / CLOCKS_PER_SEC;
                        if (time_out_range >= 0.5)
                        {
                            time_out_bool = true;
                        }
                        if (list_bef.size() == 0 || time_out_bool)
                            break;
                    }
                    if (time_out_bool)
                        break;
                    length_final_now.insert(length_final_now.end(), list_bef.begin(), list_bef.end());
                }
                if (time_out_bool)
                    break;
            }
        }
        // cout << "极差 " << range_max << " 一共找到 " << int(length_final_now.size()) << " 组" << endl;
        if (time_out_bool)
            break;
        all_length_final.insert(all_length_final.end(), length_final_now.begin(), length_final_now.end());
        if (range_max > length_matrix[int(length_matrix.size()) - 1][0] - length_matrix[0][0])
            range_max_end = true;
        else
        {
            range_max += range_interval;
            range_max_id += 1;
        }
    }
    if (time_out_bool)
    {
        cout << "Range matching timeout, skipping" << endl;
        all_length_final = {};
        gcode = WPP_ERR_UNKNOWN_EXCEPTION; // WOOD_ERR_MATCH_CAL_ERR;
        gerror = "match failed: timeout.";
        zlog_error(this_zc, "Range matching timeout, skipping");
        throw std::runtime_error(__func__);
    }
    else
        cout << "Range matching found " << int(all_length_final.size()) << " sets in total" << endl;

    return all_length_final;
}

vector<vector<vector<int>>> find_masks_list_1_from_length(vector<vector<int>> &masks_list_1,
                                                          vector<vector<int>> &masks_list_2,
                                                          vector<vector<vector<double>>> &all_length_final)
{
    vector<vector<vector<int>>> all_masks_list_1_range;
    vector<int> row = {};
    int num = masks_list_1.size();
    vector<vector<int>> masks_list_1_range_empty(num, row);
    vector<vector<int>> masks_list_1_range = masks_list_1_range_empty;
    vector<double> length_idx_1;
    vector<double> length_idx_2;
    for (int i = 0; i < all_length_final.size(); i++)
    {
        masks_list_1_range = masks_list_1_range_empty;
        length_idx_1 = all_length_final[i][0];
        length_idx_2 = all_length_final[i][1];
        for (int j = 0; j < length_idx_1.size(); j++)
        {
            masks_list_1_range[int(length_idx_2[j])] = masks_list_1[int(length_idx_1[j])];
        }
        all_masks_list_1_range.push_back(masks_list_1_range);
    }
    return all_masks_list_1_range;
}

double length_all_compute(vector<vector<int>> &a_3d_range, vector<vector<int>> &b_3d)
{
    double length_all = 0;
    for (int i = 0; i < b_3d.size(); i++)
    {
        length_all += pow((pow((a_3d_range[i][0] - b_3d[i][0]), 2) + pow((a_3d_range[i][1] - b_3d[i][1]), 2)), 0.5);
    }
    return length_all;
}

vector<vector<vector<int>>> find_masks_list_1_range(vector<vector<int>> &masks_list_1,
                                                    vector<vector<int>> &masks_list_2, int range_num_final,
                                                    vector<vector<int>> &masks_list_2_norm)
{
    time_out_bool = false;
    vector<vector<vector<int>>> masks_list_1_range_by_length;
    vector<vector<vector<double>>> all_length_final =
        find_all_length_final(masks_list_1, masks_list_2, range_num_final);
    if (time_out_bool)
    {
        masks_list_1_range_by_length = {};
    }
    else
    {
        vector<vector<vector<int>>> all_masks_list_1_range =
            find_masks_list_1_from_length(masks_list_1, masks_list_2, all_length_final);
        vector<double> length_all_list;
        for (int i = 0; i < all_masks_list_1_range.size(); i++)
            length_all_list.push_back(length_all_compute(all_masks_list_1_range[i], masks_list_2_norm));
        vector<double> length_all_list_sorted = length_all_list;
        quickSort_single(length_all_list_sorted, 0, length_all_list_sorted.size() - 1);
        int range_idx = 0;
        int count = length_all_list_sorted.size();
        if (count > 60)
        {
            count = 60;
        }
        for (int i = 0; i < count; i++)
        {
            range_idx = int(find(length_all_list.begin(), length_all_list.end(), length_all_list_sorted[i]) -
                            length_all_list.begin());
            masks_list_1_range_by_length.push_back(all_masks_list_1_range[range_idx]);
        }
    }

    return masks_list_1_range_by_length;
}
