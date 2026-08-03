#pragma once
#define _CRT_SECURE_NO_WARNINGS
#include <algorithm>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <time.h>
#include <vector>
#define _USE_MATH_DEFINES
#include <cmath>
#include <math.h>
#include <numeric>
#include <typeinfo>

#define INF 0x3f3f3f3f
#define M_PI 3.14159265358979323846

using namespace std;
using namespace cv;

double *convert_vec(vector<vector<float>> x)
{
    double *newdata = new double[x.size() * x[0].size()];
    int i = 0;
    for (auto xi : x)
    {
        for (auto xij : xi)
        {
            newdata[i] = double(xij);
            i++;
        }
    }
    return newdata;
}

double *convert_vec_2(vector<vector<double>> x)
{
    double *newdata = new double[x.size() * x[0].size()];
    int i = 0;
    for (auto xi : x)
    {
        for (auto xij : xi)
        {
            newdata[i] = double(xij);
            i++;
        }
    }
    return newdata;
}

static intptr_t augmenting_path(intptr_t nc, std::vector<double> &cost, std::vector<double> &u, std::vector<double> &v,
                                std::vector<intptr_t> &path, std::vector<intptr_t> &row4col,
                                std::vector<double> &shortestPathCosts, intptr_t i, std::vector<bool> &SR,
                                std::vector<bool> &SC, double *p_minVal)
{
    double minVal = 0;

    // Crouse's pseudocode uses set complements to keep track of remaining
    // nodes.  Here we use a vector, as it is more efficient in C++.
    intptr_t num_remaining = nc;
    std::vector<intptr_t> remaining(nc);
    for (intptr_t it = 0; it < nc; it++)
    {
        // Filling this up in reverse order ensures that the solution of a
        // constant cost matrix is the identity matrix (c.f. #11602).
        remaining[it] = nc - it - 1;
    }

    std::fill(SR.begin(), SR.end(), false);
    std::fill(SC.begin(), SC.end(), false);
    std::fill(shortestPathCosts.begin(), shortestPathCosts.end(), INFINITY);

    // find shortest augmenting path
    intptr_t sink = -1;
    while (sink == -1)
    {

        intptr_t index = -1;
        double lowest = INFINITY;
        SR[i] = true;

        for (intptr_t it = 0; it < num_remaining; it++)
        {
            intptr_t j = remaining[it];

            double r = minVal + cost[i * nc + j] - u[i] - v[j];
            if (r < shortestPathCosts[j])
            {
                path[j] = i;
                shortestPathCosts[j] = r;
            }

            // When multiple nodes have the minimum cost, we select one which
            // gives us a new sink node. This is particularly important for
            // integer cost matrices with small co-efficients.
            if (shortestPathCosts[j] < lowest || (shortestPathCosts[j] == lowest && row4col[j] == -1))
            {
                lowest = shortestPathCosts[j];
                index = it;
            }
        }

        minVal = lowest;
        intptr_t j = remaining[index];
        if (minVal == INFINITY)
        { // infeasible cost matrix
            return -1;
        }

        if (row4col[j] == -1)
        {
            sink = j;
        }
        else
        {
            i = row4col[j];
        }

        SC[j] = true;
        remaining[index] = remaining[--num_remaining];
        remaining.resize(num_remaining);
    }

    *p_minVal = minVal;
    return sink;
}

template <typename T> std::vector<intptr_t> argsort_iter(const std::vector<T> &v)
{
    std::vector<intptr_t> index(v.size());
    std::iota(index.begin(), index.end(), 0);
    std::sort(index.begin(), index.end(), [&v](intptr_t i, intptr_t j) { return v[i] < v[j]; });
    return index;
}

static int solve2(intptr_t nr, intptr_t nc, double *input_cost, bool maximize, int *a, int *b)
{
    // handle trivial inputs
    if (nr == 0 || nc == 0)
    {
        return 0;
    }

    std::vector<double> cost(input_cost, input_cost + nr * nc);

    // tall rectangular cost matrix must be transposed
    bool transpose = nc < nr;
    if (transpose)
    {
        for (intptr_t i = 0; i < nr; i++)
        {
            for (intptr_t j = 0; j < nc; j++)
            {
                cost[j * nr + i] = input_cost[i * nc + j];
            }
        }

        std::swap(nr, nc);
    }

    // negate cost matrix for maximization
    if (maximize)
    {
        for (intptr_t i = 0; i < nr * nc; i++)
        {
            cost[i] = -cost[i];
        }
    }

    // build a non-negative cost matrix
    double minval = *std::min_element(cost.begin(), cost.end());
    for (intptr_t i = 0; i < nr * nc; i++)
    {
        auto v = cost[i] - minval;
        cost[i] = v;

        // test for NaN and -inf entries
        if (v != v || v == -INFINITY)
        {
            return -2;
        }
    }

    // initialize variables
    std::vector<double> u(nr, 0);
    std::vector<double> v(nc, 0);
    std::vector<double> shortestPathCosts(nc);
    std::vector<intptr_t> path(nc, -1);
    std::vector<intptr_t> col4row(nr, -1);
    std::vector<intptr_t> row4col(nc, -1);
    std::vector<bool> SR(nr);
    std::vector<bool> SC(nc);

    // iteratively build the solution
    for (intptr_t curRow = 0; curRow < nr; curRow++)
    {

        double minVal;
        intptr_t sink = augmenting_path(nc, cost, u, v, path, row4col, shortestPathCosts, curRow, SR, SC, &minVal);
        if (sink < 0)
        {
            return -1;
        }

        // update dual variables
        u[curRow] += minVal;
        for (intptr_t i = 0; i < nr; i++)
        {
            if (SR[i] && i != curRow)
            {
                u[i] += minVal - shortestPathCosts[col4row[i]];
            }
        }

        for (intptr_t j = 0; j < nc; j++)
        {
            if (SC[j])
            {
                v[j] -= minVal - shortestPathCosts[j];
            }
        }

        // augment previous solution
        intptr_t j = sink;
        while (1)
        {
            intptr_t i = path[j];
            row4col[j] = i;
            std::swap(col4row[i], j);
            if (i == curRow)
            {
                break;
            }
        }
    }

    if (transpose)
    {
        intptr_t i = 0;
        for (auto v : argsort_iter(col4row))
        {
            a[i] = col4row[v];
            b[i] = v;
            i++;
        }
    }
    else
    {
        for (intptr_t i = 0; i < nr; i++)
        {
            a[i] = i;
            b[i] = col4row[i];
        }
    }

    return 0;
}
int *hungary(vector<vector<float>> a)
{
    int n = a.size();
    int *x = new int[n];
    int *y = new int[n];
    double *new_a = convert_vec(a);
    solve2(n, n, new_a, 0, x, y);
    return y;
}

int *hungary_2(vector<vector<double>> a)
{
    int n = a.size();
    int *x = new int[n];
    int *y = new int[n];
    double *new_a = convert_vec_2(a);
    solve2(n, n, new_a, 0, x, y);
    return y;
}
