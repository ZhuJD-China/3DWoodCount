#include <NvInferPlugin.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include "jsoncpp/json/json.h"
#include "common.hpp"
#include "rapidxml.hpp"
#include "rapidxml_utils.hpp"

#include "cuda_utils.h"
#include "logging.h"
#include "utils.h"
#include "calibrator.h"
#include "preprocess.h"
#include "cover.h"
#include "short_long_explore.h"

#include "wpp_def.h"
#include "wpp_ai.h"

using namespace std;

#define WOOD_INPUT_BLOB_NAME    "data"
#define WOOD_OUTPUT_BLOB_NAME   "prob"
#define UNET_INPUT_BLOB_NAME    "input"
#define UNET_OUTPUT_BLOB_NAME   "output"

float *g_wood_buffers[2];
void *g_do_ius_buffers[2];
void *g_getdepth_buffers[5];

static Logger gLogger;
int gcode;
string gerror;

// stuff we know about the network and the input/output blobs
static const int INPUT_H = Yolo::INPUT_H;
static const int INPUT_W = Yolo::INPUT_W;
static const int CLASS_NUM = Yolo::CLASS_NUM;
static const int OUTPUT_SIZE = Yolo::MAX_OUTPUT_BBOX_COUNT * sizeof(Yolo::Detection) / sizeof(float) + 1;  // we assume the yololayer outputs no more than MAX_OUTPUT_BBOX_COUNT boxes that conf >= 0.1

IRuntime *runtime[WPP_E_MAX];
ICudaEngine *engine[WPP_E_MAX];
IExecutionContext *context[WPP_E_MAX];

std::string g_img_names;

int gDebug = 1;
int gBranch = 0;
int gLabelMe = 0;
int gJsonImg = 0;
float gWoodconf = 0.8;
unsigned char unet_r = 60;
unsigned char unet_g = 84;
unsigned char unet_b = 236;
unsigned char unet_thickness = 2;
int gImgWidth = 4024;
int gImgHeight = 3036;
int gGenDepth = 1;
float gMinD = 0.5;
float gMaxD = 1.5;

static const std::string base64_chars =
"ABCDEFGHIJKLMNOPQRSTUVWXYZ"
"abcdefghijklmnopqrstuvwxyz"
"0123456789+/";

static inline bool is_base64(const char c)
{
    return (isalnum(c) || (c == '+') || (c == '/'));
}

std::string base64_encode(unsigned char *bytes_to_encode, unsigned int in_len)
{
    std::string ret;
    int i = 0;
    int j = 0;
    unsigned char char_array_3[3];
    unsigned char char_array_4[4];

    while (in_len--) {
        char_array_3[i++] = *(bytes_to_encode++);
        if (i == 3) {
            char_array_4[0] = (char_array_3[0] & 0xfc) >> 2;
            char_array_4[1] =
                ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
            char_array_4[2] =
                ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);
            char_array_4[3] = char_array_3[2] & 0x3f;
            for (i = 0; (i < 4); i++) {
                ret += base64_chars[char_array_4[i]];
            }
            i = 0;
        }
    }
    if (i) {
        for (j = i; j < 3; j++) {
            char_array_3[j] = '\0';
        }

        char_array_4[0] = (char_array_3[0] & 0xfc) >> 2;
        char_array_4[1] =
            ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
        char_array_4[2] =
            ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);
        char_array_4[3] = char_array_3[2] & 0x3f;

        for (j = 0; (j < i + 1); j++) {
            ret += base64_chars[char_array_4[j]];
        }

        while ((i++ < 3)) {
            ret += '=';
        }
    }
    return ret;
}

float getdepthpa(std::string calibfile)
{
    try {
        rapidxml::file<> fdoc(calibfile.c_str());
        rapidxml::xml_document<> doc;
        doc.parse<0>(fdoc.data());
        rapidxml::xml_node<> *myroot = doc.first_node("opencv_storage");
        rapidxml::xml_node<> *myp2 = myroot->first_node("P2");
        rapidxml::xml_node<> *mydata = myp2->first_node("data");
        std::vector<string> res = split(mydata->value(), " ");
        istringstream os(res[4]);
        double bf;
        os >> bf;
        float t = gImgWidth / (float)DEPTH_NEXT_INPUT_W;
        float depthPara = -bf / t;

        return depthPara;
    } catch (cv::Exception &error) {
        gcode = WPP_ERR_CPF_PARAM_ERROR;
        gerror = "cpf param error.";
        throw std::runtime_error("6005/cpf param error.");
    }
}

cv::Mat map1L, map1R, map2L, map2R;

int initFromCalFile(int group, struct calc_diameter *p)
{
    //-- load calib params
    std::string path = "./config/" + std::to_string(group) + ".xml";
    // zlog_debug(this_zc, "init config file is == %s", path.c_str());
    try {
        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened()) {
            gcode = WPP_ERR_NO_CALIB_FILE;
            gerror = "open calib file O failed.";
            zlog_error(this_zc, "open calib file failed: %s", path.c_str());
            return gcode;
        }
        cv::Mat cam1K, cam1D, cam2K, cam2D;
        cv::Mat R1, R2, P1, P2;
        fs["camK"] >> cam1K;
        fs["camD"] >> cam1D;
        fs["cam2K"] >> cam2K;
        fs["cam2D"] >> cam2D;

        fs["R1"] >> R1;
        fs["R2"] >> R2;
        fs["P1"] >> P1;
        fs["P2"] >> P2;

        fs.release();

        cv::initUndistortRectifyMap(cam1K, cam1D, R1, P1, cv::Size2d(gImgWidth, gImgHeight),
                CV_32FC1, map1L, map2L);
        cv::initUndistortRectifyMap(cam2K, cam2D, R2, P2, cv::Size2d(gImgWidth, gImgHeight),
                CV_32FC1, map1R, map2R);

        if (p) {
            p->fx = P1.at<double>(0, 0);
            p->fy = P1.at<double>(1, 1);
            p->cx = P1.at<double>(0, 2);
            p->cy = P1.at<double>(1, 2);
            p->bf = P2.at<double>(0, 3) * -1;

            p->loadCalibParamFlag = false;
        }
    } catch (cv::Exception &error) {
        gcode = WPP_ERR_CPF_PARAM_ERROR;
        gerror = "get calib param failed.";
        return gcode;
    }
    return 0;
}

int rectifyLR(cv::Mat &imgl, cv::Mat &imgr,
        cv::Mat &imgLr, cv::Mat &imgRr, int group)
{
    int ret = initFromCalFile(group, NULL);
    if (ret) return ret;
    cv::remap(imgl, imgLr, map1L, map2L, cv::INTER_LINEAR);
    cv::remap(imgr, imgRr, map1R, map2R, cv::INTER_LINEAR);
    return 0;
}

static float getPtZGivenPlane(Eigen::Vector3d center,
        Eigen::Vector3d normal, Eigen::Vector2f pt)
{
    float z = (normal.z() * center.z() - normal.x() * (pt.x() - center.x()) -
            normal.y() * (pt.y() - center.y())) / normal.z();

    return z;
}

static bool fitPlane(vector<Eigen::Vector3d> &pc, Eigen::Vector3d &normal,
        Eigen::Vector3d &center)
{
    center = Eigen::Vector3d::Zero();
    int count = 0;
    for (int idx = 0; idx < pc.size(); idx++) {
        if (pc[idx](0) != 0 || pc[idx](1) != 0 || pc[idx](2) != 0) {
            center += pc[idx];
            count++;
        }
    }

    if (count == 0) return false;

    center /= count;

    Eigen::MatrixXd A(count, 3);
    count = 0;
    for (int idx = 0; idx < pc.size(); idx++) {
        if (pc[idx](0) != 0 || pc[idx](1) != 0 || pc[idx](2) != 0) {
            A(count, 0) = pc[idx](0) - center(0);
            A(count, 1) = pc[idx](1) - center(1);
            A(count, 2) = pc[idx](2) - center(2);
            count++;
        }
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinV);
    normal(0) = svd.matrixV()(0, 2);
    normal(1) = svd.matrixV()(1, 2);
    normal(2) = svd.matrixV()(2, 2);

    normal.normalize();

    return true;
}

static bool refinePlane(vector<Eigen::Vector3d> &pc, Eigen::Vector3d &normal,
        Eigen::Vector3d &center, float thres = 0.05)
{
    Eigen::Vector3d centerR = Eigen::Vector3d::Zero();
    int count = 0;
    vector<bool> mask(pc.size(), 0);
    for (int idx = 0; idx < pc.size(); idx++) {
        if (fabs((pc[idx] - center).dot(normal)) < thres) {
            centerR += pc[idx];
            count++;
            mask[idx] = 1;
        }
    }

    if (count == 0) return false;

    centerR /= count;

    Eigen::MatrixXd A(count, 3);
    count = 0;
    for (int idx = 0; idx < pc.size(); idx++) {
        if (mask[idx]) {
            A(count, 0) = pc[idx](0) - centerR(0);
            A(count, 1) = pc[idx](1) - centerR(1);
            A(count, 2) = pc[idx](2) - centerR(2);
            count++;
        }
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinV);
    normal(0) = svd.matrixV()(0, 2);
    normal(1) = svd.matrixV()(1, 2);
    normal(2) = svd.matrixV()(2, 2);

    normal.normalize();
    center = centerR;

    return true;
}

static bool fitPlaneRansac(vector<Eigen::Vector3d> &pc, Eigen::Vector3d &normal,
        Eigen::Vector3d &center, float fitThres = 0.1,
        int nMaxIters = 1000)
{
    // zlog_debug(this_zc, "start.");
    int nPoints = pc.size();
    int maxFitN = 0;
    Eigen::Vector3d bestCenter(0,0,0), bestNormal(0,0,0);
    std::vector<int> id(3);
    for (int iter = 0; iter < nMaxIters; iter++) {
        //-- choose 3 random points
        for (int i = 0; i < 3; i++) id[i] = rand() % nPoints;
        while (id[1] == id[0]) id[1] = rand() % nPoints;
        while (id[2] == id[0] || id[2] == id[1]) id[2] = rand() % nPoints;

        //-- calc plane
        center = pc[id[0]];
        Eigen::Vector3d normal = (center - pc[id[1]]).cross(center - pc[id[2]]);
        normal.normalize();
        if (normal.norm() != 1) continue;
        int count = 0;
        for (int idx = 0; idx < pc.size(); idx++) {
            if (fabs((pc[idx] - center).dot(normal)) < fitThres) {
                count++;
            }
        }
        if (count > maxFitN) {
            maxFitN = count;
            bestCenter = center;
            bestNormal = normal;
        }
    }
    center = bestCenter;
    normal = bestNormal;
    vector<Eigen::Vector3d> points = pc;
    pc.clear();
    for (int i = 0; i < points.size(); i++) {
        if (fabs((points[i] - center).dot(normal)) < fitThres) {
            pc.emplace_back(points[i]);
        }
    }

    // zlog_debug(this_zc, "end.");
    return true;
}


int calcLogPlane(vector<WOOD> &woods, int group, float *depth,
        int dw, int dh, int width, int height)
{
    // zlog_debug(this_zc, "start.");
    int ret = 0;
    int nLObjs = woods.size();
    struct calc_diameter cd;
    ret = initFromCalFile(group, &cd);
    if (ret) return ret;

    cv::Mat imgD(cv::Size2d(dw, dh), CV_32FC1, depth);

    //-- get boxes
    vector<BBox> lboxes(nLObjs);
    for (int i = 0; i < nLObjs; i++) {
        lboxes[i] = BBox(int(woods[i].wood_bbox[0].y), int(woods[i].wood_bbox[0].x),
                int(woods[i].wood_bbox[1].y - woods[i].wood_bbox[0].y), int(woods[i].wood_bbox[1].x - woods[i].wood_bbox[0].x));
    }

    //-- get masks
    cv::Mat mask = cv::Mat::zeros(imgD.size(), CV_8UC1);
    vector<vector<cv::Point2f>> lMaskPoints;
    for (int i = 0; i < nLObjs; i++) {
        vector<vector<cv::Point2i>> dMaskPoints;
        int uv_size = woods[i].wood_points_uv.size();
        // zlog_debug(this_zc, "wood %d, points %d", i, uv_size);
        dMaskPoints.push_back(vector<cv::Point2i>(uv_size));
        lMaskPoints.push_back(vector<cv::Point2f>(uv_size));
        for (int j = 0; j < uv_size; j++) {
            lMaskPoints[i][j] =
                cv::Point2f(woods[i].wood_points_uv[j].x, woods[i].wood_points_uv[j].y);
            dMaskPoints[0][j] =
                cv::Point2i(round(woods[i].wood_points_uv[j].x / width * dw),
                        round(woods[i].wood_points_uv[j].y / height * dh));
        }

        cv::fillPoly(mask, dMaskPoints, (i + 1));

    }

    //-- calc diameter
    float cxD = cd.cx / width * dw;
    float cyD = cd.cy / height * dh;
    float fxD = cd.fx / width * dw;
    float fyD = cd.fy / height * dh;

    vector<Eigen::Vector3d> planeNormal;
    vector<Eigen::Vector3d> maskPointXYZ;
    Json::Value root;
    Json::FastWriter writer;

    Json::Value resultlist;
    Json::Value resultdata;
    for (int ni = 0; ni < nLObjs; ni++) {
        WOOD *wp = &woods[ni];
        //-- calc 3d points
        vector<Eigen::Vector3d> pointsUVD;
        for (int i = round((double)lboxes[ni].t / height * dh);
                i < round((double)(lboxes[ni].t + lboxes[ni].h) / height * dh);
                i += 4) {
            for (int j = round((double)lboxes[ni].l / width * dw);
                    j < round((double)(lboxes[ni].l + lboxes[ni].w) / width * dw);
                    j += 4) {
                if (mask.at<unsigned char>(i, j) != (ni + 1)) continue;
                float d = imgD.at<float>(i, j);
                // if (d > 7)
                //     continue;
                // float y = (i - cyD) * d / fyD;
                // float x = (j - cxD) * d / fxD;
                pointsUVD.emplace_back(Eigen::Vector3d(j, i, d));
            }
        }

        Eigen::Vector3d normal;
        Eigen::Vector3d center;
        fitPlaneRansac(pointsUVD, normal, center, 0.05, 1000);
        refinePlane(pointsUVD, normal, center, 0.05);
        refinePlane(pointsUVD, normal, center, 0.03);

        //-- calc mask points
        vector<Eigen::Vector3d> maskPoints;
        for (int i = 0; i < lMaskPoints[ni].size(); i++) {
            double x = lMaskPoints[ni][i].x / width * dw,
                   y = lMaskPoints[ni][i].y / height * dh;
            float z1 = getPtZGivenPlane(center, normal, Eigen::Vector2f(x, y));
            Eigen::Vector3d pt3((x - cxD) * z1 / fxD, (y - cyD) * z1 / fyD, z1);
            maskPoints.push_back(pt3);
            maskPointXYZ.push_back(pt3);
            // // todo
            // wp->wood_points_3d.push_back(cv::Point3d((x - cxD) * z1 / fxD * 100,
            //                                   (y - cyD) * z1 / fyD * 100, z1 *
            //                                   100));
            wp->wood_points_3d.push_back(cv::Point3d((x - cxD) * z1 / fxD * 100,
                        (y - cyD) * z1 / fyD * 100, z1 * 100));
        }

        for (int i = lboxes[ni].t; i < lboxes[ni].t + lboxes[ni].h; i++) {
            for (int j = lboxes[ni].l; j < lboxes[ni].l + lboxes[ni].w; j++) {
                double x = 1.0 * j / width * dw, y = 1.0 * i / height * dh;
                float z1 = getPtZGivenPlane(center, normal, Eigen::Vector2f(x, y));
                Eigen::Vector3d pt3((x - cxD) * z1 / fxD, (y - cyD) * z1 / fyD, z1);
            }
        }

        // -- depth of center
        // double dD = center(2);
        // dDP[ni] = dD;

        // -- fit plane
        {
            fitPlane(maskPoints, normal, center);
            planeNormal.push_back(normal);
        }

        wp->wood_normal = cv::Point3f(normal(0), normal(1), normal(2));

        Json::Value root;
        Json::Value infoList;
        Json::Value infoListxyz;
        for (vector<cv::Point2f>::iterator iter = lMaskPoints[ni].begin();
                iter != lMaskPoints[ni].end(); iter++) {
            Json::Value info;
            if (((*iter).x == 0) || ((*iter).y == 0)) {
                // cout << "in here ==0" << endl;
            }
            info.append((*iter).x);
            info.append((*iter).y);

            infoList.append(info);
        }

        resultdata["points_uv"] = infoList;

        for (vector<cv::Point3f>::iterator iter = wp->wood_points_3d.begin();
                iter != wp->wood_points_3d.end(); iter++) {
            Json::Value info;

            info.append((*iter).x);
            info.append((*iter).y);
            info.append((*iter).z);

            infoListxyz.append(info);
        }
        resultdata["points_xyz"] = infoListxyz;

        Json::Value infonormal;
        infonormal.append(normal(0));
        infonormal.append(normal(1));
        infonormal.append(normal(2));
        resultdata["normal"] = infonormal;
        resultlist.append(resultdata);
    }

    std::string filePath;

    filePath = g_img_names + WPP_2D3D_JSON_SUF;

    std::ofstream fout;
    fout.open(filePath.c_str());
    assert(fout.is_open());
    root["data"] = resultlist;
    const string output = writer.write(root);
    std::string out = root.toStyledString();
    fout << out << std::endl;

    // zlog_debug(this_zc, "end.");
    return 0;
}

int calc_short_diam(vector<WOOD> &woods)
{
    int ret = 0;
    auto start_cover = std::chrono::system_clock::now();

    /*
       1. 在这里添加圆木补缺的函数，返回一个补缺后的woods
       相比于之前，只需要修改每个WOOD结构体中的以下两个元素：
       vector<Point2f> wood_points_uv;
       vector<Point3f> wood_points_3d;
     */
    // woods = getsinglecover(woods);

    auto end_cover = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Cover time= %ldms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_cover - start_cover).count());
    auto start_diameter = end_cover;
    /*
       2. 在这里添加圆木长短轴计算的函数
     */

    for (int index = 0; index < woods.size(); index++)
    {
        WOOD *wp = &woods[index];

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        // auto start = std::chrono::system_clock::now();

        // zlog_debug(this_zc, "calc wood %d...", index);
        try {
            wp->wood_bbox.clear();
            short_explore(wp->wood_points_uv, wp->wood_points_3d, wp->wood_normal,
                    wp->wood_bbox, wp->wood_short_uv, wp->wood_min_dist);
            /*
               short_long_explore(wp->wood_points_uv, wp->wood_points_3d, wp->wood_normal,
               wp->wood_bbox, wp->wood_short_uv, wp->wood_long_uv, wp->wood_long_uv_vert,
               wp->wood_min_dist, wp->wood_max_dist, wp->wood_max_dist_vert);

               auto end = std::chrono::system_clock::now();
               zlog_debug(this_zc, "This diameter calculation %ldms",
               std::chrono::duration_cast<std::chrono::milliseconds>(end- start).count());
             */
        } catch (const runtime_error &error) {
            zlog_error(this_zc, "wood %d calc short diam failed", index);
            wp->wood_min_dist = 0;
        } catch (const std::exception& e) {
            // 捕获所有继承自 std::exception 的异常
            std::cerr << "Caught std::exception: " << e.what() << '\n';
            zlog_error(this_zc, "Caught std::exception: ");
        } catch (...) {
            // 捕获所有其他类型的异常
            std::cerr << "Caught unknown exception\n";
            zlog_error(this_zc, "Caught unknown exception");
        }  
    }


    auto end_diameter = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Total diameter calc %ldms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_diameter - start_diameter).count());

    return ret;
}

static void doInference(IExecutionContext& context, cudaStream_t& stream,
        void **buffers, float* output, size_t outcount)
{
    context.enqueue(BATCH_SIZE, buffers, stream, nullptr);
    CUDA_CHECK(cudaMemcpyAsync(output, buffers[1], outcount * sizeof(float),
                cudaMemcpyDeviceToHost, stream));
    cudaStreamSynchronize(stream);
}

static void doInferenceUnetSub(IExecutionContext &context, float *input, float* output)
{
    // zlog_debug(this_zc, "start.");
    const ICudaEngine &engine = context.getEngine();

    assert(engine.getNbBindings() == 2);

    const int inputIndex = engine.getBindingIndex(UNET_INPUT_BLOB_NAME);
    // const int outputIndex = engine.getBindingIndex(UNET_OUTPUT_BLOB_NAME);

    cudaStream_t stream;
    CUDA_CHECK(cudaStreamCreate(&stream));
    CUDA_CHECK(cudaMemcpyAsync(g_do_ius_buffers[inputIndex], input,
                BATCH_SIZE * 3 * UNET_INPUT_H * UNET_INPUT_W * sizeof(float),
                cudaMemcpyHostToDevice, stream));

    doInference(context, stream, (void **)g_do_ius_buffers, output, UNET_IMAGE_OUTPUT_SIZE);

    cudaStreamDestroy(stream);
    // zlog_debug(this_zc, "end.");
}

static cv::Mat preprocess_img_unt(cv::Mat& img)
{
    cv::Mat out;
    cv::Size dsize = cv::Size(256, 256);
    cv::resize(img, out, dsize, 0, 0, cv::INTER_AREA);
    return out;
}

static cv::Mat doInferenceUnet(int imageindex, cv::Mat imgdst)
{
    // zlog_debug(this_zc, "start.");
    static float data[UNET_IMAGE_INPUT_SIZE];
    static float prob[UNET_IMAGE_OUTPUT_SIZE];
    cv::Mat img = imgdst.clone();
    cv::Mat pr_img = preprocess_img_unt(img);

    int i = 0;
    for (int row = 0; row < UNET_INPUT_H; ++row) {
        uchar *uc_pixel = pr_img.data + row * pr_img.step;
        for (int col = 0; col < UNET_INPUT_W; ++col) {
            data[i] = (float)uc_pixel[0] / 255.0 - 0.5;
            data[i + UNET_INPUT_H * UNET_INPUT_W] = (float)uc_pixel[1] / 255.0 - 0.5;
            data[i + 2 * UNET_INPUT_H * UNET_INPUT_W] =
                (float)uc_pixel[2] / 255.0 - 0.5;
            uc_pixel += 3;
            ++i;
        }
    }

    // Run inference
    // auto start = std::chrono::system_clock::now();
    doInferenceUnetSub(*context[WPP_E_UNET], data, prob);
    // auto end = std::chrono::system_clock::now();

    std::vector<DetectionUnet> batch_res(1);

    auto &res1 = batch_res[0];
    process_cls_result(res1, &prob[0]);

    auto &res = batch_res[0];
    float *mask = res.mask;
    cv::Mat mask_mat = cv::Mat(UNET_INPUT_H, UNET_INPUT_W, CV_8UC1);
    uchar *ptmp = NULL;
    for (int i = 0; i < UNET_INPUT_H; i++) {
        ptmp = mask_mat.ptr<uchar>(i);
        for (int j = 0; j < UNET_INPUT_W; j++) {
            float *pixcel = mask + i * UNET_INPUT_H + j;
            if (*pixcel > UNET_CONF_THRESH) {
                ptmp[j] = 255;
            } else {
                ptmp[j] = 0;
            }
        }
    }

    // cv::imwrite("./result/" + std::to_string(imageindex) + ".jpg", mask_mat);
    // zlog_debug(this_zc, "end.");
    return mask_mat;
}

cv::Rect get_rect_unet(cv::Mat& img, float bbox[4])
{
    float l, r, t, b;
    float r_w = Yolo::INPUT_W / (img.cols * 1.0);
    float r_h = Yolo::INPUT_H / (img.rows * 1.0);
    if (r_h > r_w) {
        l = bbox[0] - bbox[2] / 2.f;
        r = bbox[0] + bbox[2] / 2.f;
        t = bbox[1] - bbox[3] / 2.f - (Yolo::INPUT_H - r_w * img.rows) / 2;
        b = bbox[1] + bbox[3] / 2.f - (Yolo::INPUT_H - r_w * img.rows) / 2;
        l = l / r_w;
        r = r / r_w;
        t = t / r_w;
        b = b / r_w;
    } else {
        l = bbox[0] - bbox[2] / 2.f - (Yolo::INPUT_W - r_h * img.cols) / 2;
        r = bbox[0] + bbox[2] / 2.f - (Yolo::INPUT_W - r_h * img.cols) / 2;
        t = bbox[1] - bbox[3] / 2.f;
        b = bbox[1] + bbox[3] / 2.f;
        l = l / r_h;
        r = r / r_h;
        t = t / r_h;
        b = b / r_h;
    }
    float w1 = r - l;
    float h1 = b - t;
    l = (std::max)(0 * 1.0, l - w1 * 0.05);
    t = (std::max)(0 * 1.0, t - h1 * 0.05);
    r = (std::min)(img.cols * 1.0, r + w1 * 0.05);
    b = (std::min)(img.rows * 1.0, b + h1 * 0.05);

    return cv::Rect(round(l), round(t), round(r - l), round(b - t));
}

static int check_img_rect(cv::Mat m, cv::Rect roi)
{
    return 0 <= roi.x && 0 <= roi.width && roi.x + roi.width <= m.cols && 0 <= roi.y && 0 <= roi.height && roi.y + roi.height <= m.rows;
}

int doInferenceWood(cv::Mat matImage, vector<WOOD> &woods)
{
    zlog_debug(this_zc, "start.");
    int wc;
    const int inputIndex = 0; // engine[WPP_E_WOOD]->getBindingIndex(WOOD_INPUT_BLOB_NAME);
    assert(inputIndex == 0);
    float prob[BATCH_SIZE * OUTPUT_SIZE];
    cudaStream_t stream;
    CUDA_CHECK(cudaStreamCreate(&stream));
    uint8_t* img_host = nullptr;
    uint8_t *img_device = nullptr;
    CUDA_CHECK(cudaMallocHost((void**)&img_host, MAX_IMAGE_INPUT_SIZE_THRESH * 3));
    CUDA_CHECK(cudaMalloc((void**)&img_device, MAX_IMAGE_INPUT_SIZE_THRESH * 3));

    float *buffer_idx = (float *)g_wood_buffers[inputIndex];
    cv::Mat img = matImage.clone();
    cv::Mat lm_img;
    if (gLabelMe) lm_img = matImage.clone();

    size_t size_image = img.cols * img.rows * 3;
    memcpy(img_host,img.data,size_image);
    CUDA_CHECK(cudaMemcpyAsync(img_device,img_host,size_image,cudaMemcpyHostToDevice,stream));
    preprocess_kernel_img(img_device, img.cols, img.rows, buffer_idx,
            INPUT_W, INPUT_H, stream);

    doInference(*context[WPP_E_WOOD], stream, (void **)g_wood_buffers, prob, BATCH_SIZE * OUTPUT_SIZE);

    std::vector<std::vector<Yolo::Detection>> batch_res(1);
    auto &res0 = batch_res[0];
    nms(res0, &prob[0 * OUTPUT_SIZE], gWoodconf, WOOD_NMS_THRESH);
    auto &res = batch_res[0];
    cv::Mat imgt = img;  // imgs_buffer[0];
    cv::Mat imgtdraw = imgt.clone();
    wc = res.size();
    if (wc == 0) {
        zlog_error(this_zc, "error 103 detect wood number is 0.");
        // Release stream and buffers
        cudaStreamDestroy(stream);
        CUDA_CHECK(cudaFreeHost(img_host));
        CUDA_CHECK(cudaFree(img_device));
        gcode = WPP_ERR_WPP_CNT_ZERO;
        gerror = "find wood count.";
        return gcode;
    } else
        zlog_debug(this_zc, "detected woods: %d", wc);

    std::string labelmepath;
    Json::Value lm_json, lm_flags, lm_shapes, lm_shape, lm_points;
    if (gLabelMe) {
        labelmepath = g_img_names + WPP_RECTIFIED_LM_SUF;
        lm_json["version"] = "5.1.1";
        lm_flags["a"] = 0;
        lm_flags.removeMember("a");
        lm_json["flags"] = lm_flags;
    }
    for (int j = 0; j < wc; j++) {
        WOOD w;
        cv::Rect r = get_rect_unet(imgt, res[j].bbox);
        if (!check_img_rect(imgt, r)) {
            zlog_error(this_zc, "bad rect %d: [%d, %d, %d, %d]", j, r.x, r.y, r.width, r.height);
            continue;
        }
        cv::Mat image_roi_unet = imgt(r);
        w.wood_index = j + 1;
        w.wood_bbox.push_back(Point2f(r.x, r.y));
        w.wood_bbox.push_back(Point2f(r.x + r.width, r.y + r.height));
        w.wood_conf = res[j].conf;
        // cout << j << ": " << res[j].conf << endl;
        cv::Mat rmat = doInferenceUnet(j, image_roi_unet);
        Mat mask_out;
        Size dsize = r.size();
        resize(rmat, mask_out, dsize, 0, 0, INTER_AREA);

        vector<vector<cv::Point>> contours;
        findContours(mask_out, contours, RETR_LIST, CHAIN_APPROX_NONE);

        if (gLabelMe) {
            char lm_label[32];
            sprintf(lm_label, "wood-%d", j+1);
            lm_shape.clear();
            lm_points.clear();
            lm_shape["label"] = lm_label;
        }
        if (contours.size() < 1) {
            gcode = WPP_ERR_CONTOURS_ZERO;
            gerror = "Cannot find wood contours.";
            zlog_error(this_zc, "cannot find contours for wood %d", j);
            return gcode;
        }
        cv::Mat mast_mat = cv::Mat::zeros(UNET_INPUT_H, UNET_INPUT_W, CV_8UC1);
        unsigned long long max_contour = 0;
        double max_area = cv::contourArea(cv::InputArray(contours[0]), false);

        for (size_t i = 1; i < contours.size(); i++) {
            double temp_area = cv::contourArea(cv::InputArray(contours[i]), false);
            if (max_area < temp_area) {
                max_area = temp_area;
                max_contour = i;
            }
        }

        vector<vector<cv::Point>> newcontours;
        vector<cv::Point> newcontour;
        for (size_t k = 0; k < contours[max_contour].size(); k++) {
            int tempx = r.x + contours[max_contour][k].x;
            int tempy = r.y + contours[max_contour][k].y;

            w.wood_points_uv.push_back(cv::Point2f(tempx, tempy));
            newcontour.push_back(cv::Point(tempx, tempy));
            if (gLabelMe) {
                if (k%7 != 0) continue;
                Json::Value lm_point;
                lm_point.append(tempx);
                lm_point.append(tempy);
                lm_points.append(lm_point);
            }
        }
        if (gLabelMe) {
            lm_shape["points"] = lm_points;
            lm_shape["group_id"] = Json::Value::null;
            lm_shape["shape_type"] = "polygon";
            lm_shape["flags"] = lm_flags;
            lm_shapes.append(lm_shape);
        }
        newcontours.push_back(newcontour);
        cv::drawContours(matImage, newcontours, -1, cv::Scalar(unet_r, unet_g, unet_b), unet_thickness);
        cv::rectangle(imgtdraw, r, cv::Scalar(0x27, 0xC1, 0x36), 2);
        cv::putText(imgtdraw, std::to_string((int)res[j].class_id), cv::Point(r.x, r.y - 1),
                cv::FONT_HERSHEY_PLAIN, 1.2, cv::Scalar(0xFF, 0xFF, 0xFF), 2);
        woods.push_back(w);
    }
    if (gDebug) cv::imwrite(g_img_names + "_rect.jpg", imgtdraw);

    if (gLabelMe) {
        lm_json["shapes"] = lm_shapes;
        lm_json["imagePath"] = "a.jpg";

        std::vector<unsigned char> lm_buff;
        cv::imencode(".jpg", lm_img, lm_buff);
        auto *lm_enc = reinterpret_cast<unsigned char *>(lm_buff.data());
        std::string lm_string = base64_encode(lm_enc, lm_buff.size());
        lm_json["imageData"] = lm_string;
        lm_json["imageHeight"] = gImgHeight;
        lm_json["imageWidth"] = gImgWidth;;
        std::ofstream lm_fout;
        lm_fout.open(labelmepath.c_str());
        // zlog_debug(this_zc, "save to %s", labelmepath.c_str());
        assert(lm_fout.is_open());
        Json::FastWriter lm_writer;
        const string output5 = lm_writer.write(lm_json);
        std::string lm_out = lm_json.toStyledString();
        lm_fout << lm_out << std::endl;
    }

    if (gDebug == 1) {
        cv::Mat imgcf = matImage.clone();
        wc = woods.size();
        for (int j = 0; j < wc; j++) {
            WOOD *wp = &woods[j];
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << wp->wood_conf;
            cv::Point point(round((wp->wood_bbox[0].x + wp->wood_bbox[1].x)/2) - 40,
                            round((wp->wood_bbox[0].y + wp->wood_bbox[1].y)/2));
            cv::putText(imgcf, oss.str(), point, cv::FONT_HERSHEY_PLAIN, 2.5,
                    cv::Scalar(unet_r, unet_g, unet_b), unet_thickness);
        }
        cv::imwrite(g_img_names + WPP_RECG_SUF, imgcf);
    }

    cudaStreamDestroy(stream);
    CUDA_CHECK(cudaFreeHost(img_host));
    CUDA_CHECK(cudaFree(img_device));
    zlog_debug(this_zc, "end.");
    return 0;
}

int doGetDepth(Mat &imgL, Mat &imgR, float depthpara, float *depth)
{
    int ret = 0;
    zlog_debug(this_zc, "start.");
    assert(engine[WPP_E_DEPTH]->getNbBindings() == 5);
    cv::Size initSize(DEPTH_INIT_INPUT_W, DEPTH_INIT_INPUT_H),
        nextSize(DEPTH_NEXT_INPUT_W, DEPTH_NEXT_INPUT_H);
    float *prob = (float *)g_getdepth_buffers[4];
    cv::Mat initL, initR, nextL, nextR;
    cv::resize(imgL, initL, initSize, 0, 0, cv::INTER_AREA);
    cv::resize(imgR, initR, initSize, 0, 0, cv::INTER_AREA);
    cv::resize(imgL, nextL, nextSize, 0, 0, cv::INTER_AREA);
    cv::resize(imgR, nextR, nextSize, 0, 0, cv::INTER_AREA);
    zlog_debug(this_zc, "resize 4 images done.");
    const int inputIndex0 = engine[WPP_E_DEPTH]->getBindingIndex("init_left");
    const int inputIndex1 = engine[WPP_E_DEPTH]->getBindingIndex("init_right");
    const int inputIndex2 = engine[WPP_E_DEPTH]->getBindingIndex("next_left");
    const int inputIndex3 = engine[WPP_E_DEPTH]->getBindingIndex("next_right");
    const int outputIndex = engine[WPP_E_DEPTH]->getBindingIndex("next_output");
    assert(inputIndex0 == 0);
    assert(inputIndex1 == 1);
    assert(inputIndex2 == 2);
    assert(inputIndex3 == 3);
    assert(outputIndex == 4);
    // TODO: error Error Code 1: Myelin (Final synchronize failed (715))
    cudaStream_t stream;
    try {
        CUDA_CHECK(cudaStreamCreate(&stream));
        auto fillBuffer = [](int idx, int width, int height, cv::Mat &img) {
            float *ib = (float *)g_getdepth_buffers[idx];
            for (int c = 0; c < 3; c++) {
                for (int i = 0; i < height; i++) {
                    for (int j = 0; j < width; j++)
                        ib[c * width * height + i * width + j] = img.at<cv::Vec3b>(i, j)[c];
                }
            }
        };
        fillBuffer(0, initSize.width, initSize.height, initL);
        fillBuffer(1, initSize.width, initSize.height, initR);
        fillBuffer(2, nextSize.width, nextSize.height, nextL);
        fillBuffer(3, nextSize.width, nextSize.height, nextR);
        zlog_debug(this_zc, "engine depth start.");
        bool mstate = context[WPP_E_DEPTH]->enqueueV2(g_getdepth_buffers, stream, nullptr);
        if (!mstate) {
            zlog_error(this_zc, "engine depth run failed");
            gcode = WPP_ERR_CALC_CUDA_ERR;
            gerror = "CUDA error";
            return gcode;
        }
        cudaStreamSynchronize(stream);
        zlog_debug(this_zc, "engine depth end.");

        int depthsize = DEPTH_NEXT_INPUT_W * DEPTH_NEXT_INPUT_H;
        depthpara = (float)fabs(depthpara);
        float delD;
        delD = gMaxD - gMinD;
        cv::Mat pred(nextSize, CV_32FC1);
        cv::Mat pred1(nextSize, CV_8UC1);
        for (int m = 0; m < depthsize; m++) {
            float temp = depthpara / (prob[m] < 5 ? 5 : prob[m]);
            if (temp > 8)
                depth[m] = 8;
            else if (temp > 0)
                depth[m] = temp;
            if (gGenDepth) {
                float dt = temp;
                if (dt > gMaxD)
                    dt = gMaxD;
                else if (dt < gMinD)
                    dt = gMinD;
                int i = m/DEPTH_NEXT_INPUT_W;
                int j = m%DEPTH_NEXT_INPUT_W;
                pred.at<float>(i,j) = temp;
                pred1.at<unsigned char>(i,j) = (int)(((dt - gMinD) / delD) * 255.0);
            }
        }
        if (gGenDepth) {
            cv::imwrite(g_img_names + WPP_DEPTH_TIFF_SUF, pred);
            cv::imwrite(g_img_names + WPP_DEPTH_JPG_SUF, pred1);
        }
        // if (use_unet_dp) cv::resize(pred, g_img_dp[iSide], cv::Size(IMAGE_INPUT_W, IMAGE_INPUT_H));

        cudaStreamDestroy(stream);
        zlog_debug(this_zc, "end.");
        return 0;
    } catch (const runtime_error &error) {
        zlog_error(this_zc, "runtime_error code 6101= %s", error.what());

        cudaStreamDestroy(stream);
        gcode = WPP_ERR_CALC_CUDA_ERR;
        gerror = "calculate error";
        throw std::runtime_error("6101/calculate error");

        return gcode;
    } catch (const std::exception &error) {
        zlog_error(this_zc, "exception error code 6101= %s", error.what());
        cudaStreamDestroy(stream);
        gcode = WPP_ERR_CALC_CUDA_ERR;
        gerror = "calculate error";
        throw std::runtime_error("6101/calculate error");

        return gcode;
    }
    return ret;
}

#define IS_MODEL_SET(flags, model) (flags & (1 << model))

int initModel(int flags)
{
    zlog_info(this_zc, " == start init model please wait ====");
    cudaSetDevice(DEVICE);

    char *trtModelStream;
    size_t size;

    // model: wood
    if (IS_MODEL_SET(flags, WPP_E_WOOD)) {
        std::ifstream file_wood(ENGINE_WOOD, std::ios::binary);
        if (!file_wood.good()) {
            zlog_error(this_zc, "read %s error, exit", ENGINE_WOOD);
            return 1;
        }

        trtModelStream = nullptr;
        file_wood.seekg(0, file_wood.end);
        size = file_wood.tellg();
        file_wood.seekg(0, file_wood.beg);
        trtModelStream = new char[size];
        assert(trtModelStream);
        file_wood.read(trtModelStream, size);
        file_wood.close();
        gLogger.setReportableSeverity(nvinfer1::ILogger::Severity::kERROR);

        runtime[WPP_E_WOOD] = createInferRuntime(gLogger);
        assert(runtime[WPP_E_WOOD] != nullptr);
        engine[WPP_E_WOOD] = runtime[WPP_E_WOOD]->deserializeCudaEngine(trtModelStream, size);
        assert(engine[WPP_E_WOOD] != nullptr);
        context[WPP_E_WOOD] = engine[WPP_E_WOOD]->createExecutionContext();
        assert(context[WPP_E_WOOD] != nullptr);
        delete[] trtModelStream;
        assert(engine[WPP_E_WOOD]->getNbBindings() == 2);

        CUDA_CHECK(cudaMalloc((void **)&g_wood_buffers[0],
                    BATCH_SIZE * 3 * INPUT_H * INPUT_W * sizeof(float)));
        CUDA_CHECK(cudaMalloc((void **)&g_wood_buffers[1],
                    BATCH_SIZE * OUTPUT_SIZE * sizeof(float)));

        zlog_info(this_zc, "wood model init completed");
    }


    // model: unet
    if (IS_MODEL_SET(flags, WPP_E_UNET)) {
        std::ifstream file_unet(ENGINE_UNET, std::ios::binary);
        if (!file_unet.good()) {
            zlog_error(this_zc, "read %s error, exit", ENGINE_UNET);
            return 2;
        }
        trtModelStream = nullptr;
        file_unet.seekg(0, file_unet.end);
        size = file_unet.tellg();
        file_unet.seekg(0, file_unet.beg);
        trtModelStream = new char[size];
        assert(trtModelStream);
        file_unet.read(trtModelStream, size);
        file_unet.close();

        runtime[WPP_E_UNET] = createInferRuntime(gLogger);
        assert(runtime[WPP_E_UNET] != nullptr);
        engine[WPP_E_UNET] = runtime[WPP_E_UNET]->deserializeCudaEngine(trtModelStream, size);
        assert(engine[WPP_E_UNET] != nullptr);
        context[WPP_E_UNET] = engine[WPP_E_UNET]->createExecutionContext();
        assert(context[WPP_E_UNET] != nullptr);
        delete[] trtModelStream;
        assert(engine[WPP_E_UNET]->getNbBindings() == 2);

        CUDA_CHECK(cudaMalloc(&g_do_ius_buffers[0],
                    BATCH_SIZE * 3 * UNET_INPUT_H * UNET_INPUT_W * sizeof(float)));
        CUDA_CHECK(cudaMalloc(&g_do_ius_buffers[1],
                    BATCH_SIZE * UNET_INPUT_H * UNET_INPUT_W * sizeof(float)));

        zlog_info(this_zc, "unet model init completed");
    }

    // model: depth
    if (IS_MODEL_SET(flags, WPP_E_DEPTH)) {
        std::ifstream file_depth(ENGINE_DEPTH, std::ios::binary);
        if (!file_depth.good()) {
            zlog_error(this_zc, "read %s error, exit", ENGINE_DEPTH);
            return WPP_E_DEPTH + 1;
        }
        trtModelStream = nullptr;
        file_depth.seekg(0, file_depth.end);
        size = file_depth.tellg();
        file_depth.seekg(0, file_depth.beg);
        trtModelStream = new char[size];
        assert(trtModelStream);
        file_depth.read(trtModelStream, size);
        file_depth.close();

        initLibNvInferPlugins(&gLogger.getTRTLogger(), "");
        runtime[WPP_E_DEPTH] = createInferRuntime(gLogger);
        assert(runtime[WPP_E_DEPTH] != nullptr);
        engine[WPP_E_DEPTH] = runtime[WPP_E_DEPTH]->deserializeCudaEngine(trtModelStream, size);
        assert(engine[WPP_E_DEPTH] != nullptr);
        context[WPP_E_DEPTH] = engine[WPP_E_DEPTH]->createExecutionContext();
        assert(context[WPP_E_DEPTH] != nullptr);
        delete[] trtModelStream;
        assert(engine[WPP_E_DEPTH]->getNbBindings() == 5);

        CUDA_CHECK(cudaMallocHost((void **)&g_getdepth_buffers[0],
                    BATCH_SIZE * 3 * DEPTH_INIT_INPUT_W *
                    DEPTH_INIT_INPUT_H * sizeof(float)));
        CUDA_CHECK(cudaMallocHost((void **)&g_getdepth_buffers[1],
                    BATCH_SIZE * 3 * DEPTH_INIT_INPUT_W *
                    DEPTH_INIT_INPUT_H * sizeof(float)));
        CUDA_CHECK(cudaMallocHost((void **)&g_getdepth_buffers[2],
                    BATCH_SIZE * 3 * DEPTH_NEXT_INPUT_W *
                    DEPTH_NEXT_INPUT_H * sizeof(float)));
        CUDA_CHECK(cudaMallocHost((void **)&g_getdepth_buffers[3],
                    BATCH_SIZE * 3 * DEPTH_NEXT_INPUT_W *
                    DEPTH_NEXT_INPUT_H * sizeof(float)));
        CUDA_CHECK(cudaMallocHost((void **)&g_getdepth_buffers[4],
                    BATCH_SIZE * DEPTH_NEXT_INPUT_W * DEPTH_NEXT_INPUT_H * sizeof(float)));

        zlog_info(this_zc, "depth model init completed");
    }
    return 0;
}

