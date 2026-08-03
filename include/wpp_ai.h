#ifndef _WPP_AI_H_
#define _WPP_AI_H_

#include "utile.h"

#define ENGINE_WOOD         "./model/wood.engine"
#define ENGINE_UNET         "./model/unet.engine"
#define ENGINE_DEPTH        "./model/depth.engine"

typedef enum {
    WPP_E_WOOD  = 0,
    WPP_E_UNET  = 1,
    WPP_E_DEPTH = 2,
    WPP_E_MAX   = 3
} WPP_ENGINE;

#define DEVICE 0  // GPU id
#define WOOD_NMS_THRESH 0.5
#define NMS_THRESH 0.5
#define CONF_THRESH 0.8
#define UNET_CONF_THRESH 0.85
#define BATCH_SIZE 1
#define MAX_IMAGE_INPUT_SIZE_THRESH 5000 * 5000 // ensure it exceed the maximum size in the input images !

#define UNET_INPUT_H    256
#define UNET_INPUT_W    256
#define UNET_IMAGE_OUTPUT_SIZE      UNET_INPUT_H * UNET_INPUT_W
#define UNET_IMAGE_INPUT_SIZE   3 * UNET_IMAGE_OUTPUT_SIZE

int doInferenceWood(cv::Mat matImage, std::vector<WOOD> &woods);
int doGetDepth(Mat &imgL, Mat &imgR, float depthpara, float *depth);
std::string base64_encode(unsigned char *bytes_to_encode, unsigned int in_len);
float getdepthpa(std::string calibfile);

struct BBox {
    BBox() {}

    BBox(int t, int l, int h, int w) {
        this->t = t;
        this->l = l;
        this->h = h;
        this->w = w;
    }
    int t = 0, l = 0, h = 0, w = 0;
};

struct calc_diameter {
    float fx = 0;
    float fy = 0;
    float cx = 0;
    float cy = 0;
    float bf = 0;
    bool loadCalibParamFlag = true;
};

int initFromCalFile(int group, struct calc_diameter *p);
int rectifyLR(cv::Mat &imgl, cv::Mat &imgr, cv::Mat &imgLr, cv::Mat &imgRr, int group);
int calcLogPlane(vector<WOOD> &woods, int group, float *depth, int dw, int dh, int width, int height);
int calc_short_diam(vector<WOOD> &woods);

#endif
