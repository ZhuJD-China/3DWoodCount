#ifndef __WPP_API_H__
#define __WPP_API_H__

#include "jsoncpp/json/json.h"

#include "utile.h"
#include "guangxi_reconstruct_lib.h"

#define WPP_CALC_CONFIG_PATH "./config.yaml"

typedef struct {
    int nThreads = 8;
    string datasetDir;
    string calibDir;
    vector<string> subDirs;
    vector<string> imgNames;
    int width = 4024;
    int height = 3036;
    int dw = 2048;
    int dh = 1536;
    float maxD = 1.8;
    float minD = 0.0;
    int nMinMatch = 20;
    int nMinFit = 20;
} rz_config;
extern int gBranch;
extern int gDebug;
extern int gLabelMe;
extern int gJsonImg;
extern float gWoodconf;
extern unsigned char unet_r, unet_g, unet_b, unet_thickness;
extern int gGenDepth;
extern float gMinD;
extern float gMaxD;
extern int gImgWidth;
extern int gImgHeight;
extern rz_config gConfig;;

extern std::string g_img_names;

extern std::string encoded_img;
extern Json::Value returnInfoArrayObverse;

bool exists(std::string filename);

int gen_rz_config(string path);
int load_rz_config(string path);
int clear_mess(string path);

int initModel(int flags);
void get_depth_para_all(int groups);
int wpp_recg_wood_contour(cv::Mat img, std::vector<WOOD> &woods);
int wpp_rectify(Mat &imgL, Mat &imgR, Mat &imgLr, Mat &imgRr, int group);
int get_depth_para(string cfile, int group);
int wpp_get_depth(Mat &imgL, Mat &imgR, std::string cfile, int group, float *dm);
int wpp_calc_diam(std::vector<WOOD> &woods, int group, float *dm);

cv::Rect get_rect_unet(cv::Mat& img, float bbox[4]);

int gen_cont(string datasetDir, string subDir, int cams, bool &clear_flag);
int gen_conts(std::string base_dir, int groups, int cams);
int gen_depth(std::string base_dir, int groupID, int cams);
int gen_depth2(std::string base_dir, std::string prevSubDir,
        std::string subDir, int cams, int width, int height);
int draw_cont();
int calcYaml(std::string output_dir);
int calcYaml(vector<WOOD> &woods, string output_dir);
int process_woods(vector<WOOD> &woods, string output_dir);
int calc2(std::string output_dir);

#endif
