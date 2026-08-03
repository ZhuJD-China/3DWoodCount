#include <random>
#include "sys/stat.h"
#include "curl/curl.h"
#include "wpp_ai.h"
#include "wpp_api.h"

using namespace cv;
using namespace std;

string encoded_img;

vector<string> g_calibSs;
vector<float> g_depthpara;

rz_config gConfig;

bool exists(string filename) {
    struct stat buffer;
    return (stat(filename.c_str(), &buffer) == 0);
}

int gen_rz_config(string path)
{
    FileStorage fs(path, FileStorage::WRITE);
    if (!fs.isOpened()) {
        cout << "Error: Could not open file for writing. -- " << path << endl;
        return -1;
    }
    fs << "n_threads" << gConfig.nThreads;
    fs << "width" << gConfig.width;
    fs << "height" << gConfig.height;
    fs << "dw" << gConfig.dw;
    fs << "dh" << gConfig.dh;
    fs << "min_depth" << gConfig.minD;
    fs << "max_depth" << gConfig.maxD;

    fs << "dataset_dir" << gConfig.datasetDir;
    fs << "calib_file_dir" << gConfig.calibDir;
    fs << "sub_dirs" << gConfig.subDirs;
    fs << "img_names" << gConfig.imgNames;

    fs << "match_min_matched_points" << gConfig.nMinMatch;
    fs << "match_min_fitted_pairs" << gConfig.nMinFit;
    fs << "imshow" << 1;

    gImgWidth = gConfig.width;
    gImgHeight = gConfig.height;

    fs.release();
    return 0;
}

int load_rz_config(string path)
{
    FileStorage fs(path, FileStorage::READ);
    if (!fs.isOpened()) {
        cout << "Error: Could not open file for writing. -- " << path << endl;
        return -1;
    }
    fs["n_threads" ] >> gConfig.nThreads;
    fs["width" ] >>  gConfig.width;
    fs["height" ] >>  gConfig.height;
    fs["dw" ] >>  gConfig.dw;
    fs["dh" ] >>  gConfig.dh;
    fs["min_depth" ] >>  gConfig.minD;
    fs["max_depth" ] >>  gConfig.maxD;

    fs["dataset_dir" ] >>  gConfig.datasetDir;
    fs["calib_file_dir" ] >>  gConfig.calibDir;
    fs["sub_dirs" ] >>  gConfig.subDirs;
    fs["img_names" ] >>  gConfig.imgNames;

    fs["match_min_matched_points" ] >>  gConfig.nMinMatch;
    fs["match_min_fitted_pairs" ] >>  gConfig.nMinFit;

    fs.release();
    return 0;
}

int clear_mess(string path)
{
    if (!exists(path)) {
        zlog_error(this_zc, "%s doesnot exist.", path.c_str());
        cout << path << " doesnot exist." << endl;
        return -1;
    }
    char cmd[256];
    snprintf(cmd, 256, "find %s/*/* -type d  -exec rm -rf {} \\; 2>/dev/null", path.c_str());
    return system(cmd);
}

string gen_uuid(int length, int num)
{
    if (length < 5) return "too short";
    random_device rd;
    mt19937 gen(rd());
    uniform_int_distribution<> dis(0, 15);

    stringstream ss;
    length -= 4;
    for (size_t i = 0; i < length; ++i) {
        ss << std::hex << std::setw(1) << std::setfill('0') << dis(gen);
    }
    num %= 0x10000;
    ss << std::setw(4) << std::setfill('0') << num;

    return ss.str();
}

int rectifyLR_entry(unsigned char *imglP, unsigned char *imgrP,
        unsigned char *imgLrP, unsigned char *imgRrP, int group)
{
    cv::Mat imgl(cv::Size2d(gImgWidth, gImgHeight), CV_8UC3, imglP);
    cv::Mat imgr(cv::Size2d(gImgWidth, gImgHeight), CV_8UC3, imgrP);
    cv::Mat imgLr(cv::Size2d(gImgWidth, gImgHeight), CV_8UC3, imgLrP);
    cv::Mat imgRr(cv::Size2d(gImgWidth, gImgHeight), CV_8UC3, imgRrP);

    return rectifyLR(imgl, imgr, imgLr, imgRr, group);
}

int wpp_recg_wood_contour(cv::Mat img, vector<WOOD> &woods)
{
    int ret = 0;
    zlog_debug(this_zc, "start.");

    ret = doInferenceWood(img, woods);
    if (ret) return ret;
    if (gJsonImg) {
        vector<unsigned char> buff;
        cv::imencode(".jpg", img, buff);
        auto *enc_msg = reinterpret_cast<unsigned char *>(buff.data());
        encoded_img = base64_encode(enc_msg, buff.size());
    }
    zlog_debug(this_zc, "end.");
    return 0;
}

int curlDownloadconfigFile(const char *xml_url, const char *spath)
{
    zlog_debug(this_zc, "start: %s", xml_url);
    CURL *curl = curl_easy_init();
    FILE *fp;
    CURLcode res;

    if (curl) {
        fp = fopen(spath, "wb");
        if (!fp) {
            gcode = WPP_ERR_WRITE_FILE;
            gerror = "write file failed.";
            return gcode;
        }
        zlog_debug(this_zc, "save calib to %s", spath);
        curl_easy_setopt(curl, CURLOPT_URL, xml_url);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, NULL);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, fp);
        res = curl_easy_perform(curl);
        if (res != CURLE_OK) {
            zlog_error(this_zc, "curl_easy_perform failed %d, %s", res, xml_url);
            gcode = WPP_ERR_NO_CPF;
            gerror = "cpf is not exist.";
            return gcode;
        }
        long retcode = 0;
        res = curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &retcode);
        if ((CURLE_OK == res) && retcode != 200) {
            zlog_error(this_zc, "curl_easy_getinfo failed %ld, %s", retcode, xml_url);
            gcode = WPP_ERR_NO_CPF;
            gerror = "cpf is not exist.";
            return gcode;
        }
        curl_easy_cleanup(curl);
        fclose(fp);
    }
    zlog_debug(this_zc, "end.");
    return 0;
}

int get_depth_para(string cfile, int group)
{
    int ret = 0;
    if (group < 1) {
        zlog_error(this_zc, "bad group input %d", group);
        return WPP_ERR_MAX;
    }
    group--;
    int calib_size = g_calibSs.size();
    if (group == calib_size) {
        zlog_info(this_zc, "add a new calib file %d:%s", group + 1, cfile.c_str());
        g_calibSs.push_back(cfile);
        string calibfilepath = "./config/" + to_string(group+1) + ".xml";
        ret = curlDownloadconfigFile(cfile.c_str(), calibfilepath.c_str());
        if (ret) return ret;

        float depthpara = getdepthpa(calibfilepath);
        // zlog_debug(this_zc, "depthpara is %f", depthpara);
        g_depthpara.push_back(depthpara);
    }
    else if (group > calib_size) {
        zlog_error(this_zc, "bad group input %d", group);
        return WPP_ERR_MAX;
    }
    return ret;
}

void get_depth_para_all(int groups)
{
    /* demo3
    for (int i = 0; i < 6; i++) { // fix 6 calib files
        string calib = "calib" + to_string(i+1) + to_string(i+2) + ".xml";
        float depthpara = getdepthpa(calib);
        g_depthpara.push_back(depthpara);
    }
    */
    // demo4
    for (int i = 0; i < groups; i++) { // fix 6 calib files
        string calib = "calib" + to_string(i+1) + to_string(i+2) + ".xml";
        // string calib = "1m40cm/calib" + to_string(i+1) + to_string(i+2) + ".xml";
        float depthpara = getdepthpa(calib);
        g_depthpara.push_back(depthpara);
    }
}

int wpp_rectify(Mat &imgL, Mat &imgR, Mat &imgLr, Mat &imgRr, int group)
{
    return rectifyLR_entry(imgL.data, imgR.data, imgLr.data, imgRr.data, group);
}

int wpp_get_depth(Mat &imgL, Mat &imgR, string cfile, int group, float *depth)
{
    zlog_debug(this_zc, "start.");
    float depthpara = g_depthpara[group - 1];
    return doGetDepth(imgL, imgR, depthpara, depth);
}
int wpp_calc_diam(vector<WOOD> &woods, int group, float *dm)
{
    int ret = 0;
    ret = calcLogPlane(woods, group, dm, DEPTH_NEXT_INPUT_W, DEPTH_NEXT_INPUT_H,
            gImgWidth, gImgHeight);
    if (ret) return ret;
    ret = calc_short_diam(woods);
    return ret;
}

int gen_cont(string datasetDir, string subDir, int cams, bool &clear_flag)
{
    string cur_dir = datasetDir + subDir;
    clear_flag = false;
    for (int i = 0; i < cams - 1; i++) {
        g_img_names = cur_dir + to_string(i+1) + to_string(i+2) + "/";
        cout << "gen conts in " << g_img_names << endl;
        Mat img = imread(g_img_names + "rl.jpg");
        if (img.empty()) {
            zlog_error(this_zc, "Could not open %srl.jpg", g_img_names.c_str());
            gcode = WPP_ERR_NO_RECTIFY_IMG;
            gerror = "No rectified image";
            return gcode;
        }
        vector<WOOD> woods;
        wpp_recg_wood_contour(img, woods);
        string contpath = g_img_names + "c.json";
        Json::Value c_json, c_woods, c_points;
        int wc = woods.size();
        if(std::stoi(subDir) > 9 && i == 2 && wc < 10) {
            clear_flag = true;
            return 0;
        }

        for (int k = 0; k < wc; k++) {
            WOOD *wp = &woods[k];
            c_woods.clear();
            c_points.clear();
            int nSize = wp->wood_points_uv.size();
            for (int ii = 0; ii < nSize; ii++) {
                Json::Value info;
                info.append(int(wp->wood_points_uv[ii].x));
                info.append(int(wp->wood_points_uv[ii].y));
                c_points.append(info);
            }
            c_woods["index"] = k + 1;
            c_woods["points_uv"] = c_points;
            c_json.append(c_woods);
        }
        ofstream fout;
        fout.open(contpath.c_str());
        assert(fout.is_open());
        string con_out = c_json.toStyledString();
        fout << con_out << endl;
        fout.close();
    }
    return 0;
}

int gen_conts(string base_dir, int groups, int cams)
{
    int i, j;
    for (i = 1; i < groups + 1; i++)
        for (j = 1; j < cams; j++) {
            string dir = base_dir + to_string(i) + "/" + to_string(j) + to_string(j+1) + "/";
            Mat img = imread(dir + "rl.jpg");
            vector<WOOD> woods;
            wpp_recg_wood_contour(img, woods);
            string contpath = dir + "c.json";
            Json::Value c_json, c_woods, c_points;
            int wc = woods.size();
            for (int k = 0; k < wc; k++) {
                WOOD *wp = &woods[k];
                c_woods.clear();
                c_points.clear();
                int nSize = wp->wood_points_uv.size();
                for (int ii = 0; ii < nSize; ii++) {
                    Json::Value info;
                    info.append(int(wp->wood_points_uv[ii].x));
                    info.append(int(wp->wood_points_uv[ii].y));
                    c_points.append(info);
                }
                c_woods["index"] = k + 1;
                c_woods["points_uv"] = c_points;
                c_json.append(c_woods);
            }
            ofstream fout;
            fout.open(contpath.c_str());
            assert(fout.is_open());
            string con_out = c_json.toStyledString();
            fout << con_out << endl;
            fout.close();
        }
    return 0;
}

int gen_depth(string base_dir, int groupID, int cams)
{
    char cmd[256];
    snprintf(cmd, 256, "./genDepth.sh %s %d %d", base_dir.c_str(), groupID, cams);
    zlog_debug(this_zc, "python call: %s", cmd);
    return system(cmd);
}

int gen_depth2(string base_dir, string prevSubDir, string subDir, int cams,
        int width, int height)
{
    char cmd[256];
    snprintf(cmd, 256, "./genDepth2.sh %s %s %s %d %d %d", base_dir.c_str(),
            prevSubDir.empty() ? "NULL" : prevSubDir.c_str(), subDir.c_str(),
            cams, width, height);
    zlog_debug(this_zc, "python call: %s", cmd);
    return system(cmd);
}

int draw_cont()
{
    // 打开JSON文件并读取内容
    ifstream file("points.json");

    if (!file) {
        cerr << "Failed to open file: " << endl;
        return 1;
    }

    string jsonStr((istreambuf_iterator<char>(file)), istreambuf_iterator<char>());
    Json::Value root;
    Json::CharReaderBuilder readerBuilder;
    Json::CharReader* reader = readerBuilder.newCharReader();
    string errs;
    bool success = reader->parse(jsonStr.c_str(), jsonStr.c_str() + jsonStr.length(), &root, &errs);
    delete reader;

    if (!success) {
        cerr << "Failed to parse JSON: " << errs << endl;
        return 1;
    }

    int i = 0;
    Mat img = imread("color_mask_merge.png");
    // 检查points_uv键是否存在并提取Point2f数组
    if (root.isMember("points_uv") && root["points_uv"].isArray()) {
        const Json::Value points_uv = root["points_uv"];
        vector<vector<Point>> ps;
        for (const auto& pointVec : points_uv) {
            vector<vector<cv::Point>> contours;
            vector<cv::Point> contour;

            for (const auto& point : pointVec) {
                if (point.isArray() && point.size() == 2) {
                    Point point2;
                    point2.x = point[0].asInt();
                    point2.y = point[1].asInt();
                    contour.push_back(point2);
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            i++;
            contours.push_back(contour);
            cv::drawContours(img, contours, -1,
                    cv::Scalar(unet_r, unet_g, unet_b), unet_thickness);
        }
        cout << "uv: " << i << endl;
    } else {
        zlog_error(this_zc, "JSON does not contain 'points_uv' array.");
        return -1;
    }

    imwrite(WPP_DIR_RESULT "output_c.jpg", img);

    return 0;
}

int calc2(string output_dir)
{
    vector<WOOD> woods;
    // 打开JSON文件并读取内容
    ifstream file("input.json");

    if (!file) {
        cerr << "Failed to open file: " << endl;
        return 1;
    }

    string jsonStr((istreambuf_iterator<char>(file)), istreambuf_iterator<char>());
    Json::Value root;
    Json::CharReaderBuilder readerBuilder;
    Json::CharReader* reader = readerBuilder.newCharReader();
    string errs;
    bool success = reader->parse(jsonStr.c_str(), jsonStr.c_str() + jsonStr.length(), &root, &errs);
    delete reader;

    if (!success) {
        cerr << "Failed to parse JSON: " << errs << endl;
        return 1;
    }
    cout << "starting to trans" << endl;

    int i = 0;
    int woods_count = 0;
    // 检查points_xyz键是否存在并提取Point3f数组
    if (root.isMember("data") && root["data"].isArray()) {
        const Json::Value dataall = root["data"];
        for (const auto& pointVec : dataall) {
            WOOD wood;
            wood.wood_index = i++;
            for (const auto& point : pointVec["points_xyz"]) {
                if (point.isArray() && point.size() == 3) {
                    Point3f point3f;
                    point3f.x = point[0].asFloat();
                    point3f.y = point[1].asFloat();
                    point3f.z = point[2].asFloat();
                    wood.wood_points_3d.push_back(point3f);
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            // cout << "xyz done" << endl;
            for (const auto& point : pointVec["points_uv"]) {
                if (point.isArray() && point.size() == 2) {
                    Point2f point2f;
                    point2f.x = point[0].asFloat();
                    point2f.y = point[1].asFloat();
                    wood.wood_points_uv.push_back(point2f);
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            // cout << "uv done" << endl;
            for (const auto& point : pointVec["normal"]) {
                if (point.isArray() && point.size() == 3) {
                    wood.wood_normal.x = point[0].asFloat();
                    wood.wood_normal.y = point[1].asFloat();
                    wood.wood_normal.z = point[2].asFloat();
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            // cout << "normal done" << endl;
            woods.push_back(wood);
        }
        woods_count = woods.size();
        cout << "woods: " << woods_count << endl;
    } else {
        zlog_error(this_zc, "JSON does not contain 'points_xyz' array.");
        return -1;
    }

    int ret = calc_short_diam(woods);
    if (ret) return ret;

    /*
       Mat img = imread("color_mask_merge.png");
       Mat img_no_l = imread("color_mask_merge.png");
       Mat img_no_merge = imread("color_mask.png");
       Mat img_no_c = imread("color.png");
       Mat img_new_c = imread("color.png");
     */
    Mat img = imread("colorMerge.png");
    Mat img_no_l = imread("colorMerge.png");
    Mat img_no_merge = imread("colorGroup.png");
    Mat img_no_c = imread("color.png");
    Mat img_new_c = imread("color.png");
    Json::Value joutput;
    Json::Value jwoods;
    Json::Value joutput2;
    Json::Value jwoods2;
    int max_short = 0;
    int min_short = 1000;
    int baddata = 0;
    for (const auto& wood : woods) {
        if (wood.wood_min_dist == 0) {
            baddata++;
            zlog_error(this_zc, "bad data: index %d, total %d", wood.wood_index + 1, baddata);
            cout << "baddata: " << wood.wood_index + 1 << endl;
            continue;
        }
        Json::Value info;
        Json::Value info2;
        // cout << "min diam: " << wood.wood_min_dist << ", " << wood.wood_short_uv << endl;
        /*
           int cs = wood.wood_points_uv.size();
           if (wood.wood_max_dist / wood.wood_min_dist > 2) {
           cout << "index: " << wood.wood_index << endl;
           cout << "diams: " << wood.wood_min_dist << ", " << wood.wood_max_dist << endl;
           cout << "conts: " << wood.wood_points_uv.size() << endl;
           }
           else continue;*/
        line(img, wood.wood_short_uv[0], wood.wood_short_uv[1], Scalar(255, 0, 0), 2);
        line(img, wood.wood_long_uv[0], wood.wood_long_uv[1], Scalar(0, 255, 0), 3);
        info["index"] = wood.wood_index + 1 - baddata;
        info2["index"] = wood.wood_index + 1 - baddata;
        Point point(cvRound(wood.wood_bbox[0].x), cvRound(wood.wood_bbox[0].y));
        Point point1(cvRound(wood.wood_bbox[1].x), cvRound(wood.wood_bbox[1].y));

        // info["conf"] = wood.wood_conf;
        Json::Value integerArray(Json::arrayValue);

        integerArray.append(point.x);
        integerArray.append(point.y);
        integerArray.append(point1.x);
        integerArray.append(point1.y);
        info["rect"] = integerArray;

        Point ps(cvRound(wood.wood_short_uv[0].x), cvRound(wood.wood_short_uv[0].y));
        Point ps1(cvRound(wood.wood_short_uv[1].x), cvRound(wood.wood_short_uv[1].y));

        Json::Value shortArray(Json::arrayValue);
        shortArray.append(ps.x);
        shortArray.append(ps.y);
        shortArray.append(ps1.x);
        shortArray.append(ps1.y);
        info["min_diam"] = shortArray;
        int short_diam = round(wood.wood_min_dist * 1000);
        // int long_diam = round(wood.wood_max_dist * 1000);
        info["min_diam_len"] = short_diam;
        // putText(img, to_string(wood.wood_index) + "-" + to_string(short_diam) + "-" + to_string(long_diam),
        putText(img, to_string(wood.wood_index) + "-" + to_string(short_diam),
                Point(point.x + 5, (point.y + point1.y) / 2 + 5),
                cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0x00, 0xFF, 0x00), 2);
        if (short_diam > max_short) max_short = short_diam;
        if (short_diam < min_short) min_short = short_diam;
        /*
           if (short_diam > 180) rectangle(img, wood.wood_bbox[0], wood.wood_bbox[1], Scalar(0, 255, 255), 1);
           if (short_diam < 10) rectangle(img, wood.wood_bbox[0], wood.wood_bbox[1], Scalar(0, 255, 255), 1);
        */

        // draw cont
        vector<vector<cv::Point>> contours;
        vector<cv::Point> contour;
        Json::Value lm_points;

        for (const auto& point : wood.wood_points_uv) {
            Point point2;
            point2.x = round(point.x);
            point2.y = round(point.y);
            contour.push_back(point2);
            Json::Value lm_point;
            lm_point.append(point2.x);
            lm_point.append(point2.y);
            lm_points.append(lm_point);
        }
        info2["points"] = lm_points;
        contours.push_back(contour);
        cv::drawContours(img_new_c, contours, -1,
                cv::Scalar(unet_r, unet_g, unet_b), unet_thickness);
        cv::drawContours(img_new_c, contours, 0,
                cv::Scalar(0x58, 0xfe, 0xf8), cv::FILLED);
        /*
           line(img_new_c, wood.wood_short_uv[0], wood.wood_short_uv[1], Scalar(255, 0, 0), 2);
           line(img_new_c, wood.wood_long_uv[0], wood.wood_long_uv[1], Scalar(0, 255, 0), 3);
           putText(img_new_c, to_string(wood.wood_index) + "-" + to_string(short_diam) + "-" + to_string(long_diam),
           Point(point.x + 5, (point.y + point1.y) / 2 + 5),
           cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0x00, 0xFF, 0x00), 2);
         */

        jwoods.append(info);
        jwoods2.append(info2);
    }
    joutput["woods"] = jwoods;
    joutput["max_short"] = max_short;
    joutput["min_short"] = min_short;
    joutput["count"] = (int)woods.size() - baddata;

    ofstream fout;
    fout.open(output_dir + "output.json");
    assert(fout.is_open());
    string con_out = joutput.toStyledString();
    fout << con_out << endl;
    fout.close();

    joutput2["woods"] = jwoods2;

    ofstream fout2;
    fout2.open(output_dir + "output_points.json");
    assert(fout2.is_open());
    string con_out2 = joutput2.toStyledString();
    fout2 << con_out2 << endl;
    fout2.close();

    imwrite(output_dir + "output.jpg", img);
    imwrite(output_dir + "output_no_c.jpg", img_no_c);
    imwrite(output_dir + "output_no_l.jpg", img_no_l);
    imwrite(output_dir + "output_no_merge.jpg", img_no_merge);
    imwrite(output_dir + "output_new_c.jpg", img_new_c);

    return ret;
}

int read_points_json(string output_dir)
{
    vector<WOOD> woods;
    // 打开JSON文件并读取内容
    ifstream file("input_points.json");

    if (!file) {
        cerr << "Failed to open file: " << endl;
        return 1;
    }

    string jsonStr((istreambuf_iterator<char>(file)), istreambuf_iterator<char>());
    Json::Value root;
    Json::CharReaderBuilder readerBuilder;
    Json::CharReader* reader = readerBuilder.newCharReader();
    string errs;
    bool success = reader->parse(jsonStr.c_str(), jsonStr.c_str() + jsonStr.length(), &root, &errs);
    delete reader;

    if (!success) {
        cerr << "Failed to parse JSON: " << errs << endl;
        return 1;
    }

    int i = 0;
    int woods_count = 0;
    // 检查points_xyz键是否存在并提取Point3f数组
    if (root.isMember("points_xyz") && root["points_xyz"].isArray()) {
        const Json::Value points_xyz = root["points_xyz"];
        vector<vector<Point3f>> ps;
        for (const auto& pointVec : points_xyz) {
            WOOD wood;
            wood.wood_index = i;
            for (const auto& point : pointVec) {
                if (point.isArray() && point.size() == 3) {
                    Point3f point3f;
                    point3f.x = point[0].asFloat();
                    point3f.y = point[1].asFloat();
                    point3f.z = point[2].asFloat();
                    wood.wood_points_3d.push_back(point3f);
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            woods.push_back(wood);
            i++;
        }
        woods_count = woods.size();
        cout << "woods: " << woods_count << endl;
    } else {
        zlog_error(this_zc, "JSON does not contain 'points_xyz' array.");
        return -1;
    }

    i = 0;
    // 检查points_uv键是否存在并提取Point2f数组
    if (root.isMember("points_uv") && root["points_uv"].isArray()) {
        const Json::Value points_uv = root["points_uv"];
        vector<vector<Point2f>> ps;
        for (const auto& pointVec : points_uv) {
            for (const auto& point : pointVec) {
                if (point.isArray() && point.size() == 2) {
                    Point2f point2f;
                    point2f.x = point[0].asFloat();
                    point2f.y = point[1].asFloat();
                    woods[i].wood_points_uv.push_back(point2f);
                } else {
                    cerr << "Invalid point in JSON array." << endl;
                }
            }
            // 在这里使用pointVec进行进一步处理或输出结果...
            // cout << ps1.size() << endl;
            // ps.push_back(ps1);
            i++;
        }
        cout << "uv: " << i << endl;
    } else {
        zlog_error(this_zc, "JSON does not contain 'points_uv' array.");
        return -1;
    }

    i = 0;
    // 检查normals键是否存在并提取Point3f数组
    if (root.isMember("normals") && root["normals"].isArray()) {
        const Json::Value normals = root["normals"];
        vector<Point3f> ps;
        for (const auto& point : normals) {
            if (point.isArray() && point.size() == 3) {
                woods[i].wood_normal.x = point[0].asFloat();
                woods[i].wood_normal.y = point[1].asFloat();
                woods[i].wood_normal.z = point[2].asFloat();
            } else {
                cerr << "Invalid point in JSON array." << endl;
            }
            // 在这里使用pointVec进行进一步处理或输出结果...
            i++;
        }
        cout << "normals: " << i << endl;
    } else {
        zlog_error(this_zc, "JSON does not contain 'normals' array.");
        return -1;
    }
    return process_woods(woods, output_dir);
}

int process_woods(vector<WOOD> &woods, string output_dir)
{
    int ret = calc_short_diam(woods);
    if (ret) return ret;

    /*
    Mat img = imread("color_mask_merge.png");
    Mat img_no_l = imread("color_mask_merge.png");
    Mat img_no_merge = imread("color_mask.png");
    Mat img_no_c = imread("color.png");
    Mat img_new_c = imread("color.png");
    */
    Mat img = imread("colorMerge.png");
    Mat img_no_l, img_no_merge, img_no_c, img_new_c;
    if (gDebug == 1) {
        img_no_l = imread("colorMerge.png");
        img_no_merge = imread("colorGroup.png");
        img_no_c = imread("color.png");
        img_new_c = imread("color.png");
    }
    Json::Value joutput;
    Json::Value jwoods;
    Json::Value joutput2;
    Json::Value jwoods2;
    int max_short = 0;
    int min_short = 1000;
    int baddata = 0;
    for (const auto& wood : woods) {
        if (wood.wood_min_dist == 0) {
            baddata++;
            zlog_error(this_zc, "bad data: index %d, total %d", wood.wood_index + 1, baddata);
            cout << "baddata: " << wood.wood_index + 1 << endl;
            continue;
        }
        Json::Value info;
        Json::Value info2;
        // cout << "min diam: " << wood.wood_min_dist << ", " << wood.wood_short_uv << endl;
        /*
           int cs = wood.wood_points_uv.size();
           if (wood.wood_max_dist / wood.wood_min_dist > 2) {
           cout << "index: " << wood.wood_index << endl;
           cout << "diams: " << wood.wood_min_dist << ", " << wood.wood_max_dist << endl;
           cout << "conts: " << wood.wood_points_uv.size() << endl;
           }
           else continue;
         */
        line(img, wood.wood_short_uv[0], wood.wood_short_uv[1], Scalar(255, 0, 0), 2);
        // line(img, wood.wood_long_uv[0], wood.wood_long_uv[1], Scalar(0, 255, 0), 3);
        info["index"] = wood.wood_index + 1 - baddata;
        info2["index"] = wood.wood_index + 1 - baddata;
        Point point(cvRound(wood.wood_bbox[0].x), cvRound(wood.wood_bbox[0].y));
        Point point1(cvRound(wood.wood_bbox[1].x), cvRound(wood.wood_bbox[1].y));

        // info["conf"] = wood.wood_conf;
        Json::Value integerArray(Json::arrayValue);

        integerArray.append(point.x);
        integerArray.append(point.y);
        integerArray.append(point1.x);
        integerArray.append(point1.y);
        info["rect"] = integerArray;

        Point ps(cvRound(wood.wood_short_uv[0].x), cvRound(wood.wood_short_uv[0].y));
        Point ps1(cvRound(wood.wood_short_uv[1].x), cvRound(wood.wood_short_uv[1].y));

        Json::Value shortArray(Json::arrayValue);
        shortArray.append(ps.x);
        shortArray.append(ps.y);
        shortArray.append(ps1.x);
        shortArray.append(ps1.y);
        info["min_diam"] = shortArray;
        int short_diam = round(wood.wood_min_dist * 1000);
        // int long_diam = round(wood.wood_max_dist * 1000);
        info["min_diam_len"] = short_diam;
        // putText(img, to_string(wood.wood_index) + "-" + to_string(short_diam) + "-" + to_string(long_diam),
        putText(img, to_string(wood.wood_index) + "-" + to_string(short_diam),
                Point(point.x + 5, (point.y + point1.y) / 2 + 5),
                cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0x00, 0xFF, 0x00), 2);
        if (short_diam > max_short) max_short = short_diam;
        if (short_diam < min_short) min_short = short_diam;
        /*
        if (short_diam > 180) rectangle(img, wood.wood_bbox[0], wood.wood_bbox[1], Scalar(0, 255, 255), 1);
        if (short_diam < 10) rectangle(img, wood.wood_bbox[0], wood.wood_bbox[1], Scalar(0, 255, 255), 1);
         */

        if (gDebug == 1) {
            // draw cont
            vector<vector<cv::Point>> contours;
            vector<cv::Point> contour;
            Json::Value lm_points;

            for (const auto& point : wood.wood_points_uv) {
                Point point2;
                point2.x = round(point.x);
                point2.y = round(point.y);
                contour.push_back(point2);
                Json::Value lm_point;
                lm_point.append(point2.x);
                lm_point.append(point2.y);
                lm_points.append(lm_point);
            }
            info2["points"] = lm_points;
            contours.push_back(contour);
            cv::drawContours(img_new_c, contours, -1,
                    cv::Scalar(unet_r, unet_g, unet_b), unet_thickness);
            cv::drawContours(img_new_c, contours, 0,
                    cv::Scalar(0x58, 0xfe, 0xf8), cv::FILLED);
            /*
               line(img_new_c, wood.wood_short_uv[0], wood.wood_short_uv[1], Scalar(255, 0, 0), 2);
               line(img_new_c, wood.wood_long_uv[0], wood.wood_long_uv[1], Scalar(0, 255, 0), 3);
               putText(img_new_c, to_string(wood.wood_index) + "-" + to_string(short_diam) + "-" + to_string(long_diam),
               Point(point.x + 5, (point.y + point1.y) / 2 + 5),
               cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0x00, 0xFF, 0x00), 2);
             */
        }

        jwoods.append(info);
        jwoods2.append(info2);
    }
    joutput["woods"] = jwoods;
    joutput["max_short"] = max_short;
    joutput["min_short"] = min_short;
    joutput["count"] = (int)woods.size() - baddata;

    ofstream fout;
    fout.open(output_dir + "output.json");
    assert(fout.is_open());
    string con_out = joutput.toStyledString();
    fout << con_out << endl;
    fout.close();

    joutput2["woods"] = jwoods2;

    ofstream fout2;
    fout2.open(output_dir + "points.json");
    assert(fout2.is_open());
    string con_out2 = joutput2.toStyledString();
    fout2 << con_out2 << endl;
    fout2.close();

    imwrite(output_dir + "output.jpg", img);
    if (gDebug == 1) {
        imwrite(output_dir + "output_no_c.jpg", img_no_c);
        imwrite(output_dir + "output_no_l.jpg", img_no_l);
        imwrite(output_dir + "output_no_merge.jpg", img_no_merge);
        imwrite(output_dir + "output_new_c.jpg", img_new_c);
    }

    return ret;
}

int calcYaml(string output_dir)
{
    int ret;
    zlog_debug(this_zc, "start.");
    if (!exists("points.yaml")) {
        zlog_error(this_zc, "points.yaml doesnot exist.");
        cout << "points.yaml doesnot exist." << endl;
        return -1;
    }

    ret = system("bash transPoints.sh");
    if (ret) {
        zlog_error(this_zc, "trans points.yaml failed.");
        cout << "trans points.yaml failed." << endl;
        return -2;
    }
    string save_rz = "bash save_rz.sh " + output_dir;
    ret = system(save_rz.c_str());
    return read_points_json(output_dir);
}

int calcYaml(vector<WOOD> &woods, string output_dir)
{
    zlog_debug(this_zc, "start.");
    if (gDebug == 1) {
        string save_rz = "bash save_rz.sh " + output_dir;
        int ret = system(save_rz.c_str());
        if (ret)
            zlog_error(this_zc, "save_rz failed %d", ret);
    }

    return process_woods(woods, output_dir);
}
