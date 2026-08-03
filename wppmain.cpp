#include <unistd.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <chrono>
#include <cmath>
#include <sys/stat.h>
#include <dirent.h>

#include <mqtt/async_client.h>

#include "utile.h"

#include "wpp_api.h"
#include "wpp_calib.h"
#include "wpp.h"

using namespace std;
using namespace cv;

#define WPP_VERSION         "0.7.0"

#define SET_CONFIG_INT(NAME, VAR) \
    if (root.isMember(NAME)) VAR = root[NAME].asInt();
#define SET_CONFIG_FLOAT(NAME, VAR) \
    if (root.isMember(NAME)) VAR = root[NAME].asFloat();

int widthAPI;
int heightAPI;
int dwAPI;
int dhAPI;
float minDAPI;
float maxDAPI;
int minMatchAPI;
int minFitAPI;
int chesswAPI;
int chesshAPI;
float squreAPI;

struct MqttMessage {
    string wagonId;
    string datasetDir;
    string calibDir;
    string resultDir;
    vector<string> imgNames;
    bool isDone;
    uchar group;
    int taskId;
    /*
    uchar minMatch;
    uchar minFit;
    short width;
    short height;
    short dw;
    short dh;
    float minD;
    float maxD;
    */
};
queue<MqttMessage> custom_queue;
int g_last_task = 0;

struct wppRecord {
    string wagonId;
    string result;
    uchar group;
    uchar groups;
    ushort index;
    int code;
};
vector<wppRecord> gDoneRecord, gErrRecord;
wppRecord gCurRecord;
bool wppsCalcing = false;

zlog_category_t *this_zc;
int system_ret;

extern int gImgWidth;
extern int gImgHeight;

std::string strServeraddr;
std::string strServerclientid;
string guuid;
int gcode;
string gerror;

vector<WOOD> g_woods;

Json::Value returnInfoArrayObverse;

size_t writeData(char *ptr, size_t size, size_t nmemb, void *userdata) {
    std::vector<uchar> *stream = (std::vector<uchar> *)userdata;
    size_t count = size * nmemb;
    stream->insert(stream->end(), ptr, ptr + count);
    return count;
}

static void wpp_send_calib_res(mqtt::async_client &cli)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["uuid"] = guuid;
    Info["code"] = gcode;
    Info["error"] = gerror;
    Json::Value data;
    Info["data"] = data;

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_CALIB_RES, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_calib_res(mqtt::async_client &cli, vector<int> cameras,
        string calibDir, vector<string> calibFiles)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["uuid"] = guuid;
    Info["code"] = 0;
    Info["error"] = "";
    Json::Value data;
    Json::Value cams(Json::arrayValue);
    for (int i: cameras)
        cams.append(i);
    data["camera"] = cams;
    data["calibDir"] = calibDir;
    data["calib"] = calibFiles[0];
    data["calib1"] = calibFiles[1];
    Info["data"] = data;

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_CALIB_RES, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_calib_verify_res(mqtt::async_client &cli)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["uuid"] = guuid;
    Info["code"] = gcode;
    Info["error"] = gerror;
    Json::Value data;
    Info["data"] = data;

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_CA_CH_RES, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_calib_verify_res(mqtt::async_client &cli, vector<int> cameras,
        int count, vector<float> &means, vector<float> &maxs, vector<float> &threshes)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["uuid"] = guuid;
    Info["code"] = 0;
    Info["error"] = "";
    Json::Value data;
    Json::Value cams(Json::arrayValue);
    for (int i: cameras)
        cams.append(i);
    data["camera"] = cams;
    Json::Value errors(Json::arrayValue);
    for (int i = 0; i < count; i++) {
        Json::Value error1;
        error1["case"] = i;
        error1["mean_err"] = means[i * 2];
        error1["max_err"] = maxs[i * 2];
        error1["err_thresh"] = threshes[i * 2];
        error1["mean_err1"] = means[i * 2 + 1];
        error1["max_err1"] = maxs[i * 2 + 1];
        error1["err_thresh1"] = threshes[i * 2 + 1];
        errors.append(error1);
    }
    data["err_stats"] = errors;
    data["nDataset"] = count;
    Info["data"] = data;

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_CA_CH_RES, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_result_error(mqtt::async_client &cli, wppRecord wp, string topic)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["uuid"] = "";
    Info["code"] = wp.code;
    Info["error"] = wp.result;
    Json::Value data;
    data["wagonId"] = wp.wagonId;
    data["group"] = wp.group;
    Info["data"] = data;

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(topic, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_result(mqtt::async_client &cli, string uuid, string wagon)
{
    Json::Value Info;
    Json::FastWriter writer;
    wppRecord wp;
    bool found = false;

    Info["uuid"] = uuid;
    for (auto wr : gDoneRecord) {
        if (wr.wagonId == wagon) {
            wp = wr;
            found = true;
            zlog_debug(this_zc, "found %s", wr.result.c_str());
            break;
        }
    }
    if (found) {
        Info["code"] = 0;
        Info["error"] = "";
        Json::Value data;
        data["wagonId"] = wp.wagonId;
        data["resultDir"] = wp.result;
        zlog_debug(this_zc, "save %s", wp.result.c_str());
        data["resImage1"] = "output.jpg";
        data["resImage2"] = "output_no_c.jpg";
        data["resImage3"] = "output_no_l.jpg";
        data["resImage4"] = "output_new_c.jpg";
        data["resImage5"] = "output_no_merge.jpg";
        data["resJson"] = "output.json";
        data["resPoints"] = "points.json";
        Info["data"] = data;
    }
    else {
        for (auto wr : gErrRecord) {
            if (wr.wagonId == wagon) {
                wp = wr;
                found = true;
                break;
            }
        }
        if (found) {
            Info["code"] = wp.code;
            Info["error"] = wp.result;
        }
        else {
            Info["code"] = WPP_ERR_NOT_EXIST;
            Info["error"] = "No such record.";
        }
    }

    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_RESP, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_mqtt_param_error(mqtt::async_client &cli, string wagonId, string topic)
{
    wppRecord wr;
    wr.wagonId = wagonId;
    wr.code = gcode;
    wr.result = gerror;
    wpp_send_result_error(cli, wr, topic);
}

static void wpp_send_state(mqtt::async_client &cli)
{
    Json::Value Info;
    Json::FastWriter writer;

    if (wppsCalcing) {
        Info["calc"] = 1;
        Info["wagonId"] = gCurRecord.wagonId;
        Info["group"] = gCurRecord.group;
        Info["groups"] = gCurRecord.groups;
    }
    else
        Info["calc"] = 0;
    Info["count"] = gCurRecord.index;
    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_WPP_STATE_RES, retstr.c_str(), retstr.length(), 0, false);
}

static void wpp_send_version(mqtt::async_client &cli)
{
    Json::Value Info;
    Json::FastWriter writer;

    Info["ver"] = WPP_VERSION;
    std::string retstr = writer.write(Info);
    zlog_debug(this_zc, "send mqtt msg: %s", retstr.c_str());
    cli.publish(TOPIC_GET_VER_RES, retstr.c_str(), retstr.length(), 0, false);
}

static int calc_one(mqtt::async_client &cli, MqttMessage m, bool &clear_flag)
{
    zlog_debug(this_zc, "start.");
    // zlog_debug(this_zc, "%d", m.group);
    // std::this_thread::sleep_for(std::chrono::milliseconds(25000));
    // return 0;
    auto calc_start = std::chrono::system_clock::now();
    string subDir = to_string(m.group) + "/";
    try
    {
        zlog_debug(this_zc, "Running in %s%s", m.datasetDir.c_str(), subDir.c_str());
        printf("rectify in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "rectify...");
        rectify_(m.datasetDir, subDir, widthAPI, heightAPI,
                m.imgNames, DEFUALT_N_THREADS, m.calibDir);
    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_RECTIFY;
        goto bad;
    }

    {
        printf("gen conts in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "gen conts...");
        gcode = gen_cont(m.datasetDir, subDir, m.imgNames.size(), clear_flag);
        if (gcode)
            goto bad;
    }
#if 0
    try
    {
        printf("genDetph in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "genDetph...");
        gen_depth(m.datasetDir, m.group, m.imgNames.size());
    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_GEN_DEPTH;
        goto bad;
    }
    try
    {
        printf("createCloud in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "createCloud...");
        createCloud(m.datasetDir, subDir, m.imgNames,
                minDAPI, maxDAPI, DEFUALT_N_THREADS, m.calibDir);
    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_CREATECLOUD;
        goto bad;
    }
    try
    {
        printf("match in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "match...");

        string prevSubDir;
        if (m.group > 1) prevSubDir = to_string(m.group - 1) + "/";
        match(m.datasetDir, prevSubDir, subDir, m.imgNames,
                widthAPI, heightAPI, dwAPI, dhAPI,
                minDAPI, maxDAPI, minMatchAPI, minFitAPI, m.calibDir);
    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_MATCH;
        goto bad;
    }
    try
    {
        printf("transCloud in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "transCloud...");
        transCloud(m.datasetDir, subDir, m.imgNames,
                dwAPI, dhAPI, DEFUALT_N_THREADS, m.calibDir);

    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_TRANSCLOUD;
    }
#endif
    try
    {
        string prevSubDir;
        if (m.group > 1) prevSubDir = to_string(m.group - 1) + "/";
        printf("pyProcessGroup in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "pyProcessGroup...");
        // pyProcessGroup(m.datasetDir, prevSubDir, subDir, m.imgNames.size(), dwAPI, dhAPI);
        gen_depth2(m.datasetDir, prevSubDir, subDir, m.imgNames.size(), dwAPI, dhAPI);

        printf("processGroup in %s%s\n", m.datasetDir.c_str(), subDir.c_str());
        zlog_debug(this_zc, "processGroup...");
        processGroup_(m.datasetDir, prevSubDir, subDir, m.imgNames,
                widthAPI, heightAPI, dwAPI, dhAPI, minDAPI, maxDAPI,
                minMatchAPI, minFitAPI, DEFUALT_N_THREADS, 1, m.calibDir, gDebug);
    }
    catch (const std::exception &e)
    {
        gerror = e.what();
        zlog_error(this_zc, "catch exception %s", gerror.c_str());
        gcode = WPP_ERR_API_TRANSCLOUD;
    }

bad:
    if (gcode) {
        wppRecord wr;
        wr.wagonId = m.wagonId;
        wr.code = gcode;
        wr.result = gerror;
        wr.group = m.group;
        wpp_send_result_error(cli, wr, TOPIC_WPP_ERR);
    }

    auto calc_end = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Calc one %d: %ldms", m.group,
            std::chrono::duration_cast<std::chrono::milliseconds>(calc_end - calc_start).count());
    zlog_debug(this_zc, "end.");
    return gcode;
}

static int calc_all(mqtt::async_client &cli, MqttMessage m)
{
    zlog_debug(this_zc, "start.");
    // zlog_debug(this_zc, "%d", m.group);
    // std::this_thread::sleep_for(std::chrono::milliseconds(25000));
    // return 0;
    auto calc_start = std::chrono::system_clock::now();
    int rc = 0;
    wppRecord wr;
    wr.wagonId = m.wagonId;
    wr.index = gDoneRecord.size();
    wr.groups = m.group;
    try
    {
        vector<string> subDirs;
        for (int i = 0; i < m.group; i++)
            subDirs.push_back(to_string(i+1) + "/");
        printf("mergeCloud in %s\n", m.datasetDir.c_str());
        zlog_debug(this_zc, "mergeCloud in %s", m.datasetDir.c_str());
        vector<WOOD> woods;
        merge_(m.datasetDir, subDirs, m.imgNames, widthAPI, heightAPI,
                dwAPI, dhAPI, DEFUALT_N_THREADS, woods, m.calibDir, gDebug);
        string cmd = "mkdir -p " + m.resultDir;
        system_ret = system(cmd.c_str());
        rc = calcYaml(woods, m.resultDir);
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        gcode = WPP_ERR_API_PROCESSGROUP;
        gerror = "CALL API FAILED: mergeCloud";
        wr.code = gcode;
        wr.result = gerror;
        gErrRecord.push_back(wr);
        wpp_send_result_error(cli, wr, TOPIC_WPP_RESP);
        return gcode;
    }
    if (rc) {
        wr.code = gcode;
        wr.result = gerror;
        gErrRecord.push_back(wr);
        wpp_send_result_error(cli, wr, TOPIC_WPP_RESP);
    }
    else {
        wr.code = 0;
        wr.result = m.resultDir;
        zlog_debug(this_zc, "calc_all save result to %s", wr.result.c_str());
        gDoneRecord.push_back(wr);
        wpp_send_result(cli, "", m.wagonId);
    }

    auto calc_end = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Calc all: %ldms",
            std::chrono::duration_cast<std::chrono::milliseconds>(calc_end - calc_start).count());
    zlog_debug(this_zc, "end.");
    return rc;
}


bool read_json(string path, Json::Value &root)
{
    ifstream file(path);
    stringstream buffer;
    buffer << file.rdbuf();
    string fileContent = buffer.str();

    Json::Reader reader;
    return reader.parse(fileContent, root);
}

string get_crash_filename(string s, int index)
{
    stringstream ss;
    ss << DEF_DUMPS_DIR << s;
    if (index == -1) {
        ss << "crash.json";
    }
    else {
        index %= 1000000;
        ss << std::setw(6) << std::setfill('0') << index << ".json";
    }
    return ss.str();
}

string get_task_filename(const string& directory, int index)
{
    stringstream ss;
    ss << directory;
    index %= 1000000;
    ss << std::setw(6) << std::setfill('0') << index << ".json";

    return ss.str();
}

void save_task(Json::Value &root)
{
    // save taskId.json
    int lastId = root["taskId"].asInt();
    string filename = get_task_filename(DEF_TASKS_DIR, lastId);
    ofstream fout;
    fout.open(filename);
    assert(fout.is_open());
    string con_out = root.toStyledString();
    fout << con_out << endl;
    fout.close();

    // save last
    std::ofstream file(DEF_TASK_LAST);

    if (file.is_open()) {
        file << lastId;
        file.close();
    }
    zlog_debug(this_zc, "add %s, update last to %d", filename.c_str(), lastId);
}

int parse_task(string path, MqttMessage &m)
{
    Json::Value j;
    if (!read_json(path, j)) {
        zlog_error(this_zc, "parse %s failed", path.c_str());
        return -1;
    }
    m.wagonId = j["wagonId"].asString();
    m.datasetDir = j["datasetDir"].asString() + "/";
    m.calibDir = j["calibDir"].asString() + "/";;
    m.resultDir = j["resultDir"].asString() + "/";
    for (const auto& value : j["imgNames"]) {
        string str = value.asString();
        if (str.empty()) {
            gcode = WPP_ERR_PARSE_TASK_ERR;
            gerror = "imgNames";
            return gcode;
        }
        m.imgNames.push_back(str);
    }
    m.taskId = j["taskId"].asInt();
    m.isDone = j["isDone"].asBool();
    if (m.isDone)
        m.group = j["groups"].asInt();
    else
        m.group = j["group"].asInt();

    return 0;
}

void set_op_task(int id)
{
    string cur = get_task_filename(DEF_TASKS_DIR, id);
    rename(cur.c_str(), DEF_TASK_OPING);
    // remove(DEF_TASK_DONE);
}

void del_op_task(int id)
{
    remove(DEF_TASK_OPING);
    char cmd[128];
    sprintf(cmd, "echo -n %d > %s", id, DEF_TASK_DONE);
    system_ret = system(cmd);
}

class action_listener : public virtual mqtt::iaction_listener {
    std::string name_;

    void on_failure(const mqtt::token &tok) override {
        if (tok.get_message_id() != 0)
            zlog_info(this_zc, "for token: [%d]", tok.get_message_id());
    }

    void on_success(const mqtt::token &tok) override {
        if (tok.get_message_id() != 0)
            zlog_info(this_zc, "for token: [%d]", tok.get_message_id());
        auto top = tok.get_topics();
        if (top && !top->empty())
            zlog_info(this_zc, "token topic: %s", (*top)[0].c_str());
        zlog_info(this_zc, " == init completed====");
    }

    public:
    action_listener(const std::string &name) : name_(name) {}
};

class callback : public virtual mqtt::callback,
    public virtual mqtt::iaction_listener
{
    int nretry_;
    mqtt::async_client &cli_;
    mqtt::connect_options &connOpts_;
    action_listener subListener_;
    void reconnect() {
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
        try {
            cli_.connect(connOpts_, nullptr, *this);
        } catch (const mqtt::exception &exc) {
            std::cerr << "Error: " << exc.what() << std::endl;
            exit(1);
        }
    }

    void on_failure(const mqtt::token &tok) override {
        zlog_error(this_zc, "Connection attempt failed");

        if (++nretry_ > N_RETRY_ATTEMPTS) exit(1);
        reconnect();
    }

    void on_success(const mqtt::token &tok) override {}
    static void sendHeartAlert(mqtt::async_client &clinew_) {
        zlog_info(this_zc, " == sendHeartAlert started====");
        while (true) {
            std ::this_thread::sleep_for(std ::chrono::seconds(5));  // 5s
        }
    }

    static void consumerThread(mqtt::async_client &clinew_) {
        zlog_info(this_zc, " == consumerThread started====");

        bool clear_flag = false;
        uchar end_group = 30;
        while (true) {
            if (!custom_queue.empty()) {
                wppsCalcing = true;
                MqttMessage messager = custom_queue.front();
                set_op_task(messager.taskId);
                int ret;
                gCurRecord.wagonId = messager.wagonId;
                gCurRecord.index++;
                if (messager.isDone) {
                    messager.group = std::min(end_group, messager.group);
                    gCurRecord.groups = messager.group;
                    gCurRecord.group = 0;
                    ret = calc_all(clinew_, messager);
                    for (const auto r : gDoneRecord)
                        zlog_debug(this_zc, "id: %s, index: %d", r.wagonId.c_str(), r.index);
                    custom_queue.pop();
                }
                else {
                    gCurRecord.group = messager.group;
                    gCurRecord.groups = 0;
                    ret = calc_one(clinew_, messager, clear_flag);
                    custom_queue.pop();
                    if (clear_flag){
                        end_group = messager.group - 1;
                        while (!custom_queue.empty() && !custom_queue.front().isDone){
                            custom_queue.pop();
                        }
                    }
                }
                zlog_info(this_zc, "%s return %d", messager.isDone?
                        "calc_all":"calc_one", ret);
                del_op_task(messager.taskId);
                wppsCalcing = false;
            }

            this_thread::sleep_for(chrono::milliseconds(500));
        }
    }
    void connected(const std::string &cause) override {
        std::thread t1(sendHeartAlert, std::ref(cli_));
        t1.detach();
        std::thread t2(consumerThread, std::ref(cli_));
        t2.detach();

        cli_.subscribe(TOPIC_WPP_ONE, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_ALL, QOS, nullptr, subListener_);
        cli_.subscribe("wyzl/wpp/group_all_new", QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_REQ, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_CALIB1, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_CALIB2, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_CLEAR, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_LOG_CLEAR, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_GET_VER, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_STATE, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_CALIB, QOS, nullptr, subListener_);
        cli_.subscribe(TOPIC_WPP_CA_CH, QOS, nullptr, subListener_);
    }

    void connection_lost(const std::string &cause) override {
        zlog_error(this_zc, "Connection lost");
        if (!cause.empty()) zlog_error(this_zc, "\tcause: %s", cause.c_str());

        zlog_info(this_zc, "Reconnecting...");
        nretry_ = 0;
        reconnect();
    }

    void message_arrived(mqtt::const_message_ptr msg) override {
        Json::Reader reader;
        Json::Value root;
        int rc = 0;
        zlog_debug(this_zc, "start.");

        if (reader.parse(msg->to_string(), root)) {
            zlog_debug(this_zc, "-------------reveive topic start ----------------");
            zlog_debug(this_zc, "new topic in: %s, string %s", msg->get_topic().c_str(),
                    msg->to_string().c_str());

            if (msg->get_topic() == TOPIC_WPP_ONE) {
                gcode = 0;
                gerror = "";
                // MqttMessage mqttmsg;
                // mqttmsg.isDone = false;
                // string str;

                // str = root["wagonId"].asString();
                // if (str.empty()) {
                //     gcode = WPP_ERR_MQTT_PRARM_ERR;
                //     gerror = "wagonId";
                //     return wpp_mqtt_param_error(cli_, "", TOPIC_WPP_ERR);
                // }
                // mqttmsg.wagonId = str;

                // str = root["datasetDir"].asString();
                // if (str.empty()) {
                //     gcode = WPP_ERR_MQTT_PRARM_ERR;
                //     gerror = "datasetDir";
                //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_ERR);
                // }
                // mqttmsg.datasetDir = str + "/";

                // str = root["calibDir"].asString();
                // if (str.empty()) {
                //     gcode = WPP_ERR_MQTT_PRARM_ERR;
                //     gerror = "calibDir";
                //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_ERR);
                // }
                // mqttmsg.calibDir = str + "/";

                // for (const auto& value : root["imgNames"]) {
                //     str = value.asString();
                //     if (str.empty()) {
                //         gcode = WPP_ERR_MQTT_PRARM_ERR;
                //         gerror = "imgNames";
                //         return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_ERR);
                //     }
                //     mqttmsg.imgNames.push_back(str);
                // }
                // if (mqttmsg.imgNames.empty()) {
                //     gcode = WPP_ERR_MQTT_PRARM_ERR;
                //     gerror = "imgNames";
                //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_ERR);
                // }

                // mqttmsg.group = root["group"].asInt();
                // if (mqttmsg.group < 1) {
                //     gcode = WPP_ERR_MQTT_PRARM_ERR;
                //     gerror = "group";
                //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_ERR);
                // }

                // SET_CONFIG_INT("width", widthAPI);
                // SET_CONFIG_INT("height", heightAPI);
                // SET_CONFIG_INT("dw", dwAPI);
                // SET_CONFIG_INT("dh", dhAPI);
                // SET_CONFIG_INT("minMatch", minMatchAPI);
                // SET_CONFIG_INT("minFit", minFitAPI);
                // SET_CONFIG_FLOAT("minD", minDAPI);
                // SET_CONFIG_FLOAT("maxD", maxDAPI);
                // std::string datasetDir = root.get("datasetDir", "").asString();
                // zlog_info(this_zc, "datasetDir  ==%s ", datasetDir);
                // // zlog_info(this_zc, "gBranch  ==%d ", gBranch;
                // printf("datasetDir in %s\n", datasetDir.c_str());
                // printf("gBranch in %d\n", gBranch);
                // // printf("result =$d",datasetDir.find("left") == std::string::npos);

                // if (gBranch == 1){
                //     printf("in gbranch 1");
                //     if (datasetDir.find("left") != std::string::npos) {
                //         printf("in gbranch left 1");
                //         custom_queue.push(mqttmsg);

                //     }
                // }
                // else if (gBranch == 2){
                //     printf("in gbranch 2");
                //     if (datasetDir.find("right") != std::string::npos) {
                //         printf("in gbranch right 2");
                //         g_last_task++;
                // root["taskId"] = g_last_task;
                // root["isDone"] = mqttmsg.isDone;
                // mqttmsg.taskId = g_last_task;
                // save_task(root);

                //         custom_queue.push(mqttmsg);
                //     }
                // }
                // else if (gBranch == 0)
                // {
                //     printf("in gbranch 0");
                //     g_last_task++;
                // root["taskId"] = g_last_task;
                // root["isDone"] = mqttmsg.isDone;
                // mqttmsg.taskId = g_last_task;
                // save_task(root);
                //     custom_queue.push(mqttmsg);

                // }
                
                
                
            } 
            // else if (msg->get_topic() == TOPIC_WPP_ALL) {
            //     // guuid = root["uuid"].asString();
            //     // gcode = 0;
            //     // gerror = "";
            //     // MqttMessage mqttmsg;
            //     // mqttmsg.isDone = true;
            //     // string str;

            //     // str = root["wagonId"].asString();
            //     // if (str.empty()) {
            //     //     gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //     gerror = "wagonId";
            //     //     return wpp_mqtt_param_error(cli_, "", TOPIC_WPP_RESP);
            //     // }
            //     // mqttmsg.wagonId = str;

            //     // str = root["datasetDir"].asString();
            //     // if (str.empty()) {
            //     //     gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //     gerror = "datasetDir";
            //     //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_RESP);
            //     // }
            //     // mqttmsg.datasetDir = str + "/";

            //     // if (root.isMember("resultDir"))
            //     //     mqttmsg.resultDir = root["resultDir"].asString() + "/";
            //     // else {
            //     //     mqttmsg.resultDir = mqttmsg.datasetDir;
            //     //     root["resultDir"] = mqttmsg.datasetDir;
            //     // }


            //     // str = root["calibDir"].asString();
            //     // if (str.empty()) {
            //     //     gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //     gerror = "calibDir";
            //     //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_RESP);
            //     // }
            //     // mqttmsg.calibDir = str + "/";

            //     // for (const auto& value : root["imgNames"]) {
            //     //     str = value.asString();
            //     //     if (str.empty()) {
            //     //         gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //         gerror = "imgNames";
            //     //         return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_RESP);
            //     //     }
            //     //     mqttmsg.imgNames.push_back(str);
            //     // }
            //     // if (mqttmsg.imgNames.empty()) {
            //     //     gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //     gerror = "imgNames";
            //     //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_RESP);
            //     // }

            //     // mqttmsg.group = root["groups"].asInt();
            //     // if (mqttmsg.group < 1) {
            //     //     gcode = WPP_ERR_MQTT_PRARM_ERR;
            //     //     gerror = "group";
            //     //     return wpp_mqtt_param_error(cli_, mqttmsg.wagonId, TOPIC_WPP_RESP);
            //     // }

            //     // SET_CONFIG_INT("width", widthAPI);
            //     // SET_CONFIG_INT("height", heightAPI);
            //     // SET_CONFIG_INT("dw", dwAPI);
            //     // SET_CONFIG_INT("dh", dhAPI);

            //     // g_last_task++;
            //     // root["taskId"] = g_last_task;
            //     // root["isDone"] = mqttmsg.isDone;
            //     // root["isDone"] = mqttmsg.isDone;

            //     // mqttmsg.taskId = g_last_task;
            //     // save_task(root);
            //     // custom_queue.push(mqttmsg);
            // } 
            else if (msg->get_topic() == TOPIC_WPP_ALL) {
                guuid = root["uuid"].asString();
                gcode = 0;
                gerror = "";
                
                string str;
            
                // 解析 wagonId
                str = root["wagonId"].asString();
                if (str.empty()) {
                    gcode = WPP_ERR_MQTT_PRARM_ERR;
                    gerror = "wagonId";
                    return wpp_mqtt_param_error(cli_, "", TOPIC_WPP_RESP);
                }
                string baseWagonId = str;
            
                // 解析 datasetDir
                str = root["datasetDir"].asString();
                if (str.empty()) {
                    gcode = WPP_ERR_MQTT_PRARM_ERR;
                    gerror = "datasetDir";
                    return wpp_mqtt_param_error(cli_, baseWagonId, TOPIC_WPP_RESP);
                }
                string baseDatasetDir = str + "/";
            
                // 解析 calibDir
                str = root["calibDir"].asString();
                if (str.empty()) {
                    gcode = WPP_ERR_MQTT_PRARM_ERR;
                    gerror = "calibDir";
                    return wpp_mqtt_param_error(cli_, baseWagonId, TOPIC_WPP_RESP);
                }
                string baseCalibDir = str + "/";
            
                // 解析 imgNames
                vector<string> imgNames;
                for (const auto& value : root["imgNames"]) {
                    str = value.asString();
                    if (str.empty()) {
                        gcode = WPP_ERR_MQTT_PRARM_ERR;
                        gerror = "imgNames";
                        return wpp_mqtt_param_error(cli_, baseWagonId, TOPIC_WPP_RESP);
                    }
                    imgNames.push_back(str);
                }
                if (imgNames.empty()) {
                    gcode = WPP_ERR_MQTT_PRARM_ERR;
                    gerror = "imgNames";
                    return wpp_mqtt_param_error(cli_, baseWagonId, TOPIC_WPP_RESP);
                }
            
                // 解析 groups
                int groups = root["groups"].asInt();
                if (groups < 1) {
                    gcode = WPP_ERR_MQTT_PRARM_ERR;
                    gerror = "groups";
                    return wpp_mqtt_param_error(cli_, baseWagonId, TOPIC_WPP_RESP);
                }
            
                // 设置全局参数
                SET_CONFIG_INT("width", widthAPI);
                SET_CONFIG_INT("height", heightAPI);
                SET_CONFIG_INT("dw", dwAPI);
                SET_CONFIG_INT("dh", dhAPI);
            
                // **循环处理 group，每个 group 生成一个任务**
                for (int group = 1; group <= groups; ++group) {
                    // for (const string& side : {"left", "right"}) {
                        MqttMessage mqttmsg;
                        mqttmsg.isDone = false;
                        mqttmsg.wagonId = baseWagonId ;
            
                        // 处理 datasetDir
                        string datasetDir = baseDatasetDir;
                        // size_t pos = datasetDir.find("right");
                        // if (side == "left" && pos != std::string::npos) {
                        //     datasetDir.replace(pos, 5, "left");
                        // }
                        mqttmsg.datasetDir = datasetDir;
            
                        // 处理 calibDir
                        string calibDir = baseCalibDir;
                        // pos = calibDir.find("right");
                        // if (side == "left" && pos != std::string::npos) {
                        //     calibDir.replace(pos, 5, "left");
                        // }
                        mqttmsg.calibDir = calibDir;
            
                        mqttmsg.imgNames = imgNames;
                        // mqttmsg.group = group;
                        mqttmsg.group = static_cast<unsigned char>(group);
            
                        // 生成唯一 taskId
                        g_last_task++;
                        mqttmsg.taskId = g_last_task;
            
                        // 保存任务信息
                        root["taskId"] = g_last_task;
                        root["isDone"] = mqttmsg.isDone;
                        save_task(root);
            
                        // 推送到任务队列
                        custom_queue.push(mqttmsg);
            
                        // 输出日志，符合 group_one 格式
                        cout << "已推送 group_one 任务到 custom_queue：" << endl;
                        cout << "param_value= {"
                             << "'wagonId': '" << mqttmsg.wagonId << "', "
                             << "'datasetDir': '" << mqttmsg.datasetDir << "', "
                             << "'group': " << static_cast<int>(mqttmsg.group) << ", "
                             << "'imgNames': [";
                        for (size_t i = 0; i < mqttmsg.imgNames.size(); ++i) {
                            cout << "'" << mqttmsg.imgNames[i] << "'";
                            if (i != mqttmsg.imgNames.size() - 1) cout << ", ";
                        }
                        cout << "], 'calibDir': '" << mqttmsg.calibDir << "'}" << endl;
                    // }
                }
            
                // **最后推送 `group_all` 任务**
                // for (const string& side : {"left", "right"}) {
                    MqttMessage mqttmsg;
                    mqttmsg.isDone = true;
                    mqttmsg.wagonId = baseWagonId;
            
                    // 处理 datasetDir
                    string datasetDir = baseDatasetDir;
                    // size_t pos = datasetDir.find("right");
                    // if (side == "left" && pos != std::string::npos) {
                    //     datasetDir.replace(pos, 5, "left");
                    // }
                    mqttmsg.datasetDir = datasetDir;
                    mqttmsg.resultDir = datasetDir;
            
                    // 处理 calibDir
                    string calibDir = baseCalibDir;
                    // pos = calibDir.find("right");
                    // if (side == "left" && pos != std::string::npos) {
                    //     calibDir.replace(pos, 5, "left");
                    // }
                    mqttmsg.calibDir = calibDir;
            
                    mqttmsg.imgNames = imgNames;
                    mqttmsg.group = groups;
            
                    // 生成唯一 taskId
                    g_last_task++;
                    mqttmsg.taskId = g_last_task;
            
                    // 保存任务信息
                    root["taskId"] = g_last_task;
                    root["isDone"] = mqttmsg.isDone;
                    save_task(root);
            
                    // 推送到任务队列
                    custom_queue.push(mqttmsg);
            
                    // 输出日志，符合 group_all 格式
                    cout << "已推送 group_all 任务到 custom_queue：" << endl;
                    // cout << "topic2 name " << side << " = wyzl/wpp/group_all" << endl;
                    cout << "param_value= {"
                         << "'wagonId': '" << mqttmsg.wagonId << "', "
                         << "'datasetDir': '" << mqttmsg.datasetDir << "', "
                         << "'groups': " << mqttmsg.group << ", "
                         << "'imgNames': [";
                    for (size_t i = 0; i < mqttmsg.imgNames.size(); ++i) {
                        cout << "'" << mqttmsg.imgNames[i] << "'";
                        if (i != mqttmsg.imgNames.size() - 1) cout << ", ";
                    }
                    cout << "], 'calibDir': '" << mqttmsg.calibDir << "'}" << endl;
                // }
            }else if (msg->get_topic() == TOPIC_WPP_CALIB2) {
                if (!custom_queue.empty()) {
                    zlog_error(this_zc, "Do not run calib when calculating");
                    return;
                }
                system_ret = system("rm -rf result/* data/*");
                guuid = root["uuid"].asString();
                gcode = 0;
                gerror = "";
                vector<string> datasetDir;
                for (const auto& value : root["datasetDir"])
                    datasetDir.push_back(value.asString());
                vector<string> calibFiles;
                for (const auto& value : root["calibFiles"])
                    calibFiles.push_back(value.asString());
                SET_CONFIG_INT("width", widthAPI);
                SET_CONFIG_INT("height", heightAPI);
                SET_CONFIG_INT("chessw", chesswAPI);
                SET_CONFIG_INT("chessh", chesshAPI);
                SET_CONFIG_FLOAT("squre", squreAPI);
                int camIndex = root["camera"].asInt();
                string cfName = WPP_DIR_CONFIG + to_string(camIndex) + ".xml";
                wpp_calib_stereo(root["nDataset"].asInt(), datasetDir, calibFiles,
                        camIndex, widthAPI, heightAPI,
                        chesswAPI, chesshAPI, squreAPI, cfName);
            } else if (msg->get_topic() == TOPIC_WPP_CALIB) {
                if (!custom_queue.empty()) {
                    zlog_error(this_zc, "Do not run calib when calculating");
                    return;
                }
                system_ret = system("rm -rf result/* data/*");
                guuid = root["uuid"].asString();
                gcode = 0;
                gerror = "";
                /*
                SET_CONFIG_INT("width", widthAPI);
                SET_CONFIG_INT("height", heightAPI);
                SET_CONFIG_INT("chessw", chesswAPI);
                SET_CONFIG_INT("chessh", chesshAPI);
                SET_CONFIG_FLOAT("squre", squreAPI);
                */

                vector<string> datasetDir;
                for (const auto& value : root["datasetDir"])
                    datasetDir.push_back(value.asString());
                int nDataset = root["nDataset"].asInt();
                string calibDir = root["calibDir"].asString();
                vector<int> cameras;
                for (const auto& value : root["camera"])
                    cameras.push_back(value.asInt());

                vector<string> cfNames;
                for (int i = 0; i < 3; i++) {
                    vector<int> n = {nDataset};
                    vector<string> d = {datasetDir[i]};
                    string cfName = calibDir + "/calib" + to_string(cameras[i]) + ".xml";
                    cfNames.push_back(cfName);
                    rc = wpp_calib_mono(n, d, cameras[i], widthAPI, heightAPI,
                            chesswAPI, chesshAPI, squreAPI, cfName);
                    if (rc) {
                        wpp_send_calib_res(cli_);
                        return;
                    }
                }

                vector<string> cf2Names;
                for (int i = 0; i < 2; i++) {
                    vector<string> d = {datasetDir[i], datasetDir[i+1]};
                    vector<string> calibFiles = {cfNames[i], cfNames[i+1]};
                    string cfName = calibDir + "/calib" + to_string(cameras[i])
                        + to_string(cameras[i+1]) + ".xml";
                    rc = wpp_calib_stereo(nDataset, d, calibFiles, cameras[i], widthAPI, heightAPI,
                            chesswAPI, chesshAPI, squreAPI, cfName);
                    if (rc) {
                        wpp_send_calib_res(cli_);
                        return;
                    }
                    cf2Names.push_back(cfName);
                }
                wpp_send_calib_res(cli_, cameras, calibDir, cf2Names);

            } else if (msg->get_topic() == TOPIC_WPP_CA_CH) {
                if (!custom_queue.empty()) {
                    zlog_error(this_zc, "Do not run calib when calculating");
                    return;
                }
                system_ret = system("rm -rf result/* data/*");
                guuid = root["uuid"].asString();
                gcode = 0;
                gerror = "";
                zlog_debug(this_zc, "Processing %s - %s", TOPIC_WPP_CA_CH, guuid.c_str());

                vector<float> means, maxs, threshes;
                vector<string> datasetDir;
                for (const auto& value : root["datasetDir"])
                    datasetDir.push_back(value.asString());
                int nDataset = root["nDataset"].asInt();
                string calibDir = root["calibDir"].asString();
                vector<int> cameras;
                for (const auto& value : root["camera"])
                    cameras.push_back(value.asInt());
                vector<string> calibFiles;
                for (const auto& value : root["calibFiles"])
                    calibFiles.push_back(value.asString());

                rc = wpp_calib_verify3(datasetDir, nDataset, cameras, calibFiles, means, maxs);
                if (rc) {
                    wpp_send_calib_verify_res(cli_);
                    return;
                }
                wpp_send_calib_verify_res(cli_, cameras, nDataset, means, maxs, threshes);

            } else if (msg->get_topic() == TOPIC_WPP_REQ) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                wpp_send_result(cli_, root["uuid"].asString(), root["wagonId"].asString());
            } else if (msg->get_topic() == TOPIC_WPP_STATE) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                wpp_send_state(cli_);
            } else if (msg->get_topic() == TOPIC_WPP_CLEAR) {
                system_ret = clear_mess(root["datasetDir"].asString());
            } else if (msg->get_topic() == TOPIC_LOG_CLEAR) {
                system_ret = system("> /var/log/wpp.log");
            } else if (msg->get_topic() == TOPIC_GET_VER) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                wpp_send_version(cli_);
            }
        }
    }

    void delivery_complete(mqtt::delivery_token_ptr token) override {}

    public:
    callback(mqtt::async_client &cli, mqtt::connect_options &connOpts)
        : nretry_(0),
        cli_(cli),
        connOpts_(connOpts),
        subListener_("Subscription") {}
};

int initMqtt()
{
    mqtt::async_client cli(strServeraddr, strServerclientid);
    mqtt::connect_options connOpts;
    mqtt::message willmsg(TOPIC_WPP_WILL, "", 1, true);
    mqtt::will_options will(willmsg);
    connOpts.set_will(will);
    connOpts.set_clean_session(false);
    callback cb(cli, connOpts);
    cli.set_callback(cb);
    try {
        cli.connect(connOpts, nullptr, cb);
    } catch (const mqtt::exception &exc) {
        zlog_error(this_zc, "ERROR: Unable to connect to MQTT server: %s",
                strServeraddr.c_str());
        return 1;
    }
    while (std::tolower(std::cin.get()) != 'q')
        std ::this_thread::sleep_for(std ::chrono::seconds(5));
    try {
        zlog_info(this_zc, "Disconnecting from the MQTT server...");
        cli.disconnect()->wait();
    } catch (const mqtt::exception &exc) {
        std::cerr << exc << std::endl;
        return 1;
    }
    return 0;
}
int loadTasks(const string& directory)
{
    struct stat info;
    if (stat(directory.c_str(), &info) == -1 || !(info.st_mode & S_IFDIR)) {
        zlog_info(this_zc, "%s doesnot exist, create it", directory.c_str());
        if (mkdir(directory.c_str(), 0755) == -1) {
            zlog_error(this_zc, "Failed to create dir %s", directory.c_str());
            return -1;
        }
        return 0;
    }
    if (stat(DEF_DUMPS_DIR, &info) == -1 || !(info.st_mode & S_IFDIR)) {
        zlog_info(this_zc, "%s doesnot exist, create it", DEF_DUMPS_DIR);
        if (mkdir(DEF_DUMPS_DIR, 0755) == -1) {
            zlog_error(this_zc, "Failed to create dir %s", DEF_DUMPS_DIR);
            return -1;
        }
    }

    // get cur time, YYYYMMDDHHMMSS
    auto now = chrono::system_clock::now();
    time_t now_c = chrono::system_clock::to_time_t(now);
    tm now_tm = *localtime(&now_c);
    stringstream ss;
    ss << put_time(&now_tm, "%Y%m%d%H%M%S");

    string opId, s_op = directory + WPP_TASK_OPING;
    int startIdx;
    bool need_del = false;
    if (!exists(s_op)) {
        zlog_info(this_zc, "No hanging task.");
        string s_done = directory + WPP_TASK_DONE;
        if (!exists(s_done)) {
            zlog_info(this_zc, "No pending tasks.");
            return system(WPP_TASK_CLEAR_CMD);
        }
        // get done idx
        std::ifstream file(s_done);

        if (file.is_open()) {
            file >> startIdx;
            file.close();
            zlog_info(this_zc, "add to mqtt from %d", startIdx);
            remove(s_done.c_str());
        } else {
            zlog_error(this_zc, "open %s failed", s_done.c_str());
            return system(WPP_TASK_CLEAR_CMD);
        }
    }
    else {
        Json::Value j_op;
        if (!read_json(s_op, j_op)) {
            zlog_error(this_zc, "parse operating file failed");
            return 0;
        }
        opId = j_op["wagonId"].asString();
        startIdx = j_op["taskId"].asInt();
        need_del = true;
        string crash_name = get_crash_filename(ss.str(), -1);
        rename(s_op.c_str(), crash_name.c_str());
    }

    int lastIdx, tasks = 0;
    string s_last = directory + WPP_TASK_LAST;
    if (!exists(s_last)) {
        zlog_info(this_zc, "No pending tasks.");
        return system(WPP_TASK_CLEAR_CMD);
    }
    else {
        // get last idx
        std::ifstream file(s_last);

        if (file.is_open()) {
            file >> lastIdx;
            file.close();
            zlog_info(this_zc, "add to mqtt last to %d", lastIdx);
        } else {
            zlog_error(this_zc, "open %s failed", s_last.c_str());
            return system(WPP_TASK_CLEAR_CMD);
        }
    }
    for (int i = startIdx + 1; i < lastIdx + 1; i++) {
        string filename = get_task_filename(directory, i);
        MqttMessage m;
        int ret = parse_task(filename, m);
        if (ret) {
            zlog_error(this_zc, "parse %s failed", filename.c_str());
            remove(filename.c_str());
            continue;
        }
        if (need_del) {
            if (m.wagonId == opId) {
                zlog_info(this_zc, "delete task %d, due to crash", i);
                // move to database
                string save_name = get_crash_filename(ss.str(), i);
                rename(filename.c_str(), save_name.c_str());
                // remove(filename.c_str());
                continue;
            }
        }
        zlog_info(this_zc, "add task %d group %d to custom_queue", i, m.group);
        custom_queue.push(m);
        tasks++;
    }

    if (tasks == 0) {
        zlog_info(this_zc, "No task added");
        return system(WPP_TASK_CLEAR_CMD);
    }
    return lastIdx;
}

void initConfig()
{
    cv::FileStorage fs("./config/wpp_config.yaml", cv::FileStorage::READ);
    fs["serveraddr"] >> strServeraddr;
    fs["serverclientid"] >> strServerclientid;
    fs["debug"] >> gDebug;
    fs["branch"] >> gBranch;
    fs["woodconf"] >> gWoodconf;

    // API params
    fs["width"] >> widthAPI;
    fs["height"] >> heightAPI;
    fs["dw"] >> dwAPI;
    fs["dh"] >> dhAPI;
    fs["minD"] >> minDAPI;
    fs["maxD"] >> maxDAPI;
    fs["minMatch"] >> minMatchAPI;
    fs["minFit"] >> minFitAPI;
    fs["chessw"] >> chesswAPI;
    fs["chessh"] >> chesshAPI;
    fs["squre"] >> squreAPI;

    // CALIB params
    fs["calibThresh"] >> gCalibThresh;

    // useless for wpps
    fs["lableme"] >> gLabelMe;
    fs["unet_r"] >> unet_r;
    fs["unet_g"] >> unet_g;
    fs["unet_b"] >> unet_b;
    fs["unet_thickness"] >> unet_thickness;
    fs["min_depth"] >> gMinD;
    fs["max_depth"] >> gMaxD;
    fs["gen_depth_img"] >> gGenDepth;
    fs["json_img"] >> gJsonImg;

    setbuf(stdout, NULL);
    system_ret = system("mkdir -p result data");
    zlog_info(this_zc, "WPP version: %s, mqtt %s\n"
            "Debug %s\n"
            "woodconf %.2f\n"
            "calibThresh %.3f\n"
            "image size %d * %d\n"
            "depth size %d * %d\n"
            "depth range %.2f - %.2f\n"
            "minMatch %d\n"
            "minFit %d\n"
            "chessboard size %d * %d\n"
            "squre %.2f\n",
            WPP_VERSION, strServeraddr.c_str(), gDebug?"ON":"OFF", gWoodconf, gCalibThresh,
            widthAPI, heightAPI, dwAPI, dhAPI, minDAPI, maxDAPI,
            minMatchAPI, minFitAPI, chesswAPI, chesshAPI, squreAPI);
}

int main()
{
    int rc;

    system_ret = system("mkdir -p result data tasks logs crash_record");

    rc = zlog_init("./zlog.conf");
    if (rc) {
        printf("init failed %d\n", rc);
        return -1;
    }

    this_zc = zlog_get_category("wpp");
    if (!this_zc) {
        printf("get wpp zlog fail\n");
        zlog_fini();
        return -2;
    }

    zlog_debug(this_zc, "wpp zlog is starting.");
    initConfig();
    rc = initModel(3);
    if (rc) return rc;

    g_last_task = loadTasks(DEF_TASKS_DIR);

    // initPyModule();
    initMqtt();

    zlog_fini();
    // finalizePyModule();

    return 0;
}

