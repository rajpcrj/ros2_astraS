#include "AstraProD2C.h"
#include "AstraD2C.h"
#include "depth_to_color.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <iomanip>
#include <ctime>
#include "Draw.h"
#include <string>
#include <vector>
#include <thread>
#include "opencv2/opencv.hpp"
#include <iostream>
#include <thread>
#include <vector>
#include <string>
#include <sstream>
#include <unistd.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include "opencv2/imgcodecs.hpp"
#include <mutex>
#include <iostream>
#include <atomic>
#include <csignal>
#include<bits/stdc++.h>
#include "opencv2/highgui.hpp"
/*
calib3d.hpp  dnn.hpp         flann.hpp  highgui.hpp    imgproc.hpp  objdetect.hpp  opencv_modules.hpp  stitching.hpp  videoio.hpp
core.hpp     features2d.hpp  gapi.hpp   imgcodecs.hpp  ml.hpp       opencv.hpp     photo.hpp           video.hpp
*/

#include "opencv2/calib3d.hpp"
#include "opencv2/dnn.hpp"
#include "opencv2/flann.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/objdetect.hpp"
#include "opencv2/opencv_modules.hpp"
#include "opencv2/stitching.hpp"
#include "opencv2/core.hpp"
#include "opencv2/gapi.hpp"
#include "opencv2/ml.hpp"
#include "opencv2/opencv.hpp"
#include "opencv2/photo.hpp"
#include "opencv2/video.hpp"




using namespace std;
using namespace cv;

// ============================================================================
// FIX: Global shutdown flag.
//   The original test7.cpp had several threads running `while (true)` loops
//   (updateImageLoop, startMJPEGServer with a blocking accept(), and the
//   camera loop). On Ctrl-C those threads never stopped, so the process and
//   the SimpleViewer window hung forever. This atomic flag lets every loop
//   check whether it should keep running, and we install a SIGINT handler
//   that flips it (in addition to rclcpp's own handling).
// ============================================================================
static std::atomic<bool> g_running{true};

static void signalHandler(int /*signum*/) {
    g_running.store(false);
    // Ask rclcpp to stop spinning as well.
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
}

/// Base 64 encoding functions
static const std::string base64_chars =
             "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
             "abcdefghijklmnopqrstuvwxyz"
             "0123456789+/";

static inline bool is_base64(unsigned char c) {
    return (isalnum(c) || (c == '+') || (c == '/'));
}

std::string base64_encode(unsigned char const* bytes_to_encode, unsigned int in_len) {
    std::string ret;
    int i = 0;
    int j = 0;
    unsigned char char_array_3[3];
    unsigned char char_array_4[4];

    while (in_len--) {
        char_array_3[i++] = *(bytes_to_encode++);
        if (i == 3) {
            char_array_4[0] =  (char_array_3[0] & 0xfc) >> 2;
            char_array_4[1] = ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
            char_array_4[2] = ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);
            char_array_4[3] =   char_array_3[2] & 0x3f;

            for(i = 0; (i <4) ; i++)
                ret += base64_chars[char_array_4[i]];
            i = 0;
        }
    }

    if (i) {
        for(j = i; j < 3; j++)
            char_array_3[j] = '\0';

        char_array_4[0] =  (char_array_3[0] & 0xfc) >> 2;
        char_array_4[1] = ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
        char_array_4[2] = ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);
        char_array_4[3] =   char_array_3[2] & 0x3f;

        for (j = 0; (j < i + 1); j++)
            ret += base64_chars[char_array_4[j]];

        while((i++ < 3))
            ret += '=';
    }

    return ret;
}

std::string matToBase64(const cv::Mat& img) {
    std::vector<uchar> buf;
    // Encode Mat image to PNG format in memory
    cv::imencode(".png", img, buf);

    // base64 encode the memory buffer
    return base64_encode(buf.data(), static_cast<unsigned int>(buf.size()));
}

//Base 64 encoding functions end here
///




#define COLOR_IS_MIRROR  1

// Defining global variables and declaring them etc.
cv::Mat global_cv_rgb;
cv::Mat global_cv_depth;
std::mutex global_mat_mutex; // Added mutex for thread safety
std::mutex mat_mutex;

// Crop the leftmost 80 columns
Mat myROI(Mat src)
{
    Rect rect(80, 0, src.cols - 80, src.rows);
    Mat temp(src, rect);
    return temp;
}


Mat myROI(Mat src, int len)
{
    Rect rect(len, 0, src.cols - len, src.rows);
    Mat temp(src, rect);
    return temp;
}

Mat myROI1(Mat src, int len)
{
    Rect rect(0, 0, src.cols - len, src.rows);
    Mat temp(src, rect);
    return temp;
}


Mat myROI2(Mat src, int len)
{
    Rect rect(0, 0, src.cols, src.rows - len);
    Mat temp(src, rect);
    return temp;
}


Mat matRotateClockWise90(Mat src)
{
    if (src.empty())
    {
        printf("RotateMat src is empty!");
        return src;
    }

    // Transpose the matrix
    transpose(src, src);
    // 0: flip around X axis; >0: flip around Y axis; <0: flip around both X and Y axes
    flip(src, src, 1);

    return src;
}



class CameraRCLNode : public rclcpp::Node {
public:
    CameraRCLNode(int argc, char* argv[]) : Node("camera_rcl_node") {
        RCLCPP_INFO(this->get_logger(), "Camera RCL NODE initialized");
        // Start camera in a separate thread to avoid blocking
        camera_thread_ = std::thread(&CameraRCLNode::startCameraFunction, this, argc, argv);
    }

    ~CameraRCLNode() {
        // FIX: make sure the camera loop is told to stop, then join.
        g_running.store(false);
        if (camera_thread_.joinable()) {
            camera_thread_.join();
        }
    }

private:
    std::thread camera_thread_;

    int startCameraFunction(int argc, char* argv[]) {
        cout << " *********** soft d2c v1.0*********" << endl << endl;
        printf("SimpleView.exe  [0:Non UVC/1:UVC ] [0:Color mirror/1:Color non mirror]\n");

        cout << " Esc - Exit" << endl << endl;
        int nUvc = 1;
        int nColorMirror = 0;
        (void)nUvc;

        // Positional args (isUvc, colorMirror) plus an optional named
        // debug_mode=<True|False> that gates the local SimpleViewer window
        // (default False). debug_mode= may appear anywhere and is skipped when
        // reading the two positional values.
        bool debugMode = false;
        std::vector<std::string> positional;
        for (int i = 1; i < argc; ++i)
        {
            std::string a = argv[i];
            if (a.rfind("debug_mode=", 0) == 0)
            {
                std::string v = a.substr(std::string("debug_mode=").size());
                for (char& ch : v) ch = (char)std::tolower((unsigned char)ch);
                debugMode = (v == "true" || v == "1" || v == "yes" || v == "on");
            }
            else
            {
                positional.push_back(a);
            }
        }
        if (positional.size() >= 1) nUvc         = atoi(positional[0].c_str());
        if (positional.size() >= 2) nColorMirror = atoi(positional[1].c_str());
        if (positional.size() < 2)
        {
            printf("Usage: mjpeg_server [isUvc 0/1] [colorMirror 0/1] [debug_mode=True|False]\n");
            printf("       (defaults: isUvc=1 colorMirror=0 debug_mode=False)\n");
        }
        printf("debug_mode = %s\n", debugMode ? "True" : "False");

        // Initialize some stuffs
        DepthToColor d2c;
        Draw mDraw;

        printf("Version: %s\n", d2c.GetVersion());
        d2cSwapper *pD2CSwapper = NULL;

        // Initialize astra S
        pD2CSwapper = new AstraD2C();

        ObD2CType d2cType = NORMAL_NO;
        // Don't know what are these
        SW_D2C soft_d2c;
        memset(&soft_d2c, 0, sizeof(SW_D2C));
        OBCameraParams cameraParams;
        memset(&cameraParams, 0, sizeof(OBCameraParams));
        int nRet = pD2CSwapper->CameraInit(NORMAL_NO);
        if (nRet != CAMERA_STATUS_SUCCESS)
        {
            printf("camera init failed\n");
            delete pD2CSwapper;
            return -1;
        }

        // Here calling the member function GetSoftCameraResolution  nWidth and nHeight are called by reference
        int nWidth = 0;
        int nHeight = 0;
        nRet = pD2CSwapper->GetSoftCameraResolution(nWidth, nHeight);
        if (nRet != 0)
        {
            printf("get camera resolution fail,please check pid\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // Loading parameters I guess
        memcpy(&soft_d2c, &cameraParams, sizeof(SW_D2C));

        bool success = d2c.LoadParameters((SW_D2C *)&soft_d2c);

        if (!success)
        {
            fprintf(stderr, "LoadParameters failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // printing out the resolution of the camera
        printf("soft d2c  prepare depth resolution %d x %d\n", nWidth, nHeight);
        success = d2c.PrepareDepthResolution(nWidth, nHeight);
        if (!success)
        {
            fprintf(stderr, "PrepareDepthResolution failed!\n");
            printf("PrepareDepthResolution failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        success = d2c.EnableDistortion(false);
        if (!success)
        {
            fprintf(stderr, "EnableDistortion failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // fill gaps
        success = d2c.EnableDepthGapFill(true);
        if (!success)
        {
            fprintf(stderr, "EnableDepthGapFill failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // Each depth unit = 1.0 mm
        success = d2c.SetDepthUnit(1);
        if (!success)
        {
            fprintf(stderr, "SetDepthUnit failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        success = d2c.SetMirrorMode(true);
        if (!success)
        {
            fprintf(stderr, "SetMirrorMode failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // Set the depth range of interest in the raw depth image; configure
        // according to the actual product's depth range.
        success = d2c.SetDepthRange(300.0, 2900.0);  // unit: mm
        if (!success)
        {
            fprintf(stderr, "SetDepthRange failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        // The above are some of the functions that are auxiliary

        char* _winTitle = (char*)"SimpleViewer";

        bool rgbMode = true;
        (void)rgbMode;
        IplImage IplColor, IplDepth, IplReg;  // This is some IPL stuff
        char chrDepthColorAlpha[32] = { 0 };
        const char* strRegisterInfo = "";
        char strRegisterType[100] = "";

        vector<IplImage> imgsOne(1);
        vector<IplImage> imgsTwo(2);

        CvFont font;    // Initialize the font and call the cvInitFont function
        cvInitFont(&font, CV_FONT_HERSHEY_SIMPLEX, 0.5, 0.5, 0, 1, CV_AA);

        uint16_t nPid = pD2CSwapper->GetDevicePid();  // Getting the device PID

        // Stream on/off
        int nDepthWidth = 0;
        int nDepthHeight = 0;

        int nD2CDepthWidth = 0;
        int nD2CDepthHeight = 0;

        // atlas : depth 400x640, rgb 640x480, needs special handling
        if (nPid == ATLAS_PID)
        {
            printf("Device PID is ATLAS_PID %d\n", nPid);

            nDepthWidth = IMAGE_WIDTH_400;
            nDepthHeight = IMAGE_HEIGHT_640;

            nD2CDepthWidth = IMAGE_WIDTH_480;
            nD2CDepthHeight = IMAGE_HEIGHT_640;
        }
        else if (PetrelPro_PID == nPid || nPid == PetrelPlus_PID || nPid == PetrelB_PID)
        {
            printf("Device PID is PetrelPro_PID || PetrelPlus_PID  || PetrelB_PID %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_480;
            nDepthHeight = IMAGE_HEIGHT_640;

            nD2CDepthWidth = IMAGE_WIDTH_480;
            nD2CDepthHeight = IMAGE_HEIGHT_640;
        }
        else if (DABAI_DCW_PID == nPid || DABAI_GEMINI_E_PID == nPid)
        {
            printf("Device PID is DABAI_DCW_PID || DABAI_GEMINI_E_PID   %d\n", nPid);
            printf("DCW 640x360...\n");
            nDepthWidth = IMAGE_WIDTH_640;
            nDepthHeight = IMAGE_HEIGHT_360;

            nD2CDepthWidth = IMAGE_WIDTH_640;
            nD2CDepthHeight = IMAGE_HEIGHT_360;
        }
        else
        {
            printf("Device PID is ELSE   %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_640;
            nDepthHeight = IMAGE_HEIGHT_480;

            nD2CDepthWidth = IMAGE_WIDTH_640;
            nD2CDepthHeight = IMAGE_HEIGHT_480;
        }

        // FIX: loop now also checks the global shutdown flag so Ctrl-C exits it.
        while (g_running.load() && rclcpp::ok()) {

            string d2cText = "Normal";
            cv::Mat cv_rgb(IMAGE_HEIGHT_480, IMAGE_WIDTH_640, CV_8UC3);
            cv::Mat cv_depth(nDepthHeight, nDepthWidth, CV_16UC1);//640x480

            cv::Mat aligned_depth(nD2CDepthHeight, nD2CDepthWidth, CV_16UC1);
            cv::Mat CaliDepthHistogram(nD2CDepthHeight, nD2CDepthWidth, CV_16UC1);

            // Let's get the stream data
            int nRet2 = pD2CSwapper->GetStreamData(cv_rgb, cv_depth);
            if (nPid == ATLAS_PID || nPid == PetrelPro_PID || nPid == PetrelPlus_PID || nPid == PetrelB_PID)
            {
                // rotate rgb
                cv_rgb = matRotateClockWise90(cv_rgb);
            }
            if (nRet2 == CAMERA_STATUS_SUCCESS)
            {
                int ret = 0;
                if (d2cType == SOFTWARE_D2C)
                {
                    ret = d2c.D2C(cv_depth.ptr<uint16_t>(), cv_depth.cols, cv_depth.rows,
                        aligned_depth.ptr<uint16_t>(), cv_rgb.cols, cv_rgb.rows);

                    if (ret)
                    {
                        fprintf(stderr, "D2C failed!\n");
                        break;
                    }

                    if (nColorMirror == COLOR_IS_MIRROR)	// 1 = mirror, 0 = no mirror
                    {
                        cv::flip(aligned_depth, aligned_depth, 1);
                    }

                    mDraw.GetDepthHistogram(aligned_depth, CaliDepthHistogram);
                    d2cText = "Software D2C";
                }
                else
                {
                    if ((nPid == DABAI_DCW_PID && d2cType == HARDWARE_D2C) || (nPid == DABAI_GEMINI_E_PID && d2cType == HARDWARE_D2C))
                    {
                        cv::resize(cv_depth, cv_depth, cv::Size(640, 360));
                    }

                    if (nColorMirror == COLOR_IS_MIRROR)	// 1 = mirror, 0 = no mirror
                    {
                        cv::flip(cv_depth, cv_depth, 1);
                    }

                    mDraw.GetDepthHistogram(cv_depth, CaliDepthHistogram);
                    if (d2cType == HARDWARE_D2C)
                    {
                        d2cText = "Hardware D2C";
                    }
                }

                if (nPid == ATLAS_PID)
                {
                    cv_rgb = myROI(cv_rgb);
                    CaliDepthHistogram = myROI(CaliDepthHistogram);
                }

                Mat imgROI = cv_rgb(Rect(0, 0, CaliDepthHistogram.cols, CaliDepthHistogram.rows)).clone();
                cv::addWeighted(imgROI, 0.5, CaliDepthHistogram, 0.5, 0.0, imgROI);

                // Thread-safe update of global variables
                {
                    std::lock_guard<std::mutex> lock(global_mat_mutex);
                    global_cv_rgb = cv_rgb.clone();
                    global_cv_depth = cv_depth.clone();
                }

                // Local SimpleViewer display (only when debug_mode=True).
                if (debugMode)
                {
                    IplReg = cvIplImage(imgROI);
                    imgsOne[0] = IplReg;

                    IplColor = cvIplImage(cv_rgb);
                    IplDepth = cvIplImage(CaliDepthHistogram);

                    imgsTwo[0] = IplColor;
                    imgsTwo[1] = IplDepth;

                    // Draw info on windows
                    cvPutText(&IplReg, strRegisterType, cvPoint(50, 400), &font, cvScalar(0, 0, 255, 255));
                    cvPutText(&IplReg, strRegisterInfo, cvPoint(50, 430), &font, cvScalar(0, 0, 255, 255));
                    cvPutText(&IplReg, chrDepthColorAlpha, cvPoint(10, 30), &font, cvScalar(0, 0, 255, 255));
                    cvPutText(&IplReg, "Over", cvPoint(10, 470), &font, cvScalar(0, 0, 255, 255));
                    cvPutText(&IplReg, d2cText.c_str(), cvPoint(10, 20), &font, cvScalar(0, 0, 255, 255));

                    mDraw.ShowImagesSideBySide(_winTitle, imgsTwo, "", 10, 450);
                }
            }
            else
            {
                printf("receive depth and rgb failed\n");
            }

            // Keyboard controls only work with a visible window. Without
            // debug_mode there is nothing to pump or read, so just pace the
            // loop; Ctrl-C still exits via the signal handler.
            if (!debugMode)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
                continue;
            }

            int c = cv::waitKey(3);
            if (27 == char(c))
            {
                g_running.store(false);
                nRet = pD2CSwapper->StreamStop();
                printf("stop stream :%d\n", nRet);
                break;
            }

            if (0x30 == char(c))
            {
                nRet = pD2CSwapper->StreamStop();
                printf("stop stream :%d\n", nRet);
                d2cType = HARDWARE_D2C;
                pD2CSwapper->SetD2CType(HARDWARE_D2C);
                if (nPid == DABAI_DCW_PID || nPid == DABAI_GEMINI_E_PID)
                {
                    nDepthWidth = IMAGE_WIDTH_640;
                    nDepthHeight = IMAGE_HEIGHT_360;

                    nD2CDepthWidth = IMAGE_WIDTH_640;
                    nD2CDepthHeight = IMAGE_HEIGHT_360;
                }
            }

            if (0x31 == char(c))
            {
                nRet = pD2CSwapper->StreamStop();
                printf("stop stream :%d\n", nRet);
                d2cType = SOFTWARE_D2C;
                pD2CSwapper->SetD2CType(SOFTWARE_D2C);

                if (nPid == DABAI_DCW_PID || nPid == DABAI_GEMINI_E_PID)
                {
                    nDepthWidth = IMAGE_WIDTH_640;
                    nDepthHeight = IMAGE_HEIGHT_480;

                    nD2CDepthWidth = IMAGE_WIDTH_640;
                    nD2CDepthHeight = IMAGE_HEIGHT_360;
                }
            }

            if (0x32 == char(c))
            {
                nRet = pD2CSwapper->StreamStop();
                printf("stop stream :%d\n", nRet);
                d2cType = NORMAL_NO;
                pD2CSwapper->SetD2CType(NORMAL_NO);
            }
        }

        // FIX: tear down the camera AND close the OpenCV window so the
        //      SimpleViewer does not linger on Ctrl-C.
        nRet = pD2CSwapper->StreamStop();
        printf("stop stream (shutdown) :%d\n", nRet);

        nRet = pD2CSwapper->CameraUnInit();
        printf("CameraUnInit :%d\n", nRet);

        cv::destroyAllWindows();
        // pump the GUI event queue a few times so the window actually closes
        for (int k = 0; k < 5; ++k) {
            cv::waitKey(1);
        }

        if (pD2CSwapper)
        {
            delete pD2CSwapper;
            pD2CSwapper = NULL;
        }

        return 0;
    }
};


class GlobalRGBNode : public rclcpp::Node {
public:
    GlobalRGBNode()
    : Node("global_rgb_node")
    {
        RCLCPP_INFO(this->get_logger(), "GlobalRGBNode initialized");

        // Use a reasonable queue size like 10
        publisher_ = this->create_publisher<std_msgs::msg::String>("global_rgb_size", 10);

        // Timer at ~60Hz (16ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(16),
            std::bind(&GlobalRGBNode::globalRGBhandler, this)
        );
    }

private:
    void globalRGBhandler() {
        std::lock_guard<std::mutex> lock(global_mat_mutex);
        if (global_cv_rgb.empty()) {
            RCLCPP_WARN(this->get_logger(), "global_cv_rgb is empty, skipping publish");
            return;
        }

        // Get current time string in YYYY-MM-DD HH:MM:SS format
        auto now = std::chrono::system_clock::now();
        std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);
        std::tm now_tm;
    #ifdef _WIN32
        localtime_s(&now_tm, &now_time_t);
    #else
        localtime_r(&now_time_t, &now_tm);
    #endif
        std::ostringstream time_stream;
        time_stream << std::put_time(&now_tm, "%Y-%m-%d %H:%M:%S");

        // Compose message string
        std::ostringstream msg_text;
       msg_text << "{"
         << "\"timestamp\":\"" << time_stream.str() << "\","
         << "\"rows\":" << global_cv_rgb.rows << ","
         << "\"cols\":" << global_cv_rgb.cols << ","
         << "\"base64\":\"" << matToBase64(global_cv_rgb) << ","
         << "\"depth_data\":\""<<matToBase64(global_cv_depth)<< "\""
         << "}";

        auto msg = std_msgs::msg::String();
        msg.data = msg_text.str();

        publisher_->publish(msg);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

// Function 1: Start MJPEG stream server
void startMJPEGServer(cv::Mat& image, int port = 8000) {
    int server_fd, client_socket;
    struct sockaddr_in address;
    int opt = 1;
    int addrlen = sizeof(address);

    if ((server_fd = socket(AF_INET, SOCK_STREAM, 0)) == 0) {
        perror("socket failed");
        return;
    }

    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(port);

    if (bind(server_fd, (struct sockaddr*)&address, sizeof(address)) < 0) {
        perror("bind failed");
        close(server_fd);
        return;
    }

    if (listen(server_fd, 5) < 0) {
        perror("listen");
        close(server_fd);
        return;
    }

    // FIX: make accept() non-blocking-ish by using a short timeout so the
    //      loop can check g_running and exit on Ctrl-C instead of blocking
    //      forever in accept().
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(server_fd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));

    std::cout << "MJPEG streaming at http://localhost:" << port << std::endl;

    while (g_running.load()) {
        client_socket = accept(server_fd, (struct sockaddr*)&address, (socklen_t*)&addrlen);
        if (client_socket < 0) continue;  // timed out or error -> recheck g_running

        std::string header = "HTTP/1.1 200 OK\r\n"
                             "Server: MJPEGStreamer\r\n"
                             "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
        send(client_socket, header.c_str(), header.size(), 0);

        std::vector<uchar> buf;
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 80};

        cv::Mat clone_shared_img(480, 640, CV_8UC4);

        while (g_running.load()) {
            buf.clear();
            if(port==11000){
                std::lock_guard<std::mutex> lock(global_mat_mutex);
                if (image.empty()) continue;
                try {
                    cv::cvtColor(global_cv_rgb,clone_shared_img,cv::COLOR_RGB2BGRA);
                    cv::imencode(".png", global_cv_rgb, buf, params);
                } catch (...) {
                    break;
                }
            }

            else if(port==11001){
                std::lock_guard<std::mutex> lock(global_mat_mutex);
                if (image.empty()) continue;
                try {
                    cv::cvtColor(global_cv_depth,clone_shared_img,cv::COLOR_GRAY2BGRA);
                    cv::imencode(".png", global_cv_depth, buf, params);
                } catch (...) {
                    break;
                }
            }

            else{
                std::cout<<"Invalid port number for MJPEG server: "<<port<<endl;
            }

            std::ostringstream stream;
            stream << "--frame\r\n"
                   << "Content-Type: image/jpeg\r\n"
                   << "Content-Length: " << buf.size() << "\r\n\r\n";

            std::string part = stream.str();
            if (send(client_socket, part.c_str(), part.size(), 0) < 0) break;
            if (send(client_socket, reinterpret_cast<char*>(buf.data()), buf.size(), 0) < 0) break;
            if (send(client_socket, "\r\n", 2, 0) < 0) break;

            std::this_thread::sleep_for(std::chrono::milliseconds(12));
        }

        close(client_socket);
    }

    // FIX: clean up the listening socket on shutdown.
    close(server_fd);
}

// Function 2: Continuously update the shared image from a vector of frames
void updateImageLoop(cv::Mat& shared_image, const std::vector<cv::Mat>& images) {
    // FIX: loop checks g_running so it stops on Ctrl-C.
    while (g_running.load()) {
        for (const auto& img : images) {
            if (!g_running.load()) break;
            {
                std::lock_guard<std::mutex> lock(mat_mutex);
                shared_image = img.clone();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
    }
}
int port_number= 11000;

class GlobalCallerNode : public rclcpp::Node {
public:
    GlobalCallerNode()
    : Node("global_function_caller_node") {
        RCLCPP_INFO(this->get_logger(), "Node initialized");

        // Create 60 different colored images
        for (int i = 0; i < 60; ++i) {
            cv::Mat img(480, 640, CV_8UC3, cv::Scalar(i * 4 % 256, i * 2 % 256, i * 6 % 256));
            cv::putText(img, "Frame " + std::to_string(i + 1), {50, 240}, cv::FONT_HERSHEY_SIMPLEX, 1.0, {255, 255, 255}, 2);
            images_.push_back(img);
        }

        shared_image_ = cv::Mat(480, 640, CV_8UC3);

        // FIX: the original code called updateImageLoop() directly inside the
        //   constructor, which BLOCKED forever (while(true)) so the node was
        //   never even fully constructed and could never shut down. Run every
        //   long-running loop in its own thread that we own and join in the
        //   destructor.
        server_thread_  = std::thread(startMJPEGServer, std::ref(shared_image_), port_number);
        server_thread2_ = std::thread(startMJPEGServer, std::ref(shared_image_), port_number + 1);
        update_thread_  = std::thread(updateImageLoop, std::ref(shared_image_), std::cref(images_));

        cout << "Server started at  localhost:" << port_number << endl;
    }

    ~GlobalCallerNode() {
        // FIX: signal stop and join all worker threads so the process exits
        //      cleanly on Ctrl-C instead of hanging.
        g_running.store(false);
        if (update_thread_.joinable())  update_thread_.join();
        if (server_thread_.joinable())  server_thread_.join();
        if (server_thread2_.joinable()) server_thread2_.join();
    }

private:
    cv::Mat shared_image_;
    std::vector<cv::Mat> images_;
    std::thread server_thread_;
    std::thread server_thread2_;
    std::thread update_thread_;
};


std::string matTypeToStr(int type)
{
    std::string r;

    uchar depth = type & CV_MAT_DEPTH_MASK;
    uchar chans = 1 + (type >> CV_CN_SHIFT);

    switch (depth)
    {
    case CV_8U:  r = "8U"; break;
    case CV_8S:  r = "8S"; break;
    case CV_16U: r = "16U"; break;
    case CV_16S: r = "16S"; break;
    case CV_32S: r = "32S"; break;
    case CV_32F: r = "32F"; break;
    case CV_64F: r = "64F"; break;
    default:     r = "User"; break;
    }

    r += "C" + std::to_string(chans);

    return r;
}

int main(int argc, char *argv[]) {

    // FIX: install our own SIGINT handler in addition to rclcpp's so that all
    //      raw threads (camera loop, MJPEG servers, update loop) are told to
    //      stop. We pass SignalHandlerOptions::None so rclcpp does not steal
    //      the signal, then chain to rclcpp::shutdown() ourselves.
    rclcpp::InitOptions init_options;
    rclcpp::init(argc, argv, init_options, rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    port_number = 11000;

    auto camera_node        = std::make_shared<CameraRCLNode>(argc, argv);
    auto rgb_node           = std::make_shared<GlobalRGBNode>();
    auto image_streamer_node = std::make_shared<GlobalCallerNode>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(camera_node);
    executor.add_node(rgb_node);
    executor.add_node(image_streamer_node);

    // FIX: spin until our flag is cleared (Ctrl-C) or rclcpp is shut down.
    while (g_running.load() && rclcpp::ok()) {
        executor.spin_some(std::chrono::milliseconds(50));
    }

    // Make sure everyone knows to stop before destructors run.
    g_running.store(false);

    executor.cancel();

    // Drop nodes -> destructors join all worker threads here.
    executor.remove_node(camera_node);
    executor.remove_node(rgb_node);
    executor.remove_node(image_streamer_node);

    camera_node.reset();
    rgb_node.reset();
    image_streamer_node.reset();

    cv::destroyAllWindows();

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
