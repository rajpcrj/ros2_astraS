#include "AstraProD2C.h"
#include "AstraD2C.h"
#include "depth_to_color.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
// NOTE: We deliberately do NOT use cv_bridge here.
//   cv_bridge links against the *system* OpenCV (libopencv_imgcodecs ->
//   libgdal -> libtiff). On this machine that pulls in Anaconda's libtiff.so.5
//   which is missing TIFFReadRGBATileExt, producing a runtime
//   "symbol lookup error" before main() even runs. It also loads a *second*
//   OpenCV alongside our ThirdParty OpenCV 4.12. To stay on a single, clean
//   OpenCV stack we convert cv::Mat -> sensor_msgs::msg::Image by hand below
//   (matToImageMsg), which needs no extra libraries.
#include "Draw.h"
#include "opencv2/opencv.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/highgui.hpp"
#include <chrono>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <csignal>
#include <cstring>
#include <cctype>

using namespace std;
using namespace cv;

// ============================================================================
// Global shutdown flag. Every loop checks this so Ctrl-C exits cleanly; the
// SIGINT handler flips it (and asks rclcpp to stop spinning).
// ============================================================================
static std::atomic<bool> g_running{true};

static void signalHandler(int /*signum*/) {
    g_running.store(false);
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
}

#define COLOR_IS_MIRROR  1

// Latest frames shared from the camera thread to the publisher.
cv::Mat global_cv_rgb;
cv::Mat global_cv_depth;
std::mutex global_mat_mutex;

// Crop the leftmost 80 columns (ATLAS only)
static Mat myROI(Mat src)
{
    Rect rect(80, 0, src.cols - 80, src.rows);
    return Mat(src, rect);
}

static Mat matRotateClockWise90(Mat src)
{
    if (src.empty())
    {
        printf("RotateMat src is empty!");
        return src;
    }
    transpose(src, src);
    flip(src, src, 1);
    return src;
}

// ============================================================================
//  Named command-line argument parsing.  key=value in any order, e.g.
//      ros2 run astra_cam test9 arg_uvc=1 arg_mirror=0 arg_color_res=9 arg_depth_res=4
//  getArgInt() returns the integer value for "key=", or defVal if absent.
// ============================================================================
static int getArgInt(int argc, char* argv[], const std::string& key, int defVal) {
    const std::string prefix = key + "=";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind(prefix, 0) == 0) {
            try {
                return std::stoi(a.substr(prefix.size()));
            } catch (...) {
                printf("WARNING: could not parse '%s', using default %d\n", a.c_str(), defVal);
                return defVal;
            }
        }
    }
    return defVal;
}

// Parse a boolean named arg, e.g. debug_mode=True / debug_mode=false / =1 / =0.
// Accepts (case-insensitively) true/false, 1/0, yes/no, on/off. Returns defVal
// if the key is absent or the value is unrecognised.
static bool getArgBool(int argc, char* argv[], const std::string& key, bool defVal) {
    const std::string prefix = key + "=";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind(prefix, 0) == 0) {
            std::string v = a.substr(prefix.size());
            for (char& ch : v) ch = (char)std::tolower((unsigned char)ch);
            if (v == "true" || v == "1" || v == "yes" || v == "on")  return true;
            if (v == "false" || v == "0" || v == "no" || v == "off") return false;
            printf("WARNING: could not parse '%s', using default %s\n",
                   a.c_str(), defVal ? "true" : "false");
            return defVal;
        }
    }
    return defVal;
}

static void printUsage() {
    printf("\n");
    printf("================ ros2_server usage ================\n");
    printf("Named arguments (key=value, any order, all optional):\n");
    printf("  arg_uvc=<0|1>         color is a UVC device          (default 1)\n");
    printf("  arg_mirror=<0|1>      mirror the color image         (default 0)\n");
    printf("  arg_color_res=<idx>   COLOR mode index from list     (default: device default 640x480)\n");
    printf("  arg_depth_res=<idx>   DEPTH mode index from list     (default: device default 640x480)\n");
    printf("  debug_mode=<True|False> show the local SimpleViewer window (default False)\n");
    printf("\n");
    printf("The numbered COLOR/DEPTH/IR modes printed above are the indices to use.\n");
    printf("Example:  ros2 run astra_cam ros2_server arg_color_res=9 arg_depth_res=4 debug_mode=True\n");
    printf("============================================\n\n");
}


class CameraRCLNode : public rclcpp::Node {
public:
    CameraRCLNode(int argc, char* argv[]) : Node("camera_rcl_node") {
        RCLCPP_INFO(this->get_logger(), "Camera RCL NODE initialized");
        camera_thread_ = std::thread(&CameraRCLNode::startCameraFunction, this, argc, argv);
    }

    ~CameraRCLNode() {
        g_running.store(false);
        if (camera_thread_.joinable()) {
            camera_thread_.join();
        }
    }

private:
    std::thread camera_thread_;

    int startCameraFunction(int argc, char* argv[]) {
        cout << " *********** soft d2c v1.0*********" << endl << endl;
        cout << " Esc - Exit" << endl << endl;

        // ---- Parse named arguments ----
        int nUvc          = getArgInt(argc, argv, "arg_uvc", 1);
        int nColorMirror  = getArgInt(argc, argv, "arg_mirror", 0);
        int colorResIndex = getArgInt(argc, argv, "arg_color_res", -1);  // -1 => default
        int depthResIndex = getArgInt(argc, argv, "arg_depth_res", -1);  // -1 => default
        bool debugMode    = getArgBool(argc, argv, "debug_mode", false); // SimpleViewer window
        (void)nUvc;

        DepthToColor d2c;
        Draw mDraw;

        printf("Version: %s\n", d2c.GetVersion());
        d2cSwapper *pD2CSwapper = new AstraD2C();

        ObD2CType d2cType = NORMAL_NO;
        SW_D2C soft_d2c;
        memset(&soft_d2c, 0, sizeof(SW_D2C));
        OBCameraParams cameraParams;
        memset(&cameraParams, 0, sizeof(OBCameraParams));

        // ====================================================================
        // PHASE 1 — PROBE: open the device, read out every supported video mode
        // into local tables, print them, then CLOSE the device again. We open
        // exactly once here (just like test8) and tear down cleanly before the
        // real streaming open. This avoids the failure where querying modes on a
        // not-yet-opened device left OpenNI in a state CameraInit() couldn't
        // recover from.
        // ====================================================================
        struct Mode { int w; int h; };
        std::vector<Mode> colorModes;
        std::vector<Mode> depthModes;

        int nRet = pD2CSwapper->CameraInit(NORMAL_NO);
        if (nRet != CAMERA_STATUS_SUCCESS)
        {
            printf("camera init failed (probe open)\n");
            delete pD2CSwapper;
            return -1;
        }

        pD2CSwapper->ListSupportedModes();   // human-readable dump

        // Build our own arrays of supported COLOR / DEPTH modes.
        int nColorModes = pD2CSwapper->GetModeCount(true);
        for (int i = 0; i < nColorModes; ++i)
        {
            int w = 0, h = 0;
            if (pD2CSwapper->GetModeResolutionByIndex(true, i, w, h) == CAMERA_STATUS_SUCCESS)
                colorModes.push_back({w, h});
        }
        int nDepthModes = pD2CSwapper->GetModeCount(false);
        for (int i = 0; i < nDepthModes; ++i)
        {
            int w = 0, h = 0;
            if (pD2CSwapper->GetModeResolutionByIndex(false, i, w, h) == CAMERA_STATUS_SUCCESS)
                depthModes.push_back({w, h});
        }

        printf(">> Collected %zu COLOR modes, %zu DEPTH modes\n",
               colorModes.size(), depthModes.size());
        printUsage();

        // CLOSE the device now that we have the mode tables.
        pD2CSwapper->CameraUnInit();

        // ====================================================================
        // PHASE 2 — pick the requested format from the tables, then RE-OPEN the
        // device and start streaming with that resolution.
        // ====================================================================
        if (colorResIndex >= 0)
        {
            if (colorResIndex < (int)colorModes.size())
            {
                pD2CSwapper->SetColorResolution(colorModes[colorResIndex].w,
                                                colorModes[colorResIndex].h);
                printf(">> COLOR resolution set to %d x %d (index %d)\n",
                       colorModes[colorResIndex].w, colorModes[colorResIndex].h, colorResIndex);
            }
            else
            {
                printf(">> WARNING: invalid arg_color_res=%d, using default\n", colorResIndex);
            }
        }
        if (depthResIndex >= 0)
        {
            if (depthResIndex < (int)depthModes.size())
            {
                pD2CSwapper->SetDepthResolution(depthModes[depthResIndex].w,
                                                depthModes[depthResIndex].h);
                printf(">> DEPTH resolution set to %d x %d (index %d)\n",
                       depthModes[depthResIndex].w, depthModes[depthResIndex].h, depthResIndex);
            }
            else
            {
                printf(">> WARNING: invalid arg_depth_res=%d, using default\n", depthResIndex);
            }
        }

        // RE-OPEN for streaming.
        nRet = pD2CSwapper->CameraInit(NORMAL_NO);
        if (nRet != CAMERA_STATUS_SUCCESS)
        {
            printf("camera init failed (stream open)\n");
            delete pD2CSwapper;
            return -1;
        }

        int nWidth = 0, nHeight = 0;
        nRet = pD2CSwapper->GetSoftCameraResolution(nWidth, nHeight);
        if (nRet != 0)
        {
            printf("get camera resolution fail,please check pid\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        memcpy(&soft_d2c, &cameraParams, sizeof(SW_D2C));

        if (!d2c.LoadParameters((SW_D2C *)&soft_d2c))
        {
            fprintf(stderr, "LoadParameters failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        printf("soft d2c  prepare depth resolution %d x %d\n", nWidth, nHeight);
        if (!d2c.PrepareDepthResolution(nWidth, nHeight))
        {
            fprintf(stderr, "PrepareDepthResolution failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        if (!d2c.EnableDistortion(false) ||
            !d2c.EnableDepthGapFill(true) ||
            !d2c.SetDepthUnit(1) ||
            !d2c.SetMirrorMode(true) ||
            !d2c.SetDepthRange(300.0, 2900.0))   // mm
        {
            fprintf(stderr, "d2c configuration failed!\n");
            pD2CSwapper->CameraUnInit();
            delete pD2CSwapper;
            return -1;
        }

        char* _winTitle = (char*)"SimpleViewer";
        IplImage IplColor, IplDepth, IplReg;
        char chrDepthColorAlpha[32] = { 0 };
        const char* strRegisterInfo = "";
        char strRegisterType[100] = "";

        vector<IplImage> imgsTwo(2);

        CvFont font;
        cvInitFont(&font, CV_FONT_HERSHEY_SIMPLEX, 0.5, 0.5, 0, 1, CV_AA);

        uint16_t nPid = pD2CSwapper->GetDevicePid();

        int nDepthWidth = 0, nDepthHeight = 0;
        int nD2CDepthWidth = 0, nD2CDepthHeight = 0;

        // atlas : depth 400x640, rgb 640x480, needs special handling
        if (nPid == ATLAS_PID)
        {
            printf("Device PID is ATLAS_PID %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_400;   nDepthHeight = IMAGE_HEIGHT_640;
            nD2CDepthWidth = IMAGE_WIDTH_480; nD2CDepthHeight = IMAGE_HEIGHT_640;
        }
        else if (PetrelPro_PID == nPid || nPid == PetrelPlus_PID || nPid == PetrelB_PID)
        {
            printf("Device PID is PetrelPro_PID || PetrelPlus_PID  || PetrelB_PID %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_480;   nDepthHeight = IMAGE_HEIGHT_640;
            nD2CDepthWidth = IMAGE_WIDTH_480; nD2CDepthHeight = IMAGE_HEIGHT_640;
        }
        else if (DABAI_DCW_PID == nPid || DABAI_GEMINI_E_PID == nPid)
        {
            printf("Device PID is DABAI_DCW_PID || DABAI_GEMINI_E_PID   %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_640;   nDepthHeight = IMAGE_HEIGHT_360;
            nD2CDepthWidth = IMAGE_WIDTH_640; nD2CDepthHeight = IMAGE_HEIGHT_360;
        }
        else
        {
            printf("Device PID is ELSE   %d\n", nPid);
            nDepthWidth = IMAGE_WIDTH_640;   nDepthHeight = IMAGE_HEIGHT_480;
            nD2CDepthWidth = IMAGE_WIDTH_640; nD2CDepthHeight = IMAGE_HEIGHT_480;
        }

        // ---- Color capture dimensions (default 640x480) ----
        int nColorWidth  = IMAGE_WIDTH_640;
        int nColorHeight = IMAGE_HEIGHT_480;

        // ---- Override capture dimensions if the user selected a resolution ----
        // These MUST match what the camera actually streams (set via
        // SetColorResolution / SetDepthResolution above). We read from the mode
        // tables collected during the probe phase.
        if (colorResIndex >= 0 && colorResIndex < (int)colorModes.size())
        {
            nColorWidth  = colorModes[colorResIndex].w;
            nColorHeight = colorModes[colorResIndex].h;
        }
        if (depthResIndex >= 0 && depthResIndex < (int)depthModes.size())
        {
            nDepthWidth    = depthModes[depthResIndex].w;
            nDepthHeight   = depthModes[depthResIndex].h;
            nD2CDepthWidth = depthModes[depthResIndex].w;
            nD2CDepthHeight = depthModes[depthResIndex].h;
        }

        printf(">> Capturing  COLOR %dx%d   DEPTH %dx%d\n",
               nColorWidth, nColorHeight, nDepthWidth, nDepthHeight);

        while (g_running.load() && rclcpp::ok()) {

            string d2cText = "Normal";
            cv::Mat cv_rgb(nColorHeight, nColorWidth, CV_8UC3);
            cv::Mat cv_depth(nDepthHeight, nDepthWidth, CV_16UC1);
            cv::Mat aligned_depth(nD2CDepthHeight, nD2CDepthWidth, CV_16UC1);
            cv::Mat CaliDepthHistogram(nD2CDepthHeight, nD2CDepthWidth, CV_16UC1);

            int nRet2 = pD2CSwapper->GetStreamData(cv_rgb, cv_depth);
            if (nPid == ATLAS_PID || nPid == PetrelPro_PID || nPid == PetrelPlus_PID || nPid == PetrelB_PID)
            {
                cv_rgb = matRotateClockWise90(cv_rgb);   // rotate rgb
            }
            if (nRet2 == CAMERA_STATUS_SUCCESS)
            {
                if (d2cType == SOFTWARE_D2C)
                {
                    int ret = d2c.D2C(cv_depth.ptr<uint16_t>(), cv_depth.cols, cv_depth.rows,
                        aligned_depth.ptr<uint16_t>(), cv_rgb.cols, cv_rgb.rows);
                    if (ret)
                    {
                        fprintf(stderr, "D2C failed!\n");
                        break;
                    }
                    if (nColorMirror == COLOR_IS_MIRROR)   // 1 = mirror, 0 = no mirror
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
                    if (nColorMirror == COLOR_IS_MIRROR)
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

                // Overlay the depth histogram (CV_8UC3, depth-resolution) on the
                // color image, clamping the ROI to the shared region so mismatched
                // color/depth resolutions never go out of bounds.
                int ovW = std::min(cv_rgb.cols, CaliDepthHistogram.cols);
                int ovH = std::min(cv_rgb.rows, CaliDepthHistogram.rows);
                Mat imgROI = cv_rgb(Rect(0, 0, ovW, ovH)).clone();
                Mat depthROI = CaliDepthHistogram(Rect(0, 0, ovW, ovH));
                if (imgROI.type() == depthROI.type())
                    cv::addWeighted(imgROI, 0.5, depthROI, 0.5, 0.0, imgROI);

                // Thread-safe update of the frames the publisher reads.
                {
                    std::lock_guard<std::mutex> lock(global_mat_mutex);
                    global_cv_rgb = cv_rgb.clone();
                    global_cv_depth = cv_depth.clone();
                }

                // Local SimpleViewer display (only when debug_mode=True).
                if (debugMode)
                {
                    IplReg = cvIplImage(imgROI);
                    IplColor = cvIplImage(cv_rgb);
                    IplDepth = cvIplImage(CaliDepthHistogram);
                    imgsTwo[0] = IplColor;
                    imgsTwo[1] = IplDepth;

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
                // Throttle: print at most ~once a second with the error code and
                // requested sizes so a bad resolution choice is obvious.
                static int failCount = 0;
                if ((failCount++ % 60) == 0)
                {
                    printf("receive depth and rgb failed (ret=%d). "
                           "Check that COLOR %dx%d and DEPTH %dx%d are a supported, "
                           "compatible pair for this camera.\n",
                           nRet2, nColorWidth, nColorHeight, nDepthWidth, nDepthHeight);
                }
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
            if (27 == char(c))   // Esc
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
                    nDepthWidth = IMAGE_WIDTH_640;   nDepthHeight = IMAGE_HEIGHT_360;
                    nD2CDepthWidth = IMAGE_WIDTH_640; nD2CDepthHeight = IMAGE_HEIGHT_360;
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
                    nDepthWidth = IMAGE_WIDTH_640;   nDepthHeight = IMAGE_HEIGHT_480;
                    nD2CDepthWidth = IMAGE_WIDTH_640; nD2CDepthHeight = IMAGE_HEIGHT_360;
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

        // Tear down camera and close the OpenCV window on shutdown.
        nRet = pD2CSwapper->StreamStop();
        printf("stop stream (shutdown) :%d\n", nRet);
        nRet = pD2CSwapper->CameraUnInit();
        printf("CameraUnInit :%d\n", nRet);

        cv::destroyAllWindows();
        for (int k = 0; k < 5; ++k) cv::waitKey(1);  // pump GUI queue so it closes

        delete pD2CSwapper;
        return 0;
    }
};


// ----------------------------------------------------------------------------
// matToImageMsg
//   Hand-rolled cv::Mat -> sensor_msgs::msg::Image conversion (cv_bridge
//   replacement, see the note near the includes for why we avoid cv_bridge).
// ----------------------------------------------------------------------------
static sensor_msgs::msg::Image matToImageMsg(const cv::Mat& mat,
                                             const std::string& encoding,
                                             const std_msgs::msg::Header& header)
{
    sensor_msgs::msg::Image msg;
    msg.header   = header;
    msg.height   = static_cast<uint32_t>(mat.rows);
    msg.width    = static_cast<uint32_t>(mat.cols);
    msg.encoding = encoding;
    msg.is_bigendian = 0;

    const size_t row_bytes = static_cast<size_t>(mat.cols) * mat.elemSize();
    msg.step = static_cast<uint32_t>(row_bytes);
    msg.data.resize(row_bytes * mat.rows);

    if (mat.isContinuous()) {
        std::memcpy(msg.data.data(), mat.data, row_bytes * mat.rows);
    } else {
        uchar* dst = msg.data.data();
        for (int r = 0; r < mat.rows; ++r) {
            std::memcpy(dst, mat.ptr(r), row_bytes);
            dst += row_bytes;
        }
    }
    return msg;
}

// ============================================================================
// AstraImagePublisherNode
//   Publishes the latest RGB and depth frames as ROS2 sensor_msgs/Image on:
//       feed_astra/rgb    -> bgr8   (color image)
//       feed_astra/depth  -> 16UC1  (raw depth, millimetres)
// ============================================================================
class AstraImagePublisherNode : public rclcpp::Node {
public:
    AstraImagePublisherNode()
    : Node("astra_image_publisher_node")
    {
        RCLCPP_INFO(this->get_logger(), "AstraImagePublisherNode initialized");
        rgb_publisher_   = this->create_publisher<sensor_msgs::msg::Image>("feed_astra/rgb", 10);
        depth_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("feed_astra/depth", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33),   // ~30 Hz
            std::bind(&AstraImagePublisherNode::publishFrames, this));
    }

private:
    void publishFrames() {
        if (!g_running.load()) return;

        cv::Mat rgb_copy, depth_copy;
        {
            std::lock_guard<std::mutex> lock(global_mat_mutex);
            if (!global_cv_rgb.empty())   rgb_copy   = global_cv_rgb.clone();
            if (!global_cv_depth.empty()) depth_copy = global_cv_depth.clone();
        }

        rclcpp::Time stamp = this->now();

        if (!rgb_copy.empty()) {
            std_msgs::msg::Header header;
            header.stamp = stamp;
            header.frame_id = "astra_rgb_frame";
            rgb_publisher_->publish(matToImageMsg(rgb_copy, "bgr8", header));
        }
        if (!depth_copy.empty()) {
            std_msgs::msg::Header header;
            header.stamp = stamp;
            header.frame_id = "astra_depth_frame";
            depth_publisher_->publish(matToImageMsg(depth_copy, "16UC1", header));
        }
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_publisher_;
};


int main(int argc, char *argv[]) {
    // Install our own SIGINT/SIGTERM handler (SignalHandlerOptions::None so
    // rclcpp does not steal the signal) so the camera thread stops cleanly.
    rclcpp::InitOptions init_options;
    rclcpp::init(argc, argv, init_options, rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    auto camera_node    = std::make_shared<CameraRCLNode>(argc, argv);
    auto image_pub_node = std::make_shared<AstraImagePublisherNode>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(camera_node);
    executor.add_node(image_pub_node);

    while (g_running.load() && rclcpp::ok()) {
        executor.spin_some(std::chrono::milliseconds(50));
    }

    g_running.store(false);
    executor.cancel();
    executor.remove_node(camera_node);
    executor.remove_node(image_pub_node);
    camera_node.reset();
    image_pub_node.reset();

    cv::destroyAllWindows();
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
