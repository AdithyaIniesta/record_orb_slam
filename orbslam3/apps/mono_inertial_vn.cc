// mono_inertial_vn - real-time ORB-SLAM3 MONOCULAR-INERTIAL: one camera + a VectorNav IMU, on the Jetson.
//
//   mono_inertial_vn VOCABULARY SETTINGS.yaml [options]
//   mono_inertial_vn --imu-test [FILE.csv] [--imu PORT] [--rate HZ] [--seconds N]     only the IMU: check it, or record it for Kalibr
//
//   --camera DEV   /dev/video0        --format UYVY|YUYV   UYVY        --fps N   60        (size = Camera.width/height of the settings)
//   --imu PORT     auto               --imu-filtered       use the sensor's Kalman-filter output (normally not wanted)
//   --udp HOST:PORT   poses as text, same messages as mono_live        --name NAME   --seconds N   --viewer
//   --source "GST"    other GStreamer source instead of the camera (must give NV12 or GRAY8 of the settings' size)
//
// Capture is the pipeline of jetson-tracking-perception: v4l2src -> nvvidconv -> appsink that keeps only the newest frame. SLAM needs
// gray, which is the Y plane of NV12, so the conversion to BGR is left out. Frame time = V4L2 time on CLOCK_MONOTONIC.
// Settings: IMU.T_b_c1, IMU.Noise..., IMU.Frequency (= the rate asked from the sensor) and IMU.TimeShift (Kalibr: t_imu = t_cam + shift).
// The scale is metric once "metric" is shown; that needs movement with real acceleration in the first seconds. UDP poses are the camera's,
// in the map, where z points up from then on.
// Files on exit: f_NAME.txt, kf_NAME.txt (EuRoC: t_ns x y z qx qy qz qw). ORB-SLAM3 writes these as poses of the IMU relative to the
// IMU at the first keyframe, so with the sensor mounted flat z points down there.
#include <System.h>

#include <arpa/inet.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/video/video.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include "vectornav_imu.h"

static std::atomic<bool> g_stop(false);
static void onSignal(int) { g_stop = true; }

static double seconds()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// ---------------------------------------------------------------- camera
class Camera
{
public:
    ~Camera() { stop(); }

    bool start(const std::string &source, int width, int height, std::string &error)
    {
        width_ = width; height_ = height;
        const std::string text = source + " ! appsink name=sink emit-signals=false sync=false max-buffers=1 drop=true";
        GError *e = nullptr;
        pipe_ = gst_parse_launch(text.c_str(), &e);
        if (e) { error = e->message; g_error_free(e); return false; }
        sink_ = gst_bin_get_by_name(GST_BIN(pipe_), "sink");
        gst_element_set_state(pipe_, GST_STATE_PLAYING);
        if (gst_element_get_state(pipe_, nullptr, nullptr, 5 * GST_SECOND) == GST_STATE_CHANGE_FAILURE)
        {
            error = busError();
            return false;
        }
        base_ = gst_element_get_base_time(pipe_);
        return true;
    }

    void stop()
    {
        if (!pipe_) return;
        gst_element_set_state(pipe_, GST_STATE_NULL);
        gst_element_get_state(pipe_, nullptr, nullptr, 2 * GST_SECOND);           // so the kernel really releases the device
        if (sink_) gst_object_unref(sink_);
        gst_object_unref(pipe_);
        pipe_ = sink_ = nullptr;
    }

    // newest frame; false after 200 ms without one
    bool next(cv::Mat &gray, double &t)
    {
        GstSample *sample = gst_app_sink_try_pull_sample(GST_APP_SINK(sink_), 200 * GST_MSECOND);
        if (!sample) return false;
        GstBuffer *buffer = gst_sample_get_buffer(sample);
        GstVideoInfo info;
        GstVideoFrame image;
        bool good = false;
        // plane 0 of NV12 / GRAY8 is the gray image; the video API knows its row length, also when the driver pads it
        if (buffer && gst_video_info_from_caps(&info, gst_sample_get_caps(sample)) && gst_video_frame_map(&image, &info, buffer, GST_MAP_READ))
        {
            if (GST_VIDEO_FRAME_WIDTH(&image) == width_ && GST_VIDEO_FRAME_HEIGHT(&image) == height_)
            {
                cv::Mat(height_, width_, CV_8UC1, GST_VIDEO_FRAME_PLANE_DATA(&image, 0), GST_VIDEO_FRAME_PLANE_STRIDE(&image, 0)).copyTo(gray);
                const double arrival = seconds();
                t = GST_BUFFER_PTS_IS_VALID(buffer) ? (base_ + GST_BUFFER_PTS(buffer)) * 1e-9 : arrival;
                if (std::fabs(t - arrival) > 1.0)
                {
                    if (!warned_) std::fprintf(stderr, "[live] camera time is %.1f s off, using arrival time\n", t - arrival);
                    warned_ = true;
                    t = arrival;
                }
                good = true;
            }
            gst_video_frame_unmap(&image);
        }
        gst_sample_unref(sample);
        return good;
    }

    std::string busError()
    {
        std::string text;
        GstBus *bus = gst_element_get_bus(pipe_);
        while (GstMessage *m = gst_bus_pop_filtered(bus, (GstMessageType)(GST_MESSAGE_ERROR | GST_MESSAGE_EOS)))
        {
            if (GST_MESSAGE_TYPE(m) == GST_MESSAGE_ERROR)
            {
                GError *e = nullptr;
                gst_message_parse_error(m, &e, nullptr);
                text = e->message;
                g_error_free(e);
            }
            else text = "end of stream";
            gst_message_unref(m);
        }
        gst_object_unref(bus);
        return text;
    }

private:
    GstElement *pipe_ = nullptr, *sink_ = nullptr;
    GstClockTime base_ = 0;
    int width_ = 0, height_ = 0;
    bool warned_ = false;
};

static std::string cameraSource(const std::string &device, const std::string &format, int width, int height, int fps)
{
    GstElementFactory *vic = gst_element_factory_find("nvvidconv");
    const std::string convert = vic ? "nvvidconv" : "videoconvert";
    if (vic) gst_object_unref(vic);
    return "v4l2src device=" + device + " ! video/x-raw,format=" + (format == "UYVY" ? "UYVY" : "YUY2") + ",width=" + std::to_string(width) +
           ",height=" + std::to_string(height) + ",framerate=" + std::to_string(fps) + "/1 ! " + convert + " ! video/x-raw,format=NV12";
}

// ---------------------------------------------------------------- IMU only: check, or record for Kalibr
static int imuTest(VectorNavImu &imu, const std::string &file, double limit)
{
    FILE *csv = nullptr;
    if (!file.empty())
    {
        csv = std::fopen(file.c_str(), "w");
        if (!csv) { std::perror(file.c_str()); return 1; }
        std::fprintf(csv, "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                          "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n");
        std::fprintf(stderr, "recording to %s, Ctrl+C stops\n", file.c_str());
    }
    std::fprintf(stderr, "keep the sensor still: |accel| must be about 9.81. Lying flat, z must be about -9.8\n");
    const double begin = seconds();
    std::vector<ImuSample> samples;
    while (!g_stop && imu.ok() && (limit <= 0 || seconds() - begin < limit))
    {
        double a[3] = {0, 0, 0}, g[3] = {0, 0, 0};
        size_t n = 0;
        for (const double end = seconds() + 1.0; seconds() < end && !g_stop;)
        {
            if (!imu.samplesUntil(seconds() - 0.02, 0.2, samples)) continue;
            for (const ImuSample &s : samples)
            {
                a[0] += s.ax; a[1] += s.ay; a[2] += s.az; g[0] += s.gx; g[1] += s.gy; g[2] += s.gz; ++n;
                if (csv) std::fprintf(csv, "%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", (long long)std::llround(s.t * 1e9), s.gx, s.gy, s.gz, s.ax, s.ay, s.az);
            }
            usleep(10000);
        }
        if (!n) continue;
        for (int i = 0; i < 3; ++i) { a[i] /= n; g[i] /= n; }
        const VectorNavImu::Stats st = imu.stats();
        std::fprintf(stderr, "[imu] %5.1f Hz | accel %7.3f %7.3f %7.3f  |a| %6.3f m/s2 | gyro %7.4f %7.4f %7.4f rad/s | lost %llu bad %llu | clock +-%.2f ms\n",
                     st.rate, a[0], a[1], a[2], std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), g[0], g[1], g[2],
                     (unsigned long long)st.missed, (unsigned long long)st.badCrc, st.offsetSpreadMs);
    }
    if (csv) std::fclose(csv);
    if (!imu.ok()) { std::fprintf(stderr, "[imu] the sensor stopped sending\n"); return 1; }
    return 0;
}

// ---------------------------------------------------------------- main
int main(int argc, char **argv)
{
    std::vector<std::string> files;
    std::string device = "/dev/video0", format = "UYVY", source, udp, name = "vn", testFile;
    VectorNavImu::Config imuConfig;
    int fps = 60, rate = 0;
    double limit = 0.0;
    bool viewer = false, test = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        const bool more = i + 1 < argc;
        if (a == "--camera" && more) device = argv[++i];
        else if (a == "--format" && more) format = argv[++i];
        else if (a == "--fps" && more) fps = std::atoi(argv[++i]);
        else if (a == "--source" && more) source = argv[++i];
        else if (a == "--imu" && more) imuConfig.port = argv[++i];
        else if (a == "--rate" && more) rate = std::atoi(argv[++i]);
        else if (a == "--imu-filtered") imuConfig.filtered = true;
        else if (a == "--udp" && more) udp = argv[++i];
        else if (a == "--name" && more) name = argv[++i];
        else if (a == "--seconds" && more) limit = std::atof(argv[++i]);
        else if (a == "--viewer") viewer = true;
        else if (a == "--imu-test") { test = true; if (more && argv[i + 1][0] != '-') testFile = argv[++i]; }
        else if (a[0] != '-') files.push_back(a);
        else { std::cerr << "unknown argument " << a << "\n"; return 1; }
    }
    if (!test && files.size() != 2)
    {
        std::cerr << "usage: mono_inertial_vn VOCABULARY SETTINGS.yaml [options]\n       mono_inertial_vn --imu-test [FILE.csv]\n";
        return 1;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    int width = 0, height = 0;
    if (!test)
    {
        cv::FileStorage settings(files[1], cv::FileStorage::READ);
        if (!settings.isOpened()) { std::cerr << "cannot read " << files[1] << "\n"; return 1; }
        cv::Mat Tbc;
        settings["IMU.T_b_c1"] >> Tbc;
        if (Tbc.rows != 4 || Tbc.cols != 4)
        {
            std::cerr << files[1] << " has no IMU.T_b_c1 (camera pose in the IMU frame). Make the file with make_inertial_settings.py\n";
            return 1;
        }
        width = (int)settings["Camera.width"];
        height = (int)settings["Camera.height"];
        if (!settings["IMU.TimeShift"].empty()) imuConfig.timeShift = (double)settings["IMU.TimeShift"];
        if (!rate) rate = (int)std::lround((double)settings["IMU.Frequency"]);
        else if (rate != (int)std::lround((double)settings["IMU.Frequency"])) { std::cerr << "--rate differs from IMU.Frequency in the settings\n"; return 1; }
    }
    if (rate) imuConfig.rate = rate;

    VectorNavImu imu;
    std::string error;
    if (!imu.start(imuConfig, error)) { std::cerr << "[imu] " << error << "\n"; return 1; }
    std::fprintf(stderr, "[live] IMU %s on %s, %d baud, %d Hz, %s, time shift %.2f ms\n", imu.model().c_str(), imu.port().c_str(), imu.baud(),
                 imuConfig.rate, imuConfig.filtered ? "FILTERED output" : "factory-calibrated output", imuConfig.timeShift * 1e3);
    if (test) return imuTest(imu, testFile, limit);

    int sock = -1;
    sockaddr_in dest;
    std::memset(&dest, 0, sizeof(dest));
    if (!udp.empty())
    {
        const size_t c = udp.rfind(':');
        dest.sin_family = AF_INET;
        if (c == std::string::npos || inet_pton(AF_INET, udp.substr(0, c).c_str(), &dest.sin_addr) != 1) { std::cerr << "--udp needs IP:PORT\n"; return 1; }
        dest.sin_port = htons((uint16_t)std::atoi(udp.substr(c + 1).c_str()));
        sock = socket(AF_INET, SOCK_DGRAM, 0);
    }
    const auto send = [&](const char *msg, int n) { if (sock >= 0) sendto(sock, msg, n, 0, (const sockaddr *)&dest, sizeof(dest)); };

    ORB_SLAM3::System SLAM(files[0], files[1], ORB_SLAM3::System::IMU_MONOCULAR, viewer);
    const float scale = SLAM.GetImageScale();

    gst_init(nullptr, nullptr);
    Camera camera;
    if (source.empty()) source = cameraSource(device, format, width, height, fps);
    if (!camera.start(source, width, height, error)) { std::cerr << "[live] camera: " << error << "\n"; return 1; }
    std::fprintf(stderr, "[live] camera %dx%d: %s\n", width, height, source.c_str());

    cv::Mat frame, image;
    std::vector<ImuSample> samples;
    std::vector<ORB_SLAM3::IMU::Point> points;
    double last = -1.0, okSince = 0.0, begin = seconds(), report = begin, sum = 0.0, worst = 0.0, lastFrame = begin;
    int window = 0, state = -1, before = -2, noImu = 0, windowNoImu = 0;
    unsigned long long processed = 0;
    bool tracked = false;
    std::string failure;

    while (!g_stop && (limit <= 0 || seconds() - begin < limit))
    {
        double t;
        if (!camera.next(frame, t))
        {
            const std::string text = camera.busError();
            if (!text.empty() || seconds() - lastFrame > 5.0) { failure = "camera stopped: " + (text.empty() ? "no frames" : text); break; }
            continue;
        }
        lastFrame = seconds();
        if (t <= last) continue;
        if (last < 0) imu.dropBefore(t);                                   // nothing from before the first image
        if (!imu.samplesUntil(t, 0.1, samples))
        {
            if (!imu.ok()) { failure = "the IMU stopped sending"; break; }
            ++noImu; ++windowNoImu;                                        // skip the image; its samples go with the next one
            continue;
        }
        points.clear();
        for (const ImuSample &s : samples) points.emplace_back(s.ax, s.ay, s.az, s.gx, s.gy, s.gz, s.t);

        const auto a = std::chrono::steady_clock::now();
        if (scale != 1.f) cv::resize(frame, image, cv::Size((int)(width * scale), (int)(height * scale)));
        else image = frame;
        const Sophus::SE3f Tcw = SLAM.TrackMonocular(image, t, points);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
        last = t;
        sum += ms; worst = std::max(worst, ms); ++window; ++processed;

        state = SLAM.GetTrackingState();
        if (state == 1 && before != 1 && tracked) send("N", 1);
        if (state == 2 && before != 2) okSince = t;
        before = state;
        if (state == 2)
        {
            tracked = true;
            const Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Vector3f p = Twc.translation();
            const Eigen::Quaternionf q = Twc.unit_quaternion();
            char msg[256];
            send(msg, std::snprintf(msg, sizeof(msg), "P %lld %.6f %.6f %.6f %.6f %.6f %.6f %.6f", (long long)std::llround(t * 1e9),
                                    p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()));
        }

        const double dt = seconds() - report;
        if (dt >= 1.0)
        {
            static const char *names[] = {"no images", "initialising", "TRACKING", "recently lost", "LOST", "tracking (KLT)"};
            // this call crashes inside ORB-SLAM3 before its first keyframe exists, so only once tracking has held for a second
            const bool metric = state == 2 && t - okSince > 1.0 && SLAM.GetTimeFromIMUInit() > 0;
            const VectorNavImu::Stats st = imu.stats();
            std::fprintf(stderr, "[live] %5.1f fps | track mean %5.1f ms worst %5.1f | IMU %5.1f Hz lost %llu | waited for IMU %d | %s%s\n", window / dt,
                         sum / window, worst, st.rate, (unsigned long long)st.missed, windowNoImu, state >= 0 && state <= 5 ? names[state] : "?",
                         state != 2 ? "" : metric ? ", metric" : ", no scale yet: keep moving");
            char msg[128];
            send(msg, std::snprintf(msg, sizeof(msg), "S %d %.1f %.1f %d", state, window / dt, sum / window, windowNoImu));
            report = seconds(); sum = worst = 0.0; window = windowNoImu = 0;
        }
    }
    if (!failure.empty()) std::fprintf(stderr, "[live] %s\n", failure.c_str());
    std::fprintf(stderr, "[live] %llu frames, %d skipped for missing IMU data, last state %d\n", processed, noImu, state);
    camera.stop();
    imu.stop();
    SLAM.Shutdown();
    if (tracked)                                                           // the writers crash on an empty map
    {
        SLAM.SaveTrajectoryEuRoC("f_" + name + ".txt");
        SLAM.SaveKeyFrameTrajectoryEuRoC("kf_" + name + ".txt");
    }
    else std::fprintf(stderr, "[live] never initialised: no trajectory saved\n");
    return failure.empty() ? 0 : 1;
}
