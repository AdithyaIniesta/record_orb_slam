// VectorNavImu - reads a VectorNav (VN-100/110, VN-200, VN-300) over USB/serial and gives IMU samples on this computer's
// CLOCK_MONOTONIC, the clock of the camera frames. No VectorNav SDK, no ORB-SLAM3 needed.
//
// The values are the factory-calibrated accelerometer and gyro ("UncompAccel", "UncompGyro"): scale, alignment and temperature
// are corrected, the sensor's own Kalman filter is NOT applied. ORB-SLAM3 estimates the biases itself, so a filter that also
// changes them underneath would hurt. Set Config::filtered = true for the filter-compensated values instead.
//
// Units m/s^2 and rad/s. Axes: as printed on the sensor (x forward, y right, z down); lying flat it reads about -9.8 on z.
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct ImuSample
{
    double t;                 // seconds, CLOCK_MONOTONIC
    float ax, ay, az;         // m/s^2, specific force (includes gravity)
    float gx, gy, gz;         // rad/s
};

class VectorNavImu
{
public:
    struct Config
    {
        std::string port = "auto";    // "auto" or a device such as /dev/ttyUSB0
        int baud = 0;                 // 0 = try the usual ones (the sensor's default is 115200)
        int rate = 200;               // samples per second
        bool filtered = false;        // false: factory-calibrated only; true: also bias-corrected by the sensor's Kalman filter
        double timeShift = 0.0;       // seconds taken off every time stamp (Kalibr: t_imu = t_cam + shift)
    };
    struct Stats { uint64_t samples, badCrc, missed; double rate, offsetSpreadMs; };

    ~VectorNavImu() { stop(); }
    bool start(const Config &config, std::string &error);     // finds and configures the sensor, then reads in a thread
    void stop();
    bool ok() const { return running_ && !failed_; }          // false after the cable is pulled

    // All samples not handed out yet, up to and including the FIRST one at or after time t (ORB-SLAM3 needs that one to
    // interpolate). Waits for it up to timeoutS. Returns false, and hands out nothing, when it did not arrive.
    bool samplesUntil(double t, double timeoutS, std::vector<ImuSample> &out);
    void dropBefore(double t);                                // forget everything older than t
    bool latest(ImuSample &out);

    const std::string &model() const { return model_; }
    const std::string &port() const { return port_; }
    int baud() const { return baud_; }
    Stats stats();

private:
    bool openPort(const std::string &device, int baud);
    bool command(const std::string &body, std::string &reply, int timeoutMs);
    void readLoop();
    void parse(std::vector<uint8_t> &buffer, double arrival);
    void addSample(const uint8_t *payload, double arrival);

    Config config_;
    int fd_ = -1, baud_ = 0;
    std::string port_, model_;
    std::thread thread_;
    std::atomic<bool> running_{false}, failed_{false};

    std::mutex mutex_;
    std::condition_variable arrived_;
    std::deque<ImuSample> queue_;
    ImuSample latest_{};
    bool haveLatest_ = false;
    uint64_t samples_ = 0, badCrc_ = 0, missed_ = 0;

    // sensor clock -> CLOCK_MONOTONIC
    struct Bucket { double start, lowest; };
    std::deque<Bucket> buckets_;
    double offset_ = 0.0, firstSensorT_ = -1.0, lastSensorT_ = -1.0, spread_ = 0.0;
};
