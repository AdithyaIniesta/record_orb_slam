// See vectornav_imu.h. Message layout: VectorNav VN-100/200/300 user manuals, binary output groups 1 (common) and 3 (IMU).
#include "vectornav_imu.h"

#include <fcntl.h>
#include <glob.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
// Binary message: FA | groups 05 | fields of group 1 | fields of group 3 | payload | CRC
//   group 1 bit 0: TimeStartup, uint64 ns.   group 3 bits 2,3: UncompAccel, UncompGyro   bits 9,10: Accel, AngularRate (filtered)
const uint8_t SYNC = 0xFA, GROUPS = 0x05;
const uint16_t TIME_FIELD = 0x0001, RAW_FIELDS = 0x000C, FILTERED_FIELDS = 0x0600;
const size_t HEADER = 6, PAYLOAD = 8 + 12 + 12, MESSAGE = HEADER + PAYLOAD + 2;

double now()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

uint16_t crc16(const uint8_t *data, size_t length)          // CRC16-CCITT; over a message with its CRC the result is 0
{
    uint16_t crc = 0;
    for (size_t i = 0; i < length; ++i)
    {
        crc = (uint16_t)((crc >> 8) | (crc << 8));
        crc ^= data[i];
        crc ^= (uint16_t)((crc & 0xFF) >> 4);
        crc ^= (uint16_t)(crc << 12);
        crc ^= (uint16_t)((crc & 0xFF) << 5);
    }
    return crc;
}

uint8_t xorChecksum(const std::string &s)
{
    uint8_t c = 0;
    for (char ch : s) c ^= (uint8_t)ch;
    return c;
}

bool speedOf(int baud, speed_t &speed)
{
    switch (baud)
    {
    case 9600: speed = B9600; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    default: return false;
    }
}

std::vector<std::string> candidates()
{
    std::vector<std::string> found;
    for (const char *pattern : {"/dev/serial/by-id/*VectorNav*", "/dev/ttyUSB*"})
    {
        glob_t g;
        if (glob(pattern, 0, nullptr, &g) == 0)
            for (size_t i = 0; i < g.gl_pathc; ++i) found.push_back(g.gl_pathv[i]);
        globfree(&g);
    }
    return found;
}
} // namespace

// ---------------------------------------------------------------- serial port
bool VectorNavImu::openPort(const std::string &device, int baud)
{
    speed_t speed;
    if (!speedOf(baud, speed)) return false;
    if (fd_ >= 0) close(fd_);
    fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) return false;
    termios tio;
    if (tcgetattr(fd_, &tio) != 0) { close(fd_); fd_ = -1; return false; }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) { close(fd_); fd_ = -1; return false; }
    // USB-serial chips hold data back up to 16 ms by default; ask for 1 ms. Not every driver knows this call, which is fine.
    serial_struct serial;
    if (ioctl(fd_, TIOCGSERIAL, &serial) == 0)
    {
        serial.flags |= ASYNC_LOW_LATENCY;
        ioctl(fd_, TIOCSSERIAL, &serial);
    }
    tcflush(fd_, TCIOFLUSH);
    port_ = device;
    baud_ = baud;
    return true;
}

// Sends "$<body>*XX" and waits for the sensor's answer to it. Binary or other data in between is skipped.
bool VectorNavImu::command(const std::string &body, std::string &reply, int timeoutMs)
{
    char tail[8];
    std::snprintf(tail, sizeof(tail), "*%02X\r\n", xorChecksum(body));
    const std::string text = "$" + body + tail, wanted = body.substr(0, std::min<size_t>(body.size(), 8));      // "VNWRG,75"
    if (write(fd_, text.data(), text.size()) != (ssize_t)text.size()) return false;
    std::string in;
    const double end = now() + timeoutMs * 1e-3;
    while (now() < end)
    {
        pollfd p = {fd_, POLLIN, 0};
        if (poll(&p, 1, 20) <= 0) continue;
        char chunk[512];
        const ssize_t n = read(fd_, chunk, sizeof(chunk));
        if (n <= 0) { if (n < 0 && errno != EAGAIN) return false; continue; }
        in.append(chunk, n);
        size_t from = 0;
        while ((from = in.find('$', from)) != std::string::npos)
        {
            const size_t star = in.find('*', from);
            if (star == std::string::npos || star + 2 >= in.size()) break;                                        // not complete yet
            const std::string line = in.substr(from + 1, star - from - 1);
            if (std::strtol(in.substr(star + 1, 2).c_str(), nullptr, 16) == xorChecksum(line))
            {
                if (line.compare(0, 5, "VNERR") == 0) { reply = line; return false; }
                if (line.compare(0, wanted.size(), wanted) == 0) { reply = line; return true; }
            }
            ++from;
        }
        if (in.size() > 65536) in.erase(0, 32768);
    }
    reply = "no answer";
    return false;
}

// ---------------------------------------------------------------- start / stop
bool VectorNavImu::start(const Config &config, std::string &error)
{
    stop();
    config_ = config;
    const std::vector<std::string> devices = config.port == "auto" ? candidates() : std::vector<std::string>{config.port};
    const std::vector<int> bauds = config.baud ? std::vector<int>{config.baud} : std::vector<int>{115200, 921600, 230400, 460800, 57600};
    std::string reply;
    bool found = false, denied = false;
    for (const std::string &device : devices)
    {
        for (int baud : bauds)
        {
            if (!openPort(device, baud)) { denied |= errno == EACCES; break; }
            // two tries: the first answer can be damaged by the sensor's running output
            for (int attempt = 0; attempt < 2 && !found; ++attempt) found = command("VNRRG,01", reply, 250);
            if (found) break;
        }
        if (found) break;
    }
    if (!found)
    {
        if (fd_ >= 0) { close(fd_); fd_ = -1; }
        error = denied ? "no permission for the serial port. Run: sudo usermod -aG dialout $USER   then log in again"
                       : "no VectorNav answered on " + (config.port == "auto" ? std::string("any USB/serial port") : config.port);
        return false;
    }
    model_ = reply.size() > 9 ? reply.substr(9) : "VectorNav";                                                      // "VNRRG,01,VN-100..."

    const int internalRate = model_.compare(0, 6, "VN-300") == 0 ? 400 : 800;
    const int divisor = config.rate > 0 ? internalRate / config.rate : 0;
    if (divisor < 1 || divisor * config.rate != internalRate)
    {
        error = "rate " + std::to_string(config.rate) + " is not possible, use one of 50, 100, 200, 400";
        stop();
        return false;
    }
    if ((double)MESSAGE * config.rate * 10.0 > 0.9 * baud_)
    {
        error = std::to_string(config.rate) + " samples/s do not fit into " + std::to_string(baud_) + " baud; use a lower rate";
        stop();
        return false;
    }

    // Port number 3 / async mode 3 = both serial ports of the sensor, so it does not matter which one the cable is on.
    // Nothing is written to the sensor's flash: after a power cycle it is back to its own settings.
    char binary[64];
    std::snprintf(binary, sizeof(binary), "VNWRG,75,3,%d,%02X,%04X,%04X", divisor, GROUPS, TIME_FIELD,
                  config.filtered ? FILTERED_FIELDS : RAW_FIELDS);
    struct Step { std::string text; bool required; };
    const Step steps[] = {{"VNASY,0", true}, {"VNWRG,06,0,1", false}, {"VNWRG,06,0,2", false},                       // stop other output
                          {"VNWRG,76,0,1,01,0001", false}, {"VNWRG,77,0,1,01,0001", false}, {binary, true}, {"VNASY,1", true}};
    for (const Step &step : steps)
    {
        bool done = false;
        for (int attempt = 0; attempt < 5 && !done; ++attempt) done = command(step.text, reply, 300);
        if (!done && step.required)
        {
            error = "the sensor refused \"" + step.text + "\": " + reply;
            stop();
            return false;
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.clear();
        buckets_.clear();
        haveLatest_ = false;
        samples_ = badCrc_ = missed_ = 0;
        firstSensorT_ = lastSensorT_ = -1.0;
    }
    failed_ = false;
    running_ = true;
    thread_ = std::thread(&VectorNavImu::readLoop, this);
    ImuSample s;
    for (int i = 0; i < 300 && !latest(s); ++i) usleep(10000);
    if (!latest(s))
    {
        error = "the sensor is configured but sends no data";
        stop();
        return false;
    }
    return true;
}

void VectorNavImu::stop()
{
    running_ = false;
    arrived_.notify_all();
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
}

// ---------------------------------------------------------------- reading
void VectorNavImu::readLoop()
{
    std::vector<uint8_t> buffer;
    double lastData = now();
    while (running_)
    {
        pollfd p = {fd_, POLLIN, 0};
        const int ready = poll(&p, 1, 100);
        const double arrival = now();
        if (ready > 0)
        {
            uint8_t chunk[1024];
            const ssize_t n = read(fd_, chunk, sizeof(chunk));
            if (n > 0)
            {
                buffer.insert(buffer.end(), chunk, chunk + n);
                parse(buffer, arrival);
                lastData = arrival;
            }
            else if ((n < 0 && errno != EAGAIN && errno != EINTR) || (n == 0 && (p.revents & (POLLHUP | POLLERR)))) break;   // unplugged
        }
        if (arrival - lastData > 1.0) break;
    }
    if (running_) failed_ = true;
    arrived_.notify_all();
}

void VectorNavImu::parse(std::vector<uint8_t> &buffer, double arrival)
{
    const uint16_t fields = config_.filtered ? FILTERED_FIELDS : RAW_FIELDS;
    const uint8_t header[HEADER] = {SYNC, GROUPS, (uint8_t)(TIME_FIELD & 0xFF), (uint8_t)(TIME_FIELD >> 8),
                                    (uint8_t)(fields & 0xFF), (uint8_t)(fields >> 8)};
    size_t at = 0;
    while (buffer.size() - at >= MESSAGE)
    {
        if (std::memcmp(&buffer[at], header, HEADER) != 0) { ++at; continue; }
        if (crc16(&buffer[at + 1], MESSAGE - 1) != 0)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++badCrc_;
            ++at;
            continue;
        }
        // several messages can arrive in one read: the ones before the last were sent earlier
        const double behind = (double)(buffer.size() - at - MESSAGE) * 10.0 / baud_;
        addSample(&buffer[at + HEADER], arrival - behind);
        at += MESSAGE;
    }
    buffer.erase(buffer.begin(), buffer.begin() + at);
}

void VectorNavImu::addSample(const uint8_t *payload, double arrival)
{
    uint64_t ns;
    float v[6];
    std::memcpy(&ns, payload, 8);
    std::memcpy(v, payload + 8, 24);
    for (float x : v) if (!std::isfinite(x)) return;
    const double sensorT = ns * 1e-9, period = 1.0 / config_.rate;

    std::lock_guard<std::mutex> lock(mutex_);
    if (lastSensorT_ >= 0.0)
    {
        if (sensorT <= lastSensorT_) { if (sensorT < lastSensorT_ - 1.0) failed_ = true; return; }                  // the sensor restarted
        const double steps = (sensorT - lastSensorT_) / period;
        if (steps > 1.5) missed_ += (uint64_t)(steps - 0.5);
    }
    else firstSensorT_ = sensorT;

    // The sensor's own clock is exact from sample to sample; the arrival time is late by a varying amount, never early.
    // So the smallest (arrival - sensor time) of the last 10 s, less the time the message needs on the wire, is the clock
    // offset. It is kept in 1 s buckets and followed slowly (at most 0.2 ms per second), so time stamps never jump.
    const double difference = arrival - sensorT - MESSAGE * 10.0 / baud_;
    if (buckets_.empty() || sensorT - buckets_.back().start >= 1.0) buckets_.push_back({sensorT, difference});
    else buckets_.back().lowest = std::min(buckets_.back().lowest, difference);
    while (buckets_.size() > 10) buckets_.pop_front();
    double lowest = buckets_.front().lowest, highest = lowest;
    for (const Bucket &b : buckets_) { lowest = std::min(lowest, b.lowest); highest = std::max(highest, b.lowest); }
    spread_ = highest - lowest;
    const bool settling = sensorT - firstSensorT_ < 1.0;
    if (settling) offset_ = lowest;
    else
    {
        const double limit = 2e-4 * (sensorT - lastSensorT_);
        offset_ += std::max(-limit, std::min(limit, lowest - offset_));
    }
    lastSensorT_ = sensorT;
    if (settling) return;                                                                                            // the first second only sets the clock

    latest_ = {sensorT + offset_ - config_.timeShift, v[0], v[1], v[2], v[3], v[4], v[5]};
    haveLatest_ = true;
    ++samples_;
    queue_.push_back(latest_);
    while (queue_.size() > (size_t)config_.rate * 30) queue_.pop_front();
    arrived_.notify_all();
}

// ---------------------------------------------------------------- handing out samples
bool VectorNavImu::samplesUntil(double t, double timeoutS, std::vector<ImuSample> &out)
{
    out.clear();
    std::unique_lock<std::mutex> lock(mutex_);
    const auto have = [&] { return !queue_.empty() && queue_.back().t >= t; };
    arrived_.wait_for(lock, std::chrono::duration<double>(timeoutS), [&] { return have() || !running_ || failed_; });
    if (!have()) return false;
    while (!queue_.empty())
    {
        out.push_back(queue_.front());
        queue_.pop_front();
        if (out.back().t >= t) break;
    }
    return true;
}

void VectorNavImu::dropBefore(double t)
{
    std::lock_guard<std::mutex> lock(mutex_);
    while (!queue_.empty() && queue_.front().t < t) queue_.pop_front();
}

bool VectorNavImu::latest(ImuSample &out)
{
    std::lock_guard<std::mutex> lock(mutex_);
    out = latest_;
    return haveLatest_;
}

VectorNavImu::Stats VectorNavImu::stats()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const double span = lastSensorT_ - firstSensorT_ - 1.0;
    return {samples_, badCrc_, missed_, span > 0.1 ? samples_ / span : 0.0, spread_ * 1e3};
}
