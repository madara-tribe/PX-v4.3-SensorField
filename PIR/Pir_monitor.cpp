/**

- PIR Sensor Monitor Node (ROS2 C++)
- SeamlessTrack-PX4.2 / px_pir_cpp package
- 
- Reads JSON events from pir_sensor_px.ino via POSIX serial (termios),
- prints to stdout matching pir_sensor_validate.py output format.
- 
- Build dep : rclcpp only (no external JSON library — uses lightweight parser)
- 
- Usage:
- ros2 run px_pir_cpp pir_monitor
- ros2 run px_pir_cpp pir_monitor –ros-args -p port:=/dev/ttyUSB1
  */

#include <rclcpp/rclcpp.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

// ———————————————————————–
// Tiny JSON field extractor (avoids external library dependency)
// Extracts the value of a known string key from a flat JSON object.
// Works for the fixed format emitted by pir_sensor_px.ino.
// ———————————————————————–
static std::string json_get_str(const std::string& json, const std::string& key)
{
// matches: “key”:“value”
std::string pattern = “"” + key + “":"”;
auto pos = json.find(pattern);
if (pos == std::string::npos) return “”;
pos += pattern.size();
auto end = json.find(’”’, pos);
if (end == std::string::npos) return “”;
return json.substr(pos, end - pos);
}

static long json_get_int(const std::string& json, const std::string& key)
{
// matches: “key”:123
std::string pattern = “"” + key + “":”;
auto pos = json.find(pattern);
if (pos == std::string::npos) return -1;
pos += pattern.size();
// skip leading quote if present (string value — shouldn’t happen for int fields)
if (json[pos] == ‘”’) return -1;
return std::strtol(json.c_str() + pos, nullptr, 10);
}

// ———————————————————————–
// Timestamp helper: HH:MM:SS.mmm
// ———————————————————————–
static std::string now_str()
{
using namespace std::chrono;
auto tp  = system_clock::now();
auto ms  = duration_cast<milliseconds>(tp.time_since_epoch()) % 1000;
std::time_t t = system_clock::to_time_t(tp);
std::tm tm_s;
localtime_r(&t, &tm_s);
std::ostringstream oss;
oss << std::setfill(‘0’)
<< std::setw(2) << tm_s.tm_hour << ‘:’
<< std::setw(2) << tm_s.tm_min  << ‘:’
<< std::setw(2) << tm_s.tm_sec  << ‘.’
<< std::setw(3) << ms.count();
return oss.str();
}

// ———————————————————————–
// PIRMonitorNode
// ———————————————————————–
class PIRMonitorNode : public rclcpp::Node
{
public:
PIRMonitorNode() : Node(“pir_monitor”), running_(false), fd_(-1),
detection_count_(0), total_duration_ms_(0)
{
// –– Parameters ––
declare_parameter<std::string>(“port”,    “/dev/ttyUSB1”);
declare_parameter<int>        (“baudrate”, 115200);

```
    const std::string port     = get_parameter("port").as_string();
    const int         baudrate = get_parameter("baudrate").as_int();

    start_time_ = std::chrono::steady_clock::now();

    // ---- Open serial ----
    if (!open_serial(port, baudrate)) {
        RCLCPP_ERROR(get_logger(), "Failed to open serial port. Exiting.");
        throw std::runtime_error("Serial open failed");
    }

    RCLCPP_INFO(get_logger(), "Connected to %s @ %d baud", port.c_str(), baudrate);

    // ---- Reader thread ----
    running_ = true;
    reader_thread_ = std::thread(&PIRMonitorNode::read_loop, this);

    std::cout << std::string(60, '=') << '\n'
              << "PIR Sensor Monitor (ROS2 C++) - Press Ctrl+C to stop\n"
              << std::string(60, '=') << '\n'
              << "Waiting for sensor events...\n\n";
}

~PIRMonitorNode()
{
    running_ = false;
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    if (reader_thread_.joinable()) {
        reader_thread_.join();
    }
    print_summary();
}
```

private:
// ——————————————————————
// Open and configure serial port (POSIX termios)
// ——————————————————————
bool open_serial(const std::string& port, int baudrate)
{
fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
if (fd_ < 0) {
RCLCPP_ERROR(get_logger(), “open(%s): %s”, port.c_str(), strerror(errno));
return false;
}

```
    struct termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        RCLCPP_ERROR(get_logger(), "tcgetattr: %s", strerror(errno));
        return false;
    }

    // Select baud rate
    speed_t speed = B115200;
    switch (baudrate) {
        case 9600:   speed = B9600;   break;
        case 57600:  speed = B57600;  break;
        case 115200: speed = B115200; break;
        default:
            RCLCPP_WARN(get_logger(), "Unsupported baud rate %d, defaulting to 115200", baudrate);
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 8N1, no flow control, raw mode
    tty.c_cflag  = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tty.c_cflag |=  (CLOCAL | CREAD);
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tty.c_oflag &= ~OPOST;

    // Blocking read with 1s timeout
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 10;   // 1.0 second

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        RCLCPP_ERROR(get_logger(), "tcsetattr: %s", strerror(errno));
        return false;
    }

    // Wait for Arduino reset (same as Python: time.sleep(2))
    std::this_thread::sleep_for(std::chrono::seconds(2));
    return true;
}

// ------------------------------------------------------------------
// Background reader thread — reads lines from serial
// ------------------------------------------------------------------
void read_loop()
{
    std::string line_buf;
    char ch;

    while (running_ && rclcpp::ok()) {
        ssize_t n = ::read(fd_, &ch, 1);
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            RCLCPP_ERROR(get_logger(), "read(): %s", strerror(errno));
            break;
        }
        if (n == 0) continue;   // timeout, loop again

        if (ch == '\n') {
            // trim \r if present
            if (!line_buf.empty() && line_buf.back() == '\r') {
                line_buf.pop_back();
            }
            if (!line_buf.empty()) {
                process_line(line_buf);
            }
            line_buf.clear();
        } else {
            line_buf += ch;
        }
    }
}

// ------------------------------------------------------------------
// Parse one line and dispatch
// ------------------------------------------------------------------
void process_line(const std::string& line)
{
    const std::string ts = now_str();

    // Minimal JSON validity check
    if (line.front() != '{' || line.back() != '}') {
        std::cout << '[' << ts << "] RAW: " << line << '\n';
        return;
    }

    const std::string event    = json_get_str(line, "event");
    const long        state    = json_get_int(line, "state");
    const long        duration = json_get_int(line, "dur");
    const long        ts_ard   = json_get_int(line, "ts");
    const long        sid      = json_get_int(line, "sensor_id");

    if (event == "init") {
        std::cout << '[' << ts << "] \u2713 Sensor initialized"
                  << " (id=" << sid << ", Arduino ts: " << ts_ard << "ms)\n";

    } else if (event == "detect_start") {
        ++detection_count_;
        std::cout << '[' << ts << "] \U0001F534 DETECTED  "
                  << "(#" << detection_count_ << ", id=" << sid << ")\n";

    } else if (event == "detect_end") {
        total_duration_ms_ += duration;
        double dur_sec = duration / 1000.0;
        std::cout << '[' << ts << "] \u26AA CLEARED   "
                  << "(duration: " << std::fixed << std::setprecision(2)
                  << dur_sec << "s, id=" << sid << ")\n";

    } else if (event == "heartbeat") {
        const char* state_str = state ? "ACTIVE" : "idle";
        std::cout << '[' << ts << "] \u2665  heartbeat "
                  << '(' << state_str << ", dur: " << duration
                  << "ms, id=" << sid << ")\n";

    } else {
        std::cout << '[' << ts << "] UNKNOWN event: " << line << '\n';
    }

    std::cout.flush();
}

// ------------------------------------------------------------------
// Summary on exit
// ------------------------------------------------------------------
void print_summary()
{
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time_).count();
    double elapsed = elapsed_ms / 1000.0;
    double avg_dur = (detection_count_ > 0)
        ? (total_duration_ms_ / static_cast<double>(detection_count_) / 1000.0)
        : 0.0;

    std::cout << '\n' << std::string(60, '=') << '\n';
    std::cout << "VALIDATION SUMMARY\n";
    std::cout << std::string(60, '=') << '\n';
    std::cout << "  Total runtime:      " << std::fixed << std::setprecision(1)
              << elapsed << " seconds\n";
    std::cout << "  Detection count:    " << detection_count_ << '\n';
    std::cout << "  Average duration:   " << std::setprecision(2)
              << avg_dur << " seconds\n";
    std::cout << "  Total detect time:  "
              << total_duration_ms_ / 1000.0 << " seconds\n";
    std::cout << std::string(60, '=') << '\n';

    if (detection_count_ > 0) {
        std::cout << "\n\u2713 Sensor is working correctly!\n";
    } else {
        std::cout << "\n\u26A0 No detections recorded. Check wiring and warm-up (~30s).\n";
    }
}

// ---- Members ----
std::atomic<bool>   running_;
std::thread         reader_thread_;
int                 fd_;

long                detection_count_;
long                total_duration_ms_;
std::chrono::steady_clock::time_point start_time_;
```

};

// ———————————————————————–
// main
// ———————————————————————–
int main(int argc, char* argv[])
{
rclcpp::init(argc, argv);
try {
auto node = std::make_shared<PIRMonitorNode>();
rclcpp::spin(node);
} catch (const std::exception& e) {
RCLCPP_ERROR(rclcpp::get_logger(“main”), “Exception: %s”, e.what());
}
rclcpp::shutdown();
return 0;
}
