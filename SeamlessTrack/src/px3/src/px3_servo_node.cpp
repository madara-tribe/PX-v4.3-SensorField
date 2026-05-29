// ============================================================
//  px3_servo_node.cpp  — Pattern-B 対応版
//
//  変更点 (Pattern-A → Pattern-B):
//    1. set_pir_pin() 実装追加
//       → SET_PIN_MODE コマンドを送信し、read_loop を起動
//    2. start_read_loop() / stop_read_loop() / read_loop() 追加
//       → pir_watch_node.cpp の read_loop をほぼ流用
//    3. process_report() 追加
//       → DIGITAL_REPORT(D2) を受信 → PirCallback 呼び出し
//    4. Px3ServoNode constructor に PIR ピン初期化追加
//    5. on_pir_change() 追加 → /pir/state publish
//    6. shutdown() に stop_read_loop() 追加
//
//  Pattern-A から変更なし:
//    - servo_attach / servo_write / servo_detach
//    - open_port / write_all / send_command
//    - on_angle / ready_pub / ack_pub
// ============================================================

#include <px3/px3_servo_node.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

using namespace std::chrono_literals;

namespace px3_embedded
{

// ------------------------------------------------------------
// ユーティリティ
// ------------------------------------------------------------
static speed_t to_speed_t(int baudrate)
{
  switch (baudrate) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default:
      throw std::runtime_error("Unsupported baudrate (try 115200)");
  }
}

// ============================================================
//  TelemetrixSerial
// ============================================================

TelemetrixSerial::TelemetrixSerial(const std::string& port, int baudrate)
: port_(port), baudrate_(baudrate)
{
  open_port();
}

TelemetrixSerial::~TelemetrixSerial()
{
  try { shutdown(); } catch (...) {}
}

// ------------------------------------------------------------
//  servo (Pattern-A と変更なし)
// ------------------------------------------------------------
void TelemetrixSerial::servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse)
{
  std::vector<uint8_t> cmd = {
    CMD_SERVO_ATTACH,
    pin,
    static_cast<uint8_t>((min_pulse >> 8) & 0xFF),
    static_cast<uint8_t>( min_pulse       & 0xFF),
    static_cast<uint8_t>((max_pulse >> 8) & 0xFF),
    static_cast<uint8_t>( max_pulse       & 0xFF),
  };
  send_command(cmd);
}

void TelemetrixSerial::servo_write(uint8_t pin, int angle_deg)
{
  angle_deg = std::clamp(angle_deg, 0, 180);
  std::vector<uint8_t> cmd = { CMD_SERVO_WRITE, pin, static_cast<uint8_t>(angle_deg) };
  send_command(cmd);
}

void TelemetrixSerial::servo_detach(uint8_t pin)
{
  std::vector<uint8_t> cmd = { CMD_SERVO_DETACH, pin };
  send_command(cmd);
}

// ------------------------------------------------------------
//  PIR setup [追加]
//    SET_PIN_MODE: {4, CMD_SET_PIN_MODE, pin, INPUT(0), REPORTING_ENABLED(1)}
//    その後 read_loop を起動する
// ------------------------------------------------------------
void TelemetrixSerial::set_pir_pin(uint8_t pin, PirCallback cb)
{
  pir_cb_ = std::move(cb);

  // SET_PIN_MODE コマンド送信
  // パケット長フィールド(4) + cmd(1) + pin + mode + reporting_enabled
  uint8_t cmd[5] = {4, CMD_SET_PIN_MODE, pin, PIN_MODE_INPUT, REPORTING_ENABLED};
  {
    std::lock_guard<std::mutex> lk(write_mtx_);
    ::write(fd_, cmd, sizeof(cmd));
  }

  // read_loop 起動
  start_read_loop();
}

// ------------------------------------------------------------
//  shutdown [変更] stop_read_loop() を追加
// ------------------------------------------------------------
void TelemetrixSerial::shutdown()
{
  if (shutdown_done_.exchange(true)) return;

  // read_loop 停止を先に行う（fd_ を close する前に）
  stop_read_loop();   // [追加]

  try {
    servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  } catch (...) {}

  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

// ------------------------------------------------------------
//  open_port (Pattern-A と変更なし)
// ------------------------------------------------------------
void TelemetrixSerial::open_port()
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd_ < 0) {
    throw std::runtime_error(
      "Failed to open serial port: " + port_ + " (" + std::strerror(errno) + ")");
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0)
    throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));

  cfsetospeed(&tty, to_speed_t(baudrate_));
  cfsetispeed(&tty, to_speed_t(baudrate_));

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag  = 0;
  tty.c_oflag  = 0;
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 10;   // 1s read タイムアウト（read_loop の polling 間隔）

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |=  (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0)
    throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));

  tcflush(fd_, TCIOFLUSH);
}

// ------------------------------------------------------------
//  write_all / send_command (Pattern-A と変更なし)
// ------------------------------------------------------------
void TelemetrixSerial::write_all(const uint8_t* data, size_t len)
{
  size_t off = 0;
  while (off < len) {
    ssize_t n = ::write(fd_, data + off, len - off);
    if (n < 0) {
      if (errno == EINTR) continue;
      throw std::runtime_error("Serial write failed: " + std::string(std::strerror(errno)));
    }
    off += static_cast<size_t>(n);
  }
}

void TelemetrixSerial::send_command(const std::vector<uint8_t>& cmd_without_len)
{
  if (cmd_without_len.empty())      throw std::runtime_error("Empty command");
  if (cmd_without_len.size() > 255) throw std::runtime_error("Command too long");

  std::vector<uint8_t> pkt;
  pkt.reserve(cmd_without_len.size() + 1);
  pkt.push_back(static_cast<uint8_t>(cmd_without_len.size()));
  pkt.insert(pkt.end(), cmd_without_len.begin(), cmd_without_len.end());

  std::lock_guard<std::mutex> lk(write_mtx_);
  write_all(pkt.data(), pkt.size());
}

// ------------------------------------------------------------
//  read_loop 管理 [追加]
// ------------------------------------------------------------
void TelemetrixSerial::start_read_loop()
{
  read_running_.store(true);
  read_thread_ = std::thread(&TelemetrixSerial::read_loop, this);
}

void TelemetrixSerial::stop_read_loop()
{
  read_running_.store(false);
  if (read_thread_.joinable()) read_thread_.join();
}

// pir_watch_node.cpp の read_loop と同じ構造
void TelemetrixSerial::read_loop()
{
  while (read_running_.load() && fd_ >= 0) {
    uint8_t len_byte = 0;
    ssize_t n = ::read(fd_, &len_byte, 1);
    if (n <= 0) continue;  // タイムアウト or エラー → polling 継続

    const uint8_t len = len_byte;
    if (len == 0 || len > 32) continue;  // sanity check

    uint8_t frame[32];
    size_t got = 0;
    while (got < len && read_running_.load()) {
      ssize_t r = ::read(fd_, frame + got, len - got);
      if (r > 0) got += static_cast<size_t>(r);
    }
    if (got < len) break;

    process_report(frame, len);
  }
}

// pir_watch_node.cpp の process_report / DIGITAL_REPORT 処理と同じ
void TelemetrixSerial::process_report(const uint8_t* frame, uint8_t len)
{
  if (len < 1) return;
  const uint8_t report_type = frame[0];

  switch (report_type) {
    case REPORT_DIGITAL:
      // [DIGITAL_REPORT, pin, value]
      if (len >= 3 && pir_cb_) {
        pir_cb_(frame[1], frame[2]);
      }
      break;

    case REPORT_I_AM_HERE:
    case REPORT_FIRMWARE:
      // 起動確認用レポートは無視（必要なら上位でハンドルする）
      break;

    default:
      break;
  }
}

// ============================================================
//  Px3ServoNode
// ============================================================

Px3ServoNode::Px3ServoNode(const rclcpp::NodeOptions& options)
: Node("px3", options)
{
  const auto port = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
  const auto baud = declare_parameter<int>("baudrate", 115200);
  x_center_deg_   = declare_parameter<double>("x_center_deg", 90.0);
  y_center_deg_   = declare_parameter<double>("y_center_deg", 60.0);
  const int pir_pin = declare_parameter<int>("pir_pin", PIR_PIN); // [追加]

  const double x_plus_min = 544.0;
  const double x_plus_max = 2400.0;
  const double y_plus_min = 544.0;
  const double y_plus_max = 2400.0;
  bool init_ok = false;

  // ----------------------------------------------------------
  //  /pir/state publisher [追加]
  //  QoS: reliable volatile 10
  //  watch_node が subscribe する
  // ----------------------------------------------------------
  pir_state_pub_ = create_publisher<std_msgs::msg::Bool>("/pir/state", 10);

  try {
    board_ = std::make_unique<TelemetrixSerial>(port, baud);

    // Arduino の reset 完了を待つ（Pattern-A と同じ）
    std::this_thread::sleep_for(std::chrono::seconds(4));

    // servo 初期化 (Pattern-A と同じ)
    board_->servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    board_->servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    board_->servo_attach(static_cast<uint8_t>(SERVO_X_PIN),
                         static_cast<uint16_t>(x_plus_min),
                         static_cast<uint16_t>(x_plus_max));
    board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN),
                        static_cast<int>(x_center_deg_));
    RCLCPP_INFO(get_logger(), "x_center_deg=%.3f was sent", x_center_deg_);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    board_->servo_attach(static_cast<uint8_t>(SERVO_Y_PIN),
                         static_cast<uint16_t>(y_plus_min),
                         static_cast<uint16_t>(y_plus_max));
    board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN),
                        static_cast<int>(y_center_deg_));
    RCLCPP_INFO(get_logger(), "y_center_deg=%.3f was sent", y_center_deg_);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // ----------------------------------------------------------
    //  PIR ピン設定 [追加]
    //  SET_PIN_MODE D2 + read_loop 起動
    //  コールバックで on_pir_change() を呼ぶ
    // ----------------------------------------------------------
    board_->set_pir_pin(
      static_cast<uint8_t>(pir_pin),
      [this](uint8_t pin, uint8_t value) {
        on_pir_change(pin, value);
      });
    RCLCPP_INFO(get_logger(), "px3: PIR D%d configured (reporting ON)", pir_pin);

    init_ok = true;
    RCLCPP_INFO(get_logger(), "px3: serial OK (servo + PIR)");

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "px3: serial init failed: %s", e.what());
  }

  // /px3_ready publish (Pattern-A と同じ)
  auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  ready_pub_ = create_publisher<std_msgs::msg::Bool>("px3_ready", ready_qos);

  std_msgs::msg::Bool ready_msg;
  ready_msg.data = init_ok;
  ready_pub_->publish(ready_msg);

  // /px3_ack publisher (Pattern-A と同じ)
  ack_pub_ = create_publisher<std_msgs::msg::Bool>("px3_ack", 10);

  // /inference subscriber (Pattern-A と同じ)
  sub_ = create_subscription<custom_msgs::msg::AbsResult>(
    "inference", 10,
    std::bind(&Px3ServoNode::on_angle, this, std::placeholders::_1));
}

Px3ServoNode::~Px3ServoNode()
{
  try {
    if (board_) board_->shutdown();
  } catch (...) {}
}

// on_angle (Pattern-A と変更なし)
void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg)
{
  if (board_) {
    if (msg->x_angle != 0.0f)
      board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN),
                          static_cast<int>(msg->x_angle));
    if (msg->y_angle != 0.0f)
      board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN),
                          static_cast<int>(msg->y_angle));
  }

  std_msgs::msg::Bool ack;
  ack.data = true;
  ack_pub_->publish(ack);
}

// ----------------------------------------------------------
//  on_pir_change [追加]
//    read_loop スレッドから呼ばれる。
//    デバウンスは pir_watch_node.cpp と同様に前回値との比較で行う。
//    publish は rclcpp スレッドセーフな方法で行う。
// ----------------------------------------------------------
void Px3ServoNode::on_pir_change(uint8_t /*pin*/, uint8_t value)
{
  const bool new_state = (value != 0);
  const bool old_state = pir_detected_.exchange(new_state);
  if (new_state == old_state) return;  // 変化なし → 無視（デバウンス兼用）

  // /pir/state publish
  // read_loop スレッドからの呼び出しだが、rclcpp publisher は
  // マルチスレッドから呼び出し可能（内部でロック済み）
  std_msgs::msg::Bool msg;
  msg.data = new_state;
  pir_state_pub_->publish(msg);

  // ログは RCLCPP_INFO_STREAM を避け、printf 系を使う
  // (read スレッドから logger を呼ぶと稀に問題になるため)
  // 必要なら get_logger() でも問題は出ないケースが多いが保守的に扱う
}

}  // namespace px3_embedded
