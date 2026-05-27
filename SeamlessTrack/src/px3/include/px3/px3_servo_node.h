#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "custom_msgs/msg/abs_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace px3_embedded {

// ============================================================
//  ピン・コマンド定数
// ============================================================

// サーボピン番号（Arduino 側ピン番号）
inline constexpr int SERVO_X_PIN = 10;
inline constexpr int SERVO_Y_PIN = 9;
inline constexpr int PIR_PIN = 2; // SB612B OUT → Arduino D2
// MG996R が目標角度に物理的に到達するまでの待機時間（ms）
// kAckTimeoutMs (inference.h) はこの値 + ROS通信マージンに設定すること
inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;

// Telemetrix コマンド ID
inline constexpr uint8_t CMD_SERVO_ATTACH = 7;
inline constexpr uint8_t CMD_SERVO_WRITE = 8;
inline constexpr uint8_t CMD_SERVO_DETACH = 9;
inline constexpr uint8_t CMD_SET_PIN_MODE = 1;
inline constexpr uint8_t CMD_ARE_U_THERE = 6;

// Telemetrix レポート ID
inline constexpr uint8_t REPORT_DIGITAL = 2; // DIGITAL_REPORT
inline constexpr uint8_t REPORT_I_AM_HERE = 6;
inline constexpr uint8_t REPORT_FIRMWARE = 5;

// ピンモード
inline constexpr uint8_t PIN_MODE_INPUT = 0;
inline constexpr uint8_t REPORTING_ENABLED = 1;

// ============================================================
//  TelemetrixSerial
//    シリアルポートを通じて Arduino と Telemetrix プロトコルで通信する。
//    サーボコマンドの送信（write 側）と、PIR の DIGITAL_REPORT 受信
//    （read_loop スレッド）の両方を担う。
// ============================================================
class TelemetrixSerial {
public:
  // PIR 変化通知コールバック型: on_pir_change(pin, value)
  using PirCallback = std::function<void(uint8_t pin, uint8_t value)>;

  TelemetrixSerial(const std::string& port, int baudrate);
  ~TelemetrixSerial();

  // ----- servo -----
  void servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse);
  void servo_write(uint8_t pin, int angle_deg);
  void servo_detach(uint8_t pin);

  // ----- PIR -----
  // SET_PIN_MODE で指定ピンを digital input + reporting 有効にする
  void set_pir_pin(uint8_t pin, PirCallback cb);

  void shutdown();

private:
  void open_port();
  void write_all(const uint8_t* data, size_t len);
  void send_command(const std::vector<uint8_t>& cmd_without_len);

  // DIGITAL_REPORT を待ち受け、コールバックを呼ぶ read ループ
  void start_read_loop();
  void stop_read_loop();
  void read_loop();
  void process_report(const uint8_t* frame, uint8_t len);

private:
  std::string port_;
  int baudrate_{115200};
  int fd_{-1};

  std::mutex write_mtx_;

  std::atomic<bool> read_running_{false};
  std::thread read_thread_;
  PirCallback pir_cb_;

  std::atomic<bool> shutdown_done_{false};
};

// ============================================================
//  Px3ServoNode
//    /inference トピックを受信してサーボを駆動し、
//    PIR の変化を /pir/state として publish する ROS2 ノード。
// ============================================================
class Px3ServoNode : public rclcpp::Node {
public:
  explicit Px3ServoNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~Px3ServoNode() override;

private:
  // /inference 受信 → サーボ角度書き込み → /px3_ack publish
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg);

  // TelemetrixSerial の read_loop スレッドから呼ばれる PIR 変化通知
  void on_pir_change(uint8_t pin, uint8_t value);

private:
  std::unique_ptr<TelemetrixSerial> board_;
  double x_center_deg_ = 90.0;
  double y_center_deg_ = 60.0;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ack_pub_;
  rclcpp::Subscription<custom_msgs::msg::AbsResult>::SharedPtr sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pir_state_pub_;

  std::atomic<bool> pir_detected_{false};
};

} // namespace px3_embedded
