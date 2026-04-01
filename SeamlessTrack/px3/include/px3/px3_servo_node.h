#pragma once

// ============================================================
//  px3_servo_node.h  — Pattern-B 対応版
//
//  変更点 (Pattern-A → Pattern-B):
//    1. TelemetrixSerial に read_loop スレッドを追加
//       (PIR DIGITAL_REPORT を受信するため)
//    2. PIR 用コールバック on_pir_change() を追加
//    3. Px3ServoNode に /pir/state publisher を追加
//    4. PIR ピン・Telemetrix report ID の定数を追加
// ============================================================

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

namespace px3_embedded
{

// ============================================================
//  ピン・コマンド定数
// ============================================================
inline constexpr int SERVO_X_PIN = 10;
inline constexpr int SERVO_Y_PIN = 9;
inline constexpr int PIR_PIN     = 2;   // [追加] SB612B OUT → Arduino D2

// Telemetrix コマンド
inline constexpr uint8_t CMD_SERVO_ATTACH  = 7;
inline constexpr uint8_t CMD_SERVO_WRITE   = 8;
inline constexpr uint8_t CMD_SERVO_DETACH  = 9;
inline constexpr uint8_t CMD_SET_PIN_MODE  = 1;   // [追加]
inline constexpr uint8_t CMD_ARE_U_THERE   = 6;   // [追加]

// Telemetrix レポート
inline constexpr uint8_t REPORT_DIGITAL    = 2;   // [追加] DIGITAL_REPORT
inline constexpr uint8_t REPORT_I_AM_HERE  = 6;   // [追加]
inline constexpr uint8_t REPORT_FIRMWARE   = 5;   // [追加]

// PIN モード
inline constexpr uint8_t PIN_MODE_INPUT    = 0;   // [追加]
inline constexpr uint8_t REPORTING_ENABLED = 1;   // [追加]

// ============================================================
//  TelemetrixSerial
//    [変更] read_loop スレッドを追加し、PIR の DIGITAL_REPORT を
//    受信してコールバックで上位に通知する。
//    write 側は Pattern-A と変更なし。
// ============================================================
class TelemetrixSerial
{
public:
  // PIR 変化通知コールバック型: on_pir_change(pin, value)
  using PirCallback = std::function<void(uint8_t pin, uint8_t value)>;

  TelemetrixSerial(const std::string& port, int baudrate);
  ~TelemetrixSerial();

  // ----- servo (Pattern-A と同じ) -----
  void servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse);
  void servo_write(uint8_t pin, int angle_deg);
  void servo_detach(uint8_t pin);

  // ----- PIR setup [追加] -----
  // SET_PIN_MODE で指定ピンを digital input + reporting 有効にする
  void set_pir_pin(uint8_t pin, PirCallback cb);

  void shutdown();

private:
  void open_port();
  void write_all(const uint8_t* data, size_t len);
  void send_command(const std::vector<uint8_t>& cmd_without_len);

  // [追加] read_loop: DIGITAL_REPORT を待ち受けてコールバックを呼ぶ
  void start_read_loop();
  void stop_read_loop();
  void read_loop();
  void process_report(const uint8_t* frame, uint8_t len);

private:
  std::string port_;
  int baudrate_{115200};
  int fd_{-1};

  // write 側ロック (Pattern-A と同じ)
  std::mutex write_mtx_;

  // [追加] read_loop
  std::atomic<bool> read_running_{false};
  std::thread       read_thread_;
  PirCallback       pir_cb_;

  std::atomic<bool> shutdown_done_{false};
};

// ============================================================
//  Px3ServoNode
//    [変更]
//      - /pir/state publisher 追加
//      - on_pir_change() コールバック追加
//      - PIR ピン初期化を constructor に追加
// ============================================================
class Px3ServoNode : public rclcpp::Node
{
public:
  explicit Px3ServoNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~Px3ServoNode() override;

private:
  // servo コマンド受信 (Pattern-A と同じ)
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg);

  // [追加] PIR 変化通知（TelemetrixSerial コールバックから呼ばれる）
  // read_loop スレッドから呼ばれるため、publish のみ行う
  void on_pir_change(uint8_t pin, uint8_t value);

private:
  std::unique_ptr<TelemetrixSerial> board_;
  double x_center_deg_ = 90.0;
  double y_center_deg_ = 60.0;

  // Pattern-A から継続
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr  ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr  ack_pub_;
  rclcpp::Subscription<custom_msgs::msg::AbsResult>::SharedPtr sub_;

  // [追加] /pir/state publisher
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr  pir_state_pub_;

  // [追加] PIR ステート（デバウンス用）
  std::atomic<bool> pir_detected_{false};
};

}  // namespace px3_embedded
