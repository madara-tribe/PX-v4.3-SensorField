#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

// --- Standard library ---
#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// --- OpenCV ---
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

// --- ROS2 ---
#include "custom_msgs/msg/abs_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

// --- Project ---
#include "control/axis_pd_controller.hpp"
#include "vision/bbox_geometry.hpp"
#include "vision/camera_calibration.hpp"
#include "vision/capture_settings.hpp"
#include "yolo_inference.h"

namespace onnx_inference {

static constexpr const char* kPkgPath = "/ros2_ws/work/src/px2/";

class OnnxInferenceNode : public rclcpp::Node {
public:
  explicit OnnxInferenceNode();
  ~OnnxInferenceNode() {
    if (pipeline_thread_.joinable())
      pipeline_thread_.join();
  }

private:
  enum class Mode { WATCH, DETECT_TRACK };

  // ===== ROS I/O =====
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<custom_msgs::msg::AbsResult>::SharedPtr pub_abs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ready_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;
  std::atomic<bool> wakeup_requested_{false};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ack_sub_;
  rclcpp::CallbackGroup::SharedPtr ack_group_;
  std::mutex ack_mtx_;
  std::condition_variable ack_cv_;
  bool ack_ready_ = false;

  // ===== Config / resources =====
  std::string pkg_path = kPkgPath;
  std::string device_path;
  cv::VideoCapture cap_;
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;
  std::thread pipeline_thread_;
  Mode mode_{Mode::WATCH};

  // Camera settings
  // watch_*: WATCH モードでのフレーム差分処理に使用するダウンスケール解像度・レート
  // active_*: カメラ初期化時に設定する解像度（モード遷移中は変更しない）
  int watch_width_ = 320;
  int watch_height_ = 240;
  double watch_fps_ = 10.0;

  int active_width_ = 1920;
  int active_height_ = 1080;

  // WATCH motion detection
  int motion_diff_thresh_ = 25;
  double motion_ratio_thresh_ = 0.01;
  int motion_min_frames_ = 2;
  cv::Mat prev_watch_gray_;
  int motion_streak_ = 0;

  // COOLDOWN
  int no_det_frames_ = 0;

  // Servo state
  double servo_x_deg_ = 90.0;
  double servo_y_deg_ = 90.0;
  double x_center_deg_ = 90.0;
  double y_center_deg_ = 60.0;
  double y_max_ = 90.0;
  double y_min_ = 20.0;
  double x_max_ = 90.0;
  double x_min_ = 20.0;

  control::AxisPdController yaw_axis_;
  control::AxisPdController pitch_axis_;
  vision::CameraCalib calib_;

  // ===== Control params =====
  int lost_max_frames_ = 15;
  bool save_frames_ = false;
  bool preproc_enable_{false};

  bool   first_detect_frame_{true};   // 追加：DETECT遷移直後の初回フレームフラグ
  static constexpr double kMinBoxArea = 1.0;
  static constexpr double kTargetYRatio = 0.5;
  // SERVO_ARRIVAL_WAIT_MS (30ms, px3_servo_node.h) + ROS通信マージン (20ms)
  static constexpr int kAckTimeoutMs = 50;
  static constexpr double kYawDeadZoneDeg  = 1.5;   // 追加
  static constexpr double kPitchDeadZoneDeg= 1.5;   // 追加
  double MAX_STEP = 3.0;
  double kp_yaw_ = 0.2;
  double kd_yaw_ = 0.3;
  double kp_pitch_ = 0.2;
  double kd_pitch_ = 0.3;

  // ===== Main pipeline =====
  void callbackInference();
  void runPipelineLoop();

  // ===== Subscription callbacks =====
  // /px_wakeup=true 受信 → wakeup_requested_ フラグを立てる
  void onWakeupReceived(const std_msgs::msg::Bool::SharedPtr msg);

  // /px3_ack=true 受信 → ack_ready_ をセットして wait_for_ack_ms() を解除する
  void onPx3AckReceived(std_msgs::msg::Bool::ConstSharedPtr msg);

  // /px3_ready=true 受信 → px3_ready_ フラグを立てる（DETECT 遷移の許可）
  void onPx3ReadyReceived(const std_msgs::msg::Bool::SharedPtr msg);

  // ===== helpers =====
  bool detectMotionByFrameDiff(const cv::Mat& frame_bgr);
  void enterWatchMode();
  void enterDetectTrackMode();
  void publishWakeup(bool on);
  bool wait_for_ack_ms(int timeout_ms);
  void computeYawDeg(const cv::Rect2d& box, double dt);
  void computePitchDeg(const cv::Rect2d& box, double dt);
  void publishState(float yaw_deg, float pitch_deg);
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame, const cv::Rect2d& roi_img, int frame_id,
                                 const std::string& name_prefix);
};

} // namespace onnx_inference
#endif // ONNX_INFERENCE_HPP_
