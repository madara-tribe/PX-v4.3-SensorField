// ============================================================
//  inference.cpp  — Pattern-B 対応版
//
//  変更点 (Pattern-A → Pattern-B):
//    [削除] detectMotionByFrameDiff() の実装
//    [変更] runPipelineLoop() の WATCH mode ブロック
//             Before: motion = detectMotionByFrameDiff(frame)
//                     if (motion || ext_wakeup) → DETECT mode
//             After:  ext_wakeup = wakeup_requested_.exchange(false)
//                     if (ext_wakeup && px3_ready_) → DETECT mode
//                     フレームは読み捨てのみ（低解像度・低 fps を維持）
//    [削除] パラメータ宣言:
//             motion_diff_thresh_, motion_ratio_thresh_, motion_min_frames_
//
//  Pattern-A から変更なし:
//    - constructor の全パラメータ宣言（上記3つを除く）
//    - enterWatchMode / enterDetectTrackMode
//    - DETECT+TRACK ループ全体
//    - publishState / computeYawDeg / computePitchDeg
//    - saveThirdsOverlayIfNeeded
// ============================================================

#include "inference.h"
#include "px3/px3_servo_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define ONNX_YOLO_PATH "weights/yolov7Tiny_640_640.onnx"
#define CALIB_YAML_PATH "weights/calib_result.yaml"

using namespace std::chrono_literals;

namespace onnx_inference {

OnnxInferenceNode::OnnxInferenceNode() : Node("px2") {
  // -------------------- parameters --------------------
  device_path = declare_parameter<std::string>("device_path", "/dev/video0");

  watch_width_ = declare_parameter<int>("watch_width", 320);
  watch_height_ = declare_parameter<int>("watch_height", 240);
  watch_fps_ = declare_parameter<double>("watch_fps", 2.0);

  active_width_ = declare_parameter<int>("active_width", 1920);
  active_height_ = declare_parameter<int>("active_height", 1080);
  active_fps_ = declare_parameter<double>("active_fps", 30.0);

  // -------------------------------------------------------
  //  [削除] Pattern-A の frame diff パラメータ宣言:
  //    motion_diff_thresh_  = declare_parameter<int>   ("motion_diff_thresh",  25);
  //    motion_ratio_thresh_ = declare_parameter<double>("motion_ratio_thresh", 0.01);
  //    motion_min_frames_   = declare_parameter<int>   ("motion_min_frames",   2);
  //  Pattern-B では watch mode の遷移トリガーは PIR(/px_wakeup) のみ。
  // -------------------------------------------------------

  lost_max_frames_ = declare_parameter<int>("lost_max_frames", 15);
  save_frames_ = declare_parameter<bool>("save_frames", false);

  preproc_enable_ = declare_parameter<bool>("preprocess_enable", true);

  x_max_ = declare_parameter<double>("xmax", 180.0);
  x_min_ = declare_parameter<double>("xmin", 0.0);
  y_max_ = declare_parameter<double>("ymax", 90.0);
  y_min_ = declare_parameter<double>("ymin", 20.0);
  x_center_deg_ = declare_parameter<double>("x_center_deg", 90.0);
  y_center_deg_ = declare_parameter<double>("y_center_deg", 90.0);

  // -------------------- axis controller --------------------
  yaw_axis_.Kp = kp_yaw_;
  yaw_axis_.Kd = kd_yaw_;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg = x_center_deg_;
  yaw_axis_.min_deg = x_min_;
  yaw_axis_.max_deg = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp = kp_pitch_;
  pitch_axis_.Kd = kd_pitch_;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg = y_center_deg_;
  pitch_axis_.min_deg = y_min_;
  pitch_axis_.max_deg = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);

  // -------------------- publishers/subscribers --------------------
  {
    rclcpp::QoS qos(10);
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }

  {
    // /px_wakeup: transient_local — watch_node が先に起動済みでも受信できる
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);
    wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
        "px_wakeup", qos, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data)
            wakeup_requested_.store(true);
        });
    publishWakeup(false);
  }

  ack_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  px3_ack_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (!m->data)
          return;
        {
          std::lock_guard<std::mutex> lk(ack_mtx_);
          ack_ready_ = true;
        }
        ack_cv_.notify_one();
      },
      opts);

  {
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    px3_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "px3_ready", ready_qos, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data) {
            px3_ready_ = true;
            RCLCPP_INFO(get_logger(), "px2: received px3_ready=True");
          }
        });
  }

  // -------------------- camera --------------------
  RCLCPP_INFO(get_logger(), "Opening camera at: %s", device_path.c_str());
  cap_.open(device_path);
  if (!cap_.isOpened()) {
    RCLCPP_ERROR(get_logger(), "Failed to open camera: %s", device_path.c_str());
    throw std::runtime_error("camera open failed");
  }

  applyCameraSettings(watch_width_, watch_height_, watch_fps_);
  mode_ = Mode::WATCH;

  // -------------------- calibration + model --------------------
  if (vision::loadCalibrationFile(pkg_path + CALIB_YAML_PATH, active_width_, active_height_,
                                  calib_)) {
    RCLCPP_INFO(get_logger(), "Loaded calibration: (calib %dx%d -> active %dx%d)", calib_.calib_w,
                calib_.calib_h, active_width_, active_height_);
  } else {
    RCLCPP_WARN(get_logger(), "Calibration not loaded.");
    throw std::runtime_error("Calibration not loaded");
  }

  yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));

  timer_ = create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

bool OnnxInferenceNode::applyCameraSettings(int width, int height, double fps) {
  return vision::capture::applyCameraSettingsToCap(cap_, get_logger(), width, height, fps);
}

// -------------------------------------------------------
//  [削除] detectMotionByFrameDiff()
//  Pattern-B では WATCH mode のトリガーは PIR のみ。
//  この関数は inference.cpp に存在しない。
// -------------------------------------------------------

void OnnxInferenceNode::publishWakeup(bool on) {
  std_msgs::msg::Bool m;
  m.data = on;
  wakeup_pub_->publish(m);
}

// enterWatchMode: Pattern-A と変更なし
// （frame diff 変数のリセットが不要になったので prev_watch_gray_ release も削除）
void OnnxInferenceNode::enterWatchMode() {
  mode_ = Mode::WATCH;
  no_det_frames_ = 0;
  wakeup_requested_.store(false); // ← 追加: ブロック前にクリア
  applyCameraSettings(watch_width_, watch_height_, watch_fps_);
  publishWakeup(false);
  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}

// enterDetectTrackMode: Pattern-A と変更なし
void OnnxInferenceNode::enterDetectTrackMode() {
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);

  applyCameraSettings(active_width_, active_height_, active_fps_);
  publishWakeup(true); // 念のため（watch_node → px2 の wakeup は届いているが同期のため）

  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms) {
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this] { return ack_ready_; });
}

void OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box) {
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  const double target_x = active_width_ / 2.0;
  const cv::Point2f p_tgt((float)target_x, p_meas.y);

  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);

  RCLCPP_INFO(get_logger(), "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f", yaw_rad,
              yaw_axis_.prev_err_deg, servo_x_deg_);
}

void OnnxInferenceNode::computePitchDeg(const cv::Rect2d& box) {
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  const double target_y_local = active_height_ * kTargetYRatio;
  const cv::Point2f p_tgt(p_meas.x, (float)target_y_local);

  const double pitch_rad = control::pitchErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_y_deg_ = pitch_axis_.updateFromErrorRad(pitch_rad);

  RCLCPP_INFO(get_logger(), "pitch_rad=%.3f | err_deg=%.2f | servo_y_deg_=%.2f", pitch_rad,
              pitch_axis_.prev_err_deg, servo_y_deg_);
}

void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg) {
  {
    std::lock_guard<std::mutex> lk(ack_mtx_);
    ack_ready_ = false;
  }

  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(get_logger(), "px2: publishState X=%.2f Y=%.2f", m.x_angle, m.y_angle);
  pub_abs_->publish(m);

  if (!wait_for_ack_ms(kAckTimeoutMs))
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame, const cv::Rect2d& roi_img,
                                                  int frame_id, const std::string& name_prefix) {
  if (!save_frames_)
    return;
  if (roi_img.area() < kMinBoxArea)
    return;

  const int center_x = static_cast<int>(roi_img.x + roi_img.width / 2);
  const int center_y = static_cast<int>(roi_img.y + roi_img.height / 2);

  cv::Mat vis = frame.clone();
  cv::drawMarker(vis, cv::Point(center_x, center_y), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 30, 2,
                 cv::LINE_AA);
  cv::line(vis, cv::Point(center_x, 0), cv::Point(center_x, frame.rows), cv::Scalar(0, 255, 0), 1,
           cv::LINE_AA);
  cv::line(vis, cv::Point(0, center_y), cv::Point(frame.cols, center_y), cv::Scalar(0, 255, 0), 1,
           cv::LINE_AA);
  cv::rectangle(vis, roi_img, cv::Scalar(255, 0, 0), 2, cv::LINE_AA);

  const std::filesystem::path out =
      std::filesystem::path(pkg_path) / "data" / (name_prefix + std::to_string(frame_id) + ".png");
  cv::imwrite(out.string(), vis);
  RCLCPP_INFO(get_logger(), "px2: saved image -> %s", out.string().c_str());
}

void OnnxInferenceNode::callbackInference() {
  if (started_)
    return;
  started_ = true;
  pipeline_thread_ = std::thread(&OnnxInferenceNode::runPipelineLoop, this);
}

// ============================================================
//  runPipelineLoop — WATCH mode の変更点
//
//  Pattern-A:
//    const bool motion     = detectMotionByFrameDiff(frame);
//    const bool ext_wakeup = wakeup_requested_.exchange(false);
//    if ((motion || ext_wakeup) && px3_ready_.load()) → DETECT mode
//
//  Pattern-B:
//    const bool ext_wakeup = wakeup_requested_.exchange(false);
//    if (ext_wakeup && px3_ready_.load()) → DETECT mode
//    フレームは読み捨て。低 fps スリープで CPU を節約。
//
//  DETECT+TRACK mode: Pattern-A と完全に同じ。
// ============================================================
void OnnxInferenceNode::runPipelineLoop() {
  RCLCPP_INFO(get_logger(), "[px2] Starting WATCH->DETECT+TRACK state machine (Pattern-B).");

  int frame_id = 0;
  cv::Mat frame;

  while (rclcpp::ok() && cap_.read(frame)) {
    if (frame.empty())
      continue;

    // ==================================================
    //  WATCH mode
    // ==================================================
    if (mode_ == Mode::WATCH) {
      const auto t0 = std::chrono::steady_clock::now();

      // -----------------------------------------------
      //  [変更] Pattern-B では frame diff を行わない。
      //  wakeup_requested_ = PIR 経由で watch_node から来る /px_wakeup=true
      // -----------------------------------------------
      const bool ext_wakeup = wakeup_requested_.exchange(false);
      if (ext_wakeup && px3_ready_.load()) {
        enterDetectTrackMode();
        continue;
      }

      // 低 fps を維持してフレームを読み捨て（カメラバッファを空にするため必要）
      const double fps = (watch_fps_ > 0.0 ? watch_fps_ : 2.0);
      const auto period = std::chrono::duration<double>(1.0 / fps);
      const auto dt = std::chrono::steady_clock::now() - t0;
      if (dt < period)
        std::this_thread::sleep_for(period - dt);

      ++frame_id;
      continue;
    }

    // ==================================================
    //  DETECT+TRACK mode (Pattern-A と変更なし)
    // ==================================================
    const cv::Size imsz = frame.size();
    cv::Mat inputImage = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results = yolo_->postprocess(imsz, outputTensors);

    cv::Rect2d box = vision::bbox::findBiggestBBox(results);

    if (box.area() >= kMinBoxArea) {
      no_det_frames_ = 0;
      computeYawDeg(box);
      computePitchDeg(box);
      publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_");

    } else {
      no_det_frames_++;
      if (no_det_frames_ >= lost_max_frames_)
        enterWatchMode();
    }

    ++frame_id;
  }
}

} // namespace onnx_inference

// ============================================================
//  main — Pattern-B: 3ノード構成
//    px3_node (servo + PIR 管理)
//    px2_node (YOLO 推論 + DETECT+TRACK)
//    watch_node は別プロセス (px_pir_cpp パッケージ)
// ============================================================
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  try {
    auto px3_node = std::make_shared<px3_embedded::Px3ServoNode>(
        rclcpp::NodeOptions().use_global_arguments(false));
    auto px2_node = std::make_shared<onnx_inference::OnnxInferenceNode>();

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(px3_node);
    exec.add_node(px2_node);
    exec.spin();

  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
