#include "inference.h"
#include "px3/px3_servo_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <filesystem>

#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define ONNX_YOLO_PATH  "weights/yolov7Tiny_640_640.onnx"
#define CALIB_YAML_PATH "weights/calib_result.yaml"

using namespace std::chrono_literals;

namespace onnx_inference
{

OnnxInferenceNode::OnnxInferenceNode()
: Node("px2")
{
  // -------------------- parameters --------------------
  device_path          = declare_parameter<std::string>("device_path", "/dev/video0");

  watch_width_         = declare_parameter<int>   ("watch_width",  320);
  watch_height_        = declare_parameter<int>   ("watch_height", 240);
  watch_fps_           = declare_parameter<double>("watch_fps",    2.0);

  active_width_        = declare_parameter<int>   ("active_width",  1920);
  active_height_       = declare_parameter<int>   ("active_height", 1080);
  active_fps_          = declare_parameter<double>("active_fps",    30.0);

  motion_diff_thresh_  = declare_parameter<int>   ("motion_diff_thresh",  25);
  motion_ratio_thresh_ = declare_parameter<double>("motion_ratio_thresh", 0.01);
  motion_min_frames_   = declare_parameter<int>   ("motion_min_frames",   2);

  lost_max_frames_     = declare_parameter<int>("lost_max_frames", 15);

  save_frames_         = declare_parameter<bool>("save_frames", false);

  preproc_enable_      = declare_parameter<bool>("preprocess_enable", true);

  x_max_               = declare_parameter<double>("xmax",        180.0);
  x_min_               = declare_parameter<double>("xmin",          0.0);
  y_max_               = declare_parameter<double>("ymax",         90.0);
  y_min_               = declare_parameter<double>("ymin",         20.0);
  x_center_deg_        = declare_parameter<double>("x_center_deg",  90.0);
  y_center_deg_        = declare_parameter<double>("y_center_deg",  60.0);

  // -------------------- axis controller --------------------
  yaw_axis_.Kp           = kp_yaw_;
  yaw_axis_.Kd           = kd_yaw_;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg   = x_center_deg_;
  yaw_axis_.min_deg      = x_min_;
  yaw_axis_.max_deg      = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp           = kp_pitch_;
  pitch_axis_.Kd           = kd_pitch_;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg   = y_center_deg_;
  pitch_axis_.min_deg      = y_min_;
  pitch_axis_.max_deg      = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);

  // -------------------- publishers/subscribers --------------------
  {
    rclcpp::QoS qos(10);
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }

  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);

    // -------------------------------------------------------
    // [変更] wakeup_sub_
    //   Before: ラムダで直接記述
    //     [this](const std_msgs::msg::Bool::SharedPtr msg) {
    //       if (msg->data) wakeup_requested_.store(true);
    //     }
    //   After: メンバ関数 onWakeupReceived() に分離
    //          std::bind で this を束縛して渡す
    // -------------------------------------------------------
    wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px_wakeup", qos,
      std::bind(&OnnxInferenceNode::onWakeupReceived, this,
                std::placeholders::_1));

    publishWakeup(false);
  }

  // -------------------------------------------------------
  // [変更] px3_ack_sub_
  //   Before: ラムダで直接記述
  //     [this](std_msgs::msg::Bool::ConstSharedPtr m) {
  //       if (!m->data) return;
  //       { std::lock_guard<std::mutex> lk(ack_mtx_); ack_ready_ = true; }
  //       ack_cv_.notify_one();
  //     }
  //   After: メンバ関数 onPx3AckReceived() に分離
  //          std::bind で this を束縛して渡す
  // -------------------------------------------------------
  ack_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  px3_ack_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      std::bind(&OnnxInferenceNode::onPx3AckReceived, this,
                std::placeholders::_1),
      opts);

  // -------------------------------------------------------
  // [変更] px3_ready_sub_
  //   Before: ラムダで直接記述
  //     [this](const std_msgs::msg::Bool::SharedPtr msg){
  //       if (msg->data) {
  //         px3_ready_ = true;
  //         RCLCPP_INFO(get_logger(), "px2: received px3_ready=True");
  //       }
  //     }
  //   After: メンバ関数 onPx3ReadyReceived() に分離
  //          std::bind で this を束縛して渡す
  // -------------------------------------------------------
  {
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    px3_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ready", ready_qos,
      std::bind(&OnnxInferenceNode::onPx3ReadyReceived, this,
                std::placeholders::_1));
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
  if (vision::loadCalibrationFile(pkg_path + CALIB_YAML_PATH, active_width_, active_height_, calib_)) {
    RCLCPP_INFO(get_logger(), "Loaded calibration: (calib %dx%d -> active %dx%d)",
      calib_.calib_w, calib_.calib_h, active_width_, active_height_);
  } else {
    RCLCPP_WARN(get_logger(), "Calibration not loaded.");
    throw std::runtime_error("Calibration not loaded");
  }

  yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));

  timer_ = create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

// ============================================================
//  [追加] onWakeupReceived()
//
//  役割:
//    watch_node が PIR 検知後に publish する
//    /px_wakeup=true を受け取り、wakeup_requested_ フラグを立てる
//
//  呼ばれるタイミング:
//    watch_node.cpp の publish_wakeup(true) が実行されたとき
//    (on_pir_state() 内で全条件通過後)
//
//  処理:
//    msg->data が true のとき wakeup_requested_.store(true)
//    false のときは何もしない
//    (false = enterWatchMode からの通知。runPipelineLoop 側では
//     exchange(false) で読み取るため、ここでは true のみ処理)
//
//  フラグの使われ方:
//    runPipelineLoop() の WATCH mode ループ内で
//    ext_wakeup = wakeup_requested_.exchange(false) として読み取られ
//    px3_ready_==true と AND を取って enterDetectTrackMode() を呼ぶ
//
//  変更前との対応:
//    ラムダ内の以下のコードがそのままここに移動
//      if (msg->data) wakeup_requested_.store(true);
// ============================================================
void OnnxInferenceNode::onWakeupReceived(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) wakeup_requested_.store(true);
}

// ============================================================
//  [追加] onPx3AckReceived()
//
//  役割:
//    px3 が servo_write を完了したあとに publish する
//    /px3_ack=true を受け取り、publishState() の
//    wait_for_ack_ms() ブロックを解除する
//
//  呼ばれるタイミング:
//    px3_servo_node.cpp の on_angle() が
//    ack_pub_->publish(Bool{true}) を実行したとき
//
//  処理:
//    1. msg->data が false なら無視（念のため）
//    2. ack_mtx_ をロックして ack_ready_ = true
//    3. ack_cv_.notify_one() で wait_for_ack_ms() を解除
//
//  変更前との対応:
//    ラムダ内の以下のコードがそのままここに移動
//      if (!m->data) return;
//      { std::lock_guard<std::mutex> lk(ack_mtx_); ack_ready_ = true; }
//      ack_cv_.notify_one();
// ============================================================
void OnnxInferenceNode::onPx3AckReceived(std_msgs::msg::Bool::ConstSharedPtr msg)
{
  if (!msg->data) return;
  {
    std::lock_guard<std::mutex> lk(ack_mtx_);
    ack_ready_ = true;
  }
  ack_cv_.notify_one();
}

// ============================================================
//  [追加] onPx3ReadyReceived()
//
//  役割:
//    px3 の初期化完了通知 /px3_ready=true を受け取り
//    px3_ready_ フラグを true にする
//    このフラグが true になるまで runPipelineLoop() は
//    DETECT mode に遷移しない
//
//  呼ばれるタイミング:
//    px3_servo_node.cpp の constructor で
//    ready_pub_->publish(Bool{true}) が実行されたとき
//    (transient_local のため px2 の起動タイミングに関わらず届く)
//
//  処理:
//    1. msg->data が true のとき px3_ready_ = true
//    2. ログを出力
//
//  変更前との対応:
//    ラムダ内の以下のコードがそのままここに移動
//      if (msg->data) {
//        px3_ready_ = true;
//        RCLCPP_INFO(get_logger(), "px2: received px3_ready=True");
//      }
// ============================================================
void OnnxInferenceNode::onPx3ReadyReceived(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    px3_ready_ = true;
    RCLCPP_INFO(get_logger(), "px2: received px3_ready=True");
  }
}

// ============================================================
//  以下は変更なし
// ============================================================

bool OnnxInferenceNode::applyCameraSettings(int width, int height, double fps)
{
  return vision::capture::applyCameraSettingsToCap(cap_, get_logger(), width, height, fps);
}

bool OnnxInferenceNode::detectMotionByFrameDiff(const cv::Mat& frame_bgr)
{
  cv::Mat gray;
  cv::cvtColor(frame_bgr, gray, cv::COLOR_BGR2GRAY);

  if (gray.cols != watch_width_ || gray.rows != watch_height_)
    cv::resize(gray, gray, cv::Size(watch_width_, watch_height_), 0, 0, cv::INTER_AREA);

  if (prev_watch_gray_.empty()) {
    gray.copyTo(prev_watch_gray_);
    motion_streak_ = 0;
    return false;
  }

  cv::Mat diff, thr;
  cv::absdiff(gray, prev_watch_gray_, diff);
  cv::threshold(diff, thr, motion_diff_thresh_, 255, cv::THRESH_BINARY);

  const int motion_pixels = cv::countNonZero(thr);
  const double ratio = static_cast<double>(motion_pixels)
                     / (static_cast<double>(watch_width_) * watch_height_);
  prev_watch_gray_ = gray;

  if (ratio > motion_ratio_thresh_) motion_streak_++;
  else                              motion_streak_ = 0;

  return (motion_streak_ >= motion_min_frames_);
}

void OnnxInferenceNode::publishWakeup(bool on)
{
  std_msgs::msg::Bool m;
  m.data = on;
  wakeup_pub_->publish(m);
}

void OnnxInferenceNode::enterWatchMode()
{
  mode_ = Mode::WATCH;
  no_det_frames_ = 0;
  motion_streak_ = 0;
  prev_watch_gray_.release();

  applyCameraSettings(watch_width_, watch_height_, watch_fps_);
  publishWakeup(false);
  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}

void OnnxInferenceNode::enterDetectTrackMode()
{
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);

  applyCameraSettings(active_width_, active_height_, active_fps_);
  publishWakeup(true);

  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                          [this]{ return ack_ready_; });
}

void OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box)
{
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  target_x = active_width_ / 2.0;
  const cv::Point2f p_tgt((float)target_x, p_meas.y);

  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);

  RCLCPP_INFO(get_logger(), "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f",
    yaw_rad, yaw_axis_.prev_err_deg, servo_x_deg_);
}

void OnnxInferenceNode::computePitchDeg(const cv::Rect2d& box)
{
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  const double target_y_local = active_height_ * kTargetYRatio;
  target_y = target_y_local;
  const cv::Point2f p_tgt(p_meas.x, (float)target_y_local);

  const double pitch_rad = control::pitchErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_y_deg_ = pitch_axis_.updateFromErrorRad(pitch_rad);

  RCLCPP_INFO(get_logger(), "pitch_rad=%.3f | err_deg=%.2f | servo_y_deg_=%.2f",
    pitch_rad, pitch_axis_.prev_err_deg, servo_y_deg_);
}

void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg)
{
  { std::lock_guard<std::mutex> lk(ack_mtx_); ack_ready_ = false; }

  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(get_logger(), "px2: publishState X=%.2f Y=%.2f", m.x_angle, m.y_angle);
  pub_abs_->publish(m);

  if (!wait_for_ack_ms(kAckTimeoutMs))
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                                  const cv::Rect2d& roi_img,
                                                  int frame_id,
                                                  const std::string& name_prefix)
{
  if (!save_frames_) return;
  if (roi_img.area() < kMinBoxArea) return;

  // 検出された物体の中心座標を計算
  const int center_x = static_cast<int>(roi_img.x + roi_img.width / 2);
  const int center_y = static_cast<int>(roi_img.y + roi_img.height / 2);

  cv::Mat vis = frame.clone();

  // 検出された物体の中心に十字マーカーを描画
  cv::drawMarker(vis, cv::Point(center_x, center_y), cv::Scalar(0, 0, 255),
                 cv::MARKER_CROSS, 30, 2, cv::LINE_AA);

  // 検出された物体の中心を通る縦線と横線を描画
  cv::line(vis, cv::Point(center_x, 0), cv::Point(center_x, frame.rows),
           cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
  cv::line(vis, cv::Point(0, center_y), cv::Point(frame.cols, center_y),
           cv::Scalar(0, 255, 0), 1, cv::LINE_AA);

  // 検出された物体のバウンディングボックスを描画
  cv::rectangle(vis, roi_img, cv::Scalar(255, 0, 0), 2, cv::LINE_AA);

  const std::filesystem::path out =
    std::filesystem::path(pkg_path) / "data"
    / (name_prefix + std::to_string(frame_id) + ".png");
  cv::imwrite(out.string(), vis);
}

void OnnxInferenceNode::callbackInference()
{
  if (started_) return;
  started_ = true;
  pipeline_thread_ = std::thread(&OnnxInferenceNode::runPipelineLoop, this);
}

void OnnxInferenceNode::runPipelineLoop()
{
  RCLCPP_INFO(get_logger(), "[px2] Starting WATCH->DETECT+TRACK state machine.");

  int frame_id = 0;
  cv::Mat frame;

  while (rclcpp::ok() && cap_.read(frame)) {
    if (frame.empty()) continue;

    if (mode_ == Mode::WATCH) {
      const auto t0 = std::chrono::steady_clock::now();

      const bool motion     = detectMotionByFrameDiff(frame);
      const bool ext_wakeup = wakeup_requested_.exchange(false);
      if ((motion || ext_wakeup) && px3_ready_.load()) {
        enterDetectTrackMode();
        continue;
      }

      const double fps    = (watch_fps_ > 0.0 ? watch_fps_ : 2.0);
      const auto period   = std::chrono::duration<double>(1.0 / fps);
      const auto dt       = std::chrono::steady_clock::now() - t0;
      if (dt < period) std::this_thread::sleep_for(period - dt);

      ++frame_id;
      continue;
    }

    // ===== DETECT+TRACK =====
    const cv::Size imsz = frame.size();
    cv::Mat inputImage            = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results   = yolo_->postprocess(imsz, outputTensors);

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

int main(int argc, char * argv[])
{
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
