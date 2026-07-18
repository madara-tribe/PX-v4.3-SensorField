#include "yolo_inference.h"

#include <iostream>

#define ACCURACY 0.25
#define NMS_THRESHOLD 0.45f // NMS の IoU しきい値
#define WARNING false

// ============================================================
//  YOLO11 COCO 80-class model（personに限らず全80クラスを出力）
//    output: [1, 84, 8400]   84 = cx,cy,w,h + 80 class scores
//    列優先 (column-major): rawOutput[f * num_detections + i]
//    raw 出力は NMS 未適用 → ここで cv::dnn::NMSBoxes をかける
//
//    本システムは人物検知専用のため、postprocess() では
//    person チャンネル(kPersonClassId)のスコアのみを読み、
//    他79クラス（bottle等）は評価対象から完全に除外する。
// ============================================================

// Ultralytics COCO標準クラス順で person = index 0
// ※学習/エクスポート時にクラス順を変えていないか要確認
constexpr int kPersonClassId = 0;
std::vector<std::string> kClassNames = {"person"}; // obj_idは常にkPersonClassId

YoloDetect::YoloDetect(const std::string& modelPath, float conf_threshold)
    : conf_threshold_(conf_threshold) {
  sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  sessionOptions.SetIntraOpNumThreads(numthreads);
  if (!WARNING) {
    sessionOptions.SetLogSeverityLevel(4); // suppress warning messages
  }
  session = new Ort::Session(env, modelPath.c_str(), sessionOptions);
}

YoloDetect::~YoloDetect() {
  delete session;
  session = nullptr;
}

std::vector<Result> YoloDetect::postprocess(cv::Size originalImageSize,
                                            std::vector<Ort::Value>& outputTensors) {
  auto* rawOutput = outputTensors[0].GetTensorData<float>();
  std::vector<int64_t> shape = outputTensors[0].GetTensorTypeAndShapeInfo().GetShape();

  // shape: [1, 84, 8400]  (COCO 80class + box 4)
  const int num_features = static_cast<int>(shape[1]);   // 84
  const int num_detections = static_cast<int>(shape[2]); // 8400
  const int num_classes = num_features - 4;              // 80 (personチャンネルのみ使用)

  if (kPersonClassId >= num_classes) {
    throw std::runtime_error(
        "yolo_inference: kPersonClassId is out of range for this model output");
  }

  std::vector<cv::Rect> boxes;
  std::vector<float> confidences;
  std::vector<int> class_ids;

  for (int i = 0; i < num_detections; ++i) {
    // 列優先レイアウト: feature f, detection i → rawOutput[f * num_detections + i]
    float cx = rawOutput[0 * num_detections + i];
    float cy = rawOutput[1 * num_detections + i];
    float w = rawOutput[2 * num_detections + i];
    float h = rawOutput[3 * num_detections + i];

    // COCO 80class中、personチャンネルのスコアのみを見る。
    // 他クラス(bottle等)が高スコアでもここでは一切拾わない → 誤追尾防止。
    const float score = rawOutput[(4 + kPersonClassId) * num_detections + i];

    // 信頼度しきい値未満は誤検出として破棄
    // （これがないと背景の低信頼度な誤検出を追い続けてDETECTから抜けられなくなる）
    if (score < conf_threshold_)
      continue;

    // center 形式 (cx,cy,w,h) → corner 形式 (model/letterbox 640x640 座標)
    float x1 = cx - w * 0.5f;
    float y1 = cy - h * 0.5f;
    float x2 = cx + w * 0.5f;
    float y2 = cy + h * 0.5f;

    // letterbox 座標 → 元画像座標へスケール
    x1 = unpadCoord(x1, pad_size_x, model_width_after_padding, originalImageSize.width);
    x2 = unpadCoord(x2, pad_size_x, model_width_after_padding, originalImageSize.width);
    y1 = unpadCoord(y1, pad_size_y, model_height_after_padding, originalImageSize.height);
    y2 = unpadCoord(y2, pad_size_y, model_height_after_padding, originalImageSize.height);

    cv::Rect clipped = clipBox(x1, y1, x2, y2, originalImageSize.width, originalImageSize.height);
    if (clipped.width <= 0 || clipped.height <= 0)
      continue;

    boxes.push_back(clipped);
    confidences.push_back(score);
    class_ids.push_back(kPersonClassId);
  }

  // NMS（YOLO11 raw 出力は NMS 未適用のため必須）
  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, conf_threshold_, NMS_THRESHOLD, indices);

  std::vector<Result> resultVector;
  for (int idx : indices) {
    const cv::Rect& b = boxes[idx];
    // 採用した検出のaccuracyを出力する（しきい値チューニング用）
    std::cout << "[yolo] accepted detection accuracy=" << confidences[idx]
              << " (threshold=" << conf_threshold_ << ")" << std::endl;
    resultVector.emplace_back(b.x, b.x + b.width, b.y, b.y + b.height, class_ids[idx],
                              confidences[idx]);
  }

  return resultVector;
}

// パディング除去 + 元画像サイズへのスケール変換。
// model座標 → (pad除去) / padding後サイズ * 元画像サイズ。
float YoloDetect::unpadCoord(float v, int pad, int model_size_after_padding, int original_size) {
  return ((v - pad) / static_cast<float>(model_size_after_padding)) * original_size;
}

cv::Mat YoloDetect::preprocess(cv::Mat& image, int model_input_width, int model_input_height) {

  // Channels order: BGR to RGB
  cv::cvtColor(image, image, cv::COLOR_BGR2RGB);

  // Calculate the scaling factor for resizing without distortion
  double scale;
  if (image.cols / static_cast<double>(image.rows) >
      model_input_width / static_cast<double>(model_input_height)) {
    scale = model_input_width / static_cast<double>(image.cols);
  } else {
    scale = model_input_height / static_cast<double>(image.rows);
  }

  // Resize the image with keeping the aspect ratio
  cv::Mat resizedImage;
  cv::resize(image, resizedImage, cv::Size(), scale, scale);

  model_height_after_padding = resizedImage.size[0];
  model_width_after_padding = resizedImage.size[1];
  // Create a blank canvas with the desired model input size
  cv::Mat paddedImage = cv::Mat::zeros(model_input_height, model_input_width, resizedImage.type());

  // Calculate the position to paste the resized image
  int x_offset = (paddedImage.cols - resizedImage.cols) / 2;
  int y_offset = (paddedImage.rows - resizedImage.rows) / 2;
  pad_size_y = y_offset;
  pad_size_x = x_offset;

  // Copy the resized image to the center of the canvas
  resizedImage.copyTo(
      paddedImage(cv::Rect(x_offset, y_offset, resizedImage.cols, resizedImage.rows)));
  // Convert image to float32 and normalize
  cv::Mat floatImage;
  paddedImage.convertTo(floatImage, CV_32F, 1.0 / 255.0);

  // Create a 4-dimensional blob from the image
  cv::Mat blobImage = cv::dnn::blobFromImage(floatImage);

  return blobImage;
}

cv::Mat YoloDetect::drawBoundingBox(cv::Mat& image, std::vector<Result>& resultVector) {
  for (auto result : resultVector) {

    if (result.accuracy > ACCURACY) { // Threshold, can be made function parameter

      cv::rectangle(image, cv::Point(result.x1, result.y1), cv::Point(result.x2, result.y2),
                    cv::Scalar(0, 255, 0), 2);

      cv::putText(image, kClassNames.at(result.obj_id), cv::Point(result.x1, result.y1 - 3),
                  cv::FONT_ITALIC, 0.8, cv::Scalar(255, 255, 255), 2);

      cv::putText(image, std::to_string(result.accuracy), cv::Point(result.x1, result.y1 + 30),
                  cv::FONT_ITALIC, 0.8, cv::Scalar(255, 255, 0), 2);
    }
  }
  return image;
}

cv::Rect YoloDetect::clipBox(float x1, float y1, float x2, float y2, int imageWidth,
                             int imageHeight) {
  int x1_clipped = std::max(0, std::min(static_cast<int>(x1), imageWidth - 1));
  int y1_clipped = std::max(0, std::min(static_cast<int>(y1), imageHeight - 1));
  int x2_clipped = std::max(0, std::min(static_cast<int>(x2), imageWidth - 1));
  int y2_clipped = std::max(0, std::min(static_cast<int>(y2), imageHeight - 1));
  return cv::Rect(cv::Point(x1_clipped, y1_clipped), cv::Point(x2_clipped, y2_clipped));
}

std::vector<Ort::Value> YoloDetect::RunInference(cv::Mat& inputImage) {

  size_t num_input_nodes = session->GetInputCount();
  size_t num_output_nodes = session->GetOutputCount();
  std::vector<int64_t> inputDims =
      session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

  Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                          OrtMemType::OrtMemTypeDefault);

  Ort::Value inputTensor = Ort::Value::CreateTensor<float>(memoryInfo, inputImage.ptr<float>(),
                                                           inputImage.total() * sizeof(float),
                                                           inputDims.data(), inputDims.size());

  std::vector<Ort::Value> outputTensors =
      session->Run(Ort::RunOptions{nullptr}, &input_node_name, &inputTensor, num_input_nodes,
                   &output_node_name, num_output_nodes);
  return outputTensors;
}
