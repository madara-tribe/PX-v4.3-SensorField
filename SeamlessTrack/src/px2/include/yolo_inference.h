#pragma once

#include <cstring>
#include <iostream>
#include <onnxruntime/core/session/onnxruntime_cxx_api.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

// NOTE: kCocoClassNames の extern 宣言は削除済み。
// 現行モデルは COCO 80-class model だが、postprocess() で person
// チャンネル(kPersonClassId)のみを読み取り、他クラスは無視する設計。
// obj_id は常に kPersonClassId になるため、kClassNames は
// yolo_inference.cpp 側で {"person"} の1要素のみ定義して使用する。

struct Result {
  int x1;
  int x2;
  int y1;
  int y2;
  int obj_id;
  float accuracy;

  Result(int x1_, int x2_, int y1_, int y2_, int obj_id_, float accuracy_) {
    x1 = x1_;
    x2 = x2_;
    y1 = y1_;
    y2 = y2_;
    obj_id = obj_id_;
    accuracy = accuracy_;
  }
};

class YoloDetect {
public:
  // conf_threshold: 検出採用の信頼度しきい値。これ未満のaccuracyの検出は破棄する。
  YoloDetect(const std::string& modelPath, float conf_threshold = 0.25f);
  ~YoloDetect(); // session (Ort::Session*) の解放
  cv::Mat drawBoundingBox(cv::Mat& image, std::vector<Result>& resultVector);
  cv::Mat preprocess(cv::Mat& image, int model_input_width, int model_input_height);
  std::vector<Result> postprocess(cv::Size originalImageSize,
                                  std::vector<Ort::Value>& outputTensors);
  std::vector<Ort::Value> RunInference(cv::Mat& inputImage);
  cv::Rect clipBox(float x1, float y1, float x2, float y2, int imageWidth, int imageHeight);

private:
  // パディング除去 + 元画像サイズへのスケール変換ヘルパー
  static float unpadCoord(float v, int pad, int model_size_after_padding, int original_size);

  float conf_threshold_ = 0.5f; // 検出採用の信頼度しきい値
  Ort::SessionOptions sessionOptions;
  Ort::Env env;
  Ort::Session* session;
  int numthreads = 0;
  const char* input_node_name = "images";
  const char* output_node_name = "output0";

  int pad_size_y;
  int pad_size_x;
  int model_width_after_padding;
  int model_height_after_padding;
};
