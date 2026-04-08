// ============================================================
//  yolo_inference.cpp — YOLO11 single-class model support
//
//  Model output shape: [1, 5, 8400]
//    - 5 = 4 (cx, cy, w, h) + 1 (class score for "person")
//    - 8400 = detection anchors
//
//  Changes from previous version:
//    - output_node_name: "output" → "output0"
//    - postprocess(): rewritten for [1, 5, 8400] transposed format
//    - classNames: reduced to single class "person"
//    - Added NMS via cv::dnn::NMSBoxes
// ============================================================

#include "yolo_inference.h"

#define CONF_THRESHOLD 0.25f
#define NMS_THRESHOLD  0.45f
#define WARNING false

// Single-class model (IR-trained for person detection)
std::vector<std::string> classNames = { "person" };
std::string TARGET = "person";

YoloDetect::YoloDetect(const std::string& modelPath) {
    sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    sessionOptions.SetIntraOpNumThreads(numthreads);
    if (!WARNING) {
        sessionOptions.SetLogSeverityLevel(4);
    }
    session = new Ort::Session(env, modelPath.c_str(), sessionOptions);
}

// ============================================================
//  postprocess — YOLO11 format [1, 5, 8400]
//
//  Memory layout (column-major per detection):
//    rawOutput[0 * 8400 + i] = cx
//    rawOutput[1 * 8400 + i] = cy
//    rawOutput[2 * 8400 + i] = w
//    rawOutput[3 * 8400 + i] = h
//    rawOutput[4 * 8400 + i] = class_score (single class)
// ============================================================
std::vector<Result> YoloDetect::postprocess(cv::Size originalImageSize,
                                            std::vector<Ort::Value>& outputTensors)
{
    auto* rawOutput = outputTensors[0].GetTensorData<float>();
    std::vector<int64_t> shape = outputTensors[0].GetTensorTypeAndShapeInfo().GetShape();
    
    // shape: [1, 5, 8400]
    const int num_features   = static_cast<int>(shape[1]);  // 5
    const int num_detections = static_cast<int>(shape[2]);  // 8400
    const int num_classes    = num_features - 4;            // 1

    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<int> class_ids;

    for (int i = 0; i < num_detections; i++) {
        // bbox in model coordinates (640x640 padded)
        float cx = rawOutput[0 * num_detections + i];
        float cy = rawOutput[1 * num_detections + i];
        float w  = rawOutput[2 * num_detections + i];
        float h  = rawOutput[3 * num_detections + i];

        // For single-class model, class score is at index 4
        // For multi-class, would iterate 4..(4+num_classes)
        float max_score = 0.0f;
        int   max_class = 0;
        for (int c = 0; c < num_classes; c++) {
            float score = rawOutput[(4 + c) * num_detections + i];
            if (score > max_score) {
                max_score = score;
                max_class = c;
            }
        }

        if (max_score < CONF_THRESHOLD) continue;

        // Convert center-based to corner-based (model coords)
        float x1 = cx - w / 2.0f;
        float y1 = cy - h / 2.0f;
        float x2 = cx + w / 2.0f;
        float y2 = cy + h / 2.0f;

        // Scale from padded model coords to original image
        x1 = ((x1 - pad_size_x) / model_width_after_padding)  * originalImageSize.width;
        y1 = ((y1 - pad_size_y) / model_height_after_padding) * originalImageSize.height;
        x2 = ((x2 - pad_size_x) / model_width_after_padding)  * originalImageSize.width;
        y2 = ((y2 - pad_size_y) / model_height_after_padding) * originalImageSize.height;

        // Clip to image bounds
        x1 = std::max(0.0f, std::min(x1, static_cast<float>(originalImageSize.width  - 1)));
        y1 = std::max(0.0f, std::min(y1, static_cast<float>(originalImageSize.height - 1)));
        x2 = std::max(0.0f, std::min(x2, static_cast<float>(originalImageSize.width  - 1)));
        y2 = std::max(0.0f, std::min(y2, static_cast<float>(originalImageSize.height - 1)));

        int bw = static_cast<int>(x2 - x1);
        int bh = static_cast<int>(y2 - y1);
        if (bw <= 0 || bh <= 0) continue;

        boxes.emplace_back(static_cast<int>(x1), static_cast<int>(y1), bw, bh);
        confidences.push_back(max_score);
        class_ids.push_back(max_class);
    }

    // NMS
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, CONF_THRESHOLD, NMS_THRESHOLD, indices);

    std::vector<Result> results;
    for (int idx : indices) {
        const cv::Rect& box = boxes[idx];
        // Filter by TARGET class name
        if (classNames.at(class_ids[idx]) == TARGET) {
            results.emplace_back(
                box.x,
                box.x + box.width,
                box.y,
                box.y + box.height,
                class_ids[idx],
                confidences[idx]
            );
        }
    }

    return results;
}

cv::Mat YoloDetect::preprocess(cv::Mat& image, int model_input_width, int model_input_height)
{
    // BGR to RGB
    cv::cvtColor(image, image, cv::COLOR_BGR2RGB);

    // Calculate scale to fit in model input while preserving aspect ratio
    double scale;
    if (image.cols / static_cast<double>(image.rows) >
        model_input_width / static_cast<double>(model_input_height)) {
        scale = model_input_width / static_cast<double>(image.cols);
    } else {
        scale = model_input_height / static_cast<double>(image.rows);
    }

    cv::Mat resizedImage;
    cv::resize(image, resizedImage, cv::Size(), scale, scale);

    model_height_after_padding = resizedImage.rows;
    model_width_after_padding  = resizedImage.cols;

    // Pad to model input size (letterbox)
    cv::Mat paddedImage = cv::Mat::zeros(model_input_height, model_input_width, resizedImage.type());

    int x_offset = (paddedImage.cols - resizedImage.cols) / 2;
    int y_offset = (paddedImage.rows - resizedImage.rows) / 2;
    pad_size_x = x_offset;
    pad_size_y = y_offset;

    resizedImage.copyTo(paddedImage(cv::Rect(x_offset, y_offset, resizedImage.cols, resizedImage.rows)));

    // Normalize to [0, 1]
    cv::Mat floatImage;
    paddedImage.convertTo(floatImage, CV_32F, 1.0 / 255.0);

    // NCHW blob
    cv::Mat blobImage = cv::dnn::blobFromImage(floatImage);

    return blobImage;
}

cv::Mat YoloDetect::drawBoundingBox(cv::Mat& image, std::vector<Result>& resultVector)
{
    for (const auto& result : resultVector) {
        if (result.accuracy > CONF_THRESHOLD) {
            cv::rectangle(image,
                          cv::Point(result.x1, result.y1),
                          cv::Point(result.x2, result.y2),
                          cv::Scalar(0, 255, 0), 2);

            cv::putText(image, classNames.at(result.obj_id),
                        cv::Point(result.x1, result.y1 - 3),
                        cv::FONT_ITALIC, 0.8, cv::Scalar(255, 255, 255), 2);

            cv::putText(image, std::to_string(result.accuracy),
                        cv::Point(result.x1, result.y1 + 30),
                        cv::FONT_ITALIC, 0.8, cv::Scalar(255, 255, 0), 2);
        }
    }
    return image;
}

cv::Rect YoloDetect::clipBox(float x1, float y1, float x2, float y2,
                              int imageWidth, int imageHeight)
{
    int x1_c = std::max(0, std::min(static_cast<int>(x1), imageWidth  - 1));
    int y1_c = std::max(0, std::min(static_cast<int>(y1), imageHeight - 1));
    int x2_c = std::max(0, std::min(static_cast<int>(x2), imageWidth  - 1));
    int y2_c = std::max(0, std::min(static_cast<int>(y2), imageHeight - 1));
    return cv::Rect(cv::Point(x1_c, y1_c), cv::Point(x2_c, y2_c));
}

std::vector<Ort::Value> YoloDetect::RunInference(cv::Mat& inputImage)
{
    size_t num_input_nodes  = session->GetInputCount();
    size_t num_output_nodes = session->GetOutputCount();
    std::vector<int64_t> inputDims = session->GetInputTypeInfo(0)
                                          .GetTensorTypeAndShapeInfo()
                                          .GetShape();

    Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(
        OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);

    Ort::Value inputTensor = Ort::Value::CreateTensor<float>(
        memoryInfo,
        inputImage.ptr<float>(),
        inputImage.total() * sizeof(float),
        inputDims.data(),
        inputDims.size());

    std::vector<Ort::Value> outputTensors = session->Run(
        Ort::RunOptions{nullptr},
        &input_node_name,
        &inputTensor,
        num_input_nodes,
        &output_node_name,
        num_output_nodes);

    return outputTensors;
}
