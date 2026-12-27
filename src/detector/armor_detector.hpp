#pragma once

#include <opencv2/core.hpp>
#include <vector>
enum class ArmorColor {
    Red,
    Blue
};
// 每块装甲板按“左上、左下、右下、右上”的顺序返回四个整数端点。
std::vector<std::vector<cv::Point2i>> detectArmorEndpoints(
    const cv::Mat& image,
    ArmorColor color = ArmorColor::Blue
);

bool detectArmor(
    const cv::Mat& image,
    ArmorColor color,
    cv::Mat& outputImage,
    bool verbose
);
