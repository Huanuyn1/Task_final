#pragma once

#include <opencv2/core.hpp>
#include <vector>
enum class ArmorColor { Red, Blue };
// 选出一块装甲板，按“左上、左下、右下、右上”的顺序返回四个浮点端点。
std::vector<cv::Point2f> detectArmorEndpoints(const cv::Mat& image,
                                              ArmorColor color = ArmorColor::Blue);

// 在输出图上绘制检测结果，返回是否找到装甲板。
bool detectArmor(const cv::Mat& image, ArmorColor color, cv::Mat& outputImage, bool verbose);
