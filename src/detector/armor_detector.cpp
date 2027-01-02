#include "armor_detector.hpp"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <algorithm>
#include <vector>
#include <cmath>
#include <limits>

namespace
{
struct LightBar {
    cv::RotatedRect rect;
    cv::Point2f top;
    cv::Point2f bottom;
    float length;
    float angle;
};

// 计算灯条相对竖直方向的倾角，向右倾为正。
float verticalAngle(const cv::Point2f& top, const cv::Point2f& bottom)
{
    // 从上到下，向右倾为正、向左倾为负，配对时保留方向差。
    const cv::Point2f direction = bottom - top;
    return std::atan2(direction.x, direction.y) * 180.0f / static_cast<float>(CV_PI);
}

// 从灯条中间向上或向下找亮度降到一半的位置。
bool findEdge(const std::vector<float>& profile, int center, int step, float half, int first,
              float& position)
{
    if (profile[center] < half) return false;
    const int count = static_cast<int>(profile.size());
    for (int i = center; i + step >= 0 && i + step < count; i += step) {
        const float a = profile[i];
        const float b = profile[i + step];
        if (b < half) {
            position = first + i + step * (a - half) / (a - b);
            return true;
        }
    }
    return false;
}

// 灯条端点是短边中点。用原始 RGB 色差拟合中心线，再沿行积分曲线找半高边界。
bool refineBar(const cv::Mat& rgb, ArmorColor color, LightBar& bar)
{
    const float height = bar.bottom.y - bar.top.y;
    const int first = cvFloor(bar.top.y) - 2;
    const int last = cvCeil(bar.bottom.y) + 2;
    if (height < 6 || first < 0 || last >= rgb.rows) return false;

    const int channel = color == ArmorColor::Blue ? 2 : 0;
    const float width = std::min(bar.rect.size.width, bar.rect.size.height);
    const float radius = 0.5f * width * bar.length / height + 1.5f;
    const float slope = (bar.bottom.x - bar.top.x) / height;
    std::vector<float> profile(last - first + 1);
    double sw = 0, sy = 0, sx = 0, syy = 0, syx = 0;
    int rows = 0;
    for (int y = first; y <= last; ++y) {
        const float dy = y - bar.rect.center.y;
        const float cx = bar.rect.center.x + slope * dy;
        const int x0 = cvCeil(cx - radius), x1 = cvFloor(cx + radius);
        if (x0 < 0 || x1 >= rgb.cols) return false;
        const cv::Vec3b* row = rgb.ptr<cv::Vec3b>(y);
        float sum = 0, moment = 0;
        for (int x = x0; x <= x1; ++x) {
            const cv::Vec3b& p = row[x];
            const float weight = std::max(0, p[channel] - std::max(p[1], p[2 - channel]));
            sum += weight;
            moment += weight * (x - bar.rect.center.x);
        }
        profile[y - first] = sum;
        // 避开两端只有部分像素被照亮的行。
        if (std::abs(dy) > height * 0.36f) continue;
        sw += sum;
        sy += sum * dy;
        sx += moment;
        syy += sum * dy * dy;
        syx += moment * dy;
        ++rows;
    }
    const double det = sw * syy - sy * sy;
    if (rows < 3 || sw < 50 * rows || det <= 0) return false;
    const float k = (sw * syx - sy * sx) / det;
    const float xCenter = bar.rect.center.x + (sx - k * sy) / sw;
    const float half = 0.5 * sw / rows;
    const int centerRow = cvRound(bar.rect.center.y) - first;
    cv::Point2f top, bottom;
    if (!findEdge(profile, centerRow, -1, half, first, top.y)) return false;
    if (!findEdge(profile, centerRow, 1, half, first, bottom.y)) return false;
    top.x = xCenter + k * (top.y - bar.rect.center.y);
    bottom.x = xCenter + k * (bottom.y - bar.rect.center.y);
    if (cv::norm(top - bar.top) > 1.5 || cv::norm(bottom - bar.bottom) > 1.5) return false;
    bar.top = top;
    bar.bottom = bottom;
    return true;
}

// 在调试图上标出灯条轮廓和端点。
void drawLightBar(cv::Mat& image, const LightBar& light)
{
    cv::Point2f vertices[4];
    light.rect.points(vertices);
    for (int i = 0; i < 4; ++i) {
        cv::line(image, vertices[i], vertices[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);
    }
    cv::circle(image, light.top, 1, cv::Scalar(0, 0, 255), cv::FILLED);
    cv::circle(image, light.bottom, 1, cv::Scalar(0, 0, 255), cv::FILLED);
}

// 从候选灯条中选出最匹配的一对，返回左右灯条的下标。
bool selectPair(const std::vector<LightBar>& lightBars, int& bestLeft, int& bestRight)
{
    bestLeft = -1;
    bestRight = -1;
    float bestScore = std::numeric_limits<float>::max();
    // 第二步：两两组合候选灯条，j=i+1可以避免同一对重复检查。
    const int count = static_cast<int>(lightBars.size());
    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            // 轮廓顺序不固定，先根据中心横坐标分清左右。
            int leftIndex = i;
            int rightIndex = j;
            if (lightBars[i].rect.center.x >= lightBars[j].rect.center.x) {
                std::swap(leftIndex, rightIndex);
            }
            const LightBar& left = lightBars[leftIndex];
            const LightBar& right = lightBars[rightIndex];

            // 两根灯条的长度应该接近，短边/长边在0~1之间。
            float lengthRatio =
                std::min(left.length, right.length) / std::max(left.length, right.length);
            float angleDifference = std::abs(left.angle - right.angle);

            // 用中心距离除以平均长度，远处灯条整体变小时也能使用同一阈值。
            cv::Point2f centerDelta = right.rect.center - left.rect.center;
            float centerDistance = cv::norm(centerDelta);
            float averageLength = (left.length + right.length) * 0.5f;
            float distanceRatio = centerDistance / averageLength;
            // 中心连线应该接近水平，atan2(dy,dx)求它和水平方向的夹角。
            float horizontalAngle = std::abs(std::atan2(centerDelta.y, centerDelta.x) * 180.0f /
                                             static_cast<float>(CV_PI));

            bool matched = lengthRatio >= 0.55f && angleDifference <= 15.0f &&
                           distanceRatio >= 0.8f && distanceRatio <= 4.0f &&
                           horizontalAngle <= 30.0f;
            if (!matched) {
                continue;
            }

            // 多对候选都合法时，选择长度、角度、间距关系最一致的一对。
            //  正视时灯条中心距 / 灯条高度约 2.55。相邻两块板的灯条常向两侧倾斜。
            //  按两条灯条的共同倾角估计透视压缩，避免偏爱宽高比约 2 的侧板。
            const float tilt = 0.5f * (left.angle + right.angle);
            const float sine = std::tan(tilt * CV_PI / 180.0) / 0.268f;
            const float ratio = 2.55f * std::sqrt(std::max(0.16f, 1.0f - sine * sine));
            float score = std::abs(distanceRatio - ratio) * 0.45f +
                          std::abs(distanceRatio - 2.55f) * 0.55f + 1.0f - lengthRatio +
                          angleDifference / 10.0f + horizontalAngle / 25.0f;
            if (score < bestScore) {
                bestScore = score;
                bestLeft = leftIndex;
                bestRight = rightIndex;
            }
        }
    }

    return bestLeft >= 0;
}

// 按颜色筛选灯条，完成配对和端点精修，可选绘制调试图。
std::vector<cv::Point2f> detectArmorImpl(const cv::Mat& image, ArmorColor color,
                                         cv::Mat& outputImage, bool verbose, bool draw)
{
    if (draw) outputImage = image.clone();

    if (image.empty()) {
        return {};
    }

    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_RGB2HSV);

    cv::Mat colormask;
    if (color == ArmorColor::Red) {
        cv::Mat lowRedmask;
        cv::inRange(hsv, cv::Scalar(0, 170, 80), cv::Scalar(10, 255, 255), lowRedmask);
        cv::Mat highRedmask;
        cv::inRange(hsv, cv::Scalar(165, 170, 80), cv::Scalar(180, 255, 255), highRedmask);

        cv::bitwise_or(lowRedmask, highRedmask, colormask); // 析取，合并低红区和高红区
    } else if (color == ArmorColor::Blue) {
        cv::inRange(hsv, cv::Scalar(90, 170, 80), cv::Scalar(130, 255, 255),
                    colormask); // 提高饱和度下限，减少蓝灰色窗户干扰
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(colormask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    if (verbose) {
        std::cout << "Contour count:" << contours.size() << std::endl;
    }

    std::vector<LightBar> lightBars;
    for (std::size_t i = 0; i < contours.size(); ++i) {
        // 第一步：先单独判断每个轮廓，不急于凑够两个。
        const double contourArea = cv::contourArea(contours[i]);
        if (contourArea < 4.0) {
            continue; // 面积太小的噪点无法构成灯条
        }

        cv::RotatedRect rect = cv::minAreaRect(contours[i]);
        float length = std::max(rect.size.width, rect.size.height);
        float width = std::min(rect.size.width, rect.size.height);
        if (length < 8.0f || width < 0.95f) {
            continue; // 远处灯条仍需保留数个像素，过滤孤立噪点
        }

        cv::Point2f vertices[4];
        rect.points(vertices);
        float edge01 = cv::norm(vertices[0] - vertices[1]);
        float edge12 = cv::norm(vertices[1] - vertices[2]);
        cv::Point2f midpoint1, midpoint2;
        if (edge01 < edge12) {
            midpoint1 = (vertices[0] + vertices[1]) * 0.5f;
            midpoint2 = (vertices[2] + vertices[3]) * 0.5f;
        } else {
            midpoint1 = (vertices[1] + vertices[2]) * 0.5f;
            midpoint2 = (vertices[3] + vertices[0]) * 0.5f;
        }
        // 取两条短边的中点作为灯条端点，再按y坐标分清上下。
        cv::Point2f top = midpoint1;
        cv::Point2f bottom = midpoint2;
        if (top.y > bottom.y) {
            std::swap(top, bottom);
        }

        LightBar light{rect, top, bottom, length, verticalAngle(top, bottom)};
        // 填充率=轮廓面积/外接矩形面积，灯条接近实心矩形时应接近1。
        float fillRatio = static_cast<float>(contourArea / rect.size.area());
        // 细灯条的轮廓面积受像素量化影响更大，只对它们放宽填充率。
        const float minFillRatio = width < 2.0f ? 0.25f : 0.45f;
        if (std::abs(light.angle) > 35.0f || length / width < 2.0f || fillRatio < minFillRatio) {
            continue; // 灯条应细长、接近竖直且轮廓较饱满
        }
        if (verbose) {
            std::cout << "候选灯条" << i << ":length=" << length << ",width=" << width
                      << ",angle=" << light.angle << ",fillRatio=" << fillRatio << '\n';
        }
        lightBars.push_back(light);
        if (draw) drawLightBar(outputImage, light);
    }

    int bestLeft, bestRight;
    if (!selectPair(lightBars, bestLeft, bestRight)) {
        if (verbose) std::cerr << "没有找到满足几何约束的灯条对\n";
        return {};
    }

    LightBar left = lightBars[bestLeft];
    LightBar right = lightBars[bestRight];
    // 配对后才精修，两侧同时成功才采用，避免混用两种长度定义。
    if (!refineBar(image, color, left) || !refineBar(image, color, right)) {
        left = lightBars[bestLeft];
        right = lightBars[bestRight];
    }
    cv::Point2f armorCenter = (left.rect.center + right.rect.center) * 0.5f;
    if (verbose) {
        std::cout << "装甲板中心点:(" << armorCenter.x << "," << armorCenter.y << ")\n";
    }
    if (draw) {
        cv::line(outputImage, left.top, right.top, cv::Scalar(0, 255, 255), 2);
        cv::line(outputImage, left.bottom, right.bottom, cv::Scalar(0, 255, 255), 2);
        cv::circle(outputImage, armorCenter, 4, cv::Scalar(0, 200, 200), cv::FILLED);
    }

    // 按左上、左下、右下、右上返回灯条端点，保留小数部分。
    return {left.top, left.bottom, right.bottom, right.top};
}
} // namespace

// 返回最佳装甲板的四个端点，未找到时返回空数组。
std::vector<cv::Point2f> detectArmorEndpoints(const cv::Mat& image, ArmorColor color)
{
    cv::Mat unusedImage;
    return detectArmorImpl(image, color, unusedImage, false, false);
}

// 检测装甲板并把检测结果画在输出图像上。
bool detectArmor(const cv::Mat& image, ArmorColor color, cv::Mat& outputImage, bool verbose)
{
    return !detectArmorImpl(image, color, outputImage, verbose, true).empty();
}
