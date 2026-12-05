#include "dummy_camera.hpp"

bool DummyCamera::read(RawFrame& frame) {
    // 生成一张纯灰色的 480x640 图像
    frame.image = cv::Mat(480, 640, CV_8UC3, cv::Scalar(50, 50, 50));
    // 获取当前时间戳
    frame.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    return true;
}