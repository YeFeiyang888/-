#pragma once
#include <cstdint>
#include <vector>
#include <array>
#include <opencv2/core.hpp>

enum class ArmorColor : uint8_t { RED = 0, BLUE = 1, UNKNOWN = 2 };
enum class ArmorSize : uint8_t { SMALL = 0, LARGE = 1, UNKNOWN = 2 };

struct RawFrame {
    cv::Mat  image;
    uint64_t timestamp_ns;
};

struct ArmorDetection {
    ArmorColor color = ArmorColor::UNKNOWN;
    ArmorSize  size = ArmorSize::UNKNOWN;
    uint8_t    number = 255;
    float      confidence = 0.f;
    std::array<float, 4> points{};
};

struct DetectionFrame {
    uint64_t timestamp_ns = 0;
    std::vector<ArmorDetection> armors;
};