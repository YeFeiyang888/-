#pragma once
#include "camera_base.hpp"
#include <chrono>

class DummyCamera : public CameraBase {
public:
    bool open() override { return true; }
    bool read(RawFrame& frame) override;
    void close() override {}
};