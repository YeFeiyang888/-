#pragma once
#include "camera_base.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX // 防止 Windows.h 的 min/max 宏污染标准库
#endif
#include <Windows.h> // 必须先包含 Windows.h，提供 BYTE, DWORD, BOOL 等类型
#endif

#include <CameraApi.h>
#include <memory>

class MindVisionCamera : public CameraBase {
public:
    MindVisionCamera();
    ~MindVisionCamera() override;

    bool open() override;
    bool read(RawFrame& frame) override;
    void close() override;

private:
    int hCamera_;
    tSdkCameraDevInfo devInfo_;
    unsigned char* rawBuf_;
    unsigned char* rgbBuf_;
    tSdkFrameHead frameHead_;
    bool inited_;
};