#include "mindvision_camera.hpp"
#include <chrono>
#include <iostream>

MindVisionCamera::MindVisionCamera()
    : hCamera_(-1), rawBuf_(nullptr), rgbBuf_(nullptr), inited_(false) {
}

MindVisionCamera::~MindVisionCamera() {
    close();
}

bool MindVisionCamera::open() {
    CameraSdkInit(1);
    inited_ = true;

    int cameraCount = 1;
    tSdkCameraDevInfo devList[4];
    CameraEnumerateDevice(devList, &cameraCount);
    if (cameraCount == 0) {
        std::cerr << "No MindVision camera found!" << std::endl;
        return false;
    }

    devInfo_ = devList[0];
    if (CameraInit(&devInfo_, -1, -1, &hCamera_) != CAMERA_STATUS_SUCCESS) {
        std::cerr << "CameraInit failed!" << std::endl;
        return false;
    }

    // 👇 【关键修改】先恢复自动曝光，确保画面能正常亮起来！
    CameraSetAeState(hCamera_, TRUE); // 开启自动曝光
    // CameraSetExposureTime(hCamera_, 3000); // 暂时注释掉
    // CameraSetGain(hCamera_, 0, 0, 0); // 暂时注释掉

    CameraPlay(hCamera_);

    std::cout << "MindVision Camera Initialized!" << std::endl;
    return true;
}

bool MindVisionCamera::read(RawFrame& frame) {
    if (CameraGetImageBuffer(hCamera_, &frameHead_, &rawBuf_, 2000) != CAMERA_STATUS_SUCCESS) {
        return false;
    }

    uint64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    static int last_width = 0, last_height = 0;
    if (rgbBuf_ == nullptr || last_width != frameHead_.iWidth || last_height != frameHead_.iHeight) {
        if (rgbBuf_) delete[] rgbBuf_;
        rgbBuf_ = new unsigned char[frameHead_.iWidth * frameHead_.iHeight * 3];
        last_width = frameHead_.iWidth;
        last_height = frameHead_.iHeight;
    }

    // 👇 【关键修改】检查 CameraImageProcess 是否成功！
    int status = CameraImageProcess(hCamera_, rawBuf_, rgbBuf_, &frameHead_);
    if (status != CAMERA_STATUS_SUCCESS) {
        std::cerr << "CameraImageProcess failed with code: " << status << std::endl;
    }

    CameraReleaseImageBuffer(hCamera_, rawBuf_);

    cv::Mat rgb(frameHead_.iHeight, frameHead_.iWidth, CV_8UC3, rgbBuf_);
    frame.image = rgb.clone();
    frame.timestamp_ns = ns;

    return true;
}

void MindVisionCamera::close() {
    if (hCamera_ != -1) {
        CameraUnInit(hCamera_);
        hCamera_ = -1;
    }
    if (rgbBuf_) {
        delete[] rgbBuf_;
        rgbBuf_ = nullptr;
    }
}