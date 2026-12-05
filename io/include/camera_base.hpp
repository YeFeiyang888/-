#pragma once
#include "types.hpp"

class CameraBase {
public:
    virtual ~CameraBase() = default;
    virtual bool open() = 0;
    virtual bool read(RawFrame& frame) = 0;
    virtual void close() = 0;
};