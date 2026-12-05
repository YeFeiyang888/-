#pragma once
#include <cstdint>
#include <string>
#include <functional>

class SerialPort {
public:
    SerialPort();
    ~SerialPort();
    bool open(const std::string& port, int baud);
    int  write(const uint8_t* data, size_t len);
    int  read(uint8_t* buffer, size_t max_len);
    void close();

private:
#ifdef _WIN32
    void* handle_;
#else
    int fd_;
#endif
};