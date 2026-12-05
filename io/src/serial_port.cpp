#include "serial_port.hpp"
#include <iostream>
#include <cstring>

#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

SerialPort::SerialPort() {
#ifdef _WIN32
    handle_ = INVALID_HANDLE_VALUE;
#else
    fd_ = -1;
#endif
}

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(const std::string& port, int baud) {
#ifdef _WIN32
    std::string fullPort = "\\\\.\\" + port; // 支持 COM10 以上
    handle_ = CreateFileA(fullPort.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (handle_ == INVALID_HANDLE_VALUE) return false;

    DCB dcbSerialParams = { 0 };
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
    if (!GetCommState(handle_, &dcbSerialParams)) return false;

    dcbSerialParams.BaudRate = baud;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity = NOPARITY;
    if (!SetCommState(handle_, &dcbSerialParams)) return false;

    COMMTIMEOUTS timeouts = { 0 };
    timeouts.ReadIntervalTimeout = 1;
    timeouts.ReadTotalTimeoutConstant = 1;
    timeouts.ReadTotalTimeoutMultiplier = 1;
    SetCommTimeouts(handle_, &timeouts);
    return true;
#else
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd_ == -1) return false;

    struct termios options;
    tcgetattr(fd_, &options);
    cfsetispeed(&options, baud);
    cfsetospeed(&options, baud);
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    tcsetattr(fd_, TCSANOW, &options);
    return true;
#endif
}

int SerialPort::write(const uint8_t* data, size_t len) {
#ifdef _WIN32
    DWORD bytesWritten;
    if (!WriteFile(handle_, data, (DWORD)len, &bytesWritten, NULL)) return -1;
    return bytesWritten;
#else
    return ::write(fd_, data, len);
#endif
}

int SerialPort::read(uint8_t* buffer, size_t max_len) {
#ifdef _WIN32
    DWORD bytesRead;
    if (!ReadFile(handle_, buffer, (DWORD)max_len, &bytesRead, NULL)) return -1;
    return bytesRead;
#else
    return ::read(fd_, buffer, max_len);
#endif
}

void SerialPort::close() {
#ifdef _WIN32
    if (handle_ != INVALID_HANDLE_VALUE) {
        CloseHandle(handle_);
        handle_ = INVALID_HANDLE_VALUE;
    }
#else
    if (fd_ != -1) {
        ::close(fd_);
        fd_ = -1;
    }
#endif
}