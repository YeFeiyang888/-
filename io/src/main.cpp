#include <iostream>
#include <iomanip>
#include <memory>
#include <cstring>
#include <thread>
#include <chrono>
#include <vector>
#include "serial_port.hpp"
#include "protocol.hpp"
#include "crc.hpp"

int main() {
    std::cout << "--- UART Loopback Test Start ---" << std::endl;

    // 【必须修改】把 COM3 换成你 USB转TTL 模块实际的串口号！
    std::string portName = "COM5";
    SerialPort serial;

    if (!serial.open(portName, 115200)) {
        std::cerr << "Serial open failed on " << portName << "! Please check device manager." << std::endl;
        return 1;
    }
    std::cout << "Serial opened on " << portName << " at 115200 bps." << std::endl;
    std::cout << "Make sure TX and RX are shorted (connected together)!" << std::endl;

    uint8_t seq = 0;
    int count = 0;
    std::vector<uint8_t> rxBuffer;

    while (count < 50) { // 只测试 50 次
        // 1. 构造并发送下行包
        VisionToGimbalPacket pkt{};
        pkt.seq = seq++;
        pkt.mode = 1;
        pkt.target_valid = 1;
        pkt.target_yaw = 0.123f; // 随便给个特殊值

        uint8_t wire[sizeof(VisionToGimbalPacket)];
        std::memcpy(wire, &pkt, sizeof(pkt));
        Append_CRC8_Check_Sum(wire, 3);
        Append_CRC16_Check_Sum(wire, sizeof(wire) - 2);

        serial.write(wire, sizeof(wire));

        // 稍微等一下下，让数据通过硬件的 TX 传到 RX（如果有短接线的话）
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        // 2. 接收数据（因为短接了，自己发的数据会马上被自己收到）
        uint8_t tempBuf[64];
        int n = serial.read(tempBuf, sizeof(tempBuf));
        if (n > 0) {
            rxBuffer.insert(rxBuffer.end(), tempBuf, tempBuf + n);
        }

        // 3. 简易解析：找帧头 0xA5
        if (rxBuffer.size() >= sizeof(VisionToGimbalPacket)) {
            if (rxBuffer[0] == 0xA5) {
                // 收到了自己发出的包！
                std::cout << "[Loopback Success] Round " << count
                    << " | Received " << rxBuffer.size() << " bytes." << std::endl;

                // 打印前几个字节核对一下
                std::cout << "RX Hex: ";
                for (int i = 0; i < 8; ++i) std::cout << std::hex << std::setw(2) << std::setfill('0') << (int)rxBuffer[i] << " ";
                std::cout << "..." << std::dec << std::endl;
            }
            else {
                std::cerr << "Received garbage data, header not 0xA5." << std::endl;
            }
            rxBuffer.clear(); // 测试用，直接清空
        }

        count++;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    std::cout << "Test Finished." << std::endl;
    return 0;
}