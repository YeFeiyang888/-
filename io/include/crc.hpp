#pragma once
#include <cstdint>
#include <cstddef>

uint8_t  Get_CRC8_Check_Sum(const uint8_t* pchMessage, size_t dwLength, uint8_t ucCRC8 = 0xFF);
uint16_t Get_CRC16_Check_Sum(const uint8_t* pchMessage, size_t dwLength, uint16_t wCRC = 0xFFFF);
void     Append_CRC8_Check_Sum(uint8_t* pchMessage, size_t dwLength);
void     Append_CRC16_Check_Sum(uint8_t* pchMessage, size_t dwLength);