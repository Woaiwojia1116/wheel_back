#include "sts3032.h"


void Servo_ControlPosition(uint8_t ID, uint16_t Position)
{
    uint8_t data[13] = {0};   // 总共 13 个字节
    uint16_t Speed = 1000;    // 根据例程，速度设为 1000

    data[0] = 0xFF;                             // 字头
    data[1] = 0xFF;                             // 字头
    data[2] = ID;                               // ID (如果是 ID1 就是 0x01)
    data[3] = 0x09;                             // 长度 (固定为 9)
    data[4] = 0x03;                             // 指令：写
    data[5] = 0x2A;                             // 首地址：目标位置
    data[6] = (uint8_t)(Position & 0xFF);       // 位置低位 (例：2048 的 00)
    data[7] = (uint8_t)(Position >> 8);         // 位置高位 (例：2048 的 08)
    data[8] = 0x00;                             // 预留数据低
    data[9] = 0x00;                             // 预留数据高
    data[10] = (uint8_t)(Speed & 0xFF);         // 速度低位 (例：1000 的 E8)
    data[11] = (uint8_t)(Speed >> 8);           // 速度高位 (例：1000 的 03)

    // 自动计算校验和 (从 data[2] 加到 data[11])
    uint8_t checksum = 0;
    for(uint8_t i = 2; i <= 11; i++) {
        checksum += data[i];
    }
    data[12] = (uint8_t)(~checksum);            // 校验和 (例：D5)

    // 发送 13 个字节
    HAL_UART_Transmit(&huart2, data, 13, 100);
}


void sts3032_Init_pose(void)
{
    static uint8_t toggle = 0;
    if (toggle == 0) {
            Servo_ControlPosition(0x02,1980);
            HAL_Delay(2);
            Servo_ControlPosition(0x01,2048);
            toggle = 1;
      }
}


void sts3032_mod_Control(void)
{
    uint16_t target = sts3032_receive_date();
    // uint8_t toggle = 0;
    // if (toggle == 0) {
            Servo_ControlPosition(0x02,1980 - target);
            HAL_Delay(2);
            Servo_ControlPosition(0x01,2048 + target);
    //         toggle = 1;
    //   }
}
