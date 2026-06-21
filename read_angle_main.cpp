#include "motor_protocol.h"

#include <cstdint>
#include <iomanip>
#include <iostream>

int main() {
    const std::string port = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_RS485_0002-if00-port0";
    const int baudrate = 115200;
    const uint8_t motor_id = 0x01;

    LingKongMotor motor(port, baudrate, motor_id);

    if (!motor.openPort()) {
        std::cerr << "串口打开失败" << std::endl;
        return 1;
    }

    int64_t angle_raw = 0;   // 单位：0.01 deg
    double angle_deg = 0.0;  // 单位：deg

    if (!motor.readMultiTurnAngle(angle_raw, angle_deg)) {
        std::cerr << "多圈角度读取失败" << std::endl;
        motor.closePort();
        return 1;
    }   

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "多圈角度原始值: " << angle_raw << std::endl;
    std::cout << "当前多圈角度: " << angle_deg << " deg" << std::endl;

    motor.closePort();
    return 0;
}