// #include "motor_protocol.h"

// #include <cmath>
// #include <cstdint>
// #include <iomanip>
// #include <iostream>
// #include <thread>
// #include <chrono>

// int main() {
//     const std::string port = "/dev/ttyUSB0";
//     const int baudrate = 115200;
//     const uint8_t motor_id = 0x01;

//     // 目标角度与速度限制，单位严格对应协议
//     const int64_t target_angle_raw = 3000;   // 360.00 deg
//     const uint32_t max_speed_raw = 4000;     // 720.00 dps

//     const double stop_tolerance_deg = 0.10;   // 到位误差阈值
//     const int monitor_period_ms = 50;         // 轮询周期
//     const int max_monitor_count = 200;        // 最大轮询次数

//     LingKongMotor motor(port, baudrate, motor_id);

//     if (!motor.openPort()) {
//         std::cerr << "串口打开失败" << std::endl;
//         return 1;
//     }

//     // 电机运行命令 0x88
//     if (!motor.enableMotor()) {
//         std::cerr << "电机使能失败" << std::endl;
//         motor.closePort();
//         return 1;
//     }

//     int64_t current_raw = 0;
//     double current_deg = 0.0;

//     if (!motor.readMultiTurnAngle(current_raw, current_deg)) {
//         std::cerr << "初始多圈角度读取失败" << std::endl;
//         motor.closePort();
//         return 1;
//     }

//     std::cout << std::fixed << std::setprecision(2);
//     std::cout << "初始多圈角度: " << current_deg << " deg" << std::endl;
//     std::cout << "发送 A4 多圈位置闭环控制命令2" << std::endl;
//     std::cout << "目标角度: " << target_angle_raw * 0.01 << " deg" << std::endl;
//     std::cout << "速度上限: " << max_speed_raw * 0.01 << " dps" << std::endl;

//     MotorState2 reply_state;
//     if (!motor.controlMultiTurnPosition2(target_angle_raw, max_speed_raw, &reply_state)) {
//         std::cerr << "A4 控制命令发送失败" << std::endl;
//         motor.closePort();
//         return 1;
//     }

//     std::cout << "驱动回复: "
//               << "temp=" << static_cast<int>(reply_state.temperature) << " C, "
//               << "speed=" << reply_state.speed << " dps, "
//               << "encoder=" << reply_state.encoder
//               << std::endl;

//     bool reached = false;

//     for (int i = 0; i < max_monitor_count; ++i) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(monitor_period_ms));

//         if (!motor.readMultiTurnAngle(current_raw, current_deg)) {
//             std::cerr << "轮询多圈角度失败" << std::endl;
//             continue;
//         }

//         const double error_deg = target_angle_raw * 0.01 - current_deg;

//         // std::cout << "current=" << current_deg
//         //           << " deg, error=" << error_deg
//         //           << " deg" << std::endl;

//         if (std::fabs(error_deg) <= stop_tolerance_deg) {
//             std::cout << "到达目标" << std::endl;
//             reached = true;
//             break;
//         }
//     }

//     if (!reached) {
//         std::cerr << "在设定轮询次数内未进入误差容限" << std::endl;
//     }

//     motor.closePort();
//     return reached ? 0 : 2;
// }


#include "motor_protocol.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <thread>
#include <chrono>
#include <string>
#include <stdexcept>

int main(int argc, char* argv[])
{
    const std::string port = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_RS485_0002-if00-port0";
    const int baudrate = 115200;
    const uint8_t motor_id = 0x01;

    // ============================================================
    // 默认目标角度，单位：deg
    // 运行方式：
    //   sudo ./control_motor_position 30
    // 表示目标角度为 30 deg
    //
    // 协议内部 raw 单位为 0.01 deg：
    //   raw = deg * 100
    // ============================================================
    double target_angle_deg = 30.0;

    // 默认最大速度 raw，单位按协议定义
    // 若协议为 0.01 dps，则 4000 = 40.00 dps
    const uint32_t max_speed_raw = 4000;

    const double stop_tolerance_deg = 0.10;
    const int monitor_period_ms = 50;
    const int max_monitor_count = 200;

    // ============================================================
    // 解析命令行参数
    // 用法：
    //   sudo ./control_motor_position <target_angle_deg>
    //
    // 示例：
    //   sudo ./control_motor_position 30
    //   sudo ./control_motor_position -15.5
    //   sudo ./control_motor_position 90
    // ============================================================
    if (argc >= 2) {
        try {
            target_angle_deg = std::stod(argv[1]);
        } catch (const std::exception& e) {
            std::cerr << "目标角度参数无效: " << argv[1] << std::endl;
            std::cerr << "用法: sudo ./control_motor_position <target_angle_deg>" << std::endl;
            std::cerr << "示例: sudo ./control_motor_position 30" << std::endl;
            return 1;
        }
    }

    // deg -> raw
    const int64_t target_angle_raw =
        static_cast<int64_t>(std::llround(target_angle_deg * 100.0));

    LingKongMotor motor(port, baudrate, motor_id);

    if (!motor.openPort()) {
        std::cerr << "串口打开失败" << std::endl;
        return 1;
    }

    if (!motor.enableMotor()) {
        std::cerr << "电机使能失败" << std::endl;
        motor.closePort();
        return 1;
    }

    int64_t current_raw = 0;
    double current_deg = 0.0;

    if (!motor.readMultiTurnAngle(current_raw, current_deg)) {
        std::cerr << "初始多圈角度读取失败" << std::endl;
        motor.closePort();
        return 1;
    }

    std::cout << std::fixed << std::setprecision(2);

    std::cout << "============================================================" << std::endl;
    std::cout << " 多圈位置闭环控制 A4" << std::endl;
    std::cout << " 串口: " << port << std::endl;
    std::cout << " 波特率: " << baudrate << std::endl;
    std::cout << " 电机 ID: " << static_cast<int>(motor_id) << std::endl;
    std::cout << "============================================================" << std::endl;

    std::cout << "初始多圈角度: " << current_deg << " deg" << std::endl;
    std::cout << "目标角度: " << target_angle_deg << " deg" << std::endl;
    std::cout << "目标角度 raw: " << target_angle_raw << std::endl;
    std::cout << "速度上限 raw: " << max_speed_raw << std::endl;
    std::cout << "速度上限估计: " << max_speed_raw * 0.01 << " dps" << std::endl;

    MotorState2 reply_state;

    if (!motor.controlMultiTurnPosition2(target_angle_raw, max_speed_raw, &reply_state)) {
        std::cerr << "A4 控制命令发送失败" << std::endl;
        motor.closePort();
        return 1;
    }

    std::cout << "驱动回复: "
              << "temp=" << static_cast<int>(reply_state.temperature) << " C, "
              << "speed=" << reply_state.speed << " dps, "
              << "encoder=" << reply_state.encoder
              << std::endl;

    bool reached = false;

    for (int i = 0; i < max_monitor_count; ++i) {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(monitor_period_ms)
        );

        if (!motor.readMultiTurnAngle(current_raw, current_deg)) {
            std::cerr << "轮询多圈角度失败" << std::endl;
            continue;
        }

        const double error_deg = target_angle_deg - current_deg;

        std::cout << "current=" << current_deg
                  << " deg, error=" << error_deg
                  << " deg" << std::endl;

        if (std::fabs(error_deg) <= stop_tolerance_deg) {
            std::cout << "到达目标" << std::endl;
            reached = true;
            break;
        }
    }

    if (!reached) {
        std::cerr << "在设定轮询次数内未进入误差容限" << std::endl;
    }

    motor.closePort();

    return reached ? 0 : 2;
}