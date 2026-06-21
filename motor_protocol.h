#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

#include <cstdint>
#include <string>
#include <vector>

struct MotorState2 {
    int8_t temperature = 0;
    int16_t iq_or_power = 0;
    int16_t speed = 0;      // 1 dps/LSB
    uint16_t encoder = 0;
};

class LingKongMotor {
public:
    LingKongMotor(const std::string& port = "/dev/ttyUSB0",
                  int baudrate = 115200,
                  uint8_t motor_id = 0x01);
    ~LingKongMotor();

    bool openPort();
    void closePort();
    bool isOpened() const;

    bool enableMotor();   // 0x88
    bool stopMotor();     // 0x81

    bool readState2(MotorState2& state);  // 0x9C
    bool readMultiTurnAngle(int64_t& angle_raw_0p01deg, double& angle_deg); // 0x92

    bool controlMultiTurnPosition2(int64_t target_angle_raw_0p01deg,   
                                   uint32_t max_speed_raw_0p01dps,
                                   MotorState2* reply_state = nullptr);      // 0xA4 发送控制指令

private:
    static uint8_t calcChecksum(const std::vector<uint8_t>& bytes);

    bool sendFrame(uint8_t cmd, const std::vector<uint8_t>& data = {});
    bool readExact(std::vector<uint8_t>& out, std::size_t size, int timeout_ms = 100);
    bool verifyHeader(const std::vector<uint8_t>& frame,
                      uint8_t expected_cmd,
                      uint8_t expected_data_len) const;
    bool verifyDataChecksum(const std::vector<uint8_t>& frame,
                            std::size_t data_start,
                            std::size_t data_len,
                            std::size_t checksum_index) const;
    bool readSimpleAck(uint8_t expected_cmd);
    bool parseState2Reply(const std::vector<uint8_t>& frame,
                          uint8_t expected_cmd,
                          MotorState2& state) const;

    static void appendInt64LE(std::vector<uint8_t>& data, int64_t value);// 把int64_t 拆分成8个字节  加入到vector里面
    static void appendUInt32LE(std::vector<uint8_t>& data, uint32_t value);
    static int64_t parseInt64LE(const uint8_t* p);    
    static int16_t parseInt16LE(const uint8_t* p);
    static uint16_t parseUInt16LE(const uint8_t* p);
    int baudToTermios(int baudrate) const;

private:
    std::string port_;
    int baudrate_;
    uint8_t motor_id_;
    int fd_;
};

#endif