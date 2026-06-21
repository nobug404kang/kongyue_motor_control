#include "motor_protocol.h"

#include <algorithm>
#include <cstring>
#include <iostream>
#include <stdexcept>

#include <errno.h>
#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

LingKongMotor::LingKongMotor(const std::string& port, int baudrate, uint8_t motor_id)
    : port_(port), baudrate_(baudrate), motor_id_(motor_id), fd_(-1) {}

LingKongMotor::~LingKongMotor() {
    closePort();
}

bool LingKongMotor::openPort() {
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd_ < 0) {
        std::cerr << "打开串口失败: " << port_ << ", errno=" << errno
                  << ", " << std::strerror(errno) << std::endl;
        return false;
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) {
        std::cerr << "tcgetattr 失败: " << std::strerror(errno) << std::endl;
        closePort();
        return false;
    }

    cfmakeraw(&tty);

    const int speed = baudToTermios(baudrate_);
    cfsetispeed(&tty, static_cast<speed_t>(speed));
    cfsetospeed(&tty, static_cast<speed_t>(speed));

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        std::cerr << "tcsetattr 失败: " << std::strerror(errno) << std::endl;
        closePort();
        return false;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
}

void LingKongMotor::closePort() {
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

bool LingKongMotor::isOpened() const {
    return fd_ >= 0;
}

uint8_t LingKongMotor::calcChecksum(const std::vector<uint8_t>& bytes) {
    uint32_t sum = 0;
    for (uint8_t b : bytes) {
        sum += b;
    }
    return static_cast<uint8_t>(sum & 0xFF);
}

bool LingKongMotor::sendFrame(uint8_t cmd, const std::vector<uint8_t>& data) {
    if (fd_ < 0) {
        std::cerr << "串口未打开" << std::endl;
        return false;
    }

    std::vector<uint8_t> frame;
    frame.reserve(5 + data.size() + (data.empty() ? 0 : 1));
    frame.push_back(0x3E);
    frame.push_back(cmd);
    frame.push_back(motor_id_);
    frame.push_back(static_cast<uint8_t>(data.size()));
    frame.push_back(calcChecksum({frame[0], frame[1], frame[2], frame[3]}));

    if (!data.empty()) {
        frame.insert(frame.end(), data.begin(), data.end());
        frame.push_back(calcChecksum(data));
    }

    std::size_t total = 0;
    while (total < frame.size()) {
        const ssize_t n = write(fd_, frame.data() + total, frame.size() - total);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "串口写失败: " << std::strerror(errno) << std::endl;
            return false;
        }
        total += static_cast<std::size_t>(n);
    }

    tcdrain(fd_);
    return true;
}

bool LingKongMotor::readExact(std::vector<uint8_t>& out, std::size_t size, int timeout_ms) {
    out.clear();
    out.reserve(size);

    int elapsed_ms = 0;
    const int slice_ms = 10;

    while (out.size() < size && elapsed_ms < timeout_ms) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = slice_ms * 1000;

        const int ret = select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ret < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "select 失败: " << std::strerror(errno) << std::endl;
            return false;
        }

        if (ret > 0 && FD_ISSET(fd_, &readfds)) {
            uint8_t buf[256];
            const std::size_t remain = size - out.size();
            const std::size_t once_read = std::min(remain, sizeof(buf));
            const ssize_t n = read(fd_, buf, once_read);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::cerr << "串口读失败: " << std::strerror(errno) << std::endl;
                return false;
            }
            if (n > 0) {
                out.insert(out.end(), buf, buf + n);
            }
        }

        elapsed_ms += slice_ms;
    }

    return out.size() == size;
}

bool LingKongMotor::verifyHeader(const std::vector<uint8_t>& frame,
                                 uint8_t expected_cmd,
                                 uint8_t expected_data_len) const {
    if (frame.size() < 5) {
        std::cerr << "帧长度不足" << std::endl;
        return false;
    }
    if (frame[0] != 0x3E) {
        std::cerr << "帧头错误" << std::endl;
        return false;
    }
    if (frame[1] != expected_cmd) {
        std::cerr << "命令字错误, expect=0x" << std::hex << static_cast<int>(expected_cmd)
                  << ", recv=0x" << static_cast<int>(frame[1]) << std::dec << std::endl;
        return false;
    }
    if (frame[2] != motor_id_) {
        std::cerr << "电机 ID 不匹配" << std::endl;
        return false;
    }
    if (frame[3] != expected_data_len) {
        std::cerr << "数据长度错误, expect=" << static_cast<int>(expected_data_len)
                  << ", recv=" << static_cast<int>(frame[3]) << std::endl;
        return false;
    }

    const std::vector<uint8_t> header = {frame[0], frame[1], frame[2], frame[3]};
    if (calcChecksum(header) != frame[4]) {
        std::cerr << "头部校验失败" << std::endl;
        return false;
    }
    return true;
}

bool LingKongMotor::verifyDataChecksum(const std::vector<uint8_t>& frame,
                                       std::size_t data_start,
                                       std::size_t data_len,
                                       std::size_t checksum_index) const {
    if (frame.size() <= checksum_index || frame.size() < data_start + data_len) {
        std::cerr << "数据区长度不足" << std::endl;
        return false;
    }
    const std::vector<uint8_t> data(frame.begin() + data_start, frame.begin() + data_start + data_len);
    if (calcChecksum(data) != frame[checksum_index]) {
        std::cerr << "数据校验失败" << std::endl;
        return false;
    }
    return true;
}

bool LingKongMotor::readSimpleAck(uint8_t expected_cmd) {
    std::vector<uint8_t> reply;
    if (!readExact(reply, 5, 100)) {
        std::cerr << "ACK 超时" << std::endl;
        return false;
    }
    return verifyHeader(reply, expected_cmd, 0x00);
}

bool LingKongMotor::enableMotor() {
    if (!sendFrame(0x88)) {
        return false;
    }
    return readSimpleAck(0x88);
}

bool LingKongMotor::stopMotor() {
    if (!sendFrame(0x81)) {
        return false;
    }
    return readSimpleAck(0x81);
}

void LingKongMotor::appendInt64LE(std::vector<uint8_t>& data, int64_t value) {
    const uint64_t u = static_cast<uint64_t>(value);
    for (int i = 0; i < 8; ++i) {
        data.push_back(static_cast<uint8_t>((u >> (8 * i)) & 0xFF));
    }
}

void LingKongMotor::appendUInt32LE(std::vector<uint8_t>& data, uint32_t value) {
    for (int i = 0; i < 4; ++i) {
        data.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xFF));
    }
}

int64_t LingKongMotor::parseInt64LE(const uint8_t* p) {
    uint64_t value = 0;
    for (int i = 0; i < 8; ++i) {
        value |= static_cast<uint64_t>(p[i]) << (8 * i);
    }
    return static_cast<int64_t>(value);
}

int16_t LingKongMotor::parseInt16LE(const uint8_t* p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

uint16_t LingKongMotor::parseUInt16LE(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) |
           (static_cast<uint16_t>(p[1]) << 8);
}

bool LingKongMotor::parseState2Reply(const std::vector<uint8_t>& frame,
                                     uint8_t expected_cmd,
                                     MotorState2& state) const {
    if (!verifyHeader(frame, expected_cmd, 0x07)) {
        return false;
    }
    if (!verifyDataChecksum(frame, 5, 7, 12)) {
        return false;
    }

    state.temperature = static_cast<int8_t>(frame[5]);
    state.iq_or_power = parseInt16LE(&frame[6]);
    state.speed = parseInt16LE(&frame[8]);
    state.encoder = parseUInt16LE(&frame[10]);
    return true;
}

bool LingKongMotor::readState2(MotorState2& state) {
    if (!sendFrame(0x9C)) {
        return false;
    }

    std::vector<uint8_t> reply;
    if (!readExact(reply, 13, 100)) {
        std::cerr << "读取状态2超时" << std::endl;
        return false;
    }
    return parseState2Reply(reply, 0x9C, state);
}

bool LingKongMotor::readMultiTurnAngle(int64_t& angle_raw_0p01deg, double& angle_deg) {
    if (!sendFrame(0x92)) {
        return false;
    }

    std::vector<uint8_t> reply;
    if (!readExact(reply, 14, 100)) {
        std::cerr << "读取多圈角度超时" << std::endl;
        return false;
    }

    if (!verifyHeader(reply, 0x92, 0x08)) {
        return false;
    }
    if (!verifyDataChecksum(reply, 5, 8, 13)) {
        return false;
    }

    angle_raw_0p01deg = parseInt64LE(&reply[5]);
    angle_deg = static_cast<double>(angle_raw_0p01deg) * 0.01;
    return true;
}

bool LingKongMotor::controlMultiTurnPosition2(int64_t target_angle_raw_0p01deg,
                                              uint32_t max_speed_raw_0p01dps,
                                              MotorState2* reply_state) {
    std::vector<uint8_t> data;  
    data.reserve(12);
    appendInt64LE(data, target_angle_raw_0p01deg);
    appendUInt32LE(data, max_speed_raw_0p01dps);

    if (!sendFrame(0xA4, data)) {
        return false;
    }

    std::vector<uint8_t> reply;
    if (!readExact(reply, 13, 100)) {
        std::cerr << "A4 控制回复超时" << std::endl;
        return false;
    }

    MotorState2 local_state;
    if (!parseState2Reply(reply, 0xA4, local_state)) {
        return false;
    }

    if (reply_state != nullptr) {
        *reply_state = local_state;
    }
    return true;
}

int LingKongMotor::baudToTermios(int baudrate) const {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
#ifdef B230400
        case 230400: return B230400;
#endif
#ifdef B460800
        case 460800: return B460800;
#endif
        default:
            throw std::runtime_error("不支持的波特率");
    }
}