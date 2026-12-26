#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr unsigned kServoCount = 24;
constexpr int kBusBaud = 1000000;
constexpr uint16_t kMaxPosition = 4095;
constexpr uint16_t kSkipTarget = 0xFFFF; // sync 中的 "-"，不向该 ID 写入或开启扭矩
constexpr long kMaxJog = 30L * (kMaxPosition + 1) / 360; // 30° 对应的编码器计数，向下取整

// HLS 的速度和加速度分别以 0.732 RPM、8.79°/s² 为单位。
constexpr uint8_t kDefaultAcceleration = 20;
constexpr uint16_t kDefaultSpeed = 20;
constexpr uint8_t kMaxAcceleration = 254;
uint8_t motionAcceleration = kDefaultAcceleration;
uint16_t motionSpeed = kDefaultSpeed;

struct Travel {
    uint16_t min;
    uint16_t max;
};

// 依次对应 ID 1～24。装上拉线前，把每路范围改成实测机械行程。
constexpr Travel kTravel[kServoCount] = {
    {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, // 1～6
    {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, // 7～12
    {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, // 13～18
    {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}, // 19～24
};

constexpr uint8_t kBroadcastId = 0xFE;
constexpr uint8_t kPing = 0x01;
constexpr uint8_t kRead = 0x02;
constexpr uint8_t kWrite = 0x03;
constexpr uint8_t kSyncWrite = 0x83;
constexpr uint8_t kIdReg = 5;
constexpr uint8_t kResolutionReg = 30;
constexpr uint8_t kTorqueEnableReg = 40;
constexpr uint8_t kAccelerationReg = 41;
constexpr uint8_t kGoalCurrentReg = 44;
constexpr uint8_t kSpeedReg = 46;
constexpr uint8_t kEepromLockReg = 55;
constexpr uint8_t kPresentPositionReg = 56;
constexpr size_t kGoalCurrentOffset = kGoalCurrentReg - kAccelerationReg;
constexpr size_t kSpeedOffset = kSpeedReg - kAccelerationReg;
constexpr size_t kMotionProfileSize = kSpeedOffset + 2;
constexpr size_t kMaxReplyData = 15; // 从 56 读到 70
constexpr size_t kMaxParams = 2 + kServoCount * (1 + kMotionProfileSize);
constexpr TickType_t kReplyTimeout = pdMS_TO_TICKS(12);
constexpr TickType_t kTxTimeout = pdMS_TO_TICKS(75);

uint8_t checksum(const uint8_t *frame, size_t size)
{
    unsigned sum = 0;
    for (size_t i = 2; i < size - 1; ++i) {
        sum += frame[i];
    }
    return static_cast<uint8_t>(~sum);
}

struct HlsBus {
    uart_port_t port;
    int tx;
    int rx;
    int txEnable;
    bool ready;

    void begin()
    {
        uart_config_t config{};
        config.baud_rate = kBusBaud;
        config.data_bits = UART_DATA_8_BITS;
        config.parity = UART_PARITY_DISABLE;
        config.stop_bits = UART_STOP_BITS_1;
        config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        config.source_clk = UART_SCLK_APB;
        if (uart_param_config(port, &config) != ESP_OK ||
            uart_driver_install(port, 256, 0, 0, nullptr, 0) != ESP_OK) {
            return;
        }
        // 灵影板自动切换收发。自制接口板由 RTS 控制 TX_EN。
        const uart_mode_t mode = txEnable < 0 ? UART_MODE_UART : UART_MODE_RS485_HALF_DUPLEX;
        ready = uart_set_mode(port, mode) == ESP_OK &&
                uart_set_pin(port, tx, rx, txEnable, UART_PIN_NO_CHANGE) == ESP_OK &&
                gpio_set_pull_mode(static_cast<gpio_num_t>(rx), GPIO_PULLUP_ONLY) == ESP_OK;
        if (!ready) {
            uart_driver_delete(port);
        }
    }

    bool send(uint8_t id, uint8_t instruction, const uint8_t *params, size_t count) const
    {
        if (!ready || count > kMaxParams) {
            return false;
        }
        uint8_t frame[kMaxParams + 6] = {0xFF, 0xFF, id,
                                        static_cast<uint8_t>(count + 2), instruction};
        if (count != 0) {
            memcpy(frame + 5, params, count);
        }
        const size_t size = count + 6;
        frame[size - 1] = checksum(frame, size);
        return uart_flush_input(port) == ESP_OK &&
               uart_write_bytes(port, frame, size) == static_cast<int>(size) &&
               uart_wait_tx_done(port, kTxTimeout) == ESP_OK;
    }

    bool receive(uint8_t id, uint8_t *data, size_t count, uint8_t &status) const
    {
        uint8_t frame[kMaxReplyData + 6];
        const size_t size = count + 6;
        if (count > kMaxReplyData ||
            uart_read_bytes(port, frame, size, kReplyTimeout) != static_cast<int>(size) ||
            frame[0] != 0xFF || frame[1] != 0xFF || frame[2] != id ||
            frame[3] != count + 2 || frame[size - 1] != checksum(frame, size)) {
            return false;
        }
        status = frame[4];
        if (count != 0) {
            memcpy(data, frame + 5, count);
        }
        return true;
    }

    bool ping(uint8_t id, uint8_t &status) const
    {
        return send(id, kPing, nullptr, 0) && receive(id, nullptr, 0, status);
    }

    bool read(uint8_t id, uint8_t address, uint8_t *data, uint8_t count, uint8_t &status) const
    {
        const uint8_t params[] = {address, count};
        return send(id, kRead, params, sizeof(params)) && receive(id, data, count, status);
    }

    bool writeByte(uint8_t id, uint8_t address, uint8_t value) const
    {
        const uint8_t params[] = {address, value};
        return send(id, kWrite, params, sizeof(params));
    }

    bool writeByteVerified(uint8_t id, uint8_t address, uint8_t value) const
    {
        if (!writeByte(id, address, value)) {
            return false;
        }
        uint8_t status = 0;
        uint8_t actual = 0;
        receive(id, nullptr, 0, status); // 等本次写入的应答，兼容关闭写回执的舵机
        return read(id, address, &actual, 1, status) && status == 0 && actual == value;
    }
};

HlsBus buses[] = {
#ifdef HL3606_TTL_ADAPTER
    {UART_NUM_1, D6, D7, UART_PIN_NO_CHANGE, false},
#else
    {UART_NUM_1, D6, D7, D3, false},
#endif
#ifdef HL3606_DUAL_BUS
    {UART_NUM_2, D0, D1, D8, false},
#endif
};
constexpr unsigned kBusCount = sizeof(buses) / sizeof(buses[0]);
constexpr unsigned kServosPerBus = kServoCount / kBusCount;
static_assert(kMaxParams + 2 <= 255, "FT-SCS length must fit in one byte");
static_assert(kServoCount % kBusCount == 0, "Servo IDs must divide evenly between buses");

const HlsBus &busFor(unsigned id)
{
    return buses[(id - 1) / kServosPerBus];
}

uint16_t readWord(const uint8_t *data)
{
    return data[0] | (static_cast<uint16_t>(data[1]) << 8);
}

int signedWord(const uint8_t *data)
{
    const uint16_t value = readWord(data);
    const int magnitude = value & 0x7FFF;
    return (value & 0x8000) ? -magnitude : magnitude;
}

void writeWord(uint8_t *data, uint16_t value)
{
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
}

bool checkTarget(unsigned id, long target)
{
    const Travel &limit = kTravel[id - 1];
    if (target >= 0 && target <= kMaxPosition && target >= limit.min && target <= limit.max) {
        return true;
    }
    Serial.printf("ERROR ID %u target %ld outside %u..%u\n", id, target, limit.min, limit.max);
    return false;
}

bool checkPositionMode(unsigned id)
{
    uint8_t config[4]; // 30 分辨率、31/32 偏移、33 运行模式
    uint8_t status = 0;
    if (!busFor(id).read(id, kResolutionReg, config, sizeof(config), status) || status != 0) {
        Serial.printf("ERROR ID %u could not verify position mode\n", id);
        return false;
    }
    if (config[0] != 1 || config[3] != 0) {
        Serial.printf("ERROR ID %u requires resolution=1 mode=0, got resolution=%u mode=%u\n",
                      id, config[0], config[3]);
        return false;
    }
    return true;
}

bool prepareMotion(unsigned id, uint16_t target, uint8_t *profile)
{
    // 与 HLSCL 一样整段写 41～47，回填舵机原有的目标电流寄存器值。
    uint8_t status = 0;
    if (!busFor(id).read(id, kGoalCurrentReg, profile + kGoalCurrentOffset, 2, status) || status != 0) {
        Serial.printf("ERROR ID %u current setting unconfirmed; target not written\n", id);
        return false;
    }
    profile[0] = motionAcceleration;
    writeWord(profile + 1, target);
    writeWord(profile + kSpeedOffset, motionSpeed);
    return true;
}

bool verifyMotion(unsigned id, const uint8_t *profile)
{
    uint8_t actual[kMotionProfileSize];
    uint8_t status = 0;
    if (!busFor(id).read(id, kAccelerationReg, actual, sizeof(actual), status) ||
        status != 0 || memcmp(actual, profile, sizeof(actual)) != 0) {
        Serial.printf("ERROR ID %u motion parameters unconfirmed\n", id);
        return false;
    }
    const uint16_t speed = readWord(actual + kSpeedOffset);
    Serial.printf("MOTION ID %u target=%u speed_limit_raw=%u speed_limit_rpm=%.2f acceleration=%u\n",
                  id, readWord(actual + 1), speed, speed * 0.732, actual[0]);
    return true;
}

bool writeMotion(unsigned id, const uint8_t *params, size_t count)
{
    const HlsBus &bus = busFor(id);
    if (!bus.send(id, kWrite, params, count)) {
        Serial.printf("ERROR ID %u TX failed\n", id);
        return false;
    }
    // 舵机可以关闭写回执，调用方还会回读已写入的寄存器。
    uint8_t status = 0;
    if (bus.receive(id, nullptr, 0, status) && status != 0) {
        Serial.printf("ERROR ID %u motion write status=0x%02X\n", id, status);
        return false;
    }
    return true;
}

bool ensureMotionTorque(unsigned id)
{
    const HlsBus &bus = busFor(id);
    uint8_t torque = 0;
    uint8_t status = 0;
    return bus.read(id, kTorqueEnableReg, &torque, 1, status) && status == 0 &&
           (torque == 1 || bus.writeByteVerified(id, kTorqueEnableReg, 1));
}

void move(unsigned id, long target)
{
    if (!checkTarget(id, target) || !checkPositionMode(id)) {
        return;
    }
    uint8_t params[1 + kMotionProfileSize] = {kAccelerationReg};
    uint8_t *profile = params + 1;
    if (!prepareMotion(id, static_cast<uint16_t>(target), profile) ||
        !writeMotion(id, params, sizeof(params)) || !verifyMotion(id, profile)) {
        return;
    }
    if (!ensureMotionTorque(id)) {
        Serial.printf("ERROR ID %u torque enable unconfirmed; use read %u\n", id, id);
        return;
    }
    Serial.printf("ACK ID %u target=%ld status=0x00\n", id, target);
}

bool syncWriteMotion(const uint16_t *targets, const uint8_t (&profiles)[kServoCount][kMotionProfileSize])
{
    for (unsigned bus = 0; bus < kBusCount; ++bus) {
        uint8_t params[2 + kServosPerBus * (1 + kMotionProfileSize)] = {kAccelerationReg, kMotionProfileSize};
        uint8_t *entry = params + 2;
        const unsigned first = bus * kServosPerBus;
        for (unsigned index = first; index < first + kServosPerBus; ++index) {
            if (targets[index] == kSkipTarget) {
                continue;
            }
            *entry++ = index + 1;
            memcpy(entry, profiles[index], kMotionProfileSize);
            entry += kMotionProfileSize;
        }
        if (entry != params + 2 && !buses[bus].send(kBroadcastId, kSyncWrite, params, entry - params)) {
            Serial.printf("ERROR sync TX failed on bus %c at register %u\n", 'A' + bus, kAccelerationReg);
            return false;
        }
    }
    return true;
}

void syncMove(const uint16_t *targets)
{
    unsigned selected = 0;
    uint8_t profiles[kServoCount][kMotionProfileSize];
    for (unsigned index = 0; index < kServoCount; ++index) {
        if (targets[index] == kSkipTarget) {
            continue;
        }
        ++selected;
        if (!busFor(index + 1).ready) {
            Serial.printf("ERROR bus %c UART unavailable\n", 'A' + index / kServosPerBus);
            return;
        }
        if (!checkPositionMode(index + 1) || !prepareMotion(index + 1, targets[index], profiles[index])) {
            return;
        }
    }
    if (selected == 0) {
        Serial.println("ERROR sync needs at least one target");
        return;
    }
    if (!syncWriteMotion(targets, profiles)) {
        return;
    }
    for (unsigned index = 0; index < kServoCount; ++index) {
        if (targets[index] != kSkipTarget && !verifyMotion(index + 1, profiles[index])) {
            return;
        }
    }
    // 所有目标都核对后，再给尚未使能的舵机开启扭矩。
    for (unsigned id = 1; id <= kServoCount; ++id) {
        if (targets[id - 1] != kSkipTarget && !ensureMotionTorque(id)) {
            Serial.printf("ERROR sync torque enable unconfirmed at ID %u; use stop\n", id);
            return;
        }
    }
    Serial.println(selected == kServoCount ? "SENT sync ID 1..24" : "SENT sync selected");
}

void scan()
{
    unsigned replies = 0;
    for (unsigned id = 1; id <= kServoCount; ++id) {
        uint8_t status = 0;
        if (busFor(id).ping(id, status)) {
            ++replies;
            Serial.printf("ID %u status=0x%02X\n", id, status);
        } else {
            Serial.printf("ID %u no valid reply\n", id);
        }
    }
    Serial.printf("Scan: %u/%u IDs responded\n", replies, kServoCount);
}

void readFeedback(unsigned id)
{
    uint8_t data[kMaxReplyData];
    uint8_t status = 0;
    uint8_t config[11]; // 从 30 分辨率读到 40 扭矩开关
    if (busFor(id).read(id, kResolutionReg, config, sizeof(config), status)) {
        Serial.printf("CONFIG ID %u resolution=%u mode=%u torque=%u status=0x%02X\n",
                      id, config[0], config[3], config[10], status);
    } else {
        Serial.printf("INFO ID %u configuration unavailable\n", id);
    }
    uint8_t profile[kMotionProfileSize];
    if (busFor(id).read(id, kAccelerationReg, profile, sizeof(profile), status) && status == 0) {
        const uint16_t speed = readWord(profile + kSpeedOffset);
        Serial.printf("PROFILE ID %u target=%u speed_limit_raw=%u speed_limit_rpm=%.2f acceleration=%u current_limit_raw=%u\n",
                      id, readWord(profile + 1), speed, speed * 0.732, profile[0], readWord(profile + kGoalCurrentOffset));
    }
    if (!busFor(id).read(id, kPresentPositionReg, data, sizeof(data), status)) {
        Serial.printf("ERROR ID %u no valid feedback\n", id);
        return;
    }
    // 60 和 67 分别为当前负载和舵机反馈的目标位置。
    Serial.printf("FEEDBACK ID %u target=%d load_raw=%u\n", id, signedWord(data + 11), readWord(data + 4));
    // 62/63/65/66/69 分别为电压、温度、告警、运动标志、相电流。
    Serial.printf("ID %u pos=%d voltage=%u.%uV temp=%uC moving=0x%02X "
                  "current_raw=%d alarm=0x%02X status=0x%02X speed_raw=%d\n",
                  id, signedWord(data), data[6] / 10, data[6] % 10, data[7],
                  data[10], signedWord(data + 13), data[9], status, signedWord(data + 2));
}

void jog(unsigned id, long delta)
{
    uint8_t data[2];
    uint8_t status = 0;
    if (!busFor(id).read(id, kPresentPositionReg, data, sizeof(data), status) || status != 0) {
        Serial.printf("ERROR ID %u no healthy position reply; use read %u\n", id, id);
        return;
    }
    const int position = signedWord(data);
    if (position < 0 || position > kMaxPosition) {
        Serial.printf("ERROR ID %u is outside single-turn range\n", id);
        return;
    }
    move(id, position + delta);
}

void changeId(uint8_t oldId, uint8_t newId)
{
    // 改 ID 时只在 A 总线上接一只舵机。同号设备可能返回相同的应答帧。
    const HlsBus &bus = buses[0];
    uint8_t status = 0;
    uint8_t actualId = 0;
    if (!bus.read(oldId, kIdReg, &actualId, 1, status) || status != 0 || actualId != oldId ||
        bus.ping(newId, status)) {
        Serial.println("ERROR old ID missing or new ID occupied on bus A");
        return;
    }
    if (!bus.writeByteVerified(oldId, kTorqueEnableReg, 0) ||
        !bus.writeByteVerified(oldId, kEepromLockReg, 0)) {
        bus.writeByteVerified(oldId, kEepromLockReg, 1);
        Serial.println("ERROR could not verify torque off and EEPROM unlock");
        return;
    }
    if (bus.writeByte(oldId, kIdReg, newId)) {
        delay(25);
        uint8_t ids[3]; // 主 ID、波特率档位、副 ID
        if (bus.writeByteVerified(newId, kEepromLockReg, 1) &&
            bus.read(newId, kIdReg, ids, sizeof(ids), status) && status == 0 &&
            ids[0] == newId && ids[2] == newId) {
            Serial.printf("OK ID %u -> %u on bus A, secondary ID %u; power cycle to verify\n",
                          oldId, newId, ids[2]);
            return;
        }
    }
    // ID 可能已经写入，但校验回帧丢失。对两个候选地址都尝试恢复加锁。
    bus.writeByteVerified(newId, kEepromLockReg, 1);
    bus.writeByteVerified(oldId, kEepromLockReg, 1);
    Serial.println("ERROR ID change unconfirmed; power cycle and check both IDs separately");
}

bool parseInteger(const char *text, long minimum, long maximum, long &value)
{
    char *end = nullptr;
    errno = 0;
    value = strtol(text, &end, 10);
    return end != text && *end == '\0' && errno != ERANGE &&
           value >= minimum && value <= maximum;
}

void printHelp()
{
    Serial.printf("HL3606 | ID 1..24 | position 0..4095 counts\n"
                  "scan\nread <id>\njog <id> <%ld..%ld counts>\n"
                  "move <id> <position>\nsync <p1> ... <p24> (- to skip an ID)\n"
                  "speed <1..32767> [acceleration 0..254] (next motion)\n"
                  "stop\nid <old_id> <new_id> (one servo on bus A)\nhelp\n",
                  -kMaxJog, kMaxJog);
}

void processCommand(char *line)
{
    char *args[kServoCount + 1];
    size_t count = 0;
    char *context = nullptr;
    for (char *token = strtok_r(line, " \t", &context); token;
         token = strtok_r(nullptr, " \t", &context)) {
        if (count == kServoCount + 1) {
            Serial.println("ERROR too many arguments");
            return;
        }
        args[count++] = token;
    }
    if (count == 0) {
        return;
    }

    const char *command = args[0];
    long id = 0;
    long value = 0;
    if (count == 1 && strcmp(command, "help") == 0) {
        printHelp();
    } else if (count == 1 && strcmp(command, "scan") == 0) {
        scan();
    } else if (strcmp(command, "speed") == 0) {
        long acceleration = motionAcceleration;
        if (count < 2 || count > 3 || !parseInteger(args[1], 1, 32767, value) ||
            (count == 3 && !parseInteger(args[2], 0, kMaxAcceleration, acceleration))) {
            Serial.println("ERROR expected speed <1..32767> [acceleration 0..254]");
            return;
        }
        motionSpeed = static_cast<uint16_t>(value);
        motionAcceleration = static_cast<uint8_t>(acceleration);
        if (count == 3) {
            Serial.printf("OK SPEED %u ACC %u\n", motionSpeed, motionAcceleration);
        } else {
            Serial.printf("OK SPEED %u\n", motionSpeed);
        }
    } else if (count == 1 && strcmp(command, "stop") == 0) {
        for (unsigned bus = 0; bus < kBusCount; ++bus) {
            const bool sent = buses[bus].writeByte(kBroadcastId, kTorqueEnableReg, 0);
            Serial.printf("%s bus %c torque off\n", sent ? "SENT" : "ERROR", 'A' + bus);
        }
    } else if (count == kServoCount + 1 && strcmp(command, "sync") == 0) {
        uint16_t targets[kServoCount];
        for (unsigned i = 0; i < kServoCount; ++i) {
            if (strcmp(args[i + 1], "-") == 0) {
                targets[i] = kSkipTarget;
                continue;
            }
            if (!parseInteger(args[i + 1], 0, kMaxPosition, value)) {
                Serial.printf("ERROR ID %u expects position 0..4095\n", i + 1);
                return;
            }
            if (!checkTarget(i + 1, value)) {
                return;
            }
            targets[i] = static_cast<uint16_t>(value);
        }
        syncMove(targets);
    } else if (count == 2 && strcmp(command, "read") == 0 &&
               parseInteger(args[1], 1, kServoCount, id)) {
        readFeedback(id);
    } else if (count == 3 && strcmp(command, "move") == 0 &&
               parseInteger(args[1], 1, kServoCount, id) &&
               parseInteger(args[2], 0, kMaxPosition, value)) {
        move(id, value);
    } else if (count == 3 && strcmp(command, "jog") == 0 &&
               parseInteger(args[1], 1, kServoCount, id) &&
               parseInteger(args[2], -kMaxJog, kMaxJog, value) && value != 0) {
        jog(id, value);
    } else if (count == 3 && strcmp(command, "id") == 0 &&
               parseInteger(args[1], 0, 253, id) &&
               parseInteger(args[2], 1, kServoCount, value) && id != value) {
        changeId(id, value);
    } else {
        Serial.println("ERROR command or arguments; type help");
    }
}

} // namespace

void setup()
{
    Serial.begin(115200);
    for (unsigned bus = 0; bus < kBusCount; ++bus) {
        buses[bus].begin();
        Serial.printf("Bus %c UART %s, ID %u..%u\n", 'A' + bus,
                      buses[bus].ready ? "ready" : "failed",
                      bus * kServosPerBus + 1, (bus + 1) * kServosPerBus);
    }
    printHelp();
}

void loop()
{
    static char line[160];
    static size_t length = 0;
    static bool discard = false;
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch == '\n' || ch == '\r') {
            if (discard) {
                Serial.println("ERROR invalid or overlong command line");
            } else if (length > 0) {
                line[length] = '\0';
                processCommand(line);
            }
            length = 0;
            discard = false;
        } else if (!discard) {
            if (length == sizeof(line) - 1 || (ch != '\t' && (ch < 32 || ch > 126))) {
                discard = true;
            } else {
                line[length++] = static_cast<char>(ch);
            }
        }
    }
}
