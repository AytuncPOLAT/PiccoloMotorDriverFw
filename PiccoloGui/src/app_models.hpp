#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#if defined(_MSC_VER) && !defined(__clang__)
#define __attribute__(x)
#endif
#include "../../AppLayer/Common/SystemData.hpp"
#if defined(_MSC_VER) && !defined(__clang__)
#undef __attribute__
#endif

enum class ConfigCategory : uint8_t
{
    DEVICE = 0,
    PID,
    MOTOR_PARAMETERS,
    GATE_DRIVER
};

inline const char* toCategoryLabel(ConfigCategory category)
{
    switch (category)
    {
        case ConfigCategory::DEVICE:
            return "Device";
        case ConfigCategory::PID:
            return "PID Controllers";
        case ConfigCategory::MOTOR_PARAMETERS:
            return "Motor Parameters";
        case ConfigCategory::GATE_DRIVER:
            return "Gate Driver (DRV8353S)";
        default:
            return "Unknown";
    }
}

struct ConfigItem
{
    Common::PROPERTY property;
    ConfigCategory category;
    const char* label;
    int32_t value;
};

inline const char* toPropertyLabel(Common::PROPERTY property)
{
    using Property = Common::PROPERTY;
    switch (property)
    {
        case Property::FLASH_MAGIC:
            return "Flash Magic";
        case Property::SERIAL_NO:
            return "Serial Number";
        case Property::FW_VERSION:
            return "Firmware Version";
        case Property::DEV_ADDRESS:
            return "Device Address";
        case Property::DEV_CONTROL_MODE:
            return "Control Mode";
        case Property::PID_DQ_KP:
            return "PID DQ Kp";
        case Property::PID_DQ_KI:
            return "PID DQ Ki";
        case Property::PID_DQ_KD:
            return "PID DQ Kd";
        case Property::PID_DQ_MAX_INTEGRAL_WU:
            return "PID DQ Max Integral WU";
        case Property::PID_DQ_SAT:
            return "PID DQ Saturation";
        case Property::PID_SPD_KP:
            return "PID Speed Kp";
        case Property::PID_SPD_KI:
            return "PID Speed Ki";
        case Property::PID_SPD_KD:
            return "PID Speed Kd";
        case Property::PID_SPD_MAX_INTEGRAL_WU:
            return "PID Speed Max Integral WU";
        case Property::PID_SPD_SAT:
            return "PID Speed Saturation";
        case Property::PID_POS_KP:
            return "PID Position Kp";
        case Property::PID_POS_KI:
            return "PID Position Ki";
        case Property::PID_POS_KD:
            return "PID Position Kd";
        case Property::PID_POS_MAX_INTEGRAL_WU:
            return "PID Position Max Integral WU";
        case Property::PID_POS_SAT:
            return "PID Position Saturation";
        case Property::MOTOR_ENCODER_OFFSET:
            return "Motor Encoder Offset";
        case Property::MOTOR_POLES:
            return "Motor Poles";
        case Property::DC_BUS_VOLTAGE:
            return "DC Bus Voltage";
        case Property::MULTI_TURN_ENCODER:
            return "Multi Turn Encoder";
        case Property::CURRENT_AMPLIFIER_GAIN:
            return "CSA Gain (V/V)";
        case Property::GATE_HS_SOURCE: return "High-side Source";
        case Property::GATE_HS_SINK: return "High-side Sink";
        case Property::GATE_LS_SOURCE: return "Low-side Source";
        case Property::GATE_LS_SINK: return "Low-side Sink";
        case Property::GATE_DRIVE_TIME: return "Gate Drive Time";
        case Property::GATE_DRIVER_TYPE: return "Gate Driver IC";
        case Property::GATE_CONFIG_STATUS: return "Gate Configuration Status";
        case Property::POSITION_HOME_MIN:
            return "Position Home Min";
        case Property::POSITION_HOME_MAX:
            return "Position Home Max";
        case Property::ANTI_COGGING_TORQUE_PERCENTAGE:
            return "AntiCoggingTorquePercentage";
        case Property::INVERSE_TORQUE:
            return "Inverse Torque";
        case Property::INVERSE_ENCODER:
            return "Inverse Encoder Direction";
        case Property::IMPEDANCE_KP: return "Impedance Kp (mNm/rad)";
        case Property::IMPEDANCE_KD: return "Impedance Kd (uNm*s/rad)";
        case Property::IMPEDANCE_TORQUE_LIMIT: return "Impedance Torque Limit (mNm)";
        case Property::IMPEDANCE_TORQUE_CONSTANT: return "Motor Kt (uNm/A)";
        case Property::IMPEDANCE_GEAR_EFFICIENCY: return "Gear Efficiency (permille)";
        case Property::IMPEDANCE_WATCHDOG_MS: return "Impedance Watchdog (ms)";
        case Property::IMPEDANCE_JOINT_VELOCITY: return "Joint Velocity (mrad/s)";
        case Property::IMPEDANCE_JOINT_TORQUE: return "Joint Torque (mNm)";
        case Property::IMPEDANCE_STATUS: return "Impedance Status";
        default:
            return "Unknown";
    }
}

inline int32_t toDefaultPropertyValue(Common::PROPERTY property)
{
    using Property = Common::PROPERTY;
    switch (property)
    {
        case Property::FLASH_MAGIC:
            return static_cast<int32_t>(Common::FLASH_MAGIC_NUM);
        case Property::DEV_ADDRESS:
            return 1;
        case Property::MOTOR_POLES:
            return static_cast<int32_t>(Common::MOTOR_POLES);
        case Property::POSITION_HOME_MIN:
            return -1000000;
        case Property::POSITION_HOME_MAX:
            return 1000000;
        case Property::CURRENT_AMPLIFIER_GAIN: return 20;
        case Property::ANTI_COGGING_TORQUE_PERCENTAGE: return 0;
        case Property::GATE_HS_SOURCE:
        case Property::GATE_HS_SINK:
        case Property::GATE_LS_SOURCE:
        case Property::GATE_LS_SINK: return 1;
        case Property::GATE_DRIVE_TIME: return 3;
        case Property::IMPEDANCE_KP: return 5000;
        case Property::IMPEDANCE_KD: return 100000;
        case Property::IMPEDANCE_TORQUE_LIMIT: return 1000;
        case Property::IMPEDANCE_TORQUE_CONSTANT: return 80000;
        case Property::IMPEDANCE_GEAR_EFFICIENCY: return 900;
        case Property::IMPEDANCE_WATCHDOG_MS: return 200;
        default:
            return 0;
    }
}

inline ConfigCategory toPropertyCategory(Common::PROPERTY property)
{
    using Property = Common::PROPERTY;
    const int propValue = static_cast<int>(property);
    if (Common::IsGateDriverSetting(property) || property == Property::GATE_DRIVER_TYPE ||
        property == Property::GATE_CONFIG_STATUS)
    {
        return ConfigCategory::GATE_DRIVER;
    }

    // First 5 items (0-4): Device
    if (propValue <= 4)
    {
        return ConfigCategory::DEVICE;
    }
    // Items 5-19: PID Controllers
    else if (propValue <= 19)
    {
        return ConfigCategory::PID;
    }
    // Items 20+: Motor Parameters
    else
    {
        return ConfigCategory::MOTOR_PARAMETERS;
    }
}

inline std::vector<ConfigItem> buildConfigItemsFromPropertyEnum()
{
    using Property = Common::PROPERTY;
    const int first = static_cast<int>(Property::FLASH_MAGIC);
    const int last = static_cast<int>(Property::POSITION_HOME_MAX);

    std::vector<ConfigItem> items;
    items.reserve(static_cast<std::size_t>(last - first + 1));
    for (int value = first; value <= last; ++value)
    {
        const auto property = static_cast<Property>(value);
        items.push_back(
            {property, toPropertyCategory(property), toPropertyLabel(property), toDefaultPropertyValue(property)});
    }

    items.push_back({Property::INVERSE_TORQUE,
                     toPropertyCategory(Property::INVERSE_TORQUE),
                     toPropertyLabel(Property::INVERSE_TORQUE),
                     toDefaultPropertyValue(Property::INVERSE_TORQUE)});
    items.push_back({Property::INVERSE_ENCODER,
                     toPropertyCategory(Property::INVERSE_ENCODER),
                     toPropertyLabel(Property::INVERSE_ENCODER),
                     toDefaultPropertyValue(Property::INVERSE_ENCODER)});
    items.push_back({Property::ANTI_COGGING_TORQUE_PERCENTAGE,
                     toPropertyCategory(Property::ANTI_COGGING_TORQUE_PERCENTAGE),
                     toPropertyLabel(Property::ANTI_COGGING_TORQUE_PERCENTAGE),
                     toDefaultPropertyValue(Property::ANTI_COGGING_TORQUE_PERCENTAGE)});

    for (int value = static_cast<int>(Property::GATE_HS_SOURCE);
         value <= static_cast<int>(Property::GATE_CONFIG_STATUS); ++value)
    {
        const auto property = static_cast<Property>(value);
        items.push_back({property, toPropertyCategory(property), toPropertyLabel(property),
                         toDefaultPropertyValue(property)});
    }

    for (int value = static_cast<int>(Property::IMPEDANCE_KP);
         value <= static_cast<int>(Property::IMPEDANCE_WATCHDOG_MS); ++value)
    {
        const auto property = static_cast<Property>(value);
        items.push_back({property, toPropertyCategory(property), toPropertyLabel(property),
                         toDefaultPropertyValue(property)});
    }

    return items;
};

struct TelemetryBuffer
{
    std::deque<double> t;
    std::deque<double> speed;
    std::deque<double> current;
    std::deque<double> position;
    std::deque<double> busVoltage;
    std::deque<double> pwmPercent;
    std::deque<double> driverTemp;
    std::deque<double> motorTemp;
    std::deque<double> multiTurnEncoder;
    std::deque<double> torque;
    std::size_t capacity = 1200;
    double timeWindowSeconds = 10.0;

    void trimToWindow()
    {
        while (!t.empty() && (t.back() - t.front()) > timeWindowSeconds)
        {
            t.pop_front();
            speed.pop_front();
            current.pop_front();
            position.pop_front();
            busVoltage.pop_front();
            pwmPercent.pop_front();
            driverTemp.pop_front();
            motorTemp.pop_front();
            multiTurnEncoder.pop_front();
            torque.pop_front();
        }

        while (t.size() > capacity)
        {
            t.pop_front();
            speed.pop_front();
            current.pop_front();
            position.pop_front();
            busVoltage.pop_front();
            pwmPercent.pop_front();
            driverTemp.pop_front();
            motorTemp.pop_front();
            multiTurnEncoder.pop_front();
            torque.pop_front();
        }
    }

    void setTimeWindowSeconds(double seconds)
    {
        timeWindowSeconds = seconds;
        trimToWindow();
    }

    void push(double timeS, double speedRps, double currentA, double positionDeg, double busV, double pwm, double drvTemp, double motTemp, double encoder, double torqueVal)
    {
        t.push_back(timeS);
        speed.push_back(speedRps);
        current.push_back(currentA);
        position.push_back(positionDeg);
        busVoltage.push_back(busV);
        pwmPercent.push_back(pwm);
        driverTemp.push_back(drvTemp);
        motorTemp.push_back(motTemp);
        multiTurnEncoder.push_back(encoder);
        torque.push_back(torqueVal);

        trimToWindow();
    }
};
