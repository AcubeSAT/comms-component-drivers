#include "ina3221.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "I2CRegister.hpp"

namespace INA3221 {

    etl::expected<uint16_t, Error> voltageConversion(int32_t voltage, uint16_t base, uint16_t shift) {
        const int32_t steps = voltage / base;
        const int32_t fieldLimit = 1 << (15 - shift);
        if (steps < -fieldLimit || steps >= fieldLimit) {
            return etl::unexpected(Error::CONFIG_OUT_OF_RANGE);
        }

        return static_cast<uint16_t>(steps * (1 << shift));
    }

    TickType_t ticksFromUs(uint32_t microseconds) {
        return etl::max<TickType_t>(1, pdMS_TO_TICKS((microseconds + 999) / 1000));
    }

    etl::expected<void, Error> INA3221::i2cWrite(Register address, uint16_t value) {
        if (auto result = I2CRegister::write(hi2c, to_underlying(config.address) << 1, to_underlying(address), value,
                                             MaxTimeoutDelay); not result.has_value()) {
            return etl::unexpected(Error::I2C_FAILURE);
        }

        return {};
    }

    etl::expected<uint16_t, Error> INA3221::i2cRead(Register address) {
        auto result = I2CRegister::read(hi2c, to_underlying(config.address) << 1, to_underlying(address), MaxTimeoutDelay);
        if (not result.has_value()) {
            return etl::unexpected(Error::I2C_FAILURE);
        }

        return result.value();
    }

    etl::expected<uint16_t, Error> INA3221::readMaskEnable() {
        auto maskEnable = i2cRead(Register::MASKE);
        if (not maskEnable.has_value()) {
            return etl::unexpected(maskEnable.error());
        }

        latchedAlertFlags |= maskEnable.value() & AlertFlagsMask;
        if ((maskEnable.value() & MaskEnableSettingsMask) != maskEnableWord()) {
            configured = false;
        }
        return maskEnable.value();
    }

    etl::expected<uint16_t, Error> INA3221::getConfigRegister() {
        return i2cRead(Register::CONFG);
    }

    etl::expected<uint16_t, Error> INA3221::getAlertFlags() {
        if (auto result = readMaskEnable(); not result.has_value()) {
            return etl::unexpected(result.error());
        }

        const uint16_t flags = latchedAlertFlags;
        latchedAlertFlags = 0;
        return flags;
    }

    uint16_t INA3221::configurationWord(OperatingMode operatingMode) const {
        return static_cast<uint16_t>(
                (config.enableChannel[0] << 14) | (config.enableChannel[1] << 13) | (config.enableChannel[2] << 12) |
                (to_underlying(config.averagingMode) << 9) | (to_underlying(config.busVoltageTime) << 6) |
                (to_underlying(config.shuntVoltageTime) << 3) | to_underlying(operatingMode));
    }

    uint16_t INA3221::maskEnableWord() const {
        return static_cast<uint16_t>(
                (config.summationChannelControl[0] << 14) | (config.summationChannelControl[1] << 13) |
                (config.summationChannelControl[2] << 12) | (config.enableWarnings << 11) | (config.enableCritical << 10));
    }

    etl::array<etl::pair<Register, etl::expected<uint16_t, Error>>, 9> INA3221::limitRegisters() const {
        return {{
                {Register::CH1CA, voltageConversion(config.threshold1.first, ShuntVoltBase, 3)},
                {Register::CH1WA, voltageConversion(config.threshold1.second, ShuntVoltBase, 3)},
                {Register::CH2CA, voltageConversion(config.threshold2.first, ShuntVoltBase, 3)},
                {Register::CH2WA, voltageConversion(config.threshold2.second, ShuntVoltBase, 3)},
                {Register::CH3CA, voltageConversion(config.threshold3.first, ShuntVoltBase, 3)},
                {Register::CH3WA, voltageConversion(config.threshold3.second, ShuntVoltBase, 3)},
                {Register::SHVLL, voltageConversion(config.shuntVoltageSumLimit, ShuntVoltBase, 1)},
                {Register::PWRVU, voltageConversion(config.powerValidUpper, BusVoltBase, 3)},
                {Register::PWRVL, voltageConversion(config.powerValidLower, BusVoltBase, 3)},
        }};
    }

    etl::expected<void, Error> INA3221::checkForReset() {
        auto configuration = i2cRead(Register::CONFG);
        if (not configuration.has_value()) {
            return etl::unexpected(configuration.error());
        }
        const uint16_t settingsMask = singleShot() ? SingleShotSettingsMask : ConfigurationSettingsMask;
        if ((configuration.value() & settingsMask) != (configurationWord(config.operatingMode) & settingsMask)) {
            configured = false;
            return {};
        }

        for (const auto& [registerAddress, value] : limitRegisters()) {
            auto current = i2cRead(registerAddress);
            if (not current.has_value()) {
                return etl::unexpected(current.error());
            }
            if (current.value() != value.value()) {
                configured = false;
                return {};
            }
        }
        return {};
    }

    etl::expected<void, Error> INA3221::changeOperatingMode(OperatingMode operatingMode) {
        if (auto err = i2cWrite(Register::CONFG, configurationWord(operatingMode)); not err.has_value()) {
            return err;
        }

        config.operatingMode = operatingMode;
        awaitingConversion = true;
        return {};
    }

    bool INA3221::singleShot() const {
        return config.operatingMode == OperatingMode::SHUNT_VOLTAGE_SS or
               config.operatingMode == OperatingMode::BUS_VOLTAGE_SS or
               config.operatingMode == OperatingMode::SHUNT_BUS_VOLTAGE_SS;
    }

    bool INA3221::powerDown() const {
        return config.operatingMode == OperatingMode::POWER_DOWN or
               config.operatingMode == OperatingMode::POWER_DOWN_REND;
    }

    bool INA3221::busEnabled() const {
        return config.operatingMode == OperatingMode::BUS_VOLTAGE_SS or
               config.operatingMode == OperatingMode::BUS_VOLTAGE_CONT or
               config.operatingMode == OperatingMode::SHUNT_BUS_VOLTAGE_SS or
               config.operatingMode == OperatingMode::SHUNT_BUS_VOLTAGE_CONT;
    }

    bool INA3221::shuntEnabled() const {
        return config.operatingMode == OperatingMode::SHUNT_VOLTAGE_SS or
               config.operatingMode == OperatingMode::SHUNT_VOLTAGE_CONT or
               config.operatingMode == OperatingMode::SHUNT_BUS_VOLTAGE_SS or
               config.operatingMode == OperatingMode::SHUNT_BUS_VOLTAGE_CONT;
    }

    uint32_t INA3221::conversionTimeUs() const {
        uint32_t channelTimeUs = 0;
        if (shuntEnabled()) {
            channelTimeUs += conversionTimeArray[to_underlying(config.shuntVoltageTime)];
        }
        if (busEnabled()) {
            channelTimeUs += conversionTimeArray[to_underlying(config.busVoltageTime)];
        }

        uint32_t enabledChannels = 0;
        for (const bool enabled : config.enableChannel) {
            if (enabled) {
                enabledChannels++;
            }
        }

        return channelTimeUs * enabledChannels;
    }

    etl::expected<void, Error> INA3221::waitForConversion() {
        const TickType_t cycleTicks = ticksFromUs(conversionTimeUs());
        const TickType_t timeoutTicks = 2 * cycleTicks * averagingArray[to_underlying(config.averagingMode)];
        const TickType_t startTick = xTaskGetTickCount();
        vTaskDelay(cycleTicks);

        while (true) {
            auto maskEnable = readMaskEnable();
            if (not maskEnable.has_value()) {
                return etl::unexpected(maskEnable.error());
            }
            if (maskEnable.value() & to_underlying(MaskEnableMasks::CVRF)) {
                return {};
            }
            if (xTaskGetTickCount() - startTick > timeoutTicks) {
                return etl::unexpected(Error::CONVERSION_TIMEOUT);
            }
            vTaskDelay(cycleTicks);
        }
    }

    etl::expected<ChannelMeasurement, Error> INA3221::getMeasurement() {
        if (configured) {
            if (auto result = checkForReset(); not result.has_value()) {
                return etl::unexpected(result.error());
            }
        }

        if (not configured) {
            if (auto result = setup(); not result.has_value()) {
                return etl::unexpected(result.error());
            }
        }

        if (powerDown()) {
            return etl::unexpected(Error::INVALID_STATE);
        }

        if (singleShot()) {
            if (auto result = changeOperatingMode(config.operatingMode); not result.has_value()) {
                return etl::unexpected(result.error());
            }
        }

        if (awaitingConversion) {
            if (singleShot()) {
                if (auto result = waitForConversion(); not result.has_value()) {
                    return etl::unexpected(result.error());
                }
                if (not configured) {
                    return etl::unexpected(Error::DEVICE_RESET);
                }
            } else {
                const uint32_t maxCycleUs = conversionTimeUs() * MaxConversionTimePercent / 100;
                vTaskDelay(ticksFromUs(maxCycleUs * averagingArray[to_underlying(config.averagingMode)]) + 1);
            }
            awaitingConversion = false;
        }

        VoltageMeasurement shuntMeasurement{etl::nullopt, etl::nullopt, etl::nullopt};
        VoltageMeasurement busMeasurement{etl::nullopt, etl::nullopt, etl::nullopt};
        CurrentMeasurement currentMeasurement{etl::nullopt, etl::nullopt, etl::nullopt};
        PowerMeasurement powerMeasurement{etl::nullopt, etl::nullopt, etl::nullopt};

        if (shuntEnabled()) {
            for (uint8_t channel = 0; channel <= 2; channel++) {
                if (not config.enableChannel[channel]) { continue; }

                auto dummy = getShuntVoltage(channel);
                if (not dummy.has_value()) {
                    return etl::unexpected(dummy.error());
                }

                shuntMeasurement[channel] = dummy.value();
                currentMeasurement[channel] = static_cast<int32_t>(
                        static_cast<int64_t>(shuntMeasurement[channel].value()) * MicroOhmPerOhm / config.shuntResistance);
            }
        }

        if (busEnabled()) {
            for (uint8_t channel = 0; channel <= 2; channel++) {
                if (not config.enableChannel[channel]) { continue; }

                auto dummy = getBusVoltage(channel);
                if (not dummy.has_value()) {
                    return etl::unexpected(dummy.error());
                }

                busMeasurement[channel] = dummy.value();
                if (currentMeasurement[channel].has_value()) {
                    powerMeasurement[channel] = 1e-9 * busMeasurement[channel].value() * currentMeasurement[channel].value();
                }
            }
        }

        return std::tuple{shuntMeasurement, busMeasurement, currentMeasurement, powerMeasurement};
    }

    etl::expected<int32_t, Error> INA3221::getShuntVoltage(uint8_t channel) {
        if (channel > 2) {
            return etl::unexpected(Error::INVALID_CHANNEL);
        }

        auto registerAddress = static_cast<Register>(to_underlying(Register::CH1SV) + channel * 2);

        auto registerValue = i2cRead(registerAddress);
        if (not registerValue.has_value()) {
            return etl::unexpected(registerValue.error());
        }

        auto unscaledVolts = static_cast<int16_t>(registerValue.value());
        unscaledVolts >>= 3;
        const int32_t uVolts = static_cast<int32_t>(unscaledVolts) * ShuntVoltBase;

        return uVolts;
    }

    etl::expected<int32_t, Error> INA3221::getBusVoltage(uint8_t channel) {
        if (channel > 2) {
            return etl::unexpected(Error::INVALID_CHANNEL);
        }

        auto registerAddress = static_cast<Register>(to_underlying(Register::CH1BV) + channel * 2);

        auto registerValue = i2cRead(registerAddress);
        if (not registerValue.has_value()) {
            return etl::unexpected(registerValue.error());
        }

        auto unscaledVolts = static_cast<int16_t>(registerValue.value());
        unscaledVolts >>= 3;
        const int32_t uVolts = static_cast<int32_t>(unscaledVolts) * BusVoltBase;

        return uVolts;
    }

    etl::expected<uint16_t, Error> INA3221::getDieID() {
        return i2cRead(Register::DIEID);
    }

    etl::expected<uint16_t, Error> INA3221::getManID() {
        return i2cRead(Register::MFRID);
    }

    etl::expected<void, Error> INA3221::setup() {
        configured = false;

        if (config.shuntResistance < MinShuntResistance || config.shuntVoltageSumLimit < 0 || config.powerValidUpper < 0 ||
            config.powerValidLower < 0) {
            return etl::unexpected(Error::CONFIG_OUT_OF_RANGE);
        }

        const auto limits = limitRegisters();

        for (const auto& limit : limits) {
            if (not limit.second.has_value()) {
                return etl::unexpected(limit.second.error());
            }
        }

        auto error = i2cWrite(Register::CONFG, configurationWord(config.operatingMode));
        if (not error.has_value()) { return error; }

        for (const auto& [registerAddress, value] : limits) {
            error = i2cWrite(registerAddress, value.value());
            if (not error.has_value()) { return error; }
        }

        error = i2cWrite(Register::MASKE, maskEnableWord());
        if (not error.has_value()) { return error; }

        configured = true;
        awaitingConversion = true;
        return {};
    }

    etl::expected<void, Error> INA3221::chipReset() {
        configured = false;

        if (auto result = i2cWrite(Register::CONFG, 0xF000); not result.has_value()) {
            return result;
        }

        return setup();
    }
}