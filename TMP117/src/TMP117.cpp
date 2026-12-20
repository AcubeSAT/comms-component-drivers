#include "TMP117.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "I2CRegister.hpp"

namespace TMP117 {
    etl::expected<TMP117, Error> TMP117::createTMP117(I2C_HandleTypeDef* hi2c, const Config &config, I2CAddress address) {
        const auto tmp117 = TMP117(hi2c, config, address);

        const auto deviceIDResult = tmp117.getDeviceID();
        if (!deviceIDResult) {
            return etl::unexpected(deviceIDResult.error());
        }
        if (deviceIDResult.value() != ExpectedDeviceID) {
            return etl::unexpected(Error::InvalidDeviceID);
        }

        if (const auto eepromResult = tmp117.waitForEEPROM(); !eepromResult) {
            return etl::unexpected(eepromResult.error());
        }

        if (const auto writeResult = tmp117.writeConfiguration(config); !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        return tmp117;
    }

    etl::expected<float, Error> TMP117::getTemperature() const {
        if (config.conversionMode == ConversionMode::OneShot || config.conversionMode == ConversionMode::ShutDown) {
            if (const auto conversionResult = runOneShotConversion(); !conversionResult) {
                return etl::unexpected(conversionResult.error());
            }
        }

        const auto readResult = readRegister(RegisterAddress::TemperatureRegister);
        if (!readResult) {
            return etl::unexpected(readResult.error());
        }
        if (readResult.value() == TemperatureResetValue) {
            return etl::unexpected(Error::NoDataReady);
        }
        return convertToTemperature(readResult.value());
    }

    etl::expected<void, Error> TMP117::setConfiguration(const Config &newConfig) {
        if (const auto writeResult = writeConfiguration(newConfig); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        config = newConfig;
        return {};
    }

    etl::expected<AlertFlags, Error> TMP117::getAlertFlags() {
        if (const auto readResult = readRegister(RegisterAddress::ConfigurationRegister); !readResult) {
            return etl::unexpected(readResult.error());
        }

        const AlertFlags flags{(latchedAlertFlags & HighAlertFlag) != 0, (latchedAlertFlags & LowAlertFlag) != 0};
        latchedAlertFlags = 0;
        return flags;
    }

    etl::expected<uint16_t, Error> TMP117::getDeviceID() const {
        const auto readResult = readRegister(RegisterAddress::IDRegister);
        if (!readResult) {
            return etl::unexpected(readResult.error());
        }
        return static_cast<uint16_t>(readResult.value() & DeviceIDMask);
    }

    etl::expected<uint8_t, Error> TMP117::getRevisionNumber() const {
        const auto readResult = readRegister(RegisterAddress::IDRegister);
        if (!readResult) {
            return etl::unexpected(readResult.error());
        }
        return static_cast<uint8_t>(readResult.value() >> RevisionShift);
    }

    etl::expected<void, Error> TMP117::writeConfiguration(const Config &newConfig) const {
        const auto offset = convertFromTemperature(newConfig.calibrationOffset);
        if (!offset) {
            return etl::unexpected(Error::InvalidCalibrationOffset);
        }
        const auto highLimit = convertFromTemperature(newConfig.highLimit);
        if (!highLimit) {
            return etl::unexpected(Error::InvalidHighLimit);
        }
        const auto lowLimit = convertFromTemperature(newConfig.lowLimit);
        if (!lowLimit) {
            return etl::unexpected(Error::InvalidLowLimit);
        }

        if (const auto writeResult = writeRegister(RegisterAddress::TemperatureOffset, offset.value()); !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        if (const auto writeResult = writeRegister(RegisterAddress::TemperatureHighLimit, highLimit.value());
            !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        if (const auto writeResult = writeRegister(RegisterAddress::TemperatureLowLimit, lowLimit.value());
            !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        return writeRegister(RegisterAddress::ConfigurationRegister,
                             configurationWord(newConfig, newConfig.conversionMode));
    }

    uint16_t TMP117::configurationWord(const Config &settings, const ConversionMode mode) {
        return static_cast<uint16_t>(
            (static_cast<uint16_t>(mode) << ConversionModeShift) |
            (static_cast<uint16_t>(settings.conversionCycle) << ConversionCycleShift) |
            (static_cast<uint16_t>(settings.averaging) << AveragingShift) |
            (static_cast<uint16_t>(settings.thermalAlert) << ThermalAlertShift) |
            (static_cast<uint16_t>(settings.alertPolarity) << AlertPolarityShift) |
            (static_cast<uint16_t>(settings.drAlert) << DRAlertShift));
    }

    etl::expected<void, Error> TMP117::runOneShotConversion() const {
        if (const auto clearResult = readRegister(RegisterAddress::ConfigurationRegister); !clearResult) {
            return etl::unexpected(clearResult.error());
        }

        if (const auto writeResult = writeRegister(RegisterAddress::ConfigurationRegister,
                                                   configurationWord(config, ConversionMode::OneShot)); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        const uint16_t conversions = AveragedConversions[static_cast<uint8_t>(config.averaging)];
        return waitForFlag(RegisterAddress::ConfigurationRegister, DataReadyFlag, true, ConversionTimeMs * conversions,
                           MaxConversionTimeMs * conversions);
    }

    etl::expected<void, Error> TMP117::waitForFlag(const RegisterAddress addr, const uint16_t mask, const bool set,
                                                   const uint32_t initialDelayMs, const uint32_t timeoutMs) const {
        const TickType_t startTick = xTaskGetTickCount();
        vTaskDelay(pdMS_TO_TICKS(initialDelayMs));

        while (true) {
            const auto readResult = readRegister(addr);
            if (!readResult) {
                return etl::unexpected(readResult.error());
            }
            if (((readResult.value() & mask) != 0) == set) {
                return {};
            }
            if (xTaskGetTickCount() - startTick > pdMS_TO_TICKS(timeoutMs)) {
                return etl::unexpected(Error::Timeout);
            }
            vTaskDelay(pdMS_TO_TICKS(PollIntervalMs));
        }
    }

    etl::expected<void, Error> TMP117::waitForEEPROM() const {
        return waitForFlag(RegisterAddress::EEPROMUnlock, EEPROMBusyFlag, false, 0, EEPROMTimeoutMs);
    }

    etl::expected<uint16_t, Error> TMP117::readRegister(const RegisterAddress addr) const {
        const auto readResult = I2CRegister::read(hi2c, static_cast<uint16_t>(i2cSlaveAddress),
                                                  static_cast<uint8_t>(addr), I2CTimeoutMs);
        if (!readResult) {
            return etl::unexpected(Error::I2CFailure);
        }

        if (addr == RegisterAddress::ConfigurationRegister) {
            latchedAlertFlags |= readResult.value() & (HighAlertFlag | LowAlertFlag);
        }
        return readResult.value();
    }

    etl::expected<void, Error> TMP117::writeRegister(const RegisterAddress addr, const uint16_t data) const {
        if (const auto writeResult = I2CRegister::write(hi2c, static_cast<uint16_t>(i2cSlaveAddress),
                                                        static_cast<uint8_t>(addr), data, I2CTimeoutMs);
            !writeResult) {
            return etl::unexpected(Error::I2CFailure);
        }
        return {};
    }

    float TMP117::convertToTemperature(const uint16_t raw) {
        return static_cast<float>(static_cast<int16_t>(raw)) * TemperatureResolution;
    }

    etl::optional<uint16_t> TMP117::convertFromTemperature(const float temperature) {
        if (!(temperature >= -MaxAbsoluteTemperature && temperature < MaxAbsoluteTemperature)) {
            return etl::nullopt;
        }
        return static_cast<uint16_t>(static_cast<int16_t>(temperature / TemperatureResolution));
    }
}
