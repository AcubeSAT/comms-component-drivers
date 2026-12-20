#include "TMP117.hpp"
#include "FreeRTOS.h"
#include "task.h"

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

        if (const auto eepromResult = tmp117.waitForEEPROM(0); !eepromResult) {
            return etl::unexpected(eepromResult.error());
        }

        if (const auto writeResult = tmp117.setConfiguration(); !writeResult) {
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

    etl::expected<void, Error> TMP117::setConfiguration() const {
        const auto offset = convertFromTemperature(config.calibrationOffset);
        if (!offset) {
            return etl::unexpected(Error::InvalidCalibrationOffset);
        }
        const auto highLimit = convertFromTemperature(config.highLimit);
        if (!highLimit) {
            return etl::unexpected(Error::InvalidHighLimit);
        }
        const auto lowLimit = convertFromTemperature(config.lowLimit);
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
        return writeRegister(RegisterAddress::ConfigurationRegister, configurationWord(config.conversionMode));
    }

    uint16_t TMP117::configurationWord(const ConversionMode mode) const {
        return static_cast<uint16_t>(
            (static_cast<uint16_t>(mode) << ConversionModeShift) |
            (static_cast<uint16_t>(config.conversionCycle) << ConversionCycleShift) |
            (static_cast<uint16_t>(config.averaging) << AveragingShift) |
            (static_cast<uint16_t>(config.thermalAlert) << ThermalAlertShift) |
            (static_cast<uint16_t>(config.alertPolarity) << AlertPolarityShift) |
            (static_cast<uint16_t>(config.drAlert) << DRAlertShift));
    }

    etl::expected<void, Error> TMP117::runOneShotConversion() const {
        if (const auto clearResult = readRegister(RegisterAddress::ConfigurationRegister); !clearResult) {
            return etl::unexpected(clearResult.error());
        }

        if (const auto writeResult = writeRegister(RegisterAddress::ConfigurationRegister,
                                                   configurationWord(ConversionMode::OneShot)); !writeResult) {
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

    etl::expected<void, Error> TMP117::waitForEEPROM(const uint32_t initialDelayMs) const {
        return waitForFlag(RegisterAddress::EEPROMUnlock, EEPROMBusyFlag, false, initialDelayMs, EEPROMTimeoutMs);
    }

    etl::expected<uint16_t, Error> TMP117::readRegister(const RegisterAddress addr) const {
        auto pointer = static_cast<uint8_t>(addr);
        if (HAL_I2C_Master_Transmit(hi2c, static_cast<uint16_t>(i2cSlaveAddress), &pointer, 1, I2CTimeoutMs) != HAL_OK) {
            return etl::unexpected(Error::I2CFailure);
        }

        uint8_t data[2];
        if (HAL_I2C_Master_Receive(hi2c, static_cast<uint16_t>(i2cSlaveAddress), data, 2, I2CTimeoutMs) != HAL_OK) {
            return etl::unexpected(Error::I2CFailure);
        }
        return static_cast<uint16_t>((data[0] << 8) | data[1]);
    }

    etl::expected<void, Error> TMP117::writeRegister(const RegisterAddress addr, const uint16_t data) const {
        uint8_t buffer[] = {
            static_cast<uint8_t>(addr),
            static_cast<uint8_t>(data >> 8),
            static_cast<uint8_t>(data & 0xFF)
        };

        if (HAL_I2C_Master_Transmit(hi2c, static_cast<uint16_t>(i2cSlaveAddress), buffer, 3, I2CTimeoutMs) != HAL_OK) {
            return etl::unexpected(Error::I2CFailure);
        }
        return {};
    }

    etl::expected<void, Error> TMP117::writeEEPROM(const RegisterAddress addr, const uint16_t data) const {
        if (addr != RegisterAddress::EEPROM1 && addr != RegisterAddress::EEPROM2 && addr != RegisterAddress::EEPROM3) {
            return etl::unexpected(Error::InvalidEEPROM);
        }

        if (const auto shutDownResult = writeRegister(RegisterAddress::ConfigurationRegister,
                                                      configurationWord(ConversionMode::ShutDown)); !shutDownResult) {
            return etl::unexpected(shutDownResult.error());
        }

        if (const auto unlockResult = writeRegister(RegisterAddress::EEPROMUnlock, EEPROMUnlockBit); !unlockResult) {
            return etl::unexpected(unlockResult.error());
        }

        auto programResult = writeRegister(addr, data);
        if (programResult) {
            programResult = waitForEEPROM(EEPROMProgrammingTimeMs);
        }

        if (const auto lockResult = writeRegister(RegisterAddress::EEPROMUnlock, 0); !lockResult) {
            return etl::unexpected(lockResult.error());
        }
        if (!programResult) {
            return etl::unexpected(programResult.error());
        }

        if (const auto resetResult = softReset(); !resetResult) {
            return etl::unexpected(resetResult.error());
        }
        return setConfiguration();
    }

    etl::expected<void, Error> TMP117::softReset() const {
        const auto resetWord = static_cast<uint16_t>(configurationWord(config.conversionMode) | SoftResetBit);
        if (const auto writeResult = writeRegister(RegisterAddress::ConfigurationRegister, resetWord); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        return waitForEEPROM(SoftResetTimeMs);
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
