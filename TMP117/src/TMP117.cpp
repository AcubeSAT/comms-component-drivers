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
        const auto pendingResult = writePendingConfiguration();
        if (!pendingResult) {
            return etl::unexpected(pendingResult.error());
        }
        if (pendingResult.value()) {
            return etl::unexpected(Error::NoDataReady);
        }

        if (config.conversionMode == ConversionMode::OneShot || config.conversionMode == ConversionMode::ShutDown) {
            if (const auto conversionResult = runOneShotConversion(); !conversionResult) {
                return etl::unexpected(conversionResult.error());
            }
        }

        const auto readResult = readRegister(RegisterAddress::TemperatureRegister);
        if (!readResult) {
            return etl::unexpected(readResult.error());
        }

        const auto restoreResult = restoreAfterReset();
        if (!restoreResult) {
            return etl::unexpected(restoreResult.error());
        }
        if (restoreResult.value() || readResult.value() == TemperatureResetValue) {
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
        if (const auto pendingResult = writePendingConfiguration(); !pendingResult) {
            return etl::unexpected(pendingResult.error());
        }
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
        const auto registers = temperatureRegisters(newConfig);
        for (const auto &temperatureRegister : registers) {
            if (!temperatureRegister.value) {
                return etl::unexpected(temperatureRegister.rangeError);
            }
        }

        configurationPending = true;
        for (const auto &temperatureRegister : registers) {
            if (const auto writeResult = writeRegister(temperatureRegister.address, temperatureRegister.value.value());
                !writeResult) {
                return etl::unexpected(writeResult.error());
            }
        }
        if (const auto writeResult = writeRegister(RegisterAddress::ConfigurationRegister,
                                                   configurationWord(newConfig, newConfig.conversionMode));
            !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        configurationPending = false;
        return {};
    }

    etl::expected<bool, Error> TMP117::restoreAfterReset() const {
        for (const auto &temperatureRegister : temperatureRegisters(config)) {
            const auto readResult = readRegister(temperatureRegister.address);
            if (!readResult) {
                return etl::unexpected(readResult.error());
            }
            if (temperatureRegister.value != readResult.value()) {
                if (const auto restoreResult = restoreConfiguration(); !restoreResult) {
                    return etl::unexpected(restoreResult.error());
                }
                return true;
            }
        }
        return false;
    }

    etl::expected<void, Error> TMP117::restoreConfiguration() const {
        if (const auto flagsResult = readRegister(RegisterAddress::ConfigurationRegister); !flagsResult) {
            return etl::unexpected(flagsResult.error());
        }

        configurationPending = true;
        if (const auto resetResult = softReset(); !resetResult) {
            return etl::unexpected(resetResult.error());
        }
        if (const auto abortResult = writeRegister(RegisterAddress::ConfigurationRegister,
                                                   configurationWord(config, ConversionMode::ShutDown));
            !abortResult) {
            return etl::unexpected(abortResult.error());
        }
        return writeConfiguration(config);
    }

    etl::expected<bool, Error> TMP117::writePendingConfiguration() const {
        if (!configurationPending) {
            return false;
        }
        if (const auto writeResult = writeConfiguration(config); !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        return true;
    }

    etl::array<TMP117::TemperatureRegister, 3> TMP117::temperatureRegisters(const Config &settings) {
        return {{
            {RegisterAddress::TemperatureOffset, convertFromTemperature(settings.calibrationOffset),
             Error::InvalidCalibrationOffset},
            {RegisterAddress::TemperatureHighLimit, convertFromTemperature(settings.highLimit),
             Error::InvalidHighLimit},
            {RegisterAddress::TemperatureLowLimit, convertFromTemperature(settings.lowLimit),
             Error::InvalidLowLimit},
        }};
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
        const auto configurationResult = readRegister(RegisterAddress::ConfigurationRegister);
        if (!configurationResult) {
            return etl::unexpected(configurationResult.error());
        }
        if ((configurationResult.value() & ConfigurationEEPROMBusyFlag) != 0) {
            if (const auto eepromResult = waitForEEPROM(); !eepromResult) {
                return etl::unexpected(eepromResult.error());
            }
            if (const auto restoreResult = restoreConfiguration(); !restoreResult) {
                return etl::unexpected(restoreResult.error());
            }
            if (const auto clearResult = readRegister(RegisterAddress::ConfigurationRegister); !clearResult) {
                return etl::unexpected(clearResult.error());
            }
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

    etl::expected<void, Error> TMP117::softReset() const {
        if (const auto resetResult = writeRegister(RegisterAddress::ConfigurationRegister, SoftResetBit);
            !resetResult) {
            return etl::unexpected(resetResult.error());
        }
        return waitForFlag(RegisterAddress::EEPROMUnlock, EEPROMBusyFlag, false, SoftResetTimeMs, EEPROMTimeoutMs);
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
