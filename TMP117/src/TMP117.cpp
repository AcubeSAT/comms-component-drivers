#include "TMP117.hpp"
#include "FreeRTOS.h"
#include "task.h"

namespace TMP117 {
    etl::expected<TMP117, Error> TMP117::createTMP117(I2C_HandleTypeDef* hi2c, const Config &config, I2CAddress address) {
        auto tmp117 = TMP117(hi2c, config, address);
        if (const auto writeResult = tmp117.setConfiguration(); !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        return tmp117;
    }

    etl::expected<float, Error> TMP117::getTemperature() const {
        if (const ConversionMode mode = config.conversionMode;
            mode == ConversionMode::Continuous || mode == ConversionMode::ContinuousRed
        ) {
            const auto readTemperatureResult =
                readRegister(RegisterAddress::TemperatureRegister);
            if (!readTemperatureResult) {
                return etl::unexpected(readTemperatureResult.error());
            }
            return convertToTemperature(readTemperatureResult.value()) + config.calibrationOffset;
        }

        const auto readConfigResult = readRegister(RegisterAddress::ConfigurationRegister);
        if (!readConfigResult) {
            return etl::unexpected(readConfigResult.error());
        }

        if (const auto writeResult = writeRegister(
            RegisterAddress::ConfigurationRegister,
            readConfigResult.value() & 0xC00
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        auto dataReadyResult = isDataReady();
        uint8_t msElapsed = 0;
        while (dataReadyResult && !dataReadyResult.value() && msElapsed < MaxTimeoutDelay) {
            vTaskDelay(pdMS_TO_TICKS(7));
            msElapsed += 7;
            dataReadyResult = isDataReady();
        }

        if (!dataReadyResult) {
            return etl::unexpected(dataReadyResult.error());
        }
        if (!dataReadyResult.value()) {
            return etl::unexpected(Error::Timeout);
        }

        const auto readTemperatureResult = readRegister(RegisterAddress::TemperatureRegister);
        if (!readTemperatureResult) {
            return etl::unexpected(readTemperatureResult.error());
        }
        return convertToTemperature(readTemperatureResult.value()) + config.calibrationOffset;
    }

    etl::expected<void, Error> TMP117::setConfiguration() const {
        const auto calibrationResult = convertFromTemperature(config.calibrationOffset);
        if (!calibrationResult) {
            return etl::unexpected(calibrationResult.error());
        }
        if (const auto writeResult = writeRegister(
            RegisterAddress::TemperatureOffset,
            calibrationResult.value()
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        const auto highLimitResult = convertFromTemperature(config.highLimit);
        if (!highLimitResult) {
            return etl::unexpected(highLimitResult.error());
        }
        if (const auto writeResult = writeRegister(
            RegisterAddress::TemperatureOffset,
            highLimitResult.value()
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        const auto lowLimitResult = convertFromTemperature(config.highLimit);
        if (!lowLimitResult) {
            return etl::unexpected(lowLimitResult.error());
        }
        if (const auto writeResult = writeRegister(
            RegisterAddress::TemperatureOffset,
            lowLimitResult.value()
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        const uint16_t configData =
            (static_cast<uint16_t>(config.conversionMode) << 10) |
            (static_cast<uint16_t>(config.conversionCycle) << 7) |
            (static_cast<uint16_t>(config.averaging) << 5) |
            (static_cast<uint16_t>(config.thermalAlert) << 4) |
            (static_cast<uint16_t>(config.alertPolarity) << 3) |
            (static_cast<uint16_t>(config.drAlert) << 2);

        if (const auto writeResult = writeRegister(
            RegisterAddress::ConfigurationRegister,
            configData
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }
        return {};
    }

    etl::expected<uint16_t, Error> TMP117::readRegister(RegisterAddress addr) const {
        if (const Error err = handleHALStatus(
            HAL_I2C_Master_Transmit(
                hi2c,
                static_cast<uint16_t>(i2cSlaveAddress),
                reinterpret_cast<uint8_t*>(&addr),
                1,
                MaxTimeoutDelay
            )
        ); err != Error::NoError) {
            return etl::unexpected(err);
        }

        uint8_t pData[2];
        if (const Error err = handleHALStatus(
            HAL_I2C_Master_Receive(
                hi2c,
                static_cast<uint16_t>(i2cSlaveAddress),
                pData,
                2,
                MaxTimeoutDelay
            )
        ); err != Error::NoError) {
            return etl::unexpected(err);
        }

        return (static_cast<uint16_t>(pData[0]) >> 8) | static_cast<uint16_t>(pData[1]);
    }

    etl::expected<void, Error> TMP117::writeRegister(const RegisterAddress addr, const uint16_t data) const {
        uint8_t pData[] = {
            static_cast<uint8_t>(addr),
            static_cast<uint8_t>((data >> 8) & 0xFF),
            static_cast<uint8_t>(data & 0xFF)
        };

        if (const Error err = handleHALStatus(
            HAL_I2C_Master_Transmit(
                hi2c,
                static_cast<uint16_t>(i2cSlaveAddress),
                pData,
                3,
                MaxTimeoutDelay
            )
        ); err != Error::NoError) {
            return etl::unexpected(err);
        }
        return {};
    }

    etl::expected<void, Error> TMP117::writeEEPROM(const RegisterAddress addr, const uint16_t data) const {
        if (!(
            addr == RegisterAddress::EEPROM1 ||
            addr == RegisterAddress::EEPROM2 ||
            addr == RegisterAddress::EEPROM3
        )) {
            return etl::unexpected(Error::InvalidEEPROM);
        }

        if (const auto writeResult = writeRegister(
            RegisterAddress::EEPROMUnlock,
            0x8000
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        if (const auto writeResult = writeRegister(
            addr,
            data
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        auto busyResult = isBusyEEPROM();
        uint8_t msElapsed = 0;
        while (busyResult && busyResult.value() && msElapsed < MaxTimeoutDelay) {
            vTaskDelay(pdMS_TO_TICKS(7));
            msElapsed += 7;
            busyResult = isBusyEEPROM();
        }

        if (!busyResult) {
            return etl::unexpected(busyResult.error());
        }
        if (busyResult.value()) {
            return etl::unexpected(Error::Timeout);
        }

        return softReset();
    }

    etl::expected<bool, Error> TMP117::isBusyEEPROM() const {
        const auto readUnlockResult = readRegister(RegisterAddress::EEPROMUnlock);
        if (!readUnlockResult) {
            return etl::unexpected(readUnlockResult.error());
        }
        return (readUnlockResult.value() & 0x4000) >> 14;
    }

    etl::expected<void, Error> TMP117::softReset() const {
        const auto readConfigResult = readRegister(RegisterAddress::ConfigurationRegister);
        if (!readConfigResult) {
            return etl::unexpected(readConfigResult.error());
        }
        if (const auto writeResult = writeRegister(
            RegisterAddress::ConfigurationRegister,
            readConfigResult.value() | 0x2
        ); !writeResult) {
            return etl::unexpected(writeResult.error());
        }

        vTaskDelay(pdMS_TO_TICKS(3));

        const auto readUnlockResult = readRegister(RegisterAddress::EEPROMUnlock);
        if (!readUnlockResult) {
            return etl::unexpected(readUnlockResult.error());
        }
        return writeRegister(
            RegisterAddress::EEPROMUnlock,
            readUnlockResult.value() & 0x7FFF
        );
    }

    etl::expected<bool, Error> TMP117::isDataReady() const {
        const auto readConfigResult = readRegister(RegisterAddress::ConfigurationRegister);
        if (!readConfigResult) {
            return etl::unexpected(readConfigResult.error());
        }
        return readConfigResult.value() & 0x2000;
    }

    float TMP117::convertToTemperature(const uint16_t temp) {
        return static_cast<float>(temp) * TemperaturePrecision;
    }

    etl::expected<uint16_t, Error> TMP117::convertFromTemperature(const float temp) {
        if (temp > MaxAbsoluteTemperature ||
            temp < -MaxAbsoluteTemperature
        ) {
            return etl::unexpected(Error::InvalidCalibrationOffset);
        }

        if (temp >= 0) {
            return static_cast<int16_t>(temp / TemperaturePrecision);
        }
        return static_cast<int16_t>(-temp / TemperaturePrecision + 1);
    }

    Error TMP117::handleHALStatus(const uint8_t status) {
        if (status == HAL_ERROR || status == HAL_BUSY || status == HAL_TIMEOUT) {
            return Error::Timeout;
        }
        return Error::NoError;
    }
}
