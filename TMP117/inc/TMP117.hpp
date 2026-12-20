#pragma once

#include <cstdint>
#include "main.h"
#include "etl/expected.h"

namespace TMP117 {
    /**
     * Device addresses selected by the ADD0 pin (SNOSD82D Table 7-2). Each value is the 7-bit address shifted left
     * by one bit. HAL_I2C_Master_Transmit() expects this format.
     */
    enum class I2CAddress : uint8_t {
        /** ADD0 connected to GND */
        Address1 = 0x90,
        /** ADD0 connected to V+ */
        Address2 = 0x92,
        /** ADD0 connected to SDA */
        Address3 = 0x94,
        /** ADD0 connected to SCL */
        Address4 = 0x96
    };

    /**
     * Register addresses (SNOSD82D Table 7-3)
     */
    enum class RegisterAddress : uint8_t {
        TemperatureRegister = 0x00,
        ConfigurationRegister = 0x01,
        TemperatureHighLimit = 0x02,
        TemperatureLowLimit = 0x03,
        EEPROMUnlock = 0x04,
        EEPROM1 = 0x05,
        EEPROM2 = 0x06,
        TemperatureOffset = 0x07,
        EEPROM3 = 0x08,
        IDRegister = 0x0F
    };

    /**
     * Number of conversions averaged into each result (AVG[1:0])
     */
    enum class Averaging : uint8_t {
        NoAveraging,
        Samples8,
        Samples32,
        Samples64
    };

    /**
     * Conversion cycle time in continuous conversion mode (CONV[2:0]). The values give the cycle time without
     * averaging. Averaging can lengthen the cycle of the first four values (SNOSD82D Table 7-7).
     */
    enum class ConversionCycle : uint8_t {
        /** 15.5 ms */
        Fastest,
        MS125,
        MS250,
        MS500,
        MS1000,
        /** 4 s */
        Low,
        /** 8 s */
        Lower,
        /** 16 s */
        Lowest
    };

    /**
     * Conversion mode (MOD[1:0])
     */
    enum class ConversionMode : uint8_t {
        Continuous,
        ShutDown,
        /** Continuous conversion that reads back as Continuous */
        ContinuousRed,
        OneShot
    };

    /**
     * Function of the alert flags and the ALERT pin (T/nA)
     */
    enum class ThermalAlert : uint8_t {
        AlertMode,
        ThermMode
    };

    /**
     * ALERT pin polarity (POL)
     */
    enum class AlertPolarity : uint8_t {
        ActiveLow,
        ActiveHigh
    };

    /**
     * Flags that the ALERT pin reflects (DR/Alert)
     */
    enum class DRAlert : uint8_t {
        Alert,
        DataReady
    };

    enum class Error : uint8_t {
        NoError,
        /** An I2C transfer failed, or a conversion or EEPROM write did not finish in time */
        Timeout,
        InvalidEEPROM,
        NoDataReady,
        InvalidCalibrationOffset,
        InvalidHighLimit,
        InvalidLowLimit
    };

    /**
     * Settings that TMP117::createTMP117() writes to the device
     */
    struct Config {
        /** Offset in Celsius for the temperature offset register, between -256 and 256 */
        float calibrationOffset;
        /** High alert limit in Celsius, between -256 and 256 */
        float highLimit;
        /** Low alert limit in Celsius, between -256 and 256 */
        float lowLimit;
        ConversionMode conversionMode;
        ConversionCycle conversionCycle;
        Averaging averaging;
        ThermalAlert thermalAlert;
        AlertPolarity alertPolarity;
        DRAlert drAlert;
    };

    class TMP117 {
    public:
        /**
         * Creates the driver and writes the configuration to the device
         *
         * @param hi2c      I2C handle
         * @param config    Settings to write to the device
         * @param address   Address of the device on the I2C bus
         *
         * @return The driver, or the error of the failed configuration step
         */
        [[nodiscard]] static etl::expected<TMP117, Error> createTMP117(I2C_HandleTypeDef* hi2c, const Config &config,
                                                                       I2CAddress address);

        /**
         * Gets the temperature of the sensor
         *
         * @note In the OneShot and ShutDown modes, this starts a one-shot conversion and waits for the result.
         * @note Outside the continuous modes, this reads the configuration register. In alert mode, that read clears
         *       the alert flags.
         *
         * @return The temperature in Celsius or an error
         */
        [[nodiscard]] etl::expected<float, Error> getTemperature() const;

    private:
        static constexpr float TemperaturePrecision = 0.0078125;
        static constexpr uint16_t MaxTimeoutDelay = 100;
        static constexpr uint16_t MaxAbsoluteTemperature = 256;

        I2C_HandleTypeDef* hi2c;
        Config config;
        I2CAddress i2cSlaveAddress;

        TMP117(I2C_HandleTypeDef* hi2c, const Config &config, const I2CAddress address) :
                hi2c(hi2c), config(config), i2cSlaveAddress(address) {}

        /**
         * Writes the offset, the alert limits and the configuration register from the configuration
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> setConfiguration() const;

        /**
         * Reads a register with I2C
         *
         * @param addr Register address
         *
         * @return The 16-bit value of the register or an error
         */
        [[nodiscard]] etl::expected<uint16_t, Error> readRegister(RegisterAddress addr) const;

        /**
         * Writes a register with I2C
         *
         * @param addr Register address
         * @param data Data to write to the register
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> writeRegister(RegisterAddress addr, uint16_t data) const;

        /**
         * Programs one of the EEPROM1-3 registers
         *
         * @param addr Address of the EEPROM register
         * @param data Data to store
         *
         * @note The datasheet requires an I2C general-call reset after programming. That reset affects every device
         *       on the bus. This function uses a soft reset instead.
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> writeEEPROM(RegisterAddress addr, uint16_t data) const;

        [[nodiscard]] etl::expected<bool, Error> isBusyEEPROM() const;

        /**
         * Triggers a soft reset, waits for the reset to finish and locks the EEPROM
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> softReset() const;

        [[nodiscard]] etl::expected<bool, Error> isDataReady() const;

        /**
         * Converts a temperature register value to Celsius
         *
         * @param temp Register value
         *
         * @return Temperature in Celsius
         */
        static float convertToTemperature(uint16_t temp);

        /**
         * Converts a temperature in Celsius to the register format
         *
         * @param temp Temperature in Celsius
         *
         * @return The register value, or InvalidCalibrationOffset if temp is outside -256 to 256
         */
        static etl::expected<uint16_t, Error> convertFromTemperature(float temp);

        /**
         * Converts a HAL status code into an Error
         *
         * @param status HAL status
         *
         * @return NoError for HAL_OK and Timeout for any other status
         */
        static Error handleHALStatus(uint8_t status);
    };
}
