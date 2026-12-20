#pragma once

#include <cstdint>
#include "main.h"
#include "etl/array.h"
#include "etl/expected.h"
#include "etl/optional.h"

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
        /** An I2C transfer returned a HAL status other than HAL_OK */
        I2CFailure,
        /** A one-shot conversion, the EEPROM load or an EEPROM write took longer than its timeout */
        Timeout,
        /** The register is not one of the EEPROM1-3 registers */
        InvalidEEPROM,
        /** The temperature register holds its reset value, before the first conversion ends */
        NoDataReady,
        InvalidCalibrationOffset,
        InvalidHighLimit,
        InvalidLowLimit,
        /** The device at the address reports a device ID other than 0x117 */
        InvalidDeviceID
    };

    /**
     * Settings that TMP117::createTMP117() writes to the device
     */
    struct Config {
        /** Offset in Celsius for the temperature offset register, in the range [-256, 256) */
        float calibrationOffset;
        /** High alert limit in Celsius, in the range [-256, 256) */
        float highLimit;
        /** Low alert limit in Celsius, in the range [-256, 256) */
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
         * Checks the device ID, waits for the EEPROM load and writes the configuration to the device
         *
         * @param hi2c      I2C handle
         * @param config    Settings to write to the device
         * @param address   Address of the device on the I2C bus
         *
         * @return The driver, or the error of the failed step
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
         * @return The temperature in Celsius, or NoDataReady before the first conversion ends
         */
        [[nodiscard]] etl::expected<float, Error> getTemperature() const;

        /**
         * @return The DID field of the device ID register, 0x117 for a TMP117
         */
        [[nodiscard]] etl::expected<uint16_t, Error> getDeviceID() const;

        /**
         * @return The Rev field of the device ID register
         */
        [[nodiscard]] etl::expected<uint8_t, Error> getRevisionNumber() const;

    private:
        static constexpr float TemperatureResolution = 0.0078125F;
        static constexpr float MaxAbsoluteTemperature = 256.0F;
        static constexpr uint16_t TemperatureResetValue = 0x8000;
        static constexpr uint16_t ExpectedDeviceID = 0x117;
        static constexpr uint16_t DeviceIDMask = 0x0FFF;
        static constexpr uint8_t RevisionShift = 12;

        static constexpr uint16_t I2CTimeoutMs = 100;
        static constexpr uint16_t PollIntervalMs = 1;

        /**
         * Typical and maximum duration of one conversion, 15.5 ms and 17.5 ms rounded up (SNOSD82D 6.5)
         */
        static constexpr uint16_t ConversionTimeMs = 16;
        static constexpr uint16_t MaxConversionTimeMs = 18;

        /**
         * Number of conversions for each Averaging value
         */
        static constexpr etl::array<uint16_t, 4> AveragedConversions{1, 8, 32, 64};

        /**
         * Typical time to program one EEPROM location (SNOSD82D 7.5.1.2)
         */
        static constexpr uint16_t EEPROMProgrammingTimeMs = 7;
        static constexpr uint16_t EEPROMTimeoutMs = 100;

        /**
         * Soft reset duration of 2 ms with margin (SNOSD82D Table 7-6)
         */
        static constexpr uint16_t SoftResetTimeMs = 3;

        static constexpr uint16_t DataReadyFlag = 0x2000;
        static constexpr uint16_t SoftResetBit = 0x0002;
        static constexpr uint16_t EEPROMUnlockBit = 0x8000;
        static constexpr uint16_t EEPROMBusyFlag = 0x4000;
        static constexpr uint8_t ConversionModeShift = 10;
        static constexpr uint8_t ConversionCycleShift = 7;
        static constexpr uint8_t AveragingShift = 5;
        static constexpr uint8_t ThermalAlertShift = 4;
        static constexpr uint8_t AlertPolarityShift = 3;
        static constexpr uint8_t DRAlertShift = 2;

        I2C_HandleTypeDef* hi2c;
        Config config;
        I2CAddress i2cSlaveAddress;

        TMP117(I2C_HandleTypeDef* hi2c, const Config &config, const I2CAddress address) :
                hi2c(hi2c), config(config), i2cSlaveAddress(address) {}

        /**
         * Writes the offset, the alert limits and the configuration register from the configuration
         *
         * @return An error for an offset or limit outside [-256, 256), or for a failed write
         */
        [[nodiscard]] etl::expected<void, Error> setConfiguration() const;

        /**
         * Builds the configuration register value from the configuration, with the given conversion mode
         *
         * @param mode Value for the MOD[1:0] field
         *
         * @return The configuration register value
         */
        [[nodiscard]] uint16_t configurationWord(ConversionMode mode) const;

        /**
         * Starts a one-shot conversion and waits for the Data_Ready flag. The wait grows with the number of averaged
         * conversions (SNOSD82D 7.3.2).
         *
         * @note A write does not clear Data_Ready. This function reads the configuration register first to clear a
         *       flag left by an earlier conversion.
         *
         * @return Timeout if the flag stays clear for longer than the maximum conversion time
         */
        [[nodiscard]] etl::expected<void, Error> runOneShotConversion() const;

        /**
         * Waits, then polls a register until the masked bits reach the wanted state
         *
         * @param addr              Register address
         * @param mask              Bits to check
         * @param set               true to wait until the bits are set, false to wait until they are clear
         * @param initialDelayMs    Time before the first read
         * @param timeoutMs         Time from the call until the function gives up
         *
         * @return Timeout if the bits keep their state for longer than timeoutMs
         */
        [[nodiscard]] etl::expected<void, Error> waitForFlag(RegisterAddress addr, uint16_t mask, bool set,
                                                             uint32_t initialDelayMs, uint32_t timeoutMs) const;

        /**
         * Waits until the EEPROM_Busy flag clears. The device sets the flag during power-up, a reset and an EEPROM
         * write.
         *
         * @param initialDelayMs Time before the first read
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> waitForEEPROM(uint32_t initialDelayMs) const;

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
         * Programs one of the EEPROM1-3 registers, locks the EEPROM and writes the configuration again
         *
         * @param addr Address of the EEPROM register
         * @param data Data to store
         *
         * @note The device stays in shutdown mode while the EEPROM is unlocked (SNOSD82D 7.5.1.2).
         * @note The datasheet requires an I2C general-call reset after programming. That reset affects every device
         *       on the bus. This function locks the EEPROM and uses a soft reset instead.
         * @note The function locks the EEPROM even when programming fails or times out. An unlocked EEPROM would
         *       store the next configuration write.
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> writeEEPROM(RegisterAddress addr, uint16_t data) const;

        /**
         * Triggers a soft reset and waits for the device to load the EEPROM values. Call it only with the EEPROM
         * locked, because the reset writes the configuration register.
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> softReset() const;

        /**
         * Converts a temperature register value to Celsius
         *
         * @param raw Register value in two's complement
         *
         * @return Temperature in Celsius
         */
        static float convertToTemperature(uint16_t raw);

        /**
         * Converts a temperature in Celsius to the register format
         *
         * @param temperature Temperature in Celsius
         *
         * @return The register value in two's complement, or no value if temperature is outside [-256, 256)
         */
        static etl::optional<uint16_t> convertFromTemperature(float temperature);
    };
}
