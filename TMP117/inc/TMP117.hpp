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
        /** A one-shot conversion or the EEPROM load at power-up took longer than its timeout */
        Timeout,
        /**
         * No conversion with the configured settings has ended. The temperature register holds its reset value, or
         * the driver has just restored the configuration of a reset device.
         */
        NoDataReady,
        InvalidCalibrationOffset,
        InvalidHighLimit,
        InvalidLowLimit,
        /** The device at the address reports a device ID other than 0x117 */
        InvalidDeviceID
    };

    /**
     * Settings that TMP117::createTMP117() and TMP117::setConfiguration() write to the device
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

    /**
     * HIGH_Alert and LOW_Alert flags of the configuration register
     */
    struct AlertFlags {
        bool high;
        bool low;
    };

    /**
     * Driver of one TMP117. Keep one object per device and call it through a reference. A copy loses the alert flags
     * and the state of a failed configuration write.
     */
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
         * @note Outside the continuous modes, this reads the configuration register. getAlertFlags() keeps the alert
         *       flags that this read clears.
         * @note Each call reads the temperature first. It then compares the offset and limit registers with the
         *       config. A difference shows a device reset or a changed register. The call then resets the device,
         *       writes the configuration again and returns NoDataReady. The reset sets the temperature register to
         *       its reset value. No reading from the power-on settings remains. A failed configuration write makes
         *       the next call write the stored configuration again. That call returns NoDataReady.
         * @note The comparison leaves out the configuration register, because in alert mode a read of it deasserts
         *       the ALERT pin. A reset stays hidden if the offset and both limits match their power-on values from
         *       the EEPROM. A reset during a one-shot conversion can make the call return Timeout.
         *
         * @return The temperature in Celsius, or NoDataReady before the first conversion with the configured
         *         settings ends
         */
        [[nodiscard]] etl::expected<float, Error> getTemperature() const;

        /**
         * Writes new settings to the device and stores them. The registers are volatile and take the new values at
         * once. Later conversions use them without a reset.
         *
         * @param newConfig Settings to write
         *
         * @note In continuous mode, the next reading can come from the old settings. The temperature register
         *       keeps the last result until a conversion with the new settings ends.
         * @note An I2C error leaves the old settings in the driver. The next getTemperature() or getAlertFlags()
         *       call writes them again.
         *
         * @return An error for an offset or limit outside [-256, 256), or for a failed write
         */
        [[nodiscard]] etl::expected<void, Error> setConfiguration(const Config &newConfig);

        /**
         * Returns the alert flags and clears them
         *
         * @note In alert mode, every read of the configuration register clears the flags (SNOSD82D Table 7-6). The
         *       driver keeps the flags that its own reads see until this call. In therm mode, HIGH_Alert follows the
         *       temperature and LOW_Alert stays clear.
         * @note A failed configuration write makes this call write the stored configuration first.
         *
         * @return The flags set since the last call, or an error
         */
        [[nodiscard]] etl::expected<AlertFlags, Error> getAlertFlags();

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

        static constexpr uint16_t EEPROMTimeoutMs = 100;

        /**
         * Wait for a soft reset in ms. The reset takes 2 ms (SNOSD82D Table 7-6). The wait adds margin for the early
         * return of vTaskDelay() and for the reset itself.
         */
        static constexpr uint16_t SoftResetTimeMs = 5;

        static constexpr uint16_t HighAlertFlag = 0x8000;
        static constexpr uint16_t LowAlertFlag = 0x4000;
        static constexpr uint16_t DataReadyFlag = 0x2000;
        static constexpr uint16_t EEPROMBusyFlag = 0x4000;

        /**
         * EEPROM_Busy bit of the configuration register. EEPROMBusyFlag is the same flag in the EEPROM unlock
         * register.
         */
        static constexpr uint16_t ConfigurationEEPROMBusyFlag = 0x1000;

        /**
         * Soft_Reset bit of the configuration register. A soft reset loads the EEPROM and leaves the EEPROM content
         * unchanged.
         */
        static constexpr uint16_t SoftResetBit = 0x0002;

        static constexpr uint8_t ConversionModeShift = 10;
        static constexpr uint8_t ConversionCycleShift = 7;
        static constexpr uint8_t AveragingShift = 5;
        static constexpr uint8_t ThermalAlertShift = 4;
        static constexpr uint8_t AlertPolarityShift = 3;
        static constexpr uint8_t DRAlertShift = 2;

        /**
         * Offset or limit register with its value from the settings and its range error
         */
        struct TemperatureRegister {
            RegisterAddress address;
            etl::optional<uint16_t> value;
            Error rangeError;
        };

        I2C_HandleTypeDef* hi2c;
        Config config;
        I2CAddress i2cSlaveAddress;

        /**
         * Alert flags that reads of the configuration register have seen since the last getAlertFlags() call
         */
        mutable uint16_t latchedAlertFlags = 0;

        /**
         * true after a failed configuration write. getTemperature() and getAlertFlags() then write the stored
         * configuration again.
         */
        mutable bool configurationPending = false;

        TMP117(I2C_HandleTypeDef* hi2c, const Config &config, const I2CAddress address) :
                hi2c(hi2c), config(config), i2cSlaveAddress(address) {}

        /**
         * Writes the offset, the alert limits and the configuration register from the given settings
         *
         * @param newConfig Settings to write
         *
         * @note A failed write sets configurationPending. The device keeps converting with the settings it holds.
         *
         * @return An error for an offset or limit outside [-256, 256), or for a failed write
         */
        [[nodiscard]] etl::expected<void, Error> writeConfiguration(const Config &newConfig) const;

        /**
         * Compares the offset and limit registers with the config. A difference makes it call
         * restoreConfiguration().
         *
         * @return Whether the function restored the configuration, or an error for a failed transfer or a slow
         *         EEPROM load
         */
        [[nodiscard]] etl::expected<bool, Error> restoreAfterReset() const;

        /**
         * Reads the configuration register to keep the alert flags for getAlertFlags(). It then resets the device
         * and writes the stored configuration. The reset sets the temperature register to its reset value. A
         * shutdown write aborts the conversion that the EEPROM settings start (SNOSD82D 7.4.2).
         *
         * @note A failed write sets configurationPending.
         *
         * @return An error for a failed transfer, or Timeout if the EEPROM load takes too long
         */
        [[nodiscard]] etl::expected<void, Error> restoreConfiguration() const;

        /**
         * Writes the stored configuration again if configurationPending is set
         *
         * @return Whether it wrote the configuration, or an error for a failed write
         */
        [[nodiscard]] etl::expected<bool, Error> writePendingConfiguration() const;

        /**
         * @param settings Settings with the offset and the alert limits in Celsius
         *
         * @return The offset, high limit and low limit registers with their values from the settings
         */
        [[nodiscard]] static etl::array<TemperatureRegister, 3> temperatureRegisters(const Config &settings);

        /**
         * Builds the configuration register value from the given settings and conversion mode
         *
         * @param settings  Settings for the CONV, AVG, T/nA, POL and DR/Alert fields
         * @param mode      Value for the MOD[1:0] field
         *
         * @return The configuration register value
         */
        [[nodiscard]] static uint16_t configurationWord(const Config &settings, ConversionMode mode);

        /**
         * Starts a one-shot conversion and waits for the Data_Ready flag. The wait grows with the number of averaged
         * conversions (SNOSD82D 7.3.2).
         *
         * @note A write does not clear Data_Ready. This function reads the configuration register first to clear a
         *       flag left by an earlier conversion.
         * @note If that read shows EEPROM_Busy, the device has reset. The function waits for the EEPROM load and
         *       calls restoreConfiguration() before the trigger. The device ignores configuration writes during the
         *       load (SNOSD82D 7.5.1.1). A second read then clears Data_Ready.
         *
         * @return Timeout if the EEPROM load takes too long, or if the flag stays clear for longer than the maximum
         *         conversion time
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
         * Waits until the EEPROM_Busy flag clears. The device sets the flag while it loads the EEPROM at power-up.
         *
         * @return Possible raised error
         */
        [[nodiscard]] etl::expected<void, Error> waitForEEPROM() const;

        /**
         * Sets the Soft_Reset bit and waits for the EEPROM load. The temperature register then holds its reset
         * value.
         *
         * @return An error for a failed transfer, or Timeout if the EEPROM load takes too long
         */
        [[nodiscard]] etl::expected<void, Error> softReset() const;

        /**
         * Reads a register with I2C. A read of the configuration register adds its alert flags to latchedAlertFlags.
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
