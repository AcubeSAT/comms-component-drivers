#pragma once

#include <cstdint>
#include <type_traits>
#include <tuple>
#include "etl/utility.h"
#include "etl/expected.h"
#include "etl/optional.h"
#include "etl/array.h"
#include "stm32h7xx_hal.h"


namespace INA3221 {
    /**
     * Converts an enumeration member to its underlying type.
     * Equivalent to std::to_underlying (which is not available atm)
     */
    template<typename T>
    constexpr auto to_underlying(T value) {
        return static_cast<std::underlying_type_t<T>>(value);
    }

    /// Used for storing the upper and lower voltage bounds in uV
    using VoltageThreshold = etl::pair<int32_t, int32_t>;

    /// Used for storing the voltage (either shunt or bus) value of the 3 channels in uV
    using VoltageMeasurement = etl::array<etl::optional<int32_t>, 3>;
    /// Used for storing the current value of the 3 channels in uA
    using CurrentMeasurement = etl::array<etl::optional<int32_t>, 3>;
    /// Used for storing the power consumption value of the 3 channels in mW
    using PowerMeasurement = etl::array<etl::optional<float>, 3>;
    /// Used for storing all of the measurements of the 3 channels 
    using ChannelMeasurement = std::tuple<VoltageMeasurement, VoltageMeasurement, CurrentMeasurement, PowerMeasurement>;

    /// Device I2C addresses
    enum class I2CAddress : uint16_t {
        /// Connected to GND
        ADDRESS1 = 0x40,
        /// Connected to VS
        ADDRESS2 = 0x41,
        /// Connected to SDA
        ADDRESS3 = 0x42,
        /// Connected to SCL
        ADDRESS4 = 0x43
    };

    /// Register address
    enum class Register : uint8_t {
        /// Configuration
        CONFG = 0x00,
        /// Channel 1 Shunt Voltage
        CH1SV = 0x01,
        /// Chanel 1 Bus Voltage
        CH1BV = 0x02,
        /// Channel 2 Shunt Voltage
        CH2SV = 0x03,
        /// Chanel 2 Bus Voltage
        CH2BV = 0x04,
        /// Channel 3 Shunt Voltage
        CH3SV = 0x05,
        /// Chanel 3 Bus Voltage
        CH3BV = 0x06,
        /// Chanel 1 Critical Alert Limit
        CH1CA = 0x07,
        /// Chanel 1 Warning Alert Limit
        CH1WA = 0x08,
        /// Chanel 2 Critical Alert Limit
        CH2CA = 0x09,
        /// Chanel 2 Warning Alert Limit
        CH2WA = 0x0A,
        /// Chanel 3 Critical Alert Limit
        CH3CA = 0x0B,
        /// Chanel 3 Warning Alert Limit
        CH3WA = 0x0C,
        /// Shunt-Voltage Sum
        SHVOL = 0x0D,
        /// Shunt-Voltage Sum Limit
        SHVLL = 0x0E,
        /// Mask-Enable
        MASKE = 0x0F,
        /// Power-Valid Upper Limit
        PWRVU = 0x10,
        /// Power-Valid Lower Limit
        PWRVL = 0x11,
        /// Manufacturer ID
        MFRID = 0xFE,
        /// Die ID
        DIEID = 0xFF,
    };

    /// Alert level
    enum class Alert : uint8_t {
        CRITICAL = 0,
        WARNING,
        POWER_VALID,
        TIMING_CONTROL
    };

    /// Error status
    enum class Error : uint8_t {
        NO_ERRORS = 0,
        I2C_FAILURE,
        INVALID_STATE,
        /** The conversion-ready flag stayed clear for more than twice the cycle time multiplied by the averages */
        CONVERSION_TIMEOUT,
        /** A limit or the shunt resistance in the configuration is out of range */
        CONFIG_OUT_OF_RANGE,
        /** The channel number is above 2 */
        INVALID_CHANNEL,
        /** The device reset during a single-shot measurement. The next measurement runs setup() again. */
        DEVICE_RESET,
    };

    /// The number of voltage samples that are averaged together
    enum class AveragingMode : uint16_t {
        AVG_1 = 0,
        AVG_4 = 1,
        AVG_16 = 2,
        AVG_64 = 3,
        AVG_128 = 4,
        AVG_256 = 5,
        AVG_512 = 6,
        AVG_1024 = 7,
    };

    /// Bus voltage conversion time
    enum class ConversionTime : uint16_t {
        /// 140 us
        V_140_MS = 0,
        /// 204 us
        V_204_MS = 1,
        /// 332 us
        V_332_MS = 2,
        /// 588 us
        V_588_MS = 3,
        /// 1.1 ms
        V_1_1_MS = 4,
        /// 2.116 ms
        V_2_116_MS = 5,
        /// 4.156 ms
        V_4_156_MS = 6,
        /// 8.244 ms
        V_8_244_MS = 7,
    };

    /// Array to accommodate conversion Times in us
    constexpr etl::array<uint32_t, 8> conversionTimeArray{140, 204, 332, 588, 1100, 2116, 4156, 8244};

    /**
     * Number of averaged samples for each AveragingMode value
     */
    constexpr etl::array<uint32_t, 8> averagingArray{1, 4, 16, 64, 128, 256, 512, 1024};

    /**
     * Power-on values of the limit registers in uV (SBOS576C Table 8-1). The alert limits sit at positive full scale.
     * That value keeps the alerts inactive.
     */
    constexpr int32_t AlertLimitReset = 163800;
    constexpr int32_t ShuntVoltageSumLimitReset = 655320;
    constexpr int32_t PowerValidUpperReset = 10000000;
    constexpr int32_t PowerValidLowerReset = 9000000;

    enum class MaskEnableMasks : uint16_t {
        /// conversion ready flag
        CVRF = 0x0001,
        /// timing control alert flag
        TCF = 0x0002,
        /// power-valid alert flag
        PVF = 0x0004,
        /// warning alert flag, channel 1
        WF1 = 0x0020,
        /// warning alert flag, channel 2
        WF2 = 0x0010,
        /// warning alert flag, channel 3
        WF3 = 0x0008,
        /// summation flag
        SF = 0x0040,
        /// critical alert flag, channel 1
        CF1 = 0x0200,
        /// critical alert flag, channel 2
        CF2 = 0x0100,
        /// critical alert flag, channel 3
        CF3 = 0x0080,
    };

    /**
     * Operating mode of INA3221. The main three modes are:
     *  - Power down: Turns off the current drawn to reduce power consumption. Switching from power-down
     *  mode takes approximately 40 us. I2C communication is still enabled while in this mode
     *  - Single shot: Measurements are taken only whenever this register is written and set to single shot mode
     *  (there's no need to switch the value from a previous different state).
     *  - Continuous: Measurements are constantly taken periodically until the mode is switched to either
     *  single-shot or power down
     *
     *  This register also controls whether this is applies only to shunt voltage, bus voltage
     *  or both.
     */
    enum class OperatingMode : uint16_t {
        POWER_DOWN = 0,               /// Power-down
        SHUNT_VOLTAGE_SS = 1,         /// Shunt Voltage, Single-Shot
        BUS_VOLTAGE_SS = 2,           /// Bus Voltage, Single-Shot
        SHUNT_BUS_VOLTAGE_SS = 3,     /// Shunt & Bus Voltage, Single-Shot
        POWER_DOWN_REND = 4,          /// Power-down
        SHUNT_VOLTAGE_CONT = 5,       /// Shunt Voltage, Continuous
        BUS_VOLTAGE_CONT = 6,         /// Bus Voltage, Continuous
        SHUNT_BUS_VOLTAGE_CONT = 7,   /// Shunt & Bus Voltage, Continuous
    };

    /**
     * Config of INA3221. It sets up the necessary values upon powering the device
     */
    struct INA3221Config {

        /// Determines which shunt voltage measurement channels are enabled to fill the Shunt-Voltage Sum register
        etl::array<bool, 3> summationChannelControl{true, true, true};

        /**
         * Latches the Warning alert pin (WEN) until the next read of the Mask/Enable register. getAlertFlags() and
         * single-shot measurements read that register.
         */
        bool enableWarnings = true;

        /**
         * Latches the Critical alert pin (CEN) until the next read of the Mask/Enable register. getAlertFlags() and
         * single-shot measurements read that register.
         */
        bool enableCritical = true;

        /// Determines which of the 3 channels are enabled
        etl::array<bool, 3> enableChannel{true, true, true};

        /// The number of voltage samples that are averaged together
        AveragingMode averagingMode = AveragingMode::AVG_1;

        /**
         * Time of bus voltage measurement conversion.
         * This value should be selected according to the time requirements of the application.
         * Note that it applies to all channels
         */
        ConversionTime busVoltageTime = ConversionTime::V_1_1_MS;

        /**
         * Time of shunt voltage measurement conversion.
         * This value should be selected according to the time requirements of the application.
         * Note that it applies to all channels
         */
        ConversionTime shuntVoltageTime = ConversionTime::V_1_1_MS;

        /**
         * Select mode operation of INA3221. The main three modes are:
         * - Power down: Turns off the current drawn to reduce power consumption. Switching from power-down
         * mode takes approximately 40 us. I2C communication is still enabled while in this mode
         * - Single shot: Measurements are taken only whenever this register is written and set to single shot mode
         * (there's no need to switch the value from a previous different state).
         * - Continuous: Measurements are constantly taken periodically until the mode is switched to either
         * single-shot or power down
         *
         * This register also controls whether this is applies only to shunt voltage, bus voltage
         * or both.
         */
        OperatingMode operatingMode = OperatingMode::SHUNT_BUS_VOLTAGE_CONT;

        /** Shunt voltage threshold for critical and warning alert for channel1 [uV] */
        VoltageThreshold threshold1{AlertLimitReset, AlertLimitReset};

        /** Shunt voltage threshold for critical and warning alert for channel2 [uV] */
        VoltageThreshold threshold2{AlertLimitReset, AlertLimitReset};

        /** Shunt voltage threshold for critical and warning alert for channel3 [uV] */
        VoltageThreshold threshold3{AlertLimitReset, AlertLimitReset};

        /** Shunt voltage sum limit [uV], from 0 to 655320. A negative limit would assert the alert at zero current. */
        int32_t shuntVoltageSumLimit = ShuntVoltageSumLimitReset;

        /** Upper limit of power-valid [uV], from 0 to 32760000. The register sign bit is read-only. */
        int32_t powerValidUpper = PowerValidUpperReset;

        /** Lower limit of power-valid [uV], from 0 to 32760000. The register sign bit is read-only. */
        int32_t powerValidLower = PowerValidLowerReset;

        /** Address of the device, set by the A0 pin connection */
        I2CAddress address = I2CAddress::ADDRESS1;

        /**
         * Shunt resistance in uOhm, the same for all channels. setup() rejects values below 77 uOhm, because the
         * full-scale current in uA would overflow int32_t.
         */
        uint32_t shuntResistance = 10000;
    };

    /**
     * Driver of one INA3221. Keep one object per device and call it through a reference. A copy loses the alert flags
     * and the setup state.
     */
    class INA3221 {
    public:
        /**
         * Writes the configuration register, the limit registers and the Mask/Enable register from the config
         *
         * @note A configuration write right after power-up or a reset disables the timing-control alert
         *       (SBOS576C 7.3.2.4). The driver does not use that alert.
         *
         * @return CONFIG_OUT_OF_RANGE before any write if a limit does not fit its register, the sum or a power-valid
         *         limit is negative or the shunt resistance is too small, or the I2C error
         */
        etl::expected<void, Error> setup();

        /**
         * Resets the chip and writes the config again
         */
        etl::expected<void, Error> chipReset();

        /**
         * Writes the configuration register from the config with the given operating mode and stores the mode in the
         * config.
         *
         * If the mode is set to continuous, values will be updated periodically depending on the samples and conversion
         * time set. For single-shot mode, a measurement will be taken only once and the register will need to be
         * re-written in order to get new measurements
         */
        etl::expected<void, Error> changeOperatingMode(OperatingMode operatingMode);

        /**
         * @return true if the current operating mode has bus measurements enabled, false otherwise
         */
        bool busEnabled() const;

        /**
         * @return true if the current operating mode has shunt measurements enabled, false otherwise
         */
        bool shuntEnabled() const;

        /**
         * @return true if the current operating mode is a single shot mode, false otherwise
         */
        bool singleShot() const;

        /**
         * @return true if the current operating mode is a power-down mode, false otherwise
         */
        bool powerDown() const;

        /**
         * Get Bus and Shunt voltage measurement in uV, Current measurement in uA, and Power in mW of all channels
         *
         * @note Each call compares the configuration and limit registers with the config. A difference shows a device
         *       reset or a changed register. The call then runs setup() again. A read of the Mask/Enable register
         *       releases latched alert pins. getAlertFlags() and single-shot measurements read it anyway. Those reads
         *       also compare its settings with the config.
         * @note In a single-shot mode, this triggers a conversion and waits for the conversion-ready flag. In a
         *       continuous mode, the first call after a configuration write waits for AVG full cycles.
         * @note Section 7.4.1 of SBOS576C describes averaging as a running filter. Each conversion moves the averaged
         *       value by 1/AVG of the change, so the values need about AVG conversions to settle. Table 8-4 describes
         *       AVG as a sample count. Both waits allow for both readings. Use AVG_1 for measurements that must
         *       follow the input at once.
         *
         * @return Shunt voltages, bus voltages, currents and powers of the enabled channels, in this order. Current
         *         needs shunt measurements. Power needs shunt and bus measurements. In a power-down mode, the result is
         *         INVALID_STATE. If setup() has not completed, this calls it first and returns its error. A reset
         *         that the single-shot wait finds returns DEVICE_RESET.
         */
        etl::expected<ChannelMeasurement, Error> getMeasurement();

        /**
         * Get channel shunt voltage
         *
         * @param channel channel identification number, from 0 to 2 corresponding to channels 1 to 3 respectively
         * @return the shunt voltage of the channel in uV, or INVALID_CHANNEL for a channel above 2
         */
        etl::expected<int32_t, Error> getShuntVoltage(uint8_t channel);

        /**
         * Get channel bus voltage
         *
         * @param channel channel identification number, from 0 to 2 corresponding to channels 1 to 3 respectively
         * @return the bus voltage of the channel in uV, or INVALID_CHANNEL for a channel above 2
         */
        etl::expected<int32_t, Error> getBusVoltage(uint8_t channel);

        /**
         * Return the value of Die ID register. Testing only.
         */
        etl::expected<uint16_t, Error> getDieID();

        /**
         * Return the value of Man ID register. Testing only.
         */
        etl::expected<uint16_t, Error> getManID();

        /**
         * Return the value of the Config Register.
         */
        etl::expected<uint16_t, Error> getConfigRegister();

        /**
         * Returns the alert flags and clears them
         *
         * @note Every read of the Mask/Enable register clears the CF1-3, SF and WF1-3 flags (SBOS576C Table 8-34). The
         *       driver keeps the flags that its own reads see until this call.
         *
         * @return The flags set since the last call, as MaskEnableMasks bits, or the I2C error
         */
        etl::expected<uint16_t, Error> getAlertFlags();

        INA3221(I2C_HandleTypeDef &hi2c, INA3221Config config, Error &error) :
                hi2c(&hi2c), config(std::move(config)) {
            auto temporary = setup();
            if (not temporary.has_value()) {
                error = temporary.error();
            }
        };

    private:

        /**
         * HAL I2C handle of the bus. The caller owns the handle.
         */
        I2C_HandleTypeDef* hi2c;

        /**
         * Shunt Voltage registers base unit in uV
         */
        static constexpr uint16_t ShuntVoltBase = 40;

        /**
         * Bus Voltage registers base unit in uV
         */
        static constexpr uint16_t BusVoltBase = 8000;

        /**
         * Maximum delay until timeout in I2C read/write operation
         */
        static constexpr uint16_t MaxTimeoutDelay = 100;

        /**
         * Smallest shunt resistance in uOhm that keeps the full-scale current in uA within int32_t
         */
        static constexpr uint32_t MinShuntResistance = 77;

        static constexpr int64_t MicroOhmPerOhm = 1000000;

        /**
         * Maximum conversion time as a percentage of the typical one (SBOS576C 6.5, tCONVERT)
         */
        static constexpr uint32_t MaxConversionTimePercent = 110;

        /**
         * Mask/Enable bits that a read clears: CF1-3, SF and WF1-3
         */
        static constexpr uint16_t AlertFlagsMask = 0x03F8;

        /**
         * Configuration register bits that setup() writes, without RST
         */
        static constexpr uint16_t ConfigurationSettingsMask = 0x7FFF;

        /**
         * Configuration register bits without RST and MODE. In a single-shot mode, every measurement writes MODE again.
         */
        static constexpr uint16_t SingleShotSettingsMask = 0x7FF8;

        /**
         * Mask/Enable bits that setup() writes: SCC1-3, WEN and CEN
         */
        static constexpr uint16_t MaskEnableSettingsMask = 0x7C00;

        /**
         * Writes two bytes in the given register via I2C
         *
         * @param address       Register address
         * @param value         16-bit value to write to
         * @return              Error status
         */
        etl::expected<void, Error> i2cWrite(Register address, uint16_t value);

        /**
         * Reads a given 16-bit register via I2C
         *
         * @param address       Register address
         * @return              read value and error status
         */
        etl::expected<uint16_t, Error> i2cRead(Register address);

        /**
         * Reads the Mask/Enable register. The read clears the alert flags in the device. This function keeps them for
         * getAlertFlags(). A difference between the settings bits and the config clears the configured flag.
         *
         * @return The register value, or the I2C error
         */
        etl::expected<uint16_t, Error> readMaskEnable();

        /**
         * Builds the configuration register value from the config
         *
         * @param operatingMode Value for the MODE field
         * @return              Configuration register value
         */
        uint16_t configurationWord(OperatingMode operatingMode) const;

        /**
         * @return The Mask/Enable register value from the config
         */
        uint16_t maskEnableWord() const;

        /**
         * @return The alert, summation and power-valid limit registers with their values from the config, or the range
         *         error of each value
         */
        etl::array<etl::pair<Register, etl::expected<uint16_t, Error>>, 9> limitRegisters() const;

        /**
         * Compares the configuration and limit registers with the config. In a single-shot mode, the comparison leaves
         * out MODE. A difference clears the configured flag.
         *
         * @return The I2C error
         */
        etl::expected<void, Error> checkForReset();

        /**
         * @return Duration in us of one single-shot conversion of the enabled channels and signals
         */
        uint32_t conversionTimeUs() const;

        /**
         * Waits for one conversion cycle, then polls the conversion-ready flag once per cycle. It gives up when more than
         * twice the cycle time multiplied by the averages has passed since the call.
         *
         * @return CONVERSION_TIMEOUT if the flag stays clear, or the I2C error
         */
        etl::expected<void, Error> waitForConversion();

        INA3221Config config;

        /**
         * true once setup() has written the whole config to the device
         */
        bool configured = false;

        /**
         * true from a configuration write until getMeasurement() has waited for a conversion
         */
        bool awaitingConversion = false;

        /**
         * Alert flags that reads of the Mask/Enable register have seen since the last getAlertFlags() call
         */
        uint16_t latchedAlertFlags = 0;
    };
}
