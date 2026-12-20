#pragma once

#include <cstdint>
#include "stm32h7xx_hal.h"
#include "etl/expected.h"

namespace I2CRegister {
    /**
     * Reads a 16-bit register that the device sends MSB first. The function writes the register pointer, then reads
     * two bytes.
     *
     * @param hi2c          I2C handle
     * @param address       Device address shifted left by one bit, as HAL_I2C_Master_Transmit() expects
     * @param reg           Register pointer
     * @param timeoutMs     HAL timeout of each transfer
     * @return              The register value, or the HAL status of the failed transfer
     */
    inline etl::expected<uint16_t, HAL_StatusTypeDef> read(I2C_HandleTypeDef* hi2c, uint16_t address, uint8_t reg,
                                                           uint32_t timeoutMs) {
        if (const HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, address, &reg, 1, timeoutMs);
            status != HAL_OK) {
            return etl::unexpected(status);
        }

        uint8_t data[2];
        if (const HAL_StatusTypeDef status = HAL_I2C_Master_Receive(hi2c, address, data, 2, timeoutMs);
            status != HAL_OK) {
            return etl::unexpected(status);
        }
        return static_cast<uint16_t>((data[0] << 8) | data[1]);
    }

    /**
     * Writes a 16-bit register MSB first, after the register pointer, in one transfer
     *
     * @param hi2c          I2C handle
     * @param address       Device address shifted left by one bit, as HAL_I2C_Master_Transmit() expects
     * @param reg           Register pointer
     * @param value         Value to write
     * @param timeoutMs     HAL timeout of the transfer
     * @return              The HAL status of the failed transfer
     */
    inline etl::expected<void, HAL_StatusTypeDef> write(I2C_HandleTypeDef* hi2c, uint16_t address, uint8_t reg,
                                                        uint16_t value, uint32_t timeoutMs) {
        uint8_t data[] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)};
        if (const HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, address, data, 3, timeoutMs);
            status != HAL_OK) {
            return etl::unexpected(status);
        }
        return {};
    }
}
