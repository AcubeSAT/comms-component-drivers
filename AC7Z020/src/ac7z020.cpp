#include "ac7z020.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "etl/algorithm.h"

namespace {
    /*
     * Pulls FPGA_NSS low on construction and high on destruction,
     * so that no `return` path can leave the chip selected.
     */
    class ChipSelectGuard {
    public:
        ChipSelectGuard()  { HAL_GPIO_WritePin(FPGA_NSS_GPIO_Port, FPGA_NSS_Pin, GPIO_PIN_RESET); }
        ~ChipSelectGuard() { release(); }
        void release()     { HAL_GPIO_WritePin(FPGA_NSS_GPIO_Port, FPGA_NSS_Pin, GPIO_PIN_SET); }

        ChipSelectGuard(const ChipSelectGuard&) = delete;
        ChipSelectGuard& operator=(const ChipSelectGuard&) = delete;
    };

    void writeU32(uint32_t value, etl::span<uint8_t> destination) {
        destination[0] = static_cast<uint8_t>(value >> 24);
        destination[1] = static_cast<uint8_t>(value >> 16);
        destination[2] = static_cast<uint8_t>(value >> 8);
        destination[3] = static_cast<uint8_t>(value);
    }

    uint32_t readU32(etl::span<const uint8_t> source) {
        return (static_cast<uint32_t>(source[0]) << 24) |
               (static_cast<uint32_t>(source[1]) << 16) |
               (static_cast<uint32_t>(source[2]) << 8)  |
                static_cast<uint32_t>(source[3]);
    }

    bool allBytesEqual(etl::span<const uint8_t> bytes, uint8_t value) {
        return etl::all_of(bytes.begin(), bytes.end(), [value](uint8_t b) { return b == value; });
        memcmp();
    }
}

namespace AC7Z020 {

etl::expected<void, Error> ac7z020::Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler) {
    if (spiHandle == nullptr || !crcFunction.is_valid()) {
        return etl::unexpected(Error::INVALID_ARGUMENT);
    }

    hspi = spiHandle;
    crc = crcFunction;
    interruptStatusHandler = handler;

    HAL_GPIO_WritePin(FPGA_NSS_GPIO_Port, FPGA_NSS_Pin, GPIO_PIN_SET); // deselected

    /* fpga power supply and boot
     * Boot options: 00->JTAG, 01->NAND, 10->QSPI, 11->EMMC
     */
    HAL_GPIO_WritePin(FPGA_BOOT_0_GPIO_Port, FPGA_BOOT_0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FPGA_BOOT_1_GPIO_Port, FPGA_BOOT_1_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(1000));

    HAL_GPIO_WritePin(P5V_FPGA_EN_GPIO_Port, P5V_FPGA_EN_Pin, GPIO_PIN_SET);

    vTaskDelay(pdMS_TO_TICKS(PowerDelayMs));
    return {};
}

constexpr RequestInfo* ac7z020::findRequestInfo(RequestCode request) {
    for (const auto& info : RequestTable) {
        if (info.code == request) {
            return &info;
        }
    }
    return nullptr;
}

etl::expected<uint16_t, Error> ac7z020::buildRequest(RequestCode request, etl::span<const uint8_t> txPayload, etl::span<uint8_t> tx, const CrcFunction& crcFn) {

    const size_t coveredLength = static_cast<size_t>(RequestCodeLength) + txPayload.size();

    if (!crcFn.is_valid() || tx.size() < coveredLength + CrcLength) {
        return etl::unexpected(Error::INVALID_ARGUMENT);
    }

    etl::fill(tx.begin(), tx.end(), ErrorCodeOk);
    tx[0] = static_cast<uint8_t>(request);
    etl::copy_n(txPayload.begin(), txPayload.end(), tx.begin() + RequestCodeLength);

    const uint32_t requestCrc = crcFn(tx.first(coveredLength));
    writeU32(requestCrc, tx.subspan(coveredLength, CrcLength));

    if () {

    }

    return static_cast<uint16_t>(coveredLength + CrcLength);
}

etl::optional<InterruptStatus> ac7z020::decodeInterruptStatus(uint8_t code, uint8_t magic) const {

    for (const auto& entry : InterruptStatusTable) {
        if (static_cast<uint8_t>(entry.status) == code && entry.magic == magic) {
            return entry.status;
        }
    }
    return etl::nullopt;
}

etl::expected<void, Error> ac7z020::validateResponse(etl::span<const uint8_t> response, const CrcFunction& crcFn) const {

    if (!crcFn.is_valid()) {
        return etl::unexpected(Error::INVALID_ARGUMENT);
    }

    if (response.size() < ErrorCodeLength + CrcLength) {
        return etl::unexpected(Error::INVALID_RESPONSE_SIZE);
    }

    if (allBytesEqual(response, InvalidCrcMarker)) {
        return etl::unexpected(Error::FPGA_INVALID_CRC);
    }
    if (allBytesEqual(response, InvalidRequestMarker)) {
        return etl::unexpected(Error::FPGA_INVALID_REQUEST);
    }

    const auto coveredCRC = response.first(response.size() - CrcLength);
    const auto receivedCRC = readU32(response.last(CrcLength));

    if (crcFn(covered) != receivedCRC) {
        return etl::unexpected(Error::RESPONSE_CRC_MISMATCH);
    }

    if (response[0] != ErrorCodeOk) {
        return etl::unexpected(Error::FPGA_WRONG_ERRORCODE);
    }

    return {};
}

etl::expected<void, Error> ac7z020::transferPolling(const uint8_t* tx, uint8_t* rx, uint16_t numBytes) {

    if (HAL_SPI_TransmitReceive(hspi, tx, rx, numBytes, PollingTimeoutMs) != HAL_OK) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_POLLING);
    }
    return {};
}

etl::expected<void, Error> ac7z020::transferDMA(const uint8_t* tx, uint8_t* rx, uint16_t numBytes) {

    if (HAL_SPI_TransmitReceive_DMA(hspi, tx, rx, numBytes) != HAL_OK) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }

    // TODO: It will be replaced once concurrency is added
    const uint32_t startTick = HAL_GetTick();
    while (HAL_SPI_GetState(hspi) != HAL_SPI_STATE_READY) {
        if ((HAL_GetTick() - startTick) >= DmaTimeoutMs) {
            HAL_SPI_Abort(hspi);
            return etl::unexpected(Error::SPI_DMA_TIMEOUT);
        }
    }

    if (HAL_SPI_GetError(hspi) != HAL_SPI_ERROR_NONE) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }

    return {};
}

etl::expected<uint16_t, Error> ac7z020::Transaction(RequestCode request, etl::span<const uint8_t> requestPayload, etl::span<uint8_t> responsePayload) {

    if (hspi == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED);
    }

    const RequestInfo* info = findRequestInfo(request);
    if (info == nullptr || requestPayload.size() != info->requestPayloadLength) {
        return etl::unexpected(Error::INVALID_REQUEST);
    }

    auto requestLength = buildRequest(request, requestPayload, txBuffer, crc);
    if (requestLength == 0) {
        return etl::unexpected(requestLength.error());
    }

    ChipSelectGuard chipSelect;

    if (auto status = transferPolling(txBuffer.data(), rxBuffer.data(), HeaderPhaseLength); !status) {
        return etl::unexpected(status.error());
    }

    if (auto event = decodeInterruptStatus(rxBuffer[0], rxBuffer[1]); event.has_value()) {
        if (interruptStatusHandler.is_valid()) {
            interruptStatusHandler(event.value());
        }
    }

    uint16_t responseLength = info->responsePayloadLength;
    if (info->isFrameRead) {
        const uint16_t frameLength = static_cast<uint16_t>((rxBuffer[2] << 8) | rxBuffer[3]);
        if (frameLength == 0 || frameLength > MaxUhfRxFrameLength || frameLength > responsePayload.size()) {
            return etl::unexpected(Error::INVALID_FRAME_LENGTH);
        }
        responseLength = frameLength;
    }
    if (responsePayload.size() < responseLength) {
        return etl::unexpected(Error::INVALID_RESPONSE);
    }

    const uint16_t total = totalLength(*requestLength, responseLength);
    if (total > MaxTransactionLength) {
        return etl::unexpected(Error::INVALID_REQUEST_OR_RESPONSE);
    }

    const uint16_t remainingBytes = static_cast<uint16_t>(total - HeaderPhaseLength);

    if (remainingBytes < DmaThresholdBytes) {
        transferPolling(&txBuffer[HeaderPhaseLength], &rxBuffer[HeaderPhaseLength], remainingBytes);
    }
    else {
        transferDMA(&txBuffer[HeaderPhaseLength], &rxBuffer[HeaderPhaseLength], remainingBytes);
    }

    chipSelect.release();

    const auto response = etl::span<const uint8_t>(rxBuffer).subspan(responseOffset(*requestLength), ErrorCodeLength + responseLength + CrcLength);

    if (auto valid = validateResponse(response, crc); !valid) {
        return etl::unexpected(valid.error());
    }

    if (responseLength > 0) {
        etl::copy_n(response.begin() + ErrorCodeLength, responseLength, responsePayload.begin());
    }
    return responseLength;
}

etl::expected<void, Error> ac7z020::voidTransaction(RequestCode request, etl::span<const uint8_t> requestPayload) {

    auto result = Transaction(request, requestPayload, {});
    if (!result) {
        return etl::unexpected(result.error());
    }
    return {};
}

/* ------------------------------------------------------------------
 * Public API: one function per RequestCode
 *   ------------------------------------------------------------------
 */

etl::expected<void, Error> ac7z020::nop() {
    return voidTransaction(RequestCode::NOP);
}

etl::expected<uint16_t, Error> ac7z020::stringLoopback(etl::span<const uint8_t> txData, etl::span<uint8_t> rxData) {
    return Transaction(RequestCode::STRING_LOOPBACK, txData, rxData);
}

etl::expected<void, Error> ac7z020::sendUhfTxFrame(etl::span<const uint8_t> frame) {
    return voidTransaction(RequestCode::SEND_UHF_TX_FRAME, frame);
}

etl::expected<void, Error> ac7z020::sendSbandTxFrame(etl::span<const uint8_t> frame) {
    return voidTransaction(RequestCode::SEND_SBAND_TX_FRAME, frame);
}

etl::expected<uint16_t, Error> ac7z020::getUhfRxFrame(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_UHF_RX_FRAME, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getTotalUhfTxCodewordsTransmitted(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getTotalSbandTxCodewordsTransmitted(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getTotalUhfRxPreamblesDetected(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getTotalUhfRxCodewordsDetected(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getTotalValidUhfRxCodewords(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_TOTAL_VALID_UHF_RX_CODEWORDS, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getPlTemperature(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_PL_TEMPERATURE, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getOperatingMode(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_OPERATING_MODE, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getHousekeepingParameters(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_HOUSEKEEPING_PARAMETERS, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getAllParameters(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_ALL_PARAMETERS, {}, destination);
}

etl::expected<void, Error> ac7z020::resetUhfTxChain() {
    return voidTransaction(RequestCode::RESET_UHF_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetSbandTxChain() {
    return voidTransaction(RequestCode::RESET_SBAND_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetUhfRxChain() {
    return voidTransaction(RequestCode::RESET_UHF_RX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetPl() {
    return voidTransaction(RequestCode::RESET_PL);
}

etl::expected<void, Error> ac7z020::switchOperatingMode(etl::span<const uint8_t> modeData) {
    return voidTransaction(RequestCode::SWITCH_OPERATING_MODE, modeData);
}

} // namespace AC7Z020
