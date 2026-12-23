#include "ac7z020.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "etl/algorithm.h"
#include "etl/limits.h"
#include "semphr.h"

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
        destination[0] = static_cast<uint8_t>(value);
        destination[1] = static_cast<uint8_t>(value >> 8);
        destination[2] = static_cast<uint8_t>(value >> 16);
        destination[3] = static_cast<uint8_t>(value >> 24);
    }

    uint32_t readU32(etl::span<const uint8_t> source) {
        return static_cast<uint32_t>(source[0]) |
               (static_cast<uint32_t>(source[1]) << 8) |
               (static_cast<uint32_t>(source[2]) << 16) |
               (static_cast<uint32_t>(source[3]) << 24);
    }

    bool allBytesEqual(etl::span<const uint8_t> bytes, uint8_t value) {
        return etl::all_of(bytes.begin(), bytes.end(), [value](uint8_t b) { return b == value; });
    }
}

namespace AC7Z020 {

void ac7z020::configureBootPins(BootOption bootOption) {

    GPIO_PinState boot0 = GPIO_PIN_RESET;
    GPIO_PinState boot1 = GPIO_PIN_RESET;

    switch (bootOption) {
        case AC7Z020::BootOption::JTAG:
            boot1 = GPIO_PIN_RESET;
            boot0 = GPIO_PIN_RESET;
            break;
        case AC7Z020::BootOption::NAND:
            boot1 = GPIO_PIN_RESET;
            boot0 = GPIO_PIN_SET;
            break;
        case AC7Z020::BootOption::QSPI:
            boot1 = GPIO_PIN_SET;
            boot0 = GPIO_PIN_RESET;
            break;
        case AC7Z020::BootOption::EMMC:
            boot1 = GPIO_PIN_SET;
            boot0 = GPIO_PIN_SET;
            break;
    }
    HAL_GPIO_WritePin(FPGA_BOOT_0_GPIO_Port, FPGA_BOOT_0_Pin, boot0);
    HAL_GPIO_WritePin(FPGA_BOOT_1_GPIO_Port, FPGA_BOOT_1_Pin, boot1);
}


etl::expected<void, Error> ac7z020::Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler, AC7Z020::BootOption bootOption, etl::span<uint8_t> tx, etl::span<uint8_t> rx) {

    if (spiHandle == nullptr || !crcFunction.is_valid() || !handler.is_valid()) {
        return etl::unexpected{Error::INVALID_ARGUMENT};
    }

    if (tx.size() < HeaderPhaseLength || rx.size() < HeaderPhaseLength) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }

    if (dmaSemaphore == nullptr) {
        dmaSemaphore = xSemaphoreCreateBinaryStatic(&dmaSemaphoreBuffer);
    }

    hspi = spiHandle;
    crc = crcFunction;
    interruptStatusHandler = handler;

    HAL_GPIO_WritePin(FPGA_NSS_GPIO_Port, FPGA_NSS_Pin, GPIO_PIN_SET); // deselected

    txBuffer = tx;
    rxBuffer = rx;

    configureBootPins(bootOption);
    vTaskDelay(pdMS_TO_TICKS(BootDelayMs));

#ifdef P5V_FPGA_EN_Pin
    HAL_GPIO_WritePin(P5V_FPGA_EN_GPIO_Port, P5V_FPGA_EN_Pin, GPIO_PIN_SET);
#endif

    vTaskDelay(pdMS_TO_TICKS(PowerDelayMs));
    return {};
}


etl::expected<uint16_t, Error> ac7z020::buildRequest(RequestCode request, uint16_t payloadLength) {

    const size_t coveredLength = RequestCodeLength + payloadLength;
    const size_t requestLength = coveredLength + CrcLength;

    if (requestLength > txBuffer.size() ||
        requestLength > etl::numeric_limits<uint16_t>::max()) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }

    txBuffer[0] = static_cast<uint8_t>(request);

    const auto requestCrc = this->crc(txBuffer.first(coveredLength));

    if (!requestCrc.has_value()) {
        return etl::unexpected(Error::CRC_CALCULATION_FAILED);
    }

    writeU32(requestCrc.value(), txBuffer.subspan(coveredLength, CrcLength));

    return static_cast<uint16_t>(requestLength);
}

etl::expected<void, Error> ac7z020::validateResponse(etl::span<const uint8_t> response) const {

    if (response.size() < ErrorCodeLength + CrcLength) {
        return etl::unexpected(Error::INVALID_RESPONSE_SIZE);
    }

    if (allBytesEqual(response, static_cast<uint8_t>(ResponseCodes::INVALID_CRC_MARKER))) {
        return etl::unexpected(Error::FPGA_INVALID_CRC);
    }
    if (allBytesEqual(response, static_cast<uint8_t>(ResponseCodes::INVALID_REQUEST_MARKER))) {
        return etl::unexpected(Error::FPGA_INVALID_REQUEST);
    }

    const auto crcInput = response.first(response.size() - CrcLength);
    const auto receivedCrc = readU32(response.last(CrcLength));

    const auto expectedCrc = this->crc(crcInput);
    if (!expectedCrc.has_value()) {
        return etl::unexpected(Error::CRC_CALCULATION_FAILED);
    }
    if (expectedCrc.value() != receivedCrc) {
        return etl::unexpected(Error::RESPONSE_CRC_MISMATCH);
    }

    switch (static_cast<ResponseCodes>(response[0])) {
        case ResponseCodes::OK:
            return {};
        case ResponseCodes::NOT_IN_VALID_MODE:
            return etl::unexpected(Error::FPGA_NOT_IN_VALID_MODE);
        case ResponseCodes::OPERATIONAL_MODE_TRANSITION_FAILED:
            return etl::unexpected(Error::FPGA_OPERATIONAL_MODE_TRANSITION_FAILED);
        default:
            return etl::unexpected(Error::FPGA_WRONG_ERRORCODE);
    }
}

etl::expected<void, Error> ac7z020::transferPolling(etl::span<const uint8_t> tx, etl::span<uint8_t> rx) {
    if (tx.size() != rx.size()) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }
    if (HAL_SPI_TransmitReceive(hspi, tx.data(), rx.data(), static_cast<uint16_t>(tx.size()), PollingTimeoutMs) != HAL_OK) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_POLLING);
    }
    return {};
}

etl::expected<void, Error> ac7z020::transferDMA(etl::span<const uint8_t> tx, etl::span<uint8_t> rx) {
    if (tx.size() != rx.size()) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }
    if (dmaSemaphore == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED_DMASEMAPHORE);
    }

    xSemaphoreTake(dmaSemaphore, 0);

    if (HAL_SPI_TransmitReceive_DMA(hspi, tx.data(), rx.data(), static_cast<uint16_t>(tx.size())) != HAL_OK) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }
    if (xSemaphoreTake(dmaSemaphore, pdMS_TO_TICKS(DmaTimeoutMs)) != pdTRUE) {
        HAL_SPI_Abort(hspi);
        return etl::unexpected(Error::SPI_DMA_TIMEOUT);
    }

    if (HAL_SPI_GetError(hspi) != HAL_SPI_ERROR_NONE) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }

    return {};
}

etl::expected<void, Error> ac7z020::spiTransactionCompleteIrqHandler() {
    if (dmaSemaphore == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED_DMASEMAPHORE);
    }

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(dmaSemaphore, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
    return {};
}

etl::expected<void, Error> ac7z020::transferRemainingBytes(uint16_t total, etl::span<const uint8_t> tx, etl::span<uint8_t> rx) {
    if (total < HeaderPhaseLength || total > tx.size() || total > rx.size()) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }

    const uint16_t remainingBytes = static_cast<uint16_t>(total - HeaderPhaseLength);
    const auto txRemaining = tx.subspan(HeaderPhaseLength, remainingBytes);
    const auto rxRemaining = rx.subspan(HeaderPhaseLength, remainingBytes);

    if (remainingBytes < DmaThresholdBytes) {
        return transferPolling(txRemaining, rxRemaining);
    }
    return transferDMA(txRemaining, rxRemaining);
}

etl::expected<uint16_t, Error> ac7z020::resolveResponseLength(const RequestInfo& info) const {

    uint16_t responseLength = info.responsePayloadLength;
    if (info.isFrameRead) {
        const uint16_t frameLength = static_cast<uint16_t>((rxBuffer[3] << 8) | rxBuffer[2]);
        if (frameLength == 0 || frameLength > MaxRxFrameLength) {
            return etl::unexpected(Error::INVALID_FRAME_LENGTH);
        }
        responseLength = frameLength;
    }

    return responseLength;
}

etl::expected<etl::span<const uint8_t>, Error> ac7z020::transaction(RequestCode request) {

    const auto info = findRequestInfo(request);
    if (!info.isValid) {
        return etl::unexpected(Error::INVALID_REQUEST);
    }

    auto requestLength = buildRequest(request, info.requestPayloadLength);
    if (!requestLength.has_value()) {
        return etl::unexpected(requestLength.error());
    }

    const auto txHeader = etl::span<const uint8_t>(txBuffer).first(HeaderPhaseLength);
    const auto rxHeader = etl::span<uint8_t>(rxBuffer).first(HeaderPhaseLength);

    ChipSelectGuard chipSelect{};

    if (auto status = transferPolling(txHeader, rxHeader); !status) {
        return etl::unexpected(status.error());
    }

    const uint16_t interruptStatus = static_cast<uint16_t>(rxBuffer[1] << 8 | rxBuffer[0]);
    if (auto interruptCode = decodeInterruptStatus(interruptStatus); interruptCode.has_value()) {
        if (interruptStatusHandler.is_valid()) {
            interruptStatusHandler(interruptCode.value());
        }
    }

    const auto resolvedLength = resolveResponseLength(info);
    if (!resolvedLength.has_value()) {
        return etl::unexpected(resolvedLength.error());
    }

    const uint16_t responseLength = *resolvedLength;
    const auto total = totalLength(*requestLength, responseLength);

    if (!total.has_value() || *total > MaxTransactionLength) {
        return etl::unexpected(Error::INVALID_REQUEST_OR_RESPONSE);
    }

    if (*total > txBuffer.size()) {
        return etl::unexpected(Error::OVERFLOW_TX_BUFFER);
    }
    if (*total > rxBuffer.size()) {
        return etl::unexpected(Error::OVERFLOW_RX_BUFFER);
    }

    etl::fill(txBuffer.begin() + *requestLength, txBuffer.begin() + *total, DummyBytes);

    const auto status = transferRemainingBytes(*total, txBuffer, rxBuffer);

    chipSelect.release();

    if (!status) {
        return etl::unexpected(status.error());
    }

    const auto offset = responseOffset(*requestLength);
    if (!offset.has_value()) {
        return etl::unexpected(Error::INVALID_REQUEST_OR_RESPONSE);
    }

    const auto response = etl::span<const uint8_t>(rxBuffer).subspan(*offset, ErrorCodeLength + responseLength + CrcLength);

    if (auto valid = validateResponse(response); !valid) {
        return etl::unexpected(valid.error());
    }

    return response.subspan(ErrorCodeLength, responseLength);
}

etl::expected<void, Error> ac7z020::sendCommand(RequestCode request) {

    auto result = transaction(request);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return {};
}

etl::expected<uint32_t, Error> ac7z020::readU32Transaction(RequestCode request) {
    auto result = transaction(request);
    if (!result) {
        return etl::unexpected(result.error());
    }
    if (result->size() == sizeof(uint16_t)) {
        return static_cast<uint32_t>((*result)[0]) | (static_cast<uint32_t>((*result)[1]) << 8);
    }
    if (result->size() != sizeof(uint32_t)) {
        return etl::unexpected(Error::INVALID_RESPONSE_SIZE);
    }
    return readU32(*result);
}
/* ------------------------------------------------------------------
 * Public API: one function per RequestCode
 *   ------------------------------------------------------------------
 */

etl::expected<void, Error> ac7z020::nop() {
    return sendCommand(RequestCode::NOP);
}

etl::expected<etl::span<const uint8_t>, Error> ac7z020::runStringLoopback() {
    return transaction(RequestCode::STRING_LOOPBACK);
}

etl::expected<void, Error> ac7z020::sendUhfTxFrame() {
    return sendCommand(RequestCode::SEND_UHF_TX_FRAME);
}

etl::expected<void, Error> ac7z020::sendSbandTxFrame() {
    return sendCommand(RequestCode::SEND_SBAND_TX_FRAME);
}

etl::expected<etl::span<const uint8_t>, Error> ac7z020::getUhfRxFrame() {
    return transaction(RequestCode::GET_UHF_RX_FRAME);
}

etl::expected<uint32_t, Error> ac7z020::getTotalUhfTxCodewordsTransmitted() {
    return readU32Transaction(RequestCode::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED);
}

etl::expected<uint32_t, Error> ac7z020::getTotalSbandTxCodewordsTransmitted() {
    return readU32Transaction(RequestCode::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED);
}

etl::expected<uint32_t, Error> ac7z020::getTotalUhfRxPreamblesDetected() {
    return readU32Transaction(RequestCode::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED);
}

etl::expected<uint32_t, Error> ac7z020::getTotalUhfRxCodewordsDetected() {
    return readU32Transaction(RequestCode::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED);
}

etl::expected<uint32_t, Error> ac7z020::getTotalValidUhfRxCodewords() {
    return readU32Transaction(RequestCode::GET_TOTAL_VALID_UHF_RX_CODEWORDS);
}

etl::expected<uint32_t, Error> ac7z020::getPlTemperature() {
    return readU32Transaction(RequestCode::GET_PL_TEMPERATURE);
}

etl::expected<uint8_t, Error> ac7z020::getOperatingMode() {
    auto result = transaction(RequestCode::GET_OPERATING_MODE);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return (*result)[0];
}

etl::expected<HousekeepingParameters, Error> ac7z020::getHousekeepingParameters() {
    auto result = transaction(RequestCode::GET_HOUSEKEEPING_PARAMETERS);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return HousekeepingParameters{*result};
}

etl::expected<AllParameters, Error> ac7z020::getAllParameters() {
    auto result = transaction(RequestCode::GET_ALL_PARAMETERS);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return AllParameters{*result};
}

etl::expected<void, Error> ac7z020::resetUhfTxChain() {
    return sendCommand(RequestCode::RESET_UHF_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetSbandTxChain() {
    return sendCommand(RequestCode::RESET_SBAND_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetUhfRxChain() {
    return sendCommand(RequestCode::RESET_UHF_RX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetPl() {
    return sendCommand(RequestCode::RESET_PL);
}

etl::expected<void, Error> ac7z020::switchOperatingMode(uint8_t mode) {
    if (hspi == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED);
    }
    txBuffer[RequestCodeLength] = mode;
    return sendCommand(RequestCode::SWITCH_OPERATING_MODE);
}

} // namespace AC7Z020
