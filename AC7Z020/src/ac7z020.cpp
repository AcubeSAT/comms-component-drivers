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


etl::expected<void, Error> ac7z020::Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler, AC7Z020::BootOption bootOption) {

    if (spiHandle == nullptr || !crcFunction.is_valid() || !handler.is_valid()) {
        return etl::unexpected(Error::INVALID_ARGUMENT);
    }

    if (dmaSemaphore == nullptr) {
        dmaSemaphore = xSemaphoreCreateBinaryStatic(&dmaSemaphorebuffer);
    }

    hspi = spiHandle;
    crc = crcFunction;
    interruptStatusHandler = handler;

    HAL_GPIO_WritePin(FPGA_NSS_GPIO_Port, FPGA_NSS_Pin, GPIO_PIN_SET); // deselected

	configureBootPins(bootOption);
	vTaskDelay(pdMS_TO_TICKS(BootDelayMS));

#ifdef P5V_FPGA_EN_Pin
    HAL_GPIO_WritePin(P5V_FPGA_EN_GPIO_Port, P5V_FPGA_EN_Pin, GPIO_PIN_SET);
#endif

    vTaskDelay(pdMS_TO_TICKS(PowerDelayMs));
    return {};
}


etl::expected<uint16_t, Error> ac7z020::buildRequest(RequestCode request, etl::span<const uint8_t> txPayload, etl::span<uint8_t> tx) {

    const size_t coveredLength = static_cast<size_t>(RequestCodeLength) + txPayload.size();

    if (tx.size() < coveredLength + CrcLength) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }

    etl::fill(tx.begin(), tx.end(), DummyBytes);
    tx[0] = static_cast<uint8_t>(request);
    etl::copy_n(txPayload.begin(), txPayload.size(), tx.begin() + RequestCodeLength);

    const auto requestCrc = this->crc(tx.first(coveredLength));
    if (!requestCrc.has_value()) {
        return etl::unexpected(Error::CRC_CALCULATION_FAILED);
    }

    writeU32(requestCrc.value(), tx.subspan(coveredLength, CrcLength));

    if (coveredLength + CrcLength > etl::numeric_limits<uint16_t>::max()) {
        return etl::unexpected(Error::INVALID_BUFFER_SIZE);
    }

    return static_cast<uint16_t>(coveredLength + CrcLength);
}

etl::expected<void, Error> ac7z020::validateResponse(etl::span<const uint8_t> response) const {

    if (response.size() < ErrorCodeLength + CrcLength) {
        return etl::unexpected(Error::INVALID_RESPONSE_SIZE);
    }

    if (allBytesEqual(response, static_cast<uint8_t>(ResponseCodes:: InvalidCrcMarker))) {
        return etl::unexpected(Error::FPGA_INVALID_CRC);
    }
    if (allBytesEqual(response, static_cast<uint8_t>(ResponseCodes::InvalidRequestMarker))) {
        return etl::unexpected(Error::FPGA_INVALID_REQUEST);
    }

    const auto coveredCRC = response.first(response.size() - CrcLength);
    const auto receivedCRC = readU32(response.last(CrcLength));

    const auto expectedCrc = this->crc(coveredCRC);
    if (!expectedCrc.has_value()) {
        return etl::unexpected(Error::CRC_CALCULATION_FAILED);
    }
    if (expectedCrc.value() != receivedCRC) {
        return etl::unexpected(Error::RESPONSE_CRC_MISMATCH);
    }

    if (response[0] != static_cast<uint8_t>(ResponseCodes::OK)) {
        return etl::unexpected(Error::FPGA_WRONG_ERRORCODE);
    }

    return {};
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

    if (HAL_SPI_TransmitReceive_DMA(hspi, tx.data(), rx.data(), static_cast<uint16_t>(tx.size())) != HAL_OK) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }
    if (xSemaphoreTake(dmaSemaphore,pdMS_TO_TICKS(DmaTimeoutMs))!=pdTRUE) {
        HAL_SPI_Abort(hspi);
        return etl::unexpected(Error::SPI_DMA_TIMEOUT);
    }

    if (HAL_SPI_GetError(hspi) != HAL_SPI_ERROR_NONE) {
        return etl::unexpected(Error::SPI_TRANSFER_FAILED_DMA);
    }

    return {};
}
etl::expected<void,Error> ac7z020::spiTransactionComplete() {
    if (dmaSemaphore == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED_DMASEMAPHORE);
    }

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(dmaSemaphore,&higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
    return{};
}

etl::expected<void, Error> ac7z020::transfer_DMA_Polling(uint16_t total, etl::span<const uint8_t> tx, etl::span<uint8_t> rx) {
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

etl::expected<uint16_t, Error> ac7z020::resolveResponseLength(const RequestInfo& info, uint16_t requestLength, size_t maxResponseSize) const {
    uint16_t responseLength = info.responsePayloadLength;
    if (info.isFrameRead) {
        const uint16_t frameLength = static_cast<uint16_t>((rxBuffer[2] << 8) | rxBuffer[3]);
        if (frameLength == 0 || frameLength > MaxUhfRxFrameLength || frameLength > maxResponseSize) {
            return etl::unexpected(Error::INVALID_FRAME_LENGTH);
        }
        responseLength = frameLength;
    }
    if (maxResponseSize < responseLength) {
        return etl::unexpected(Error::INVALID_RESPONSE);
    }

    const auto total = totalLength(requestLength, responseLength);
    if (!total.has_value() || *total > MaxTransactionLength) {
        return etl::unexpected(Error::INVALID_REQUEST_OR_RESPONSE);
    }

    return responseLength;
}

etl::expected<uint16_t, Error> ac7z020::Transaction(RequestCode request, etl::span<const uint8_t> requestPayload, etl::span<uint8_t> responsePayload) {

    if (hspi == nullptr) {
        return etl::unexpected(Error::NOT_INITIALIZED);
    }

    const auto info = findRequestInfo(request);
    if (!info.isValid || requestPayload.size() != info.requestPayloadLength) {
        return etl::unexpected(Error::INVALID_REQUEST);
    }

    auto requestLength = buildRequest(request, requestPayload, txBuffer);
    if (!requestLength.has_value()) {
        return etl::unexpected(requestLength.error());
    }

    ChipSelectGuard chipSelect;

    const auto txHeader = etl::span<const uint8_t>(txBuffer).first(HeaderPhaseLength);
    const auto rxHeader = etl::span<uint8_t>(rxBuffer).first(HeaderPhaseLength);
    if (auto status = transferPolling(txHeader, rxHeader); !status) {
        return etl::unexpected(status.error());
    }

    if (auto event = decodeInterruptStatus(rxBuffer[0], rxBuffer[1]); event.has_value()) {
        if (interruptStatusHandler.is_valid()) {
            interruptStatusHandler(event.value());
        }
    }

    const auto resolvedLength = resolveResponseLength(info, *requestLength, responsePayload.size());
    if (!resolvedLength.has_value()) {
        return etl::unexpected(resolvedLength.error());
    }
    const uint16_t responseLength = *resolvedLength;

    const auto total = totalLength(*requestLength, responseLength);
    if (!total.has_value()) {
        return etl::unexpected(Error::INVALID_REQUEST_OR_RESPONSE);
    }

    const auto status = transfer_DMA_Polling(*total, txBuffer, rxBuffer);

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

    if (responseLength > 0) {
        etl::copy_n(response.begin() + ErrorCodeLength, responseLength, responsePayload.begin());
    }
    return responseLength;
}

etl::expected<void, Error> ac7z020::transactionWithoutResponse(RequestCode request, etl::span<const uint8_t> requestPayload) {

    auto result = Transaction(request, requestPayload, {});
    if (!result) {
        return etl::unexpected(result.error());
    }
    return {};
}

etl::expected<uint32_t, Error> ac7z020::readU32Transaction(RequestCode request) {
    etl::array<uint8_t, sizeof(uint32_t)> rx{};
    auto result = Transaction(request, {}, rx);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return readU32(rx);
}
/* ------------------------------------------------------------------
 * Public API: one function per RequestCode
 *   ------------------------------------------------------------------
 */

etl::expected<void, Error> ac7z020::nop() {
    return transactionWithoutResponse(RequestCode::NOP);
}

etl::expected<uint16_t, Error> ac7z020::stringLoopback(etl::span<const uint8_t> txData, etl::span<uint8_t> rxData) {
    return Transaction(RequestCode::STRING_LOOPBACK, txData, rxData);
}

etl::expected<void, Error> ac7z020::sendUhfTxFrame(etl::span<const uint8_t> frame) {
    return transactionWithoutResponse(RequestCode::SEND_UHF_TX_FRAME, frame);
}

etl::expected<void, Error> ac7z020::sendSbandTxFrame(etl::span<const uint8_t> frame) {
    return transactionWithoutResponse(RequestCode::SEND_SBAND_TX_FRAME, frame);
}

etl::expected<uint16_t, Error> ac7z020::getUhfRxFrame(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_UHF_RX_FRAME, {}, destination);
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
    etl::array<uint8_t, sizeof(uint8_t)> rx{};
    auto result = Transaction(RequestCode::GET_OPERATING_MODE, {}, rx);
    if (!result) {
        return etl::unexpected(result.error());
    }
    return rx[0];
}

etl::expected<uint16_t, Error> ac7z020::getHousekeepingParameters(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_HOUSEKEEPING_PARAMETERS, {}, destination);
}

etl::expected<uint16_t, Error> ac7z020::getAllParameters(etl::span<uint8_t> destination) {
    return Transaction(RequestCode::GET_ALL_PARAMETERS, {}, destination);
}

etl::expected<void, Error> ac7z020::resetUhfTxChain() {
    return transactionWithoutResponse(RequestCode::RESET_UHF_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetSbandTxChain() {
    return transactionWithoutResponse(RequestCode::RESET_SBAND_TX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetUhfRxChain() {
    return transactionWithoutResponse(RequestCode::RESET_UHF_RX_CHAIN);
}

etl::expected<void, Error> ac7z020::resetPl() {
    return transactionWithoutResponse(RequestCode::RESET_PL);
}

etl::expected<void, Error> ac7z020::switchOperatingMode(uint8_t mode) {
    return transactionWithoutResponse(RequestCode::SWITCH_OPERATING_MODE, etl::span<const uint8_t>(&mode, sizeof(uint8_t)));
}

} // namespace AC7Z020
