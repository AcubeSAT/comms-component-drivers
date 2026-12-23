#pragma once

#include "ac7z020definitions.hpp"
#include "stm32h7xx_hal.h"
#include "etl/delegate.h"
#include "etl/expected.h"
#include "etl/limits.h"
#include "etl/optional.h"
#include "etl/span.h"
#include <cstdint>
#include "FreeRTOS.h"
#include "semphr.h"


namespace AC7Z020 {

using CrcResult = etl::optional<uint32_t>;
using CrcFunction = etl::delegate<CrcResult(etl::span<const uint8_t>)>;
using InterruptStatusHandler = etl::delegate<void(InterruptMagic)>;

/**
 * MCU-side SPI driver for the AC7Z020 FPGA.
 */
class ac7z020 {
public:

    etl::expected<void, Error> Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler, BootOption bootOption, etl::span<uint8_t> tx, etl::span<uint8_t> rx);

    /** Call from HAL_SPI_TxRxCpltCallback for the FPGA SPI handle to wake the waiting task. */
    etl::expected<void, Error> spiTransactionCompleteIrqHandler();

    /** Poll the interrupt status without changing the FPGA state. */
    etl::expected<void, Error> nop();

    etl::expected<etl::span<const uint8_t>, Error> runStringLoopback();

    etl::expected<void, Error> sendUhfTxFrame();

    etl::expected<void, Error> sendSbandTxFrame();

    etl::expected<etl::span<const uint8_t>, Error> getUhfRxFrame();

    etl::expected<uint32_t, Error> getTotalUhfTxCodewordsTransmitted();

    etl::expected<uint32_t, Error> getTotalSbandTxCodewordsTransmitted();

    etl::expected<uint32_t, Error> getTotalUhfRxPreamblesDetected();

    etl::expected<uint32_t, Error> getTotalUhfRxCodewordsDetected();

    etl::expected<uint32_t, Error> getTotalValidUhfRxCodewords();

    etl::expected<uint32_t, Error> getPlTemperature();

    etl::expected<uint8_t, Error> getOperatingMode();

    etl::expected<HousekeepingParameters, Error> getHousekeepingParameters();

    etl::expected<AllParameters, Error> getAllParameters();

    etl::expected<void, Error> resetUhfTxChain();

    etl::expected<void, Error> resetSbandTxChain();

    etl::expected<void, Error> resetUhfRxChain();

    etl::expected<void, Error> resetPl();

    /** A mode that requires a new bitstream can take effect after the FPGA acknowledges the request. */
    etl::expected<void, Error> switchOperatingMode(uint8_t mode);

private:
    /** Return the length including the request code and CRC, excluding dummy bytes. */
    etl::expected<uint16_t, Error> buildRequest(RequestCode request, uint16_t payloadLength);

    etl::expected<etl::span<const uint8_t>, Error> transaction(RequestCode request);

    etl::expected<void, Error> transferDMA(etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    etl::expected<void, Error> transferPolling(etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    /**
     * Checks a response of the form [error code][payload][crc32].
     * Detects the "invalid CRC" / "invalid request" markers, the CRC and the error code.
     */
    etl::expected<void, Error> validateResponse(etl::span<const uint8_t> response) const;

    etl::expected<uint16_t, Error> resolveResponseLength(const RequestInfo& info) const;

    /** Continue after the header using polling below DmaThresholdBytes and DMA otherwise. */
    etl::expected<void, Error> transferRemainingBytes(uint16_t total, etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    /** Validate the response and discard its payload. */
    etl::expected<void, Error> sendCommand(RequestCode request);

    etl::expected<uint32_t, Error> readU32Transaction(RequestCode request);

    void configureBootPins(BootOption bootOption);

    SPI_HandleTypeDef* hspi = nullptr;
    CrcFunction crc;
    InterruptStatusHandler interruptStatusHandler;

    static  etl::optional<uint16_t> responseOffset(uint16_t requestLength) {
        const uint32_t offset = static_cast<uint32_t>(requestLength) + ProcessingDelayBytes;
        if (offset > etl::numeric_limits<uint16_t>::max()) {
            return etl::nullopt;
        }
        return static_cast<uint16_t>(offset);
    }

    static  etl::optional<uint16_t> totalLength(uint16_t requestLength, uint16_t responsePayloadLength) {
        const auto offset = responseOffset(requestLength);
        if (!offset.has_value()) {
            return etl::nullopt;
        }
        const uint32_t total = static_cast<uint32_t>(*offset) + ErrorCodeLength + responsePayloadLength + CrcLength;
        if (total > etl::numeric_limits<uint16_t>::max()) {
            return etl::nullopt;
        }
        return static_cast<uint16_t>(total);
    }

    static constexpr RequestInfo makeRequestInfo(RequestCode request, bool isFrameRead, RequestPayloadLength reqLen, ResponsePayloadLength resLen) {
        return RequestInfo{request, isFrameRead, static_cast<uint16_t>(reqLen), static_cast<uint16_t>(resLen)};
    }

    static constexpr RequestInfo findRequestInfo(RequestCode request) {
    switch (request) {
        case RequestCode::NOP:
            return makeRequestInfo(request, false, RequestPayloadLength::NOP, ResponsePayloadLength::NOP);

        case RequestCode::STRING_LOOPBACK:
            return makeRequestInfo(request, false, RequestPayloadLength::STRING_LOOPBACK, ResponsePayloadLength::STRING_LOOPBACK);

        case RequestCode::SEND_UHF_TX_FRAME:
            return makeRequestInfo(request, false, RequestPayloadLength::SEND_UHF_TX_FRAME, ResponsePayloadLength::SEND_UHF_TX_FRAME);

        case RequestCode::SEND_SBAND_TX_FRAME:
            return makeRequestInfo(request, false, RequestPayloadLength::SEND_SBAND_TX_FRAME, ResponsePayloadLength::SEND_SBAND_TX_FRAME);

        case RequestCode::GET_UHF_RX_FRAME:
            return makeRequestInfo(request, true, RequestPayloadLength::GET_UHF_RX_FRAME, ResponsePayloadLength::GET_UHF_RX_FRAME);

        case RequestCode::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED, ResponsePayloadLength::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED);

        case RequestCode::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED, ResponsePayloadLength::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED);

        case RequestCode::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED, ResponsePayloadLength::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED);

        case RequestCode::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED, ResponsePayloadLength::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED);

        case RequestCode::GET_TOTAL_VALID_UHF_RX_CODEWORDS:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_TOTAL_VALID_UHF_RX_CODEWORDS, ResponsePayloadLength::GET_TOTAL_VALID_UHF_RX_CODEWORDS);

        case RequestCode::GET_PL_TEMPERATURE:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_PL_TEMPERATURE, ResponsePayloadLength::GET_PL_TEMPERATURE);

        case RequestCode::GET_OPERATING_MODE:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_OPERATING_MODE, ResponsePayloadLength::GET_OPERATING_MODE);

        case RequestCode::GET_HOUSEKEEPING_PARAMETERS:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_HOUSEKEEPING_PARAMETERS, ResponsePayloadLength::GET_HOUSEKEEPING_PARAMETERS);

        case RequestCode::GET_ALL_PARAMETERS:
            return makeRequestInfo(request, false, RequestPayloadLength::GET_ALL_PARAMETERS, ResponsePayloadLength::GET_ALL_PARAMETERS);

        case RequestCode::RESET_UHF_TX_CHAIN:
            return makeRequestInfo(request, false, RequestPayloadLength::RESET_UHF_TX_CHAIN, ResponsePayloadLength::RESET_UHF_TX_CHAIN);

        case RequestCode::RESET_SBAND_TX_CHAIN:
            return makeRequestInfo(request, false, RequestPayloadLength::RESET_SBAND_TX_CHAIN, ResponsePayloadLength::RESET_SBAND_TX_CHAIN);

        case RequestCode::RESET_UHF_RX_CHAIN:
            return makeRequestInfo(request, false, RequestPayloadLength::RESET_UHF_RX_CHAIN, ResponsePayloadLength::RESET_UHF_RX_CHAIN);

        case RequestCode::RESET_PL:
            return makeRequestInfo(request, false, RequestPayloadLength::RESET_PL, ResponsePayloadLength::RESET_PL);

        case RequestCode::SWITCH_OPERATING_MODE:
            return makeRequestInfo(request, false, RequestPayloadLength::SWITCH_OPERATING_MODE, ResponsePayloadLength::SWITCH_OPERATING_MODE);

        default:
            return RequestInfo{request, false, 0, 0, false};
        }
    }

    static etl::optional<InterruptMagic> decodeInterruptStatus(uint16_t interruptStatus) {
        switch (interruptStatus) {

        case static_cast<uint16_t>(InterruptMagic::NONE):
                return InterruptMagic::NONE;

        case static_cast<uint16_t>(InterruptMagic::RECEIVED_UHF_RX_CODEWORD_PREAMBLE):
                return InterruptMagic::RECEIVED_UHF_RX_CODEWORD_PREAMBLE;

        case static_cast<uint16_t>(InterruptMagic::RECEIVED_UHF_RX_FRAME):
                return InterruptMagic::RECEIVED_UHF_RX_FRAME;

        default:
                return etl::nullopt;
        }
    }

    static constexpr uint8_t DummyBytes = 0x00;
    static constexpr uint16_t BootDelayMs = 1000;
    static constexpr uint16_t PowerDelayMs = 500;
    static constexpr uint32_t PollingTimeoutMs = 10;
    static constexpr uint32_t DmaTimeoutMs = 20;   // TODO: MaxTransactionLength * 8 / SPI speed and also with a margin

    SemaphoreHandle_t dmaSemaphore = nullptr;
    StaticSemaphore_t dmaSemaphoreBuffer{};

    etl::span<uint8_t> txBuffer;
    etl::span<uint8_t> rxBuffer;
};

} // namespace AC7Z020
