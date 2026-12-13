#pragma once

#include "ac7z020definitions.hpp"
#include "stm32h7xx_hal.h"
#include "etl/delegate.h"
#include "etl/expected.h"
#include "etl/optional.h"
#include "etl/span.h"
#include <cstdint>
#include "FreeRTOS.h"
#include "semphr.h"


namespace AC7Z020 {

using CrcResult = etl::optional<uint32_t>;
using CrcFunction = etl::delegate<CrcResult(etl::span<const uint8_t>)>;
using InterruptStatusHandler = etl::delegate<void(InterruptStatus)>;

/* FPGA-MCU SPI DRIVER */
class ac7z020 {
public:
    etl::expected<void, Error> Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler, BootOption bootOption);
    /** ----------------
     * Public API: one function per RequestCode
     * ----------------
     */

    etl::expected<void,Error> spiTransactionComplete();

	/* Sends a side-effect-free NOP to fetch the 4-byte header (InterruptStatus + FrameLength). */
    etl::expected<void, Error> nop();

    etl::expected<uint16_t, Error> stringLoopback(etl::span<const uint8_t> txData, etl::span<uint8_t> rxData);

    etl::expected<void, Error> sendUhfTxFrame(etl::span<const uint8_t> frame);

    etl::expected<void, Error> sendSbandTxFrame(etl::span<const uint8_t> frame);

    etl::expected<uint16_t, Error> getUhfRxFrame(etl::span<uint8_t> destination);

    etl::expected<uint32_t, Error> getTotalUhfTxCodewordsTransmitted();

    etl::expected<uint32_t, Error> getTotalSbandTxCodewordsTransmitted();

    etl::expected<uint32_t, Error> getTotalUhfRxPreamblesDetected();

    etl::expected<uint32_t, Error> getTotalUhfRxCodewordsDetected();

    etl::expected<uint32_t, Error> getTotalValidUhfRxCodewords();

    etl::expected<uint32_t, Error> getPlTemperature(); // TODO: confirm exact scalar type with FPGA spec

    etl::expected<uint8_t, Error> getOperatingMode(); // TODO: confirm exact type/enum with FPGA spec

    etl::expected<uint16_t, Error> getHousekeepingParameters(etl::span<uint8_t> destination); // TODO: replace with struct once defined

    etl::expected<uint16_t, Error> getAllParameters(etl::span<uint8_t> destination); // TODO: replace with struct once defined

    etl::expected<void, Error> resetUhfTxChain();

    etl::expected<void, Error> resetSbandTxChain();

    etl::expected<void, Error> resetUhfRxChain();

    etl::expected<void, Error> resetPl();

    etl::expected<void, Error> switchOperatingMode(uint8_t mode); // TODO: set SwitchOperatingModeRequestPayloadLength = 1 when confirmed



private:
    /** ----------------
     * Protocol & transaction helpers
     * ----------------
     */
    etl::expected<uint16_t, Error> buildRequest(RequestCode request, etl::span<const uint8_t> txPayload, etl::span<uint8_t> tx);

    /**
     * The brain function of the driver,
     * calls builds requests,crc calculation,it sends and receives spi transactions, calls the validateResponse  and returns the length of the response
     */
    etl::expected<uint16_t, Error> Transaction(RequestCode request, etl::span<const uint8_t> requestPayload, etl::span<uint8_t> responsePayload);

    etl::expected<void, Error> transferDMA(etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    etl::expected<void, Error> transferPolling(etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    /**
     * Checks a response of the form [error code][payload][crc32].
     * Detects the "invalid CRC" / "invalid request" markers, the CRC and the error code.
     */
    etl::expected<void, Error> validateResponse(etl::span<const uint8_t> response) const;

    etl::expected<uint16_t, Error> resolveResponseLength(const RequestInfo& info, uint16_t requestLength, size_t maxResponseSize) const;

    etl::expected<void, Error> transfer_DMA_Polling(uint16_t total, etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    etl::expected<void, Error> transacteWithoutResponse(RequestCode request, etl::span<const uint8_t> requestPayload = {});

    etl::expected<uint32_t, Error> readU32Transaction(RequestCode request);

	void configureBootPins(BootOption bootOption);

    SPI_HandleTypeDef* hspi = nullptr;
    CrcFunction crc;
    InterruptStatusHandler interruptStatusHandler;

    static inline etl::optional<uint16_t> responseOffset(uint16_t requestLength) {
        const uint32_t offset = static_cast<uint32_t>(requestLength) + ProcessingDelayBytes;
        if (offset > etl::numeric_limits<uint16_t>::max()) {
            return etl::nullopt;
        }
        return static_cast<uint16_t>(offset);
    }

    static inline etl::optional<uint16_t> totalLength(uint16_t requestLength, uint16_t responsePayloadLength) {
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

    static inline etl::optional<InterruptStatus> decodeInterruptStatus(uint8_t code, uint8_t magic) {
        switch (static_cast<InterruptStatus>(code)) {
        case InterruptStatus::NONE:
            if (magic == static_cast<uint8_t>(InterruptMagic::NONE)) {
                return InterruptStatus::NONE;
            }
            return etl::nullopt;
        case InterruptStatus::RECEIVED_UHF_RX_CODEWORD_PREAMBLE:
            if (magic == static_cast<uint8_t>(InterruptMagic::RECEIVED_UHF_RX_CODEWORD_PREAMBLE)) {
                return InterruptStatus::RECEIVED_UHF_RX_CODEWORD_PREAMBLE;
            }
            return etl::nullopt;
        case InterruptStatus::RECEIVED_UHF_RX_FRAME:
            if (magic == static_cast<uint8_t>(InterruptMagic::RECEIVED_UHF_RX_FRAME)) {
                return InterruptStatus::RECEIVED_UHF_RX_FRAME;
            }
            return etl::nullopt;
        default:
            return etl::nullopt;
        }
    }

    static constexpr uint8_t DummyBytes = 0x00;
    static constexpr uint16_t BootDelayMS = 1000;
    static constexpr uint16_t PowerDelayMs = 500;
    static constexpr uint32_t PollingTimeoutMs = 10;
    static constexpr uint32_t DmaTimeoutMs = 20;   // TODO: MaxTransactionLength * 8 / SPI speed and also with a margin

    SemaphoreHandle_t dmaSemaphore = nullptr;
    StaticSemaphore_t dmaSemaphorebuffer{};


    /// The driver's own buffers: contiguous for the CRC and SPI transfers.
    etl::array<uint8_t, MaxTransactionLength> txBuffer{};
    etl::array<uint8_t, MaxTransactionLength> rxBuffer{};
};

} // namespace AC7Z020
