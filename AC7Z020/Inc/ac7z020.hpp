#pragma once

#include "ac7z020definitions.hpp"
#include "stm32h7xx_hal.h"
#include "etl/delegate.h"
#include "etl/expected.h"
#include "etl/optional.h"
#include "etl/span.h"
#include <cstdint>

namespace AC7Z020 {

using CrcFunction = etl::delegate<uint32_t(etl::span<const uint8_t>)>;
using InterruptStatusHandler = etl::delegate<void(InterruptStatus)>;


class ac7z020 {
public:
    etl::expected<void, Error> Initialize(SPI_HandleTypeDef* spiHandle, CrcFunction crcFunction, InterruptStatusHandler handler, BootOption bootOption);


    /** ----------------
     * Public API: one function per RequestCode
     * ----------------
     */

    etl::expected<void, Error> nop(); /* Sends a side-effect-free NOP to fetch the 4-byte header (InterruptStatus + FrameLength). */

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


    void configureBootPins(BootOption bootOption);


private:
    /** ----------------
     * Protocol & transaction helpers
     * ----------------
     */
    etl::expected<uint16_t, Error> buildRequest(RequestCode request, etl::span<const uint8_t> txPayload, etl::span<uint8_t> tx, const CrcFunction& crcFn);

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
    etl::expected<void, Error> validateResponse(etl::span<const uint8_t> response, const CrcFunction& crcFn) const;

    etl::expected<void, Error> transfer(uint16_t total, etl::span<const uint8_t> tx, etl::span<uint8_t> rx);

    etl::expected<void, Error> transactionWithoutResponse(RequestCode request, etl::span<const uint8_t> requestPayload = {});

    etl::expected<uint32_t, Error> readU32Transaction(RequestCode request);

    SPI_HandleTypeDef* hspi = nullptr;
    CrcFunction crc;
    InterruptStatusHandler interruptStatusHandler;

    static constexpr uint16_t responseOffset(uint16_t requestLength) {
        return requestLength + ProcessingDelayBytes;
    }

    static constexpr uint16_t totalLength(uint16_t requestLength, uint16_t responsePayloadLength) {
        return responseOffset(requestLength) + ErrorCodeLength + responsePayloadLength + CrcLength;
    }

    static constexpr RequestInfo findRequestInfo(RequestCode request) {
    switch (request) {
        case RequestCode::NOP:
            return RequestInfo{request, false, NopRequestPayloadLength, NopResponsePayloadLength};

        case RequestCode::STRING_LOOPBACK:
            return RequestInfo{request, false, StringLoopbackRequestPayloadLength, StringLoopbackResponsePayloadLength};

        case RequestCode::SEND_UHF_TX_FRAME:
            return RequestInfo{request, false, SendUhfTxFrameRequestPayloadLength, SendUhfTxFrameResponsePayloadLength};

        case RequestCode::SEND_SBAND_TX_FRAME:
            return RequestInfo{request, false, SendSbandTxFrameRequestPayloadLength, SendSbandTxFrameResponsePayloadLength};

        case RequestCode::GET_UHF_RX_FRAME:
            return RequestInfo{request, true, GetUhfRxFrameRequestPayloadLength, GetUhfRxFrameResponsePayloadLength};

        case RequestCode::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED:
            return RequestInfo{request, false, GetTotalUhfTxCodewordsTransmittedRequestPayloadLength, GetTotalUhfTxCodewordsTransmittedResponsePayloadLength};

        case RequestCode::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED:
            return RequestInfo{request, false, GetTotalSbandTxCodewordsTransmittedRequestPayloadLength, GetTotalSbandTxCodewordsTransmittedResponsePayloadLength};

        case RequestCode::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED:
            return RequestInfo{request, false, GetTotalUhfRxPreamblesDetectedRequestPayloadLength, GetTotalUhfRxPreamblesDetectedResponsePayloadLength};

        case RequestCode::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED:
            return RequestInfo{request, false, GetTotalUhfRxCodewordsDetectedRequestPayloadLength, GetTotalUhfRxCodewordsDetectedResponsePayloadLength};

        case RequestCode::GET_TOTAL_VALID_UHF_RX_CODEWORDS:
            return RequestInfo{request, false, GetTotalValidUhfRxCodewordsRequestPayloadLength, GetTotalValidUhfRxCodewordsResponsePayloadLength};

        case RequestCode::GET_PL_TEMPERATURE:
            return RequestInfo{request, false, GetPlTemperatureRequestPayloadLength, GetPlTemperatureResponsePayloadLength};

        case RequestCode::GET_OPERATING_MODE:
            return RequestInfo{request, false, GetOperatingModeRequestPayloadLength, GetOperatingModeResponsePayloadLength};

        case RequestCode::GET_HOUSEKEEPING_PARAMETERS:
            return RequestInfo{request, false, GetHousekeepingParametersRequestPayloadLength, GetHousekeepingParametersResponsePayloadLength};

        case RequestCode::GET_ALL_PARAMETERS:
            return RequestInfo{request, false, GetAllParametersRequestPayloadLength, GetAllParametersResponsePayloadLength};

        case RequestCode::RESET_UHF_TX_CHAIN:
            return RequestInfo{request, false, ResetUhfTxChainRequestPayloadLength, ResetUhfTxChainResponsePayloadLength};

        case RequestCode::RESET_SBAND_TX_CHAIN:
            return RequestInfo{request, false, ResetSbandTxChainRequestPayloadLength, ResetSbandTxChainResponsePayloadLength};

        case RequestCode::RESET_UHF_RX_CHAIN:
            return RequestInfo{request, false, ResetUhfRxChainRequestPayloadLength, ResetUhfRxChainResponsePayloadLength};

        case RequestCode::RESET_PL:
            return RequestInfo{request, false, ResetPlRequestPayloadLength, ResetPlResponsePayloadLength};

        case RequestCode::SWITCH_OPERATING_MODE:
            return RequestInfo{request, false, SwitchOperatingModeRequestPayloadLength, SwitchOperatingModeResponsePayloadLength};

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

    /// The driver's own buffers: contiguous for the CRC and SPI transfers.
    etl::array<uint8_t, MaxTransactionLength> txBuffer{};
    etl::array<uint8_t, MaxTransactionLength> rxBuffer{};
};

} // namespace AC7Z020
