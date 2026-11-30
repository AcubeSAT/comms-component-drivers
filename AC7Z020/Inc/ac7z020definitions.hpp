#pragma once

#include <cstddef>
#include <cstdint>
#include <etl/array.h>

namespace AC7Z020 {

    enum class Error : uint8_t {
        NOT_INITIALIZED,                  /* initialize() was not called */
        INVALID_ARGUMENT,
        INVALID_REQUEST,
        INVALID_RESPONSE,
        INVALID_REQUEST_OR_RESPONSE,
        SPI_TRANSFER_FAILED_DMA,
        SPI_TRANSFER_FAILED_POLLING,      /* HAL returned an error */
        SPI_DMA_TIMEOUT,                  /* DMA did not finish in time */
        INVALID_FRAME_LENGTH,             /* the Frame Length header is 0 or too big */
        INVALID_RESPONSE_SIZE,
        FPGA_INVALID_CRC,                 /* the FPGA says our request CRC was wrong */
        FPGA_INVALID_REQUEST,             /* the FPGA does not know this request code */
        RESPONSE_CRC_MISMATCH,            /* our check of the FPGA's response failed */
        FPGA_WRONG_ERRORCODE,             /* the FPGA answered with a non-zero error code */
    };

    enum class RequestCode : uint8_t {
        NOP = 0x00,
        STRING_LOOPBACK = 0x01,
        SEND_UHF_TX_FRAME = 0x02,
        SEND_SBAND_TX_FRAME = 0x03,
        GET_UHF_RX_FRAME = 0x04,
        GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED = 0x05,
        GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED = 0x06,
        GET_TOTAL_UHF_RX_PREAMBLES_DETECTED = 0x07,
        GET_TOTAL_UHF_RX_CODEWORDS_DETECTED = 0x09,
        GET_TOTAL_VALID_UHF_RX_CODEWORDS = 0x0A,
        GET_PL_TEMPERATURE = 0x0B,
        GET_OPERATING_MODE = 0x0C,
        GET_HOUSEKEEPING_PARAMETERS = 0x0D,
        GET_ALL_PARAMETERS = 0x0E,
        RESET_UHF_TX_CHAIN = 0x0F,
        RESET_SBAND_TX_CHAIN = 0x10,
        RESET_UHF_RX_CHAIN = 0x11,
        RESET_PL = 0x12,
        SWITCH_OPERATING_MODE = 0x13,
    };

    enum class InterruptStatus  : uint8_t {
        NONE = 0x00,
        RECEIVED_UHF_RX_CODEWORD_PREAMBLE = 0x01,
        RECEIVED_UHF_RX_FRAME = 0x02,
    };

    struct InterruptStatusEntry {
        InterruptStatus status;
        uint8_t magic;
    };

    inline constexpr uint8_t InterruptStatusLength = 3;
    inline constexpr uint8_t InterruptStatus_NONE_Magic = 0x5A;
    inline constexpr uint8_t InterruptStatus_RECEIVED_UHF_RX_CODEWORD_PREAMBLE_Magic = 0xC3;
    inline constexpr uint8_t InterruptStatus_RECEIVED_UHF_RX_FRAME_Magic = 0x8B;

    inline constexpr etl::array<InterruptStatusEntry, InterruptStatusLength> InterruptStatusTable = {{
        {InterruptStatus::NONE, InterruptStatus_NONE_Magic},
        {InterruptStatus::RECEIVED_UHF_RX_CODEWORD_PREAMBLE, InterruptStatus_RECEIVED_UHF_RX_CODEWORD_PREAMBLE_Magic},
        {InterruptStatus::RECEIVED_UHF_RX_FRAME, InterruptStatus_RECEIVED_UHF_RX_FRAME_Magic}
    }};


    /* ------------------------------------------------------------------
     * Transaction format
     *------------------------------------------------------------------
     */
    inline constexpr uint8_t RequestCodeLength = 1;
    inline constexpr uint16_t CrcLength = 4;
    inline constexpr uint16_t HeaderPhaseLength = 4;   /* The bytes are for code,magic, Frame Length MSB, LSB */
    inline constexpr uint16_t ProcessingDelayBytes = 2;   // TODO: measure on the EQM
    inline constexpr uint16_t ErrorCodeLength = 1;
    inline constexpr uint16_t DmaThresholdBytes = 32;  /* below this polling is faster than DMA */
    inline constexpr uint8_t ErrorCodeOk = 0x00;
    inline constexpr uint8_t InvalidCrcMarker = 0xE1;
    inline constexpr uint8_t InvalidRequestMarker = 0xE2;

    inline constexpr std::size_t RequestCodeCount = 19;

    struct RequestInfo {
        RequestCode code;
        bool isFrameRead;
        uint16_t requestPayloadLength;
        uint16_t responsePayloadLength;
    };

    /* ------------------------------------------------------------------
     * Lengths of each request and response in bytes
     *------------------------------------------------------------------
     */

    inline constexpr uint16_t MaxRequest = 1000; // TODO: confirm
    inline constexpr uint16_t MaxResponse = 1000; // TODO: confirm

    inline constexpr uint16_t NopRequestPayloadLength = 0;
    inline constexpr uint16_t NopResponsePayloadLength = 0;

    inline constexpr uint16_t StringLoopbackRequestPayloadLength = 0; // TODO: confirm
    inline constexpr uint16_t StringLoopbackResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t SendUhfTxFrameRequestPayloadLength = 256;
    inline constexpr uint16_t SendUhfTxFrameResponsePayloadLength = 0;

    inline constexpr uint16_t SendSbandTxFrameRequestPayloadLength = 256;
    inline constexpr uint16_t SendSbandTxFrameResponsePayloadLength = 0;

    inline constexpr uint16_t GetUhfRxFrameRequestPayloadLength = 0;
    inline constexpr uint16_t GetUhfRxFrameResponsePayloadLength = 0; // TODO: confirm
    inline constexpr uint16_t MaxUhfRxFrameLength = 256;

    inline constexpr uint16_t GetTotalUhfTxCodewordsTransmittedRequestPayloadLength = 0;
    inline constexpr uint16_t GetTotalUhfTxCodewordsTransmittedResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetTotalSbandTxCodewordsTransmittedRequestPayloadLength = 0;
    inline constexpr uint16_t GetTotalSbandTxCodewordsTransmittedResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetTotalUhfRxPreamblesDetectedRequestPayloadLength = 0;
    inline constexpr uint16_t GetTotalUhfRxPreamblesDetectedResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetTotalUhfRxCodewordsDetectedRequestPayloadLength = 0;
    inline constexpr uint16_t GetTotalUhfRxCodewordsDetectedResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetTotalValidUhfRxCodewordsRequestPayloadLength = 0;
    inline constexpr uint16_t GetTotalValidUhfRxCodewordsResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetPlTemperatureRequestPayloadLength = 0;
    inline constexpr uint16_t GetPlTemperatureResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetOperatingModeRequestPayloadLength = 0;
    inline constexpr uint16_t GetOperatingModeResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetHousekeepingParametersRequestPayloadLength = 0;
    inline constexpr uint16_t GetHousekeepingParametersResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t GetAllParametersRequestPayloadLength = 0;
    inline constexpr uint16_t GetAllParametersResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t ResetUhfTxChainRequestPayloadLength = 0;
    inline constexpr uint16_t ResetUhfTxChainResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t ResetSbandTxChainRequestPayloadLength = 0;
    inline constexpr uint16_t ResetSbandTxChainResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t ResetUhfRxChainRequestPayloadLength = 0;
    inline constexpr uint16_t ResetUhfRxChainResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t ResetPlRequestPayloadLength = 0;
    inline constexpr uint16_t ResetPlResponsePayloadLength = 0; // TODO: confirm

    inline constexpr uint16_t SwitchOperatingModeRequestPayloadLength = 0; // TODO: confirm
    inline constexpr uint16_t SwitchOperatingModeResponsePayloadLength = 0;

    inline constexpr etl::array<RequestInfo, RequestCodeCount> RequestTable = {{
        {RequestCode::NOP,                                      false, NopRequestPayloadLength, NopResponsePayloadLength},
        {RequestCode::STRING_LOOPBACK,                          false, StringLoopbackRequestPayloadLength, StringLoopbackResponsePayloadLength},
        {RequestCode::SEND_UHF_TX_FRAME,                        false, SendUhfTxFrameRequestPayloadLength, SendUhfTxFrameResponsePayloadLength},
        {RequestCode::SEND_SBAND_TX_FRAME,                      false, SendSbandTxFrameRequestPayloadLength, SendSbandTxFrameResponsePayloadLength},
        {RequestCode::GET_UHF_RX_FRAME,                         true,  GetUhfRxFrameRequestPayloadLength, GetUhfRxFrameResponsePayloadLength},
        {RequestCode::GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED,   false, GetTotalUhfTxCodewordsTransmittedRequestPayloadLength, GetTotalUhfTxCodewordsTransmittedResponsePayloadLength},
        {RequestCode::GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED, false, GetTotalSbandTxCodewordsTransmittedRequestPayloadLength, GetTotalSbandTxCodewordsTransmittedResponsePayloadLength},
        {RequestCode::GET_TOTAL_UHF_RX_PREAMBLES_DETECTED,      false, GetTotalUhfRxPreamblesDetectedRequestPayloadLength, GetTotalUhfRxPreamblesDetectedResponsePayloadLength},
        {RequestCode::GET_TOTAL_UHF_RX_CODEWORDS_DETECTED,      false, GetTotalUhfRxCodewordsDetectedRequestPayloadLength, GetTotalUhfRxCodewordsDetectedResponsePayloadLength},
        {RequestCode::GET_TOTAL_VALID_UHF_RX_CODEWORDS,         false, GetTotalValidUhfRxCodewordsRequestPayloadLength, GetTotalValidUhfRxCodewordsResponsePayloadLength},
        {RequestCode::GET_PL_TEMPERATURE,                       false, GetPlTemperatureRequestPayloadLength, GetPlTemperatureResponsePayloadLength},
        {RequestCode::GET_OPERATING_MODE,                       false, GetOperatingModeRequestPayloadLength, GetOperatingModeResponsePayloadLength},
        {RequestCode::GET_HOUSEKEEPING_PARAMETERS,              false, GetHousekeepingParametersRequestPayloadLength, GetHousekeepingParametersResponsePayloadLength},
        {RequestCode::GET_ALL_PARAMETERS,                       false, GetAllParametersRequestPayloadLength, GetAllParametersResponsePayloadLength},
        {RequestCode::RESET_UHF_TX_CHAIN,                       false, ResetUhfTxChainRequestPayloadLength, ResetUhfTxChainResponsePayloadLength},
        {RequestCode::RESET_SBAND_TX_CHAIN,                     false, ResetSbandTxChainRequestPayloadLength, ResetSbandTxChainResponsePayloadLength},
        {RequestCode::RESET_UHF_RX_CHAIN,                       false, ResetUhfRxChainRequestPayloadLength, ResetUhfRxChainResponsePayloadLength},
        {RequestCode::RESET_PL,                                 false, ResetPlRequestPayloadLength, ResetPlResponsePayloadLength},
        {RequestCode::SWITCH_OPERATING_MODE,                    false, SwitchOperatingModeRequestPayloadLength, SwitchOperatingModeResponsePayloadLength},
    }};

    inline constexpr uint16_t MaxTransactionLength =
        sizeof(RequestCode) + MaxRequest + CrcLength
        + ProcessingDelayBytes + sizeof(Error)
        + MaxResponse + CrcLength;

}
