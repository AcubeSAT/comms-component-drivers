#pragma once

#include <cstddef>
#include <cstdint>
#include <etl/span.h>

namespace AC7Z020 {

    enum class Error : uint8_t {
        NOT_INITIALIZED,                  /* Initialize() was not called */
        INVALID_ARGUMENT,
        INVALID_BUFFER_SIZE,
        INVALID_REQUEST,
        INVALID_RESPONSE,
        INVALID_REQUEST_OR_RESPONSE,
        OVERFLOW_TX_BUFFER,
        OVERFLOW_RX_BUFFER,
        CRC_CALCULATION_FAILED,
        SPI_TRANSFER_FAILED_DMA,
        SPI_TRANSFER_FAILED_POLLING,      /* HAL returned an error */
        SPI_DMA_TIMEOUT,                  /* DMA did not finish in time */
        NOT_INITIALIZED_DMASEMAPHORE,
        INVALID_FRAME_LENGTH,             /* the Frame Length header is 0 or too big */
        INVALID_RESPONSE_SIZE,
        FPGA_INVALID_CRC,                 /* the FPGA says our request CRC was wrong */
        FPGA_INVALID_REQUEST,             /* the FPGA does not know this request code */
        RESPONSE_CRC_MISMATCH,            /* our check of the FPGA's response failed */
        FPGA_WRONG_ERRORCODE,             /* unrecognized FPGA status */
        FPGA_NOT_IN_VALID_MODE,
        FPGA_OPERATIONAL_MODE_TRANSITION_FAILED,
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

    /** Pairwise distances of 10, 11 and 11 maximize the minimum for three 16-bit codes. */
    enum class InterruptMagic : uint16_t {
        NONE = 0x0000,
        RECEIVED_UHF_RX_CODEWORD_PREAMBLE = 0x03FF,
        RECEIVED_UHF_RX_FRAME = 0xFC1F,
    };

    enum class ResponseCodes : uint8_t {
        OK = 0x00,
        NOT_IN_VALID_MODE = 0x01,
        OPERATIONAL_MODE_TRANSITION_FAILED = 0x02,
        INVALID_CRC_MARKER = 0xE1,
        INVALID_REQUEST_MARKER = 0xE2,
    };

    enum class BootOption : uint8_t {
        JTAG,
        NAND,
        QSPI,
        EMMC
    };

    /* ------------------------------------------------------------------
     * Transaction format
     *------------------------------------------------------------------
     */
    inline constexpr uint8_t RequestCodeLength = 1;
    inline constexpr uint16_t CrcLength = 4;
    inline constexpr uint16_t HeaderPhaseLength = 4;   /* Little-endian interrupt status and frame length */
    inline constexpr uint16_t ProcessingDelayBytes = 2;   // TODO: measure on the EQM
    inline constexpr uint16_t ErrorCodeLength = 1;
    inline constexpr uint16_t DmaThresholdBytes = 32;  /* below this polling is faster than DMA */

    /** Raw RX views pending the FPGA parameter layouts. */
    struct HousekeepingParameters {
        etl::span<const uint8_t> raw;
    };

    struct AllParameters {
        etl::span<const uint8_t> raw;
    };

    struct RequestInfo {
        RequestCode code;
        bool isFrameRead;
        uint16_t requestPayloadLength;
        uint16_t responsePayloadLength;
        bool isValid = true;
    };

    /* ------------------------------------------------------------------
     * Lengths of each request and response in bytes
     *------------------------------------------------------------------
     */

    inline constexpr uint16_t MaxRequest = 1024; // TODO: confirm
    inline constexpr uint16_t MaxResponse = 1024; // TODO: confirm
    inline constexpr uint16_t MaxTxFrameLength = 256;
    inline constexpr uint16_t MaxRxFrameLength = 256;

    enum class RequestPayloadLength : uint16_t {
        NOP = 0,
        STRING_LOOPBACK = 20,
        SEND_UHF_TX_FRAME = MaxTxFrameLength,
        SEND_SBAND_TX_FRAME = MaxTxFrameLength,
        GET_UHF_RX_FRAME = 0,
        GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED = 0,
        GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED = 0,
        GET_TOTAL_UHF_RX_PREAMBLES_DETECTED = 0,
        GET_TOTAL_UHF_RX_CODEWORDS_DETECTED = 0,
        GET_TOTAL_VALID_UHF_RX_CODEWORDS = 0,
        GET_PL_TEMPERATURE = 0,
        GET_OPERATING_MODE = 0,
        GET_HOUSEKEEPING_PARAMETERS = 0,
        GET_ALL_PARAMETERS = 0,
        RESET_UHF_TX_CHAIN = 0,
        RESET_SBAND_TX_CHAIN = 0,
        RESET_UHF_RX_CHAIN = 0,
        RESET_PL = 0,
        SWITCH_OPERATING_MODE = 1,
    };

    enum class ResponsePayloadLength : uint16_t {
        NOP = 0,
        STRING_LOOPBACK = 20,
        SEND_UHF_TX_FRAME = 0,
        SEND_SBAND_TX_FRAME = 0,
        GET_UHF_RX_FRAME = 0, /* Length comes from the RX header */
        GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED = 2,
        GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED = 2,
        GET_TOTAL_UHF_RX_PREAMBLES_DETECTED = 2,
        GET_TOTAL_UHF_RX_CODEWORDS_DETECTED = 2,
        GET_TOTAL_VALID_UHF_RX_CODEWORDS = 2,
        GET_PL_TEMPERATURE = 2,
        GET_OPERATING_MODE = 1,
        GET_HOUSEKEEPING_PARAMETERS = 0, /* Pending FPGA layout */
        GET_ALL_PARAMETERS = 0,
        RESET_UHF_TX_CHAIN = 0,
        RESET_SBAND_TX_CHAIN = 0,
        RESET_UHF_RX_CHAIN = 0,
        RESET_PL = 0,
        SWITCH_OPERATING_MODE = 0,
    };

    inline constexpr uint16_t MaxTransactionLength =
        sizeof(RequestCode) + MaxRequest + CrcLength
        + ProcessingDelayBytes + sizeof(Error)
        + MaxResponse + CrcLength;

}
