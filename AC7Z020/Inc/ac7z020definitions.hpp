#pragma once

#include <cstddef>
#include <cstdint>
#include <etl/array.h>

namespace AC7Z020 {

    enum class Error : uint8_t {
        NOT_INITIALIZED,                  /* initialize() was not called */
        INVALID_ARGUMENT,
		INVALID_BUFFER_SIZE,
        INVALID_REQUEST,
        INVALID_RESPONSE,
        INVALID_REQUEST_OR_RESPONSE,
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
        NONE = 0x5A,
        RECEIVED_UHF_RX_CODEWORD_PREAMBLE = 0xC3,
        RECEIVED_UHF_RX_FRAME = 0x8B,
    };

    enum class ResponseCodes : uint8_t {
        OK = 0x00,
        InvalidCrcMarker = 0xE1,
        InvalidRequestMarker = 0xE2,
    };

    /* The max hamming distance of 3 uint8_t numbers */
    enum class InterruptMagic : uint8_t {
        NONE = 0x00, /* 00000000 */
        RECEIVED_UHF_RX_CODEWORD_PREAMBLE = 0x0F /* 00001111 */,
        RECEIVED_UHF_RX_FRAME = 0xF0 /* 11110000 */,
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
    inline constexpr uint16_t HeaderPhaseLength = 4;   /* The bytes are for code,magic, Frame Length MSB, LSB */
    inline constexpr uint16_t ProcessingDelayBytes = 2;   // TODO: measure on the EQM
    inline constexpr uint16_t ErrorCodeLength = 1;
    inline constexpr uint16_t DmaThresholdBytes = 32;  /* below this polling is faster than DMA */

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

    inline constexpr uint16_t MaxRequest = 1000; // TODO: confirm
    inline constexpr uint16_t MaxResponse = 1000; // TODO: confirm
    inline constexpr uint16_t MaxUhfRxFrameLength = 256;

    enum class RequestPayloadLength : uint16_t {
        NOP = 0,
        STRING_LOOPBACK = 0, // TODO: confirm
        SEND_UHF_TX_FRAME = 256,
        SEND_SBAND_TX_FRAME = 256,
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
        SWITCH_OPERATING_MODE = 0, // TODO: confirm
    };

    enum class ResponsePayloadLength : uint16_t {
        NOP = 0,
        STRING_LOOPBACK = 0, // TODO: confirm
        SEND_UHF_TX_FRAME = 0,
        SEND_SBAND_TX_FRAME = 0,
        GET_UHF_RX_FRAME = 0, // TODO: confirm
        GET_TOTAL_UHF_TX_CODEWORDS_TRANSMITTED = 0, // TODO: confirm
        GET_TOTAL_SBAND_TX_CODEWORDS_TRANSMITTED = 0, // TODO: confirm
        GET_TOTAL_UHF_RX_PREAMBLES_DETECTED = 0, // TODO: confirm
        GET_TOTAL_UHF_RX_CODEWORDS_DETECTED = 0, // TODO: confirm
        GET_TOTAL_VALID_UHF_RX_CODEWORDS = 0, // TODO: confirm
        GET_PL_TEMPERATURE = 0, // TODO: confirm
        GET_OPERATING_MODE = 0, // TODO: confirm
        GET_HOUSEKEEPING_PARAMETERS = 0, // TODO: confirm
        GET_ALL_PARAMETERS = 0, // TODO: confirm
        RESET_UHF_TX_CHAIN = 0, // TODO: confirm
        RESET_SBAND_TX_CHAIN = 0, // TODO: confirm
        RESET_UHF_RX_CHAIN = 0, // TODO: confirm
        RESET_PL = 0, // TODO: confirm
        SWITCH_OPERATING_MODE = 0,
    };

    inline constexpr uint16_t MaxTransactionLength =
        sizeof(RequestCode) + MaxRequest + CrcLength
        + ProcessingDelayBytes + sizeof(Error)
        + MaxResponse + CrcLength;

}
