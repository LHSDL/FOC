#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "serial_protocol.h"

static void test_crc8_atm_reference_vector(void)
{
    static const uint8_t text[] = "123456789";
    assert(SerialProtocol_Crc8(text, 9U) == 0xF4U);
}

static void test_build_velocity_frame(void)
{
    const uint8_t payload[] = { 0xB8U, 0x0BU };
    uint8_t frame[24] = {0};
    uint8_t length = SerialProtocol_Build(SERIAL_CMD_VELOCITY, 0x31U,
                                          payload, 2U, frame, sizeof(frame));

    assert(length == 8U);
    assert(frame[0] == 0xAAU && frame[1] == 0x55U);
    assert(frame[2] == 4U);
    assert(frame[3] == SERIAL_CMD_VELOCITY);
    assert(frame[4] == 0x31U);
    assert(frame[5] == 0xB8U && frame[6] == 0x0BU);
    assert(frame[7] == SerialProtocol_Crc8(&frame[2], 5U));
}

static void test_build_align_frame(void)
{
    uint8_t frame[8] = {0};
    uint8_t length = SerialProtocol_Build(SERIAL_CMD_ALIGN, 1U, 0, 0U,
                                          frame, sizeof(frame));

    assert(length == 6U);
    assert(frame[0] == 0xAAU && frame[1] == 0x55U);
    assert(frame[2] == 2U && frame[3] == SERIAL_CMD_ALIGN);
    assert(frame[4] == 1U && frame[5] == 0xBAU);
}

static void test_parser_emits_one_valid_frame(void)
{
    uint8_t bytes[] = { 0xAAU, 0x55U, 4U, SERIAL_CMD_VELOCITY,
                        7U, 0x10U, 0x00U, 0x00U };
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};

    SerialProtocol_Init(&parser);
    bytes[7] = SerialProtocol_Crc8(&bytes[2], 5U);

    for (uint8_t i = 0U; i < sizeof(bytes) - 1U; ++i)
        assert(SerialProtocol_Feed(&parser, bytes[i], &decoded) !=
               SERIAL_PROTOCOL_INPUT_FRAME);

    assert(SerialProtocol_Feed(&parser, bytes[7], &decoded) ==
           SERIAL_PROTOCOL_INPUT_FRAME);
    assert(decoded.cmd == SERIAL_CMD_VELOCITY);
    assert(decoded.seq == 7U);
    assert(decoded.payload_length == 2U);
    assert(decoded.payload[0] == 0x10U && decoded.payload[1] == 0x00U);
}

static void test_parser_drops_bad_crc_and_recovers_text(void)
{
    const uint8_t bad[] = { 0xAAU, 0x55U, 2U, SERIAL_CMD_PING, 1U, 0x00U };
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};

    SerialProtocol_Init(&parser);
    for (uint8_t i = 0U; i < sizeof(bad); ++i)
        assert(SerialProtocol_Feed(&parser, bad[i], &decoded) !=
               SERIAL_PROTOCOL_INPUT_FRAME);

    assert(SerialProtocol_Feed(&parser, (uint8_t)'s', &decoded) ==
           SERIAL_PROTOCOL_INPUT_TEXT);
}

static void test_ascii_bytes_remain_text(void)
{
    const uint8_t ascii[] = { 'v', 'e', 'l', ' ', '0', '\r' };
    SerialProtocolParser parser;
    SerialProtocolFrame decoded = {0};

    SerialProtocol_Init(&parser);
    for (uint8_t i = 0U; i < sizeof(ascii); ++i)
        assert(SerialProtocol_Feed(&parser, ascii[i], &decoded) ==
               SERIAL_PROTOCOL_INPUT_TEXT);
}

int main(void)
{
    test_crc8_atm_reference_vector();
    test_build_velocity_frame();
    test_build_align_frame();
    test_parser_emits_one_valid_frame();
    test_parser_drops_bad_crc_and_recovers_text();
    test_ascii_bytes_remain_text();
    return 0;
}
