#include "serial_protocol.h"

enum
{
    SERIAL_PARSER_WAIT_SOF0 = 0,
    SERIAL_PARSER_WAIT_SOF1,
    SERIAL_PARSER_WAIT_LENGTH,
    SERIAL_PARSER_WAIT_DATA,
    SERIAL_PARSER_WAIT_CRC
};

void SerialProtocol_Init(SerialProtocolParser *parser)
{
    parser->state = SERIAL_PARSER_WAIT_SOF0;
    parser->length = 0U;
    parser->index = 0U;
}

uint8_t SerialProtocol_Crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;

    while (length-- > 0U)
    {
        crc ^= *data++;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1U) ^ 0x07U)
                                 : (uint8_t)(crc << 1U);
        }
    }

    return crc;
}

uint8_t SerialProtocol_Build(uint8_t cmd, uint8_t seq, const uint8_t *payload,
                             uint8_t payload_length, uint8_t *output,
                             uint8_t output_capacity)
{
    uint8_t length = (uint8_t)(SERIAL_PROTOCOL_MIN_LENGTH + payload_length);
    uint8_t total_length = (uint8_t)(length + 4U);

    if (payload_length > SERIAL_PROTOCOL_MAX_PAYLOAD || output == 0 ||
        (payload_length > 0U && payload == 0) || output_capacity < total_length)
    {
        return 0U;
    }

    output[0] = SERIAL_PROTOCOL_SOF0;
    output[1] = SERIAL_PROTOCOL_SOF1;
    output[2] = length;
    output[3] = cmd;
    output[4] = seq;

    for (uint8_t i = 0U; i < payload_length; ++i)
        output[5U + i] = payload[i];

    output[5U + payload_length] =
        SerialProtocol_Crc8(&output[2], (uint8_t)(length + 1U));

    return total_length;
}

SerialProtocolFeedResult SerialProtocol_Feed(SerialProtocolParser *parser,
                                             uint8_t byte,
                                             SerialProtocolFrame *frame)
{
    switch (parser->state)
    {
    case SERIAL_PARSER_WAIT_SOF0:
        if (byte == SERIAL_PROTOCOL_SOF0)
        {
            parser->state = SERIAL_PARSER_WAIT_SOF1;
            return SERIAL_PROTOCOL_INPUT_CONSUMED;
        }
        return SERIAL_PROTOCOL_INPUT_TEXT;

    case SERIAL_PARSER_WAIT_SOF1:
        if (byte == SERIAL_PROTOCOL_SOF1)
        {
            parser->state = SERIAL_PARSER_WAIT_LENGTH;
            return SERIAL_PROTOCOL_INPUT_CONSUMED;
        }
        parser->state = (byte == SERIAL_PROTOCOL_SOF0) ?
                        SERIAL_PARSER_WAIT_SOF1 : SERIAL_PARSER_WAIT_SOF0;
        return (byte == SERIAL_PROTOCOL_SOF0) ?
               SERIAL_PROTOCOL_INPUT_CONSUMED : SERIAL_PROTOCOL_INPUT_TEXT;

    case SERIAL_PARSER_WAIT_LENGTH:
        if (byte < SERIAL_PROTOCOL_MIN_LENGTH ||
            byte > SERIAL_PROTOCOL_MAX_LENGTH)
        {
            parser->state = (byte == SERIAL_PROTOCOL_SOF0) ?
                            SERIAL_PARSER_WAIT_SOF1 : SERIAL_PARSER_WAIT_SOF0;
            return (byte == SERIAL_PROTOCOL_SOF0) ?
                   SERIAL_PROTOCOL_INPUT_CONSUMED : SERIAL_PROTOCOL_INPUT_TEXT;
        }
        parser->length = byte;
        parser->index = 0U;
        parser->state = SERIAL_PARSER_WAIT_DATA;
        return SERIAL_PROTOCOL_INPUT_CONSUMED;

    case SERIAL_PARSER_WAIT_DATA:
        parser->data[parser->index++] = byte;
        if (parser->index >= parser->length)
            parser->state = SERIAL_PARSER_WAIT_CRC;
        return SERIAL_PROTOCOL_INPUT_CONSUMED;

    case SERIAL_PARSER_WAIT_CRC:
    {
        uint8_t crc_data[SERIAL_PROTOCOL_MAX_LENGTH + 1U];
        crc_data[0] = parser->length;
        for (uint8_t i = 0U; i < parser->length; ++i)
            crc_data[1U + i] = parser->data[i];

        if (byte == SerialProtocol_Crc8(crc_data,
                                        (uint8_t)(parser->length + 1U)))
        {
            frame->cmd = parser->data[0];
            frame->seq = parser->data[1];
            frame->payload_length =
                (uint8_t)(parser->length - SERIAL_PROTOCOL_MIN_LENGTH);
            for (uint8_t i = 0U; i < frame->payload_length; ++i)
                frame->payload[i] = parser->data[2U + i];
            SerialProtocol_Init(parser);
            return SERIAL_PROTOCOL_INPUT_FRAME;
        }

        SerialProtocol_Init(parser);
        return SERIAL_PROTOCOL_INPUT_CONSUMED;
    }

    default:
        SerialProtocol_Init(parser);
        return SERIAL_PROTOCOL_INPUT_CONSUMED;
    }
}
