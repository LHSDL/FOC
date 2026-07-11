#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <stdint.h>

#define SERIAL_PROTOCOL_SOF0          0xAAU
#define SERIAL_PROTOCOL_SOF1          0x55U
#define SERIAL_PROTOCOL_MAX_PAYLOAD   16U
#define SERIAL_PROTOCOL_MIN_LENGTH    2U
#define SERIAL_PROTOCOL_MAX_LENGTH    \
    (SERIAL_PROTOCOL_MIN_LENGTH + SERIAL_PROTOCOL_MAX_PAYLOAD)

#define SERIAL_CMD_PING               0x01U
#define SERIAL_CMD_ENABLE             0x02U
#define SERIAL_CMD_VELOCITY           0x03U
#define SERIAL_CMD_ESTOP              0x04U
#define SERIAL_CMD_CLEAR_FAULT        0x05U
#define SERIAL_CMD_GET_STATUS         0x06U
#define SERIAL_CMD_ALIGN              0x07U
#define SERIAL_CMD_ACK                0x80U
#define SERIAL_CMD_STATUS             0x81U

typedef struct
{
    uint8_t cmd;
    uint8_t seq;
    uint8_t payload_length;
    uint8_t payload[SERIAL_PROTOCOL_MAX_PAYLOAD];
} SerialProtocolFrame;

typedef enum
{
    SERIAL_PROTOCOL_INPUT_TEXT = 0,
    SERIAL_PROTOCOL_INPUT_CONSUMED,
    SERIAL_PROTOCOL_INPUT_FRAME
} SerialProtocolFeedResult;

typedef struct
{
    uint8_t state;
    uint8_t length;
    uint8_t index;
    uint8_t data[SERIAL_PROTOCOL_MAX_LENGTH];
} SerialProtocolParser;

void SerialProtocol_Init(SerialProtocolParser *parser);
uint8_t SerialProtocol_Crc8(const uint8_t *data, uint8_t length);
uint8_t SerialProtocol_Build(uint8_t cmd, uint8_t seq, const uint8_t *payload,
                             uint8_t payload_length, uint8_t *output,
                             uint8_t output_capacity);
SerialProtocolFeedResult SerialProtocol_Feed(SerialProtocolParser *parser,
                                             uint8_t byte,
                                             SerialProtocolFrame *frame);

#endif
