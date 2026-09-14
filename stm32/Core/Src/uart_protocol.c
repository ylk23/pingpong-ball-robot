#include "uart_protocol.h"
#include <string.h>
#include <stdlib.h>

/* 帧头定义 */
#define HEADER_STRING   "$BALL"
#define HEADER_LEN      5

void UART_Protocol_Init(UartParser_t *parser)
{
    memset(parser, 0, sizeof(UartParser_t));
    parser->state = PROTOCOL_IDLE;
    parser->header_index = 0;
    parser->buffer_index = 0;
    parser->last_recv_time = 0;
    parser->last_complete_time = 0;
}

void UART_Protocol_Reset(UartParser_t *parser)
{
    parser->state = PROTOCOL_IDLE;
    parser->header_index = 0;
    parser->buffer_index = 0;
}

/* 返回 true 表示本条消息已经完整接收 */
bool UART_Protocol_Feed(UartParser_t *parser, char byte, uint32_t tick_ms)
{
    parser->last_recv_time = tick_ms;

    switch (parser->state)
    {
    case PROTOCOL_IDLE:
        if (byte == '$') {
            parser->state = PROTOCOL_HEADER;
            parser->header_index = 1;   /* 匹配了 $ */
        }
        break;

    case PROTOCOL_HEADER:
        if (parser->header_index < HEADER_LEN) {
            if (byte == HEADER_STRING[parser->header_index]) {
                parser->header_index++;
                /* 帧头匹配完毕 */
                if (parser->header_index == HEADER_LEN) {
                    parser->state = PROTOCOL_DATA;
                    parser->buffer_index = 0;
                    memset(parser->buffer, 0, sizeof(parser->buffer));
                }
            } else {
                /* 匹配失败，重新等待帧头 */
                parser->state = PROTOCOL_IDLE;
                parser->header_index = 0;
            }
        }
        break;

    case PROTOCOL_DATA:
        if (byte == '\n') {
            /* 一条消息结束 */
            parser->buffer[parser->buffer_index] = '\0';
            parser->state = PROTOCOL_READY;
            parser->last_complete_time = tick_ms;
            return true;
        } else if (byte == '\r') {
            /* 忽略回车 */
            break;
        } else if (parser->buffer_index < sizeof(parser->buffer) - 1) {
            parser->buffer[parser->buffer_index++] = byte;
        }
        break;

    case PROTOCOL_READY:
        /* 有新数据来之前先别丢 */
        break;
    }

    return false;
}

static bool is_valid_range(const BallData_t *ball)
{
    if (ball->status > 1) return false;
    if (ball->cx >= IMG_WIDTH) return false;
    if (ball->cy >= IMG_HEIGHT) return false;
    if (ball->area > IMG_WIDTH * IMG_HEIGHT) return false;
    return true;
}

bool UART_Protocol_GetResult(UartParser_t *parser, BallData_t *out)
{
    if (parser->state != PROTOCOL_READY)
        return false;

    /* 解析: $BALL,status,cx,cy,area */
    int parsed = sscanf(parser->buffer, "%*[^,],%d,%d,%d,%d",
                        (int *)&out->status,
                        (int *)&out->cx,
                        (int *)&out->cy,
                        (int *)&out->area);

    if (parsed != 4) {
        parser->state = PROTOCOL_IDLE;
        return false;
    }

    out->valid = true;

    /* 数值范围校验 */
    if (!is_valid_range(out)) {
        out->valid = false;
        out->status = 0;
    }

    /* 准备接收下一条 */
    parser->state = PROTOCOL_IDLE;
    parser->header_index = 0;

    return out->valid;
}

bool UART_Protocol_IsTimeout(const UartParser_t *parser, uint32_t tick_ms)
{
    if (parser->last_complete_time == 0)
        return true;
    return (tick_ms - parser->last_complete_time) > COMM_TIMEOUT_MS;
}
