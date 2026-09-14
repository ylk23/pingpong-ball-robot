#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* 协议配置 - 与 protocol/uart_protocol.md 保持一致 */
#define UART_BAUDRATE       115200
#define UART_DATA_BITS      8
#define UART_PARITY         'N'
#define UART_STOP_BITS      1

#define SEND_INTERVAL_MS    100     /* OpenMV 发送周期 */
#define COMM_TIMEOUT_MS     300     /* 通信超时阈值 */

#define IMG_WIDTH           320     /* 图像宽度 */
#define IMG_HEIGHT          240     /* 图像高度 */

/* 解析结果 */
typedef struct {
    bool    valid;      /* 是否为完整有效消息 */
    uint8_t status;     /* 0=无球, 1=有球 */
    uint16_t cx;        /* 球心横坐标 */
    uint16_t cy;        /* 球心纵坐标 */
    uint16_t area;      /* 像素面积 */
} BallData_t;

/* 协议状态 */
typedef enum {
    PROTOCOL_IDLE = 0,          /* 等待帧头 $ */
    PROTOCOL_HEADER,            /* 正在匹配 BALL */
    PROTOCOL_DATA,              /* 正在接收数据字段 */
    PROTOCOL_READY              /* 一条完整消息就绪 */
} ProtocolState_t;

/* 协议解析器 */
typedef struct {
    ProtocolState_t state;
    uint8_t header_index;       /* 帧头匹配进度 */
    char    buffer[64];         /* 接收缓冲区 */
    uint8_t buffer_index;
    uint32_t last_recv_time;    /* 最后收到字节的时间戳(ms) */
    uint32_t last_complete_time;/* 最后一条完整消息的时间戳(ms) */
} UartParser_t;

/* API */
void    UART_Protocol_Init(UartParser_t *parser);
void    UART_Protocol_Reset(UartParser_t *parser);
bool    UART_Protocol_Feed(UartParser_t *parser, char byte, uint32_t tick_ms);
bool    UART_Protocol_GetResult(UartParser_t *parser, BallData_t *out);
bool    UART_Protocol_IsTimeout(const UartParser_t *parser, uint32_t tick_ms);

#endif /* UART_PROTOCOL_H */
