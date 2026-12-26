#include "stm32f10x.h"
#include "target_manager.h"
#include <stdio.h>

static volatile uint32_t ms;
static volatile uint8_t queue[256], head, tail;
static volatile uint8_t lost;
static VisionRx rx;
static VisionFrame frame;

void SysTick_Handler(void) { ++ms; }

void USART3_IRQHandler(void) {
    uint32_t sr = USART3->SR;
    uint8_t data = USART3->DR;
    uint8_t next = head+1;
    if ((sr & (USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)) || next==tail) {
        lost=1;
    } else if (sr & USART_SR_RXNE) {
        queue[head]=data;
        head=next;
    }
}

static void log_text(const char *s) {
    while (*s) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR=(uint8_t)*s++;
    }
}

static TargetManager target;

static void show(void) {
    char text[112];
    const Ball *b=&target.last;
    if (target.state==TARGET_LOCKED) {
        snprintf(text,sizeof text,"seq=%u status=%02X N=%u LOCK cx=%u cy=%u color=%u ex=%+d\r\n",
                 frame.seq,frame.status,frame.count,b->cx,b->cy,b->color,(int)b->cx-160);
    } else {
        const char *state=target.state==TARGET_HOLD ? "HOLD" :
                          target.state==TARGET_INVALID ? "INVALID" : "NONE";
        snprintf(text,sizeof text,"seq=%u status=%02X N=%u %s miss=%u\r\n",
                 frame.seq,frame.status,frame.count,state,target.misses);
    }
    log_text(text);
}
int main(void) {
    /* Repository SystemInit: 72 MHz core/APB2, 36 MHz APB1. */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    GPIOA->CRH=(GPIOA->CRH & ~(15u<<4)) | (11u<<4); /* PA9 TX */
    GPIOB->BSRR=1u<<11;
    GPIOB->CRH=(GPIOB->CRH & ~(15u<<12)) | (8u<<12); /* PB11 RX pull-up */
    USART1->BRR=625;
    USART1->CR1=USART_CR1_UE|USART_CR1_TE;
    SysTick_Config(72000);
    USART3->BRR=313;
    USART3->CR1=USART_CR1_UE|USART_CR1_RE|USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART3_IRQn);
    log_text("TARGET-STATIC 115200 320x240\r\n");
    uint8_t timeout_reported=0;
    for (;;) {
        if (lost) {
            NVIC_DisableIRQ(USART3_IRQn);
            tail=head;
            lost=0;
            NVIC_EnableIRQ(USART3_IRQn);
            rx.used=0;
            rx.valid=0;
            target_reset(&target);
            log_text("RX ERROR\r\n");
        }
        if (tail!=head) {
            uint8_t v=queue[tail++];
            if (vision_feed(&rx,v,ms,&frame)) {
                target_update(&target,&frame);
                show();
                if (rx.valid) timeout_reported=0;
            }
        }
        if (!timeout_reported && ms-rx.last_ms>=VISION_TIMEOUT_MS) {
            rx.valid=0;
            target_reset(&target);
            timeout_reported=1;
            log_text("VISION TIMEOUT\r\n");
        }
    }
}

