#include "stm32f10x.h"
#include "motor.h"
#include <stdio.h>
#include "range.h"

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

static Approach control;

static void send_drive(Drive drive) {
    char cmd[MOTOR_BUFFER];
    motor_frame(cmd, drive);
    for (char *p=cmd; *p; ++p) {
        while (!(USART3->SR & USART_SR_TXE)) {}
        USART3->DR=(uint8_t)*p;
    }
    while (!(USART3->SR & USART_SR_TC)) {}
}

static void report(void) {
    static const char *const names[]={
        "IDLE","WAIT","LEFT","RIGHT","FWD","FINAL","DONE","KEY STOP","RX ERROR",
        "INVALID","VISION TIMEOUT","TASK TIMEOUT","ALIGN TIMEOUT",
        "TARGET LOST","ENC ERROR","STALL","DIST LIMIT"
    };
    char line[112];
    int lock=target.state==TARGET_LOCKED;
    snprintf(line,sizeof line,"%s seq=%u %s ex=%d range=%d travel=%ld final=%ld mm\r\n",
             names[control.phase],frame.seq,lock ? "LOCK" :
             target.state==TARGET_HOLD ? "HOLD" : target.state==TARGET_NONE ? "NONE" : "INVALID",
             lock ? (int)target.last.cx-160 : 0,
             lock ? (int)(range_mm(target.last.cy)+0.5f) : -1,(long)control.mm,(long)control.final_mm);
    log_text(line);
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
    GPIOA->BSRR=1u<<8;
    GPIOA->CRH=(GPIOA->CRH & ~15u) | 8u; /* KEY1 PA8 pull-up */
    GPIOB->CRH=(GPIOB->CRH & ~(15u<<8)) | (11u<<8); /* PB10 TX */
    USART3->BRR=313;
    USART3->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART3_IRQn);
    send_drive(STOP);
    encoder_front_init();
    encoder_front_set_signs(-1,1);
    Drive sent=STOP;
    Phase fault=VISION_TIMEOUT;
    log_text("REACQUIRE-TEST 115200 KEY1 PA8 IDLE\r\n");
    for (;;) {
        uint32_t now=ms;
        Phase previous_fault=fault, previous=control.phase;
        const TargetManager *fresh=NULL;
        if (lost) {
            NVIC_DisableIRQ(USART3_IRQn);
            tail=head;
            lost=0;
            NVIC_EnableIRQ(USART3_IRQn);
            rx.used=0;
            rx.valid=0;
            fault=RX_ERROR;
            target_reset(&target);
        } else if (fault==IDLE && !vision_valid(&rx,now)) {
            rx.valid=0;
            fault=VISION_TIMEOUT;
            target_reset(&target);
        } else if (tail!=head && vision_feed(&rx,queue[tail++],now,&frame)) {
            target_update(&target,&frame);
            fresh=&target;
            fault=rx.valid ? IDLE : INVALID_FRAME;
        }
        unsigned down=(GPIOA->IDR & (1u<<8))==0;
        Drive drive=approach_step(&control,now,down,fault,fresh);
        if (drive!=sent) {
            send_drive(drive);
            sent=drive;
        }
        /* Motor output takes priority over USART1 diagnostics. */
        if (previous_fault!=fault && fault!=IDLE)
            log_text(fault==RX_ERROR ? "RX ERROR\r\n" :
                     fault==VISION_TIMEOUT ? "VISION TIMEOUT\r\n" : "INVALID FRAME\r\n");
        if (fresh || previous!=control.phase) report();
    }
}



