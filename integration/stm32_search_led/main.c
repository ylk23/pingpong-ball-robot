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

#include "continuous.h"

static Continuous session;
#include "status_led.h"
static StatusLed lamp;

static void update_led(uint32_t now) {
    imu_attitude_t imu;
    imu_diagnostics_t diag;
    imu_uart_diagnostics(&diag);
    int valid=imu_uart_get(now,IMU_MAX_AGE_MS,&imu);
    /* NLED PB13 active low; BSRR does not touch PB10/PB11. */
    GPIOB->BSRR=led_step(&lamp,&session,now,&diag,valid) ? (1u<<29) : (1u<<13);
}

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
    static const char *const states[]={"READY","LOOK","RUN","SETTLE","EMPTY END","COUNT END","TIME END","ABORT","SCAN","VERIFY","IMU ERROR","SEARCH TIMEOUT"};
    char line[144];
    int lock=session.target.state==TARGET_LOCKED;
    snprintf(line,sizeof line,"%s n=%u scan=%d %s seq=%u %s ex=%d range=%d travel=%ld final=%ld mm\r\n",
             states[session.state],session.completed,(int)session.scan.degrees,names[session.ball.phase],frame.seq,lock ? "LOCK" :
             session.target.state==TARGET_HOLD ? "HOLD" : session.target.state==TARGET_NONE ? "NONE" : "INVALID",
             lock ? (int)session.target.last.cx-160 : 0,
             lock ? (int)(range_mm(session.target.last.cy)+0.5f) : -1,(long)session.ball.mm,(long)session.ball.final_mm);
    log_text(line);
}
int main(void) {
    /* Repository SystemInit: 72 MHz core/APB2, 36 MHz APB1. */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    GPIOA->CRH=(GPIOA->CRH & ~(15u<<4)) | (11u<<4); /* PA9 TX */
    GPIOB->BSRR=1u<<13;
    GPIOB->CRH=(GPIOB->CRH & ~(15u<<20)) | (3u<<20);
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
    imu_uart_init();
    encoder_front_init();
    encoder_front_set_signs(-1,1);
    Drive sent=STOP;
    Phase fault=VISION_TIMEOUT;
    log_text("SEARCH-TEST 115200 KEY1 PA8 IDLE\r\n");
    for (;;) {
        uint32_t now=ms;
        imu_uart_process(now);
        SessionState old=session.state;
        Phase previous_fault=fault, previous=session.ball.phase;
        const VisionFrame *fresh=NULL;
        if (lost) {
            NVIC_DisableIRQ(USART3_IRQn);
            tail=head;
            lost=0;
            NVIC_EnableIRQ(USART3_IRQn);
            rx.used=0;
            rx.valid=0;
            fault=RX_ERROR;

        } else if (fault==IDLE && !vision_valid(&rx,now)) {
            rx.valid=0;
            fault=VISION_TIMEOUT;

        } else if (tail!=head && vision_feed(&rx,queue[tail++],now,&frame)) {

            fresh=&frame;
            fault=rx.valid ? IDLE : INVALID_FRAME;
        }
        unsigned down=(GPIOA->IDR & (1u<<8))==0;
        Drive drive=continuous_step(&session,now,down,fault,fresh);
        if (drive!=sent) {
            send_drive(drive);
            sent=drive;
            if (session.state==SETTLE || session.state==VERIFY_BALL) session.stopped=ms;
        }
        update_led(now);
        /* Motor output takes priority over USART1 diagnostics. */
        if (previous_fault!=fault && fault!=IDLE)
            log_text(fault==RX_ERROR ? "RX ERROR\r\n" :
                     fault==VISION_TIMEOUT ? "VISION TIMEOUT\r\n" : "INVALID FRAME\r\n");
        if (old!=session.state || fresh || previous!=session.ball.phase) report();
    }
}






