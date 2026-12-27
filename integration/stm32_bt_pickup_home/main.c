#include "stm32f10x.h"
#include "motor.h"
#include "range.h"
#include "continuous.h"
#include "status_led.h"
#include "pose2d.h"
#include "bt_cmd.h"
#include "fan.h"
#include "lift.h"
#include "ir_counter.h"
#include <math.h>
#include <stdio.h>

#define BT_BRR_115200     625u
#define BBOX_FLASH_ADDR   0x0800F800u
#define BBOX_MAGIC        0xB078u
#define BBOX_SLOTS        64u

typedef struct {
    uint16_t magic;
    uint16_t elapsed_ds;   /* Elapsed mission time in 0.1 s units */
    uint8_t  state;
    uint8_t  phase;
    uint8_t  home_reason;
    uint8_t  ir_round;
    uint16_t ir_total;
    int16_t  x_cm;
    int16_t  y_cm;
    int16_t  heading_deg;
} BlackboxRec;

_Static_assert(sizeof(BlackboxRec) == 16u, "BlackboxRec must be 16 bytes");

static volatile uint32_t ms;
static volatile uint8_t vq[256], v_head, v_tail, v_lost;
static volatile uint8_t bq[256], b_head, b_tail;
static volatile uint8_t fan_isr_ready = 0;
static volatile uint8_t ir_isr_ready = 0;
static volatile uint8_t ir_mask_lift_busy = 0;

static VisionRx rx;
static VisionFrame frame;
static Continuous session;
static StatusLed lamp;
static Pose2D pose;
static BtCmd bt_parser;
static FanCtrl fan;
static LiftCtrl lift;
static uint8_t beep_pulses_left = 0, beep_is_on = 0;
static uint32_t beep_edge_ms = 0;
static uint32_t bbox_start_ms = 0;
static uint8_t  bbox_next_slot = 0;

static const char *const k_phases[] = {
    "IDLE","WAIT","LEFT","RIGHT","FWD","FINAL","DONE","KEY_STOP","RX_ERR",
    "INVALID","VIS_TIMEOUT","TASK_TIMEOUT","ALIGN_TIMEOUT",
    "LOST","ENC_ERR","STALL","DIST_LIM"
};
static const char *const k_states[] = {
    "READY","DEPART","LOOK","RUN","SETTLE","SCAN","VERIFY",
    "H_PRE_T","H_TURN0","H_PRE_D","H_DRIVE","H_PRE_H","H_HEAD0",
    "H_PRE_U","H_LIFT","H_POST_U",
    "HOME_DONE","TIME_END","ABORT","IMU_ERR","SCAN_TO","HOME_TO"
};
_Static_assert(sizeof(k_states) / sizeof(k_states[0]) == HOME_TIMEOUT + 1, "states table mismatch");

void SysTick_Handler(void) {
    uint32_t t = ++ms;
    if (fan_isr_ready) {
        fan_step(&fan, t);
    }
    if (ir_isr_ready) {
        uint32_t idr_b = GPIOB->IDR;
        ir_counter_poll_1ms(t,
                            (uint8_t)((idr_b >> 1) & 1u), /* PB1: Sensor S4 pin 2 (SD4, next to IMU wire) */
                            (uint8_t)((idr_b >> 4) & 1u), /* PB4: PWM Servo #5 white signal pin */
                            ir_mask_lift_busy);
    }
}

static void fan_set_atomic(uint8_t on, uint32_t now) {
    __disable_irq();
    fan_set(&fan, on, now);
    __enable_irq();
}

static void fan_duty_atomic(uint8_t duty) {
    __disable_irq();
    fan_set_duty(&fan, duty);
    __enable_irq();
}

/* ---- Non-volatile Flash Black-Box Flight Recorder (0x0800F800, survives battery power-off!) ---- */
static void flash_unlock_hw(void) {
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
}

static void flash_lock_hw(void) {
    FLASH->CR |= FLASH_CR_LOCK;
}

static void flash_wait_busy(void) {
    uint32_t guard = 400000u;
    while ((FLASH->SR & FLASH_SR_BSY) && --guard) {}
}

static void bbox_begin_new_run(uint32_t now) {
    flash_unlock_hw();
    flash_wait_busy();
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = BBOX_FLASH_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    flash_wait_busy();
    FLASH->CR &= ~FLASH_CR_PER;
    flash_lock_hw();
    bbox_start_ms = now;
    bbox_next_slot = 0u;
}

static void bbox_append(uint32_t now, uint32_t ir_tot) {
    if (bbox_next_slot >= BBOX_SLOTS) return;
    volatile uint16_t *dst = (volatile uint16_t *)(BBOX_FLASH_ADDR + (uint32_t)bbox_next_slot * sizeof(BlackboxRec));
    if (dst[0] != 0xFFFFu) return;

    uint32_t dt_ds = (now - bbox_start_ms) / 100u;
    if (dt_ds > 65535u) dt_ds = 65535u;
    uint32_t ir_rnd = continuous_is_active(&session) ? continuous_round_balls(&session, ir_tot) : 0u;
    BlackboxRec rec = {
        .magic       = BBOX_MAGIC,
        .elapsed_ds  = (uint16_t)dt_ds,
        .state       = (uint8_t)session.state,
        .phase       = (uint8_t)session.ball.phase,
        .home_reason = (uint8_t)session.home_reason,
        .ir_round    = (uint8_t)(ir_rnd > 255u ? 255u : ir_rnd),
        .ir_total    = (uint16_t)(ir_tot > 65535u ? 65535u : ir_tot),
        .x_cm        = (int16_t)(pose.x_mm / 10.0f),
        .y_cm        = (int16_t)(pose.y_mm / 10.0f),
        .heading_deg = (int16_t)(pose.heading_deg),
    };
    const uint16_t *src = (const uint16_t *)&rec;
    flash_unlock_hw();
    flash_wait_busy();
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    for (unsigned i = 0; i < sizeof(BlackboxRec) / 2u; ++i) {
        FLASH->CR |= FLASH_CR_PG;
        dst[i] = src[i];
        flash_wait_busy();
        FLASH->CR &= ~FLASH_CR_PG;
    }
    flash_lock_hw();
    ++bbox_next_slot;
}

static unsigned bbox_count_saved(void) {
    const BlackboxRec *arr = (const BlackboxRec *)BBOX_FLASH_ADDR;
    unsigned n = 0;
    while (n < BBOX_SLOTS && arr[n].magic == BBOX_MAGIC) ++n;
    return n;
}

static void beep_hw_init(void) {
    GPIOB->BSRR = (1u << 21); /* PB5 LOW (OFF) */
    GPIOB->CRL = (GPIOB->CRL & ~(15u << 20)) | (3u << 20); /* PB5 Out_PP 50MHz */
}

static void beep_trigger(uint8_t count, uint32_t now) {
    if (!count) return;
    beep_pulses_left = count;
    beep_is_on = 1;
    beep_edge_ms = now;
    GPIOB->BSRR = (1u << 5);
}

static void beep_step(uint32_t now) {
    if (!beep_pulses_left) return;
    if ((uint32_t)(now - beep_edge_ms) >= 90u) {
        beep_edge_ms = now;
        if (beep_is_on) {
            beep_is_on = 0;
            GPIOB->BSRR = (1u << 21);
            --beep_pulses_left;
        } else {
            beep_is_on = 1;
            GPIOB->BSRR = (1u << 5);
        }
    }
}

void fan_hw_init(void) {
    GPIOB->BSRR = (1u << 16) | (1u << 25) | (1u << 19); /* PB0, PB9, PB3 LOW (OFF) */
    GPIOB->CRL = (GPIOB->CRL & ~(15u | (15u << 12))) | 3u | (3u << 12); /* PB0 & PB3 Out_PP 50MHz */
    GPIOB->CRH = (GPIOB->CRH & ~(15u << 4)) | (3u << 4);                /* PB9 Out_PP 50MHz */
}

void fan_hw_write(uint8_t high) {
    if (high) {
        GPIOB->BSRR = 1u | (1u << 9) | (1u << 3);
    } else {
        GPIOB->BSRR = (1u << 16) | (1u << 25) | (1u << 19);
    }
}

void lift_hw_init(void) {
    GPIOA->BSRR = (1u << 21) | (1u << 20); /* PA5 LOW, PA4 LOW */
    GPIOA->CRL = (GPIOA->CRL & ~(255u << 16)) | (0x33u << 16); /* PA4 & PA5 Out_PP 50MHz */
}

void lift_hw_write(uint8_t in1, uint8_t in2) {
    if (in1 && in2) {
        in1 = 0;
        in2 = 0;
    }
    if (!in1) GPIOA->BSRR = (1u << 21); /* PA5 LOW */
    if (!in2) GPIOA->BSRR = (1u << 20); /* PA4 LOW */
    if (in1)  GPIOA->BSRR = (1u << 5);  /* PA5 HIGH */
    if (in2)  GPIOA->BSRR = (1u << 4);  /* PA4 HIGH */
}

void ir_counter_init(void) {
    /* Dual-port IR input (both Input Pull-Up, polled at 1 kHz in SysTick with 4 ms digital filter):
       1) PB1 = Sensor S4 pin 2 (SD4, directly adjacent to IMU TX wire on S4)
       2) PB4 = PWM Servo port #5 white signal pin (standard 3-pin plug option!) */
    GPIOB->BSRR = (1u << 1) | (1u << 4);
    GPIOB->CRL = (GPIOB->CRL & ~((15u << 4) | (15u << 16))) | (8u << 4) | (8u << 16);
    ir_counter_reset_filter();
}

void USART3_IRQHandler(void) {
    uint32_t sr = USART3->SR;
    uint8_t data = (uint8_t)USART3->DR;
    uint8_t next = (uint8_t)(v_head + 1u);
    if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) || next == v_tail) {
        v_lost = 1;
    } else if (sr & USART_SR_RXNE) {
        vq[v_head] = data;
        v_head = next;
    }
}

void USART1_IRQHandler(void) {
    uint32_t sr = USART1->SR;
    uint8_t data = (uint8_t)USART1->DR;
    if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        return;
    }
    if (sr & USART_SR_RXNE) {
        uint8_t next = (uint8_t)(b_head + 1u);
        if (next != b_tail) {
            bq[b_head] = data;
            b_head = next;
        }
    }
}

static void log_text(const char *s) {
    USART1->BRR = BT_BRR_115200;
    for (const char *p = s; *p; ++p) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = (uint8_t)*p;
    }
    while (!(USART1->SR & USART_SR_TC)) {}

    USART1->CR1 &= ~(USART_CR1_RE | USART_CR1_RXNEIE);
    GPIOB->BSRR = (1u << 6);
    GPIOB->CRL = (GPIOB->CRL & ~(15u << 24)) | (3u << 24);
    AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
    GPIOA->CRH = (GPIOA->CRH & ~(15u << 4)) | (11u << 4);
    for (const char *p = s; *p; ++p) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = (uint8_t)*p;
    }
    while (!(USART1->SR & USART_SR_TC)) {}

    GPIOA->BSRR = (1u << 9);
    GPIOA->CRH = (GPIOA->CRH & ~(15u << 4)) | (3u << 4);
    AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_USART1_REMAP;
    GPIOB->CRL = (GPIOB->CRL & ~(15u << 24)) | (11u << 24);
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR1 |= (USART_CR1_RE | USART_CR1_RXNEIE);

    imu_uart_process(ms);
}

static void bbox_dump_all(void) {
    const BlackboxRec *arr = (const BlackboxRec *)BBOX_FLASH_ADDR;
    unsigned n = bbox_count_saved();
    char line[160];
    snprintf(line, sizeof line, "[BLACKBOX LOG: %u saved events]\r\n", n);
    log_text(line);
    for (unsigned i = 0; i < n; ++i) {
        const BlackboxRec *r = &arr[i];
        const char *st = (r->state <= HOME_TIMEOUT) ? k_states[r->state] : "?";
        const char *ph = (r->phase <= DIST_LIMIT)   ? k_phases[r->phase] : "?";
        snprintf(line, sizeof line,
                 "  #%02u t=%u.%us %s(%s) hr=%u ir=%u/%u(tot=%u) pos=(%d,%d)cm h=%ddeg\r\n",
                 i + 1u, (unsigned)(r->elapsed_ds / 10u), (unsigned)(r->elapsed_ds % 10u),
                 st, ph, (unsigned)r->home_reason,
                 (unsigned)r->ir_round, (unsigned)BALLS_PER_TRIP, (unsigned)r->ir_total,
                 (int)r->x_cm, (int)r->y_cm, (int)r->heading_deg);
        log_text(line);
    }
}

static void bbox_print_digest(void) {
    unsigned n = bbox_count_saved();
    if (!n) return;
    const BlackboxRec *arr = (const BlackboxRec *)BBOX_FLASH_ADDR;
    const BlackboxRec *last = &arr[n - 1u];
    unsigned max_ir = 0;
    for (unsigned i = 0; i < n; ++i) {
        if (arr[i].ir_total > max_ir) max_ir = arr[i].ir_total;
    }
    const char *st = (last->state <= HOME_TIMEOUT) ? k_states[last->state] : "?";
    const char *ph = (last->phase <= DIST_LIMIT)   ? k_phases[last->phase] : "?";
    char line[160];
    snprintf(line, sizeof line,
             "[LAST-RUN(%u ev, %u.%us): end=%s(%s) hr=%u max_ir=%u end_pos=(%d,%d)cm h=%ddeg | send $LOG! for full]\r\n",
             n, (unsigned)(last->elapsed_ds / 10u), (unsigned)(last->elapsed_ds % 10u),
             st, ph, (unsigned)last->home_reason, max_ir,
             (int)last->x_cm, (int)last->y_cm, (int)last->heading_deg);
    log_text(line);
}

static void update_led(uint32_t now) {
    imu_attitude_t imu;
    imu_diagnostics_t diag;
    imu_uart_diagnostics(&diag);
    int valid = imu_uart_get(now, IMU_MAX_AGE_MS, &imu);
    GPIOB->BSRR = led_step(&lamp, &session, now, &diag, valid) ? (1u << 29) : (1u << 13);
}

static void send_cmd_usart3(const char *cmd) {
    for (const char *p = cmd; *p; ++p) {
        while (!(USART3->SR & USART_SR_TXE)) {}
        USART3->DR = (uint8_t)*p;
    }
    while (!(USART3->SR & USART_SR_TC)) {}
}

static void send_drive_pwm(Drive drive, int turn_pwm) {
    char cmd[MOTOR_BUFFER];
    motor_frame_turn_pwm(cmd, drive, turn_pwm);
    send_cmd_usart3(cmd);
}

static void send_manual_wheels(BtEvent mev) {
    char cmd[MOTOR_BUFFER];
    switch (mev) {
    case BT_EVENT_MANUAL_FWD:
        motor_frame_wheels(cmd, MANUAL_FWD_SPEED, MANUAL_FWD_SPEED, MANUAL_FWD_SPEED, MANUAL_FWD_SPEED);
        break;
    case BT_EVENT_MANUAL_BACK:
        motor_frame_wheels(cmd, -MANUAL_BACK_SPEED, -MANUAL_BACK_SPEED, -MANUAL_BACK_SPEED, -MANUAL_BACK_SPEED);
        break;
    case BT_EVENT_MANUAL_LEFT:
        motor_frame_wheels(cmd, -MANUAL_TURN_SPEED, MANUAL_TURN_SPEED, -MANUAL_TURN_SPEED, MANUAL_TURN_SPEED);
        break;
    case BT_EVENT_MANUAL_RIGHT:
        motor_frame_wheels(cmd, MANUAL_TURN_SPEED, -MANUAL_TURN_SPEED, MANUAL_TURN_SPEED, -MANUAL_TURN_SPEED);
        break;
    case BT_EVENT_MANUAL_STRAFE_L:
        motor_frame_wheels(cmd, -MANUAL_STRAFE_SPEED, MANUAL_STRAFE_SPEED, MANUAL_STRAFE_SPEED, -MANUAL_STRAFE_SPEED);
        break;
    case BT_EVENT_MANUAL_STRAFE_R:
        motor_frame_wheels(cmd, MANUAL_STRAFE_SPEED, -MANUAL_STRAFE_SPEED, -MANUAL_STRAFE_SPEED, MANUAL_STRAFE_SPEED);
        break;
    default:
        motor_frame_wheels(cmd, 0, 0, 0, 0);
        break;
    }
    send_cmd_usart3(cmd);
}

static void report(uint32_t now, Phase link_fault, BtEvent manual_mode) {
    char line[224];
    imu_attitude_t imu;
    int imu_ok = pose.origin_latched && imu_uart_get(now, IMU_MAX_AGE_MS, &imu);
    int vis_ok = (link_fault == IDLE);
    int h10 = (int)(pose.heading_deg >= 0.0f ? pose.heading_deg * 10.0f + 0.5f
                                             : pose.heading_deg * 10.0f - 0.5f);
    int h_abs = h10 < 0 ? -h10 : h10;
    int px = (int)(pose.x_mm >= 0.0f ? pose.x_mm + 0.5f : pose.x_mm - 0.5f);
    int py = (int)(pose.y_mm >= 0.0f ? pose.y_mm + 0.5f : pose.y_mm - 0.5f);
    uint32_t ir_tot = ir_counter_total_get();
    uint32_t ir_rnd = continuous_is_active(&session)
                    ? continuous_round_balls(&session, ir_tot)
                    : ir_counter_session_get();
    uint32_t idr_b = GPIOB->IDR;
    unsigned s4_lvl  = (unsigned)((idr_b >> 1) & 1u);
    unsigned dj5_lvl = (unsigned)((idr_b >> 4) & 1u);
    const char *st_str = (manual_mode != BT_EVENT_NONE) ? "MANUAL" : k_states[session.state];
    const char *lstr = (lift.state == LIFT_ST_IDLE) ? "OFF" :
                       (lift.state == LIFT_ST_AUTO_RISE) ? "RISE" :
                       (lift.state == LIFT_ST_AUTO_HOLD) ? "HOLD" :
                       (lift.state == LIFT_ST_AUTO_FALL) ? "FALL" :
                       (lift.state == LIFT_ST_JOG_UP ||
                        (lift.state == LIFT_ST_DEADTIME && lift.next_after_deadtime == LIFT_ST_JOG_UP)) ? "UP" :
                       (lift.state == LIFT_ST_JOG_DOWN ||
                        (lift.state == LIFT_ST_DEADTIME && lift.next_after_deadtime == LIFT_ST_JOG_DOWN)) ? "DN" : "WAIT";
    snprintf(line, sizeof line,
             "%s %s vis=%s(%u) imu=%s scan=%d ir=%lu/%u(tot=%lu,S4=%u,DJ5=%u) | x=%d y=%d h=%s%d.%d | fan=%u(%u%%) lift=%s\r\n",
             st_str, k_phases[session.ball.phase],
             vis_ok ? "OK" : "WAIT", (unsigned)frame.seq,
             imu_ok ? "OK" : "WAIT",
             (int)session.scan.degrees,
             (unsigned long)ir_rnd, (unsigned)BALLS_PER_TRIP, (unsigned long)ir_tot, s4_lvl, dj5_lvl,
             px, py, (h10 < 0 ? "-" : ""), h_abs / 10, h_abs % 10,
             (unsigned)fan.running, (unsigned)fan.duty_pct, lstr);
    log_text(line);
}

int main(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    fan_hw_init();
    lift_hw_init();
    beep_hw_init();
    fan_init(&fan);
    lift_init(&lift);

    /* PA9 idle HIGH Out_PP; PA8 KEY1 pull-up; PA10 USB_RX pull-up */
    GPIOA->BSRR = (1u << 10) | (1u << 9) | (1u << 8);
    GPIOA->CRH = (GPIOA->CRH & ~(15u << 8)) | (8u << 8);
    GPIOA->CRH = (GPIOA->CRH & ~(15u << 4)) | (3u << 4);
    GPIOA->CRH = (GPIOA->CRH & ~15u) | 8u;

    /* Disable JTAG FIRST so PB3 & PB4 are pure GPIOs (PB4 = DJ5 IR option!) */
    AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_USART1_REMAP;

    /* PB6 AF_PP TX, PB7 IPU RX; PB13 NLED OFF; PB11 USART3 RX IPU; PB10 USART3 TX AF_PP */
    GPIOB->BSRR = (1u << 6) | (1u << 7) | (1u << 11) | (1u << 13);
    GPIOB->CRL = (GPIOB->CRL & ~(255u << 24)) | (0x8Bu << 24);
    GPIOB->CRH = (GPIOB->CRH & ~(15u << 20)) | (3u << 20);
    GPIOB->CRH = (GPIOB->CRH & ~(15u << 12)) | (8u << 12);
    GPIOB->CRH = (GPIOB->CRH & ~(15u << 8))  | (11u << 8);

    USART1->BRR = BT_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);

    USART3->BRR = 313;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART3_IRQn);

    ir_counter_init();
    SysTick_Config(72000);
    fan_isr_ready = 1u;
    ir_isr_ready  = 1u;

    send_drive_pwm(STOP, TURN_SPEED);
    imu_uart_init();
    encoder_front_init();
    encoder_front_set_signs(-1, 1);
    pose2d_init(&pose);
    bt_cmd_init(&bt_parser);

    Drive sent = STOP;
    int sent_turn_pwm = TURN_SPEED;
    BtEvent manual_mode = BT_EVENT_NONE;
    uint32_t turn_begin_ms = 0;
    uint32_t turn_check_ms = 0;
    float turn_check_heading = 0.0f;
    int turn_boost = 0;
    Phase fault = VISION_TIMEOUT;
    uint32_t last_pose_ms = 0;
    uint32_t last_report_ms = 0;
    uint32_t last_bbox_digest_ms = 0;
    uint32_t last_drive_tx_ms = 0;
    uint32_t last_good_vision_ms = 0;
    uint8_t  have_good_vision = 0;
    uint32_t prev_ir_tot = 0;
    uint8_t  bbox_active_run = 0;

    log_text("BT-PICKUP-V9 READY (10-BALL TRIP, DPAD=MOVE, BTN1=START@HERE, BTN2=STOP, BTN3=HOME, BTN4=LIFT)\r\n");
    bbox_dump_all();

    for (;;) {
        uint32_t now = ms;
        imu_uart_process(now);
        if ((uint32_t)(now - last_pose_ms) >= 10u) {
            last_pose_ms = now;
            pose2d_update(&pose, now);
        }

        BtEvent bt_ev = BT_EVENT_NONE;
        while (b_tail != b_head) {
            BtEvent ev = bt_cmd_feed(&bt_parser, bq[b_tail++], now);
            if (ev == BT_EVENT_NONE) continue;

            if (ev == BT_EVENT_STOP) {
                bt_ev = BT_EVENT_STOP;
                manual_mode = BT_EVENT_NONE;
                fan_set_atomic(0, now);
                lift_stop(&lift);
                send_drive_pwm(STOP, TURN_SPEED);
                sent = STOP;
                last_drive_tx_ms = now;
                break;
            } else if (ev >= BT_EVENT_MANUAL_FWD && ev <= BT_EVENT_MANUAL_STRAFE_R) {
                /* Manual D-pad: immediately abort any auto mission, cut fan & lift, drive wheels! */
                bt_ev = ev;
                manual_mode = ev;
                fan_set_atomic(0, now);
                lift_stop(&lift);
                send_manual_wheels(ev);
                sent = STOP;
                last_drive_tx_ms = now;
            } else if (ev == BT_EVENT_LIFT_AUTO) {
                /* Button #4: stop wheels & fan, run Rise(22s) -> Hold(10s) -> Auto Fall(27s)! */
                bt_ev = BT_EVENT_LIFT_AUTO;
                manual_mode = BT_EVENT_NONE;
                fan_set_atomic(0, now);
                send_drive_pwm(STOP, TURN_SPEED);
                sent = STOP;
                last_drive_tx_ms = now;
                if (lift_is_busy(&lift)) {
                    lift_stop(&lift);
                    beep_trigger(2u, now);
                    log_text("[BT BTN4 LIFT -> STOP]\r\n");
                } else {
                    lift_start_auto_cycle(&lift, now);
                    beep_trigger(1u, now);
                    log_text("[BT BTN4 LIFT AUTO: RISE 22s -> HOLD 10s -> FALL 27s]\r\n");
                }
            } else if (ev == BT_EVENT_START) {
                manual_mode = BT_EVENT_NONE;
                if (bt_ev != BT_EVENT_STOP) bt_ev = BT_EVENT_START;
            } else if (ev == BT_EVENT_GO_HOME) {
                manual_mode = BT_EVENT_NONE;
                if (bt_ev != BT_EVENT_STOP) {
                    bt_ev = BT_EVENT_GO_HOME;
                    fan_set_atomic(0, now);
                    lift_stop(&lift);
                    beep_trigger(1u, now);
                }
            } else if (ev == BT_EVENT_DUMP_LOG) {
                bbox_dump_all();
            } else if (ev == BT_EVENT_FAN_DUTY_DOWN || ev == BT_EVENT_FAN_DUTY_UP) {
                int nd = (int)fan.duty_pct + (ev == BT_EVENT_FAN_DUTY_UP ? (int)FAN_PWM_DUTY_STEP : -(int)FAN_PWM_DUTY_STEP);
                uint8_t clamped = (nd < (int)FAN_PWM_DUTY_MIN) ? FAN_PWM_DUTY_MIN :
                                  (nd > (int)FAN_PWM_DUTY_MAX) ? FAN_PWM_DUTY_MAX : (uint8_t)nd;
                uint8_t hit_lim = (clamped == fan.duty_pct);
                fan_duty_atomic(clamped);
                beep_trigger(hit_lim ? 3u : 1u, now);
                char dmsg[64];
                snprintf(dmsg, sizeof dmsg, "[BT FAN DUTY -> %u%%]\r\n", (unsigned)fan.duty_pct);
                log_text(dmsg);
            } else if (ev == BT_EVENT_LIFT_TOGGLE) {
                if (!continuous_is_active(&session)) {
                    lift_btn_toggle(&lift, now);
                    beep_trigger(lift.state == LIFT_ST_IDLE ? 2u : 1u, now);
                } else {
                    lift_stop(&lift);
                }
            } else if (ev == BT_EVENT_FAN_ON && !continuous_is_active(&session)) {
                fan_set_atomic(1, now);
                log_text("[BT FAN ON]\r\n");
            } else if (ev == BT_EVENT_FAN_OFF) {
                fan_set_atomic(0, now);
                log_text("[BT FAN OFF]\r\n");
            } else if (ev == BT_EVENT_FAN_TEST && !continuous_is_active(&session)) {
                __disable_irq();
                fan_pulse(&fan, FAN_TEST_PULSE_MS, now);
                __enable_irq();
                log_text("[BT FAN PULSE 1.5s]\r\n");
            } else if (ev == BT_EVENT_LIFT_UP && !continuous_is_active(&session)) {
                lift_jog_up(&lift, now);
                log_text("[BT LIFT UP]\r\n");
            } else if (ev == BT_EVENT_LIFT_DOWN && !continuous_is_active(&session)) {
                lift_jog_down(&lift, now);
                log_text("[BT LIFT DOWN]\r\n");
            } else if (ev == BT_EVENT_LIFT_STOP) {
                lift_stop(&lift);
                log_text("[BT LIFT STOP]\r\n");
            }
        }

        int was_active = continuous_is_active(&session);
        SessionState old_state = session.state;
        Phase prev_phase = session.ball.phase;
        const VisionFrame *fresh = NULL;

        if (v_lost) {
            NVIC_DisableIRQ(USART3_IRQn);
            v_tail = v_head;
            v_lost = 0;
            NVIC_EnableIRQ(USART3_IRQn);
            rx.used = 0;
        }
        while (v_tail != v_head) {
            if (vision_feed(&rx, vq[v_tail++], now, &frame)) {
                if (rx.valid) {
                    fresh = &frame;
                    have_good_vision = 1u;
                    last_good_vision_ms = now;
                    fault = IDLE;
                    break;
                } else if (!have_good_vision) {
                    fault = INVALID_FRAME;
                }
            }
        }
        if (have_good_vision && (uint32_t)(now - last_good_vision_ms) >= 3500u) {
            rx.valid = 0;
            fault = VISION_TIMEOUT;
        }

        unsigned key_down = (GPIOA->IDR & (1u << 8)) == 0;
        if (key_down) {
            if (manual_mode != BT_EVENT_NONE) {
                manual_mode = BT_EVENT_NONE;
                send_drive_pwm(STOP, TURN_SPEED);
                sent = STOP;
            }
            if (was_active) fan_set_atomic(0, now);
            if (lift.state != LIFT_ST_IDLE) lift_stop(&lift);
        }

        lift_step(&lift, now);
        ir_mask_lift_busy = (uint8_t)(lift_is_busy(&lift) ? 1u : 0u);

        /* Audible 1-beep confirmation every time IR counter (S4/PB1 or DJ5/PB4) counts a ball! */
        uint32_t cur_ir_tot = ir_counter_total_get();
        int ir_incremented = (cur_ir_tot != prev_ir_tot);
        if (ir_incremented) {
            prev_ir_tot = cur_ir_tot;
            if (!beep_pulses_left) beep_trigger(1u, now);
        }

        Drive drive = continuous_step(&session, now, key_down, bt_ev, fault,
                                      fresh, &pose, cur_ir_tot, &lift);

        int now_active = continuous_is_active(&session);

        /* Flash Black-Box recording: erase once on mission start while stationary, log transitions & IR counts */
        if (!was_active && now_active) {
            bbox_begin_new_run(now);
            bbox_active_run = 1u;
            bbox_append(now, cur_ir_tot);
        } else if (bbox_active_run) {
            if (old_state != session.state || ir_incremented) {
                bbox_append(now, cur_ir_tot);
            }
            if (!now_active) {
                bbox_active_run = 0u;
            }
        }

        if (manual_mode != BT_EVENT_NONE) {
            pose.driving_forward = (manual_mode == BT_EVENT_MANUAL_FWD) ? 1u : 0u;
            pose.in_place_turn   = (manual_mode == BT_EVENT_MANUAL_LEFT ||
                                    manual_mode == BT_EVENT_MANUAL_RIGHT) ? 1u : 0u;
        } else {
            pose.driving_forward = (drive == FORWARD) ? 1u : 0u;
            pose.in_place_turn   = (drive == LEFT || drive == RIGHT) ? 1u : 0u;
        }

        if (old_state != SCAN && session.state == SCAN) {
            beep_trigger(2u, now);
        } else if (!(old_state >= HOME_PRE_TURN && old_state <= HOME_POST_UNLOAD) &&
                   session.state == HOME_PRE_TURN && bt_ev != BT_EVENT_GO_HOME) {
            beep_trigger(3u, now);
        }

        if (!was_active && now_active) {
            ir_counter_session_clear();
        } else if (old_state != DEPART_FWD && session.state == DEPART_FWD) {
            ir_counter_session_clear();
        }

        /* Impeller control: ON continuously during pickup/search, STRICTLY OFF during HOME_* and manual/idle! */
        if (now_active && manual_mode == BT_EVENT_NONE) {
            int want_fan = continuous_should_run_fan(&session);
            if (want_fan && !fan.running) {
                fan_set_atomic(1, now);
            } else if (!want_fan && fan.running) {
                fan_set_atomic(0, now);
            }
        } else if (was_active && fan.running) {
            fan_set_atomic(0, now);
        }

        lift_step(&lift, now);
        ir_mask_lift_busy = (uint8_t)(lift_is_busy(&lift) ? 1u : 0u);
        beep_step(now);

        if (manual_mode != BT_EVENT_NONE) {
            turn_boost = 0;
            if ((uint32_t)(now - last_drive_tx_ms) >= 500u) {
                send_manual_wheels(manual_mode);
                last_drive_tx_ms = now;
            }
        } else {
            int active_turn_pwm = TURN_SPEED;
            if (drive == LEFT || drive == RIGHT) {
                int fine_aim = 0;
                if (session.state == HOME_TURN_HEADING) {
                    float rem0 = pose2d_wrap180(0.0f - pose.heading_deg);
                    if (rem0 < 0.0f) rem0 = -rem0;
                    if (rem0 < 25.0f) fine_aim = 1;
                } else if (session.state == HOME_TURN_ORIGIN) {
                    float aim = atan2f(-pose.y_mm, -pose.x_mm) * 57.2957795f;
                    float rem = pose2d_wrap180(aim - pose.heading_deg);
                    if (rem < 0.0f) rem = -rem;
                    if (rem < 25.0f) fine_aim = 1;
                }
                int base_pwm  = fine_aim ? TURN_FINE_SPEED : TURN_SPEED;
                int kick_pwm  = fine_aim ? TURN_FINE_KICK  : TURN_KICK_SPEED;
                uint32_t kms  = fine_aim ? TURN_FINE_KICK_MS : TURN_KICK_MS;

                if (sent != drive) {
                    turn_begin_ms = now;
                    turn_check_ms = now;
                    turn_check_heading = pose.heading_deg;
                    turn_boost = 0;
                } else if ((uint32_t)(now - turn_check_ms) >= 300u) {
                    float moved = pose.heading_deg - turn_check_heading;
                    if (moved < 0.0f) moved = -moved;
                    if (moved < (fine_aim ? 1.2f : 2.5f) && (base_pwm + turn_boost) < TURN_BOOST_MAX) {
                        turn_boost += 12;
                    }
                    turn_check_ms = now;
                    turn_check_heading = pose.heading_deg;
                }
                if ((uint32_t)(now - turn_begin_ms) < kms && (base_pwm + turn_boost) < kick_pwm) {
                    active_turn_pwm = kick_pwm;
                } else {
                    active_turn_pwm = base_pwm + turn_boost;
                    if (active_turn_pwm > TURN_BOOST_MAX) active_turn_pwm = TURN_BOOST_MAX;
                }
            } else {
                turn_boost = 0;
            }

            if (drive != sent || ((drive == LEFT || drive == RIGHT) && active_turn_pwm != sent_turn_pwm)) {
                send_drive_pwm(drive, active_turn_pwm);
                sent = drive;
                sent_turn_pwm = active_turn_pwm;
                last_drive_tx_ms = now;
                if (session.state == SETTLE || session.state == VERIFY_BALL ||
                    session.state == HOME_PRE_TURN || session.state == HOME_PRE_DRIVE ||
                    session.state == HOME_PRE_HEADING || session.state == HOME_PRE_UNLOAD ||
                    session.state == HOME_POST_UNLOAD) {
                    session.stopped = ms;
                }
            } else if (drive != STOP && (uint32_t)(now - last_drive_tx_ms) >= 500u) {
                send_drive_pwm(drive, active_turn_pwm);
                last_drive_tx_ms = now;
            }
        }
        update_led(now);

        if (bt_ev == BT_EVENT_START) {
            if (continuous_is_active(&session)) {
                beep_trigger(1u, now);
                log_text("[BT BTN1 START OK -> ORIGIN=(0,0,0) & DEPART 400mm]\r\n");
            } else if (fault != IDLE) {
                beep_trigger(4u, now);
                log_text("[BT BTN1 BLOCKED: OpenMV vision not ready!]\r\n");
            } else {
                beep_trigger(5u, now);
                log_text("[BT BTN1 BLOCKED: IMU not ready!]\r\n");
            }
        } else if (bt_ev == BT_EVENT_GO_HOME) {
            log_text("[BT BTN3 STOP & GO HOME]\r\n");
        }

        if (old_state != session.state || prev_phase != session.ball.phase ||
            (uint32_t)(now - last_report_ms) >= 500u) {
            last_report_ms = now;
            report(now, fault, manual_mode);
        }

        /* Periodically emit 1-line Flash Blackbox digest when idle so USB inspection after battery power-off sees last run immediately */
        if (!now_active && manual_mode == BT_EVENT_NONE &&
            (uint32_t)(now - last_bbox_digest_ms) >= 3000u) {
            last_bbox_digest_ms = now;
            bbox_print_digest();
        }
    }
}
