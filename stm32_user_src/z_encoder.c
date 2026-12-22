#include "z_encoder.h"
#include "z_delay.h"
#include "z_timer.h"
#include "z_usart.h"
#include "z_main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static u16 enc_prev_lf = 0;
static u16 enc_prev_rf = 0;
static s32 enc_acc_lf  = 0;
static s32 enc_acc_rf  = 0;

static s32 enc_cpr     = ENC_DEFAULT_CPR;
static int enc_sign_lf = ENC_DEFAULT_SIGN_LF;
static int enc_sign_rf = ENC_DEFAULT_SIGN_RF;

static u8  fwd_running    = 0;
static s32 fwd_target_mm  = 0;
static int fwd_cruise_spd = ENC_FWD_DEFAULT_SPEED;
static u32 fwd_start_ms   = 0;
static u32 fwd_timeout_ms = 0;
static u32 fwd_last_ms    = 0;
static u32 fwd_last_tx_ms = 0;
static int fwd_last_l     = 0;
static int fwd_last_r     = 0;

static char enc_tx_buf[128];

static s32 iabs32(s32 v) {
    return (v < 0) ? -v : v;
}

static int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void tim_encoder_config(TIM_TypeDef *TIMx) {
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef ic;

    TIM_Cmd(TIMx, DISABLE);
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = 0;
    tb.TIM_Period = 0xFFFF;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIMx, &tb);

    TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_ICStructInit(&ic);
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 6;
    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(TIMx, &ic);
    ic.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(TIMx, &ic);

    TIM_ClearFlag(TIMx, TIM_FLAG_Update);
    TIM_SetCounter(TIMx, 0);
    TIM_Cmd(TIMx, ENABLE);
}

void setup_encoder(void) {
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    /* LF: PA0/PA1 (TIM2_CH1/CH2), RF: PA6/PA7 (TIM3_CH1/CH2).
     * Match KPZ32_pose_left_1m.hex: GPIO_Mode_IN_FLOATING. */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    tim_encoder_config(TIM2);
    tim_encoder_config(TIM3);

    enc_prev_lf = TIM_GetCounter(TIM2);
    enc_prev_rf = TIM_GetCounter(TIM3);
    enc_acc_lf = 0;
    enc_acc_rf = 0;
    fwd_running = 0;
}

void encoder_poll(void) {
    u16 cur_lf = TIM_GetCounter(TIM2);
    u16 cur_rf = TIM_GetCounter(TIM3);
    s16 d_lf = (s16)(cur_lf - enc_prev_lf);
    s16 d_rf = (s16)(cur_rf - enc_prev_rf);

    enc_prev_lf = cur_lf;
    enc_prev_rf = cur_rf;
    enc_acc_lf += (s32)d_lf * enc_sign_lf;
    enc_acc_rf += (s32)d_rf * enc_sign_rf;
}

void encoder_zero(void) {
    encoder_poll();
    enc_acc_lf = 0;
    enc_acc_rf = 0;
}

void encoder_set_cal(s32 cpr, int sign_lf, int sign_rf) {
    if (cpr >= 100 && cpr <= 100000) {
        enc_cpr = cpr;
    }
    if (sign_lf == 1 || sign_lf == -1) {
        enc_sign_lf = sign_lf;
    }
    if (sign_rf == 1 || sign_rf == -1) {
        enc_sign_rf = sign_rf;
    }
}

s32 encoder_get_lf(void) {
    return enc_acc_lf;
}

s32 encoder_get_rf(void) {
    return enc_acc_rf;
}

static s32 counts_to_mm(s32 counts) {
    long long num;
    long long den;
    if (enc_cpr <= 0) return 0;
    num = (long long)counts * ENC_WHEEL_CIRC_UM;
    den = (long long)enc_cpr * 1000LL;
    if (num >= 0) {
        return (s32)((num + den / 2) / den);
    }
    return (s32)((num - den / 2) / den);
}

s32 encoder_dist_mm(void) {
    s32 lf = enc_acc_lf;
    s32 rf = enc_acc_rf;
    s32 alf = iabs32(lf);
    s32 arf = iabs32(rf);
    s32 eff;

    /* Single-encoder fallback if one channel is disconnected / stalled */
    if (alf > 80 && arf < 10) {
        eff = lf;
    } else if (arf > 80 && alf < 10) {
        eff = rf;
    } else {
        eff = (lf + rf) / 2;
    }
    return counts_to_mm(eff);
}

void encoder_report(void) {
    encoder_poll();
    sprintf(enc_tx_buf, "$ENC lf=%ld rf=%ld mm=%ld cpr=%ld sign=%d,%d active=%u!\r\n",
            (long)enc_acc_lf, (long)enc_acc_rf, (long)encoder_dist_mm(),
            (long)enc_cpr, enc_sign_lf, enc_sign_rf, (unsigned)fwd_running);
    zx_uart_send_str((u8 *)enc_tx_buf);
}

static void emit_stop_twice(void) {
    car_run(0, 0, 0, 0);
    tb_delay_ms(20);
    car_run(0, 0, 0, 0);
}

void encoder_cancel_fwd(int send_stop) {
    if (fwd_running) {
        fwd_running = 0;
        if (send_stop) {
            emit_stop_twice();
        }
    } else if (send_stop) {
        car_run(0, 0, 0, 0);
    }
}

u8 encoder_fwd_active(void) {
    return fwd_running;
}

void encoder_start_fwd(s32 target_mm, int speed) {
    if (target_mm < ENC_FWD_MIN_MM) target_mm = ENC_FWD_MIN_MM;
    if (target_mm > ENC_FWD_MAX_MM) target_mm = ENC_FWD_MAX_MM;
    if (speed < 150) speed = 150;
    if (speed > 950) speed = 950;

    encoder_zero();
    fwd_target_mm = target_mm;
    fwd_cruise_spd = speed;
    fwd_start_ms = millis();
    fwd_timeout_ms = 2500U + (u32)target_mm * 8U;
    fwd_last_ms = fwd_start_ms;
    fwd_last_tx_ms = fwd_start_ms;
    fwd_running = 1;

    sprintf(enc_tx_buf, "$FWD:START mm=%ld spd=%d!\r\n", (long)fwd_target_mm, fwd_cruise_spd);
    zx_uart_send_str((u8 *)enc_tx_buf);

    {
        int init_spd = (fwd_target_mm <= ENC_FWD_SLOW_MM && fwd_cruise_spd > ENC_FWD_SLOW_SPEED)
                       ? ENC_FWD_SLOW_SPEED : fwd_cruise_spd;
        fwd_last_l = init_spd;
        fwd_last_r = init_spd;
        car_run(init_spd, init_spd, init_spd, init_spd);
    }
}

void loop_encoder(void) {
    u32 now;
    u32 elapsed;
    s32 dist_mm;
    s32 rem_mm;
    int base_spd;
    int corr = 0;
    int l_spd, r_spd;

    encoder_poll();
    if (!fwd_running) {
        return;
    }

    now = millis();
    if ((u32)(now - fwd_last_ms) < ENC_FWD_LOOP_MS) {
        return;
    }
    fwd_last_ms = now;
    elapsed = (u32)(now - fwd_start_ms);
    dist_mm = encoder_dist_mm();

    /* 1. Target distance reached */
    if (dist_mm >= fwd_target_mm) {
        fwd_running = 0;
        emit_stop_twice();
        sprintf(enc_tx_buf, "$DONE:OK mm=%ld target=%ld lf=%ld rf=%ld!\r\n",
                (long)dist_mm, (long)fwd_target_mm, (long)enc_acc_lf, (long)enc_acc_rf);
        zx_uart_send_str((u8 *)enc_tx_buf);
        return;
    }

    /* 2. Safety stall / missing-encoder check */
    if (elapsed >= ENC_FWD_NOENC_MS && iabs32(enc_acc_lf) < 20 && iabs32(enc_acc_rf) < 20) {
        fwd_running = 0;
        emit_stop_twice();
        sprintf(enc_tx_buf, "$DONE:NOENC mm=%ld target=%ld lf=%ld rf=%ld!\r\n",
                (long)dist_mm, (long)fwd_target_mm, (long)enc_acc_lf, (long)enc_acc_rf);
        zx_uart_send_str((u8 *)enc_tx_buf);
        return;
    }

    /* 3. Safety timeout */
    if (elapsed >= fwd_timeout_ms) {
        fwd_running = 0;
        emit_stop_twice();
        sprintf(enc_tx_buf, "$DONE:TIMEOUT mm=%ld target=%ld lf=%ld rf=%ld!\r\n",
                (long)dist_mm, (long)fwd_target_mm, (long)enc_acc_lf, (long)enc_acc_rf);
        zx_uart_send_str((u8 *)enc_tx_buf);
        return;
    }

    /* 4. Two-stage speed profile + gentle heading hold when both encoders active */
    rem_mm = fwd_target_mm - dist_mm;
    base_spd = (rem_mm <= ENC_FWD_SLOW_MM && fwd_cruise_spd > ENC_FWD_SLOW_SPEED)
               ? ENC_FWD_SLOW_SPEED : fwd_cruise_spd;

    if (enc_acc_lf > 40 && enc_acc_rf > 40) {
        s32 diff = enc_acc_lf - enc_acc_rf;
        corr = clamp_int((int)(diff / 4), -ENC_FWD_HEADING_MAX, ENC_FWD_HEADING_MAX);
    }

    l_spd = clamp_int(base_spd - corr, 120, 950);
    r_spd = clamp_int(base_spd + corr, 120, 950);

    if (abs(l_spd - fwd_last_l) >= 25 || abs(r_spd - fwd_last_r) >= 25 ||
        (u32)(now - fwd_last_tx_ms) >= ENC_FWD_KEEPALIVE_MS) {
        fwd_last_l = l_spd;
        fwd_last_r = r_spd;
        fwd_last_tx_ms = now;
        car_run(l_spd, r_spd, l_spd, r_spd);
    }
}

void encoder_report_diag(void) {
    u32 t0 = millis();
    u16 p_or = 0;
    u16 p_and = 0xFFFF;
    u16 prev_idr = (u16)(GPIOA->IDR & 0x00C3U);
    u32 e0 = 0, e1 = 0, e6 = 0, e7 = 0;
    u16 c2_0 = TIM2->CNT;
    u16 c3_0 = TIM3->CNT;
    u16 c2_1, c3_1;

    /* Sample PA0/PA1/PA6/PA7 for 50 ms to detect any pin activity/noise */
    while ((u32)(millis() - t0) < 50U) {
        u16 idr = (u16)(GPIOA->IDR & 0x00C3U);
        u16 chg = (u16)(idr ^ prev_idr);
        p_or |= idr;
        p_and &= idr;
        if (chg & 0x0001U) e0++;
        if (chg & 0x0002U) e1++;
        if (chg & 0x0040U) e6++;
        if (chg & 0x0080U) e7++;
        prev_idr = idr;
    }
    c2_1 = TIM2->CNT;
    c3_1 = TIM3->CNT;

    sprintf(enc_tx_buf,
            "$ENCD T2=%04X/%04X/%04X/%04X d=%d T3=%04X/%04X/%04X/%04X d=%d!\r\n",
            (unsigned)TIM2->CR1, (unsigned)TIM2->SMCR, (unsigned)TIM2->CCMR1, (unsigned)TIM2->CCER,
            (int)(s16)(c2_1 - c2_0),
            (unsigned)TIM3->CR1, (unsigned)TIM3->SMCR, (unsigned)TIM3->CCMR1, (unsigned)TIM3->CCER,
            (int)(s16)(c3_1 - c3_0));
    zx_uart_send_str((u8 *)enc_tx_buf);

    sprintf(enc_tx_buf,
            "$ENCP CRL=%08lX MAPR=%08lX idr=%02X/%02X/%02X e=%lu,%lu,%lu,%lu!\r\n",
            (unsigned long)GPIOA->CRL, (unsigned long)AFIO->MAPR,
            (unsigned)(GPIOA->IDR & 0x00C3U), (unsigned)p_and, (unsigned)p_or,
            (unsigned long)e0, (unsigned long)e1, (unsigned long)e6, (unsigned long)e7);
    zx_uart_send_str((u8 *)enc_tx_buf);
}

u8 encoder_handle_cmd(const char *cmd) {
    const char *p;
    if (!cmd) return 0;

    if (strstr(cmd, "$ENCD!") != NULL) {
        encoder_report_diag();
        return 1;
    }
    if (strstr(cmd, "$ENC?!") != NULL) {
        encoder_report();
        return 1;
    }
    if (strstr(cmd, "$ENCZ!") != NULL) {
        encoder_zero();
        zx_uart_send_str((u8 *)"$ENCZ:OK!\r\n");
        return 1;
    }
    if (strstr(cmd, "$STOP!") != NULL) {
        encoder_cancel_fwd(1);
        zx_uart_send_str((u8 *)"$STOP:OK!\r\n");
        return 1;
    }
    p = strstr(cmd, "$ENCC:");
    if (p != NULL) {
        long cpr = enc_cpr;
        int sl = enc_sign_lf;
        int sr = enc_sign_rf;
        if (sscanf(p + 6, "%ld,%d,%d", &cpr, &sl, &sr) >= 1) {
            encoder_set_cal((s32)cpr, sl, sr);
        }
        sprintf(enc_tx_buf, "$ENCC:OK cpr=%ld sign=%d,%d!\r\n",
                (long)enc_cpr, enc_sign_lf, enc_sign_rf);
        zx_uart_send_str((u8 *)enc_tx_buf);
        return 1;
    }
    p = strstr(cmd, "$FWD:");
    if (p != NULL) {
        long mm = 0;
        int spd = ENC_FWD_DEFAULT_SPEED;
        int n = sscanf(p + 5, "%ld,%d", &mm, &spd);
        if (n >= 1 && mm > 0) {
            encoder_start_fwd((s32)mm, spd);
        }
        return 1;
    }
    return 0;
}
