#include "encoder_front.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

static uint16_t last_lf, last_rf;
static uint16_t odom_last_lf, odom_last_rf;
static encoder_front_counts_t cumulative;
static encoder_front_counts_t odom_cumulative;
static int8_t sign_lf = 1, sign_rf = 1;
static uint8_t synced, odom_inited;

static void configure_timer(TIM_TypeDef *tim)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_ICInitTypeDef input;
    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = 0;
    base.TIM_Period = 0xFFFFU;
    TIM_TimeBaseInit(tim, &base);
    TIM_EncoderInterfaceConfig(tim, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_ICStructInit(&input);
    input.TIM_ICSelection = TIM_ICSelection_DirectTI;
    input.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    input.TIM_ICFilter = 6;
    input.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(tim, &input);
    input.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(tim, &input);
    TIM_SetCounter(tim, 0);
    TIM_Cmd(tim, ENABLE);
}

void encoder_front_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    configure_timer(TIM2);
    configure_timer(TIM3);
    cumulative.lf_count = cumulative.rf_count = 0;
    odom_cumulative.lf_count = odom_cumulative.rf_count = 0;
    odom_last_lf = (uint16_t)TIM_GetCounter(TIM2);
    odom_last_rf = (uint16_t)TIM_GetCounter(TIM3);
    odom_inited = 1;
    synced = 0;
    encoder_front_sync();
}

void encoder_front_sync(void)
{
    last_lf = (uint16_t)TIM_GetCounter(TIM2);
    last_rf = (uint16_t)TIM_GetCounter(TIM3);
    synced = 1;
}

int encoder_front_sample(encoder_front_counts_t *delta)
{
    uint16_t lf, rf;
    int16_t dlf, drf;
    if (!delta || !synced) return 0;
    lf = (uint16_t)TIM_GetCounter(TIM2);
    rf = (uint16_t)TIM_GetCounter(TIM3);
    dlf = (int16_t)(uint16_t)(lf - last_lf);
    drf = (int16_t)(uint16_t)(rf - last_rf);
    last_lf = lf;
    last_rf = rf;
    /* A 16-bit counter cannot distinguish >32767 transitions per sample.
       The caller must sample frequently enough; this check cannot detect wraps. */
    delta->lf_count = (int32_t)dlf * sign_lf;
    delta->rf_count = (int32_t)drf * sign_rf;
    cumulative.lf_count += delta->lf_count;
    cumulative.rf_count += delta->rf_count;
    return 1;
}

void encoder_front_total(encoder_front_counts_t *total)
{
    if (total) *total = cumulative;
}

void encoder_front_odom_poll(encoder_front_counts_t *total)
{
    uint16_t lf = (uint16_t)TIM_GetCounter(TIM2);
    uint16_t rf = (uint16_t)TIM_GetCounter(TIM3);
    if (!odom_inited) {
        odom_last_lf = lf;
        odom_last_rf = rf;
        odom_inited = 1;
    } else {
        int16_t dlf = (int16_t)(uint16_t)(lf - odom_last_lf);
        int16_t drf = (int16_t)(uint16_t)(rf - odom_last_rf);
        odom_last_lf = lf;
        odom_last_rf = rf;
        odom_cumulative.lf_count += (int32_t)dlf * sign_lf;
        odom_cumulative.rf_count += (int32_t)drf * sign_rf;
    }
    if (total) *total = odom_cumulative;
}

void encoder_front_set_signs(int8_t lf_sign, int8_t rf_sign)
{
    sign_lf = lf_sign < 0 ? -1 : 1;
    sign_rf = rf_sign < 0 ? -1 : 1;
}
