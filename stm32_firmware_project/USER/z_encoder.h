#ifndef __Z_ENCODER_H__
#define __Z_ENCODER_H__

#include "stm32f10x_conf.h"
#include "z_type.h"

/* Hardware quadrature encoder wiring (2026-12-21):
 *   LF (left-front wheel)  A/B -> PA0 / PA1 -> TIM2 CH1 / CH2 (4x quadrature)
 *   RF (right-front wheel) A/B -> PA6 / PA7 -> TIM3 CH1 / CH2 (4x quadrature)
 *
 * Wheel geometry:
 *   Wheel outer diameter = 80 mm -> circumference = pi * 80 = 251.3274 mm
 *   ENC_WHEEL_CIRC_UM    = 251327 um (fixed-point integer arithmetic)
 *   Default CPR          = 4000 counts/rev (1000-line quadrature x 4)
 *   Runtime override     : $ENCC:<cpr>,<sign_lf>,<sign_rf>!
 */
#define ENC_WHEEL_DIAM_MM       80
#define ENC_WHEEL_CIRC_UM       251327LL
#define ENC_DEFAULT_CPR         4000L
#define ENC_DEFAULT_SIGN_LF    -1
#define ENC_DEFAULT_SIGN_RF     1

/* Closed-loop straight distance control ($FWD:<mm>! or $FWD:<mm>,<spd>!) */
#define ENC_FWD_MIN_MM          30L
#define ENC_FWD_MAX_MM          3000L
#define ENC_FWD_DEFAULT_SPEED   900
#define ENC_FWD_SLOW_MM         140L
#define ENC_FWD_SLOW_SPEED      260
#define ENC_FWD_LOOP_MS         20U
#define ENC_FWD_KEEPALIVE_MS    400U
#define ENC_FWD_NOENC_MS        1200U
#define ENC_FWD_HEADING_MAX     120

void setup_encoder(void);
void encoder_poll(void);
void encoder_zero(void);
void encoder_set_cal(s32 cpr, int sign_lf, int sign_rf);
void encoder_report(void);

s32  encoder_get_lf(void);
s32  encoder_get_rf(void);
s32  encoder_dist_mm(void);

void encoder_start_fwd(s32 target_mm, int speed);
void encoder_cancel_fwd(int send_stop);
u8   encoder_fwd_active(void);
void loop_encoder(void);

/* Parse $ENC?! / $ENCZ! / $ENCC:... / $FWD:... / $STOP!
 * Returns 1 if handled, 0 otherwise. */
u8   encoder_handle_cmd(const char *cmd);

#endif /* __Z_ENCODER_H__ */
