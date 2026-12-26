#include "status_led.h"
#include <assert.h>
#include <stdio.h>
static Continuous s;
static StatusLed lamp;
static imu_diagnostics_t d;
static void check(SessionState state, Phase p, unsigned now, int valid, unsigned expected) {
    s.state=state;
    s.ball.phase=p;
    led_step(&lamp,&s,now,&d,valid);
    assert(lamp.pattern==expected);
}
int main(void) {
    for(unsigned n=2;n<=8;n++) {
        unsigned edges=0,prev=0;
        for(unsigned t=0;t<300*n+1500;t++) {
            unsigned on=led_level(n,t);
            if(on && !prev) edges++;
            prev=on;
            if(t>=300*n) assert(!on);
        }
        assert(edges==n && led_level(n,300*n+1500));
    }
    check(READY_KEY,IDLE,0,0,2);
    d.received_bytes=7;
    check(READY_KEY,IDLE,100,0,3);
    d.euler_frames=1;
    check(READY_KEY,IDLE,200,1,LED_READY);
    check(READY_KEY,IDLE,701,0,4);
    check(READY_KEY,IDLE,1600,0,2);
    check(LOOK,IDLE,2000,0,LED_WAIT);
    check(IMU_ERROR,IDLE,4000,0,2);
    d.received_bytes=24;
    check(IMU_ERROR,IDLE,4050,1,2);
    check(LOOK,IDLE,4100,1,LED_WAIT);
    check(SCAN,IDLE,4200,1,LED_SCAN);
    check(VERIFY_BALL,IDLE,4300,1,LED_WAIT);
    check(IMU_ERROR,IDLE,4600,0,4);
    check(IMU_ERROR,IDLE,6600,0,4);
    check(LOOK,IDLE,6700,1,LED_WAIT);
    check(RUN_BALL,ADVANCE,6800,1,LED_RUN);
    check(ABORTED,VISION_TIMEOUT,7000,1,5);
    check(LOOK,IDLE,7100,1,LED_WAIT);
    check(ABORTED,STALL,7200,1,6);
    check(LOOK,IDLE,7300,1,LED_WAIT);
    check(SEARCH_TIMEOUT,IDLE,7400,1,7);
    check(LOOK,IDLE,7500,1,LED_WAIT);
    check(ABORTED,TARGET_LOST,7600,1,8);
    check(LOOK,IDLE,7700,1,LED_WAIT);
    check(ABORTED,KEY_STOP,7800,1,LED_OFF);
    check(EMPTY_END,IDLE,7900,1,LED_OFF);
    puts("LED PASS");
}
