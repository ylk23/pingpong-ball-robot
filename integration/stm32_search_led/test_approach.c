#include "motor.h"
#include "range.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static Approach a;
static TargetManager t;
static unsigned syncs;
static encoder_front_counts_t delta;

void encoder_front_sync(void) { ++syncs; }
int encoder_front_sample(encoder_front_counts_t *out) {
    *out=delta;
    delta=(encoder_front_counts_t){0};
    return 1;
}
static Drive see(unsigned now, unsigned x, unsigned y, unsigned color) {
    VisionFrame f={.status=1,.count=color?1:0,.balls={{x,y,color}}};
    target_update(&t,&f);
    return approach_step(&a,now,0,IDLE,&t);
}
static void start(void) {
    a=(Approach){0};
    target_reset(&t);
    syncs=0;
    delta=(encoder_front_counts_t){0};
    assert(see(30,0,0,0)==STOP);
    approach_step(&a,40,1,IDLE,NULL);
    approach_step(&a,70,1,IDLE,NULL);
    approach_step(&a,80,0,IDLE,NULL);
    assert(approach_step(&a,110,0,IDLE,NULL)==STOP && a.phase==WAIT_FRAME);
}
static void straight(void) {
    start();
    assert(see(120,160,150,1)==FORWARD && syncs==1);
}
int main(void) {
    char buf[MOTOR_BUFFER];
    motor_frame(buf,FORWARD);
    assert(!strcmp(buf,"{#007P1599T0000!#009P1650T0000!#006P1600T0000!#008P1350T0000!}"));
    motor_frame(buf,STOP);
    assert(!strcmp(buf,"{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}"));
    motor_frame(buf,LEFT);
    assert(!strcmp(buf,"{#007P1400T0000!#009P1600T0000!#006P1400T0000!#008P1400T0000!}"));
    motor_frame(buf,RIGHT);
    assert(!strcmp(buf,"{#007P1600T0000!#009P1400T0000!#006P1600T0000!#008P1600T0000!}"));
    assert(range_mm(196)>700 && range_mm(197)<700);
    assert(mean_x_mm(4000,4000)==251);
    start();
    assert(see(120,160,200,1)==FORWARD && a.phase==FINAL_RUN && syncs==1);
    assert(approach_step(&a,121,1,IDLE,NULL)==STOP && a.phase==KEY_STOP);
    start();
    assert(see(120,160,196,1)==FORWARD && a.phase==ADVANCE);
    delta=(encoder_front_counts_t){10,12};
    assert(see(130,160,197,1)==FORWARD && a.phase==FINAL_RUN && syncs==1);
    assert(a.base_lf==10 && a.base_rf==12);
    for(int i=1;i<=400;i++) {
        delta=(encoder_front_counts_t){40,44};
        assert(see(130+20*i,0,0,0)==FORWARD && a.phase==FINAL_RUN);
    }
    delta=(encoder_front_counts_t){707,707};
    assert(see(8150,20,130,2)==FORWARD && a.final_mm==1099);
    delta=(encoder_front_counts_t){1,1};
    assert(approach_step(&a,8170,0,IDLE,NULL)==STOP && a.final_mm==1100 && a.phase==DONE);
    assert(see(8200,160,200,1)==STOP);
    straight();
    delta=(encoder_front_counts_t){1500,1700};
    assert(see(170,190,150,1)==FORWARD && a.mm==100);
    assert(see(220,191,150,1)==STOP && a.phase==WAIT_FRAME);
    assert(see(270,185,150,1)==RIGHT);
    assert(see(320,175,150,1)==STOP);
    assert(see(370,160,150,1)==FORWARD && syncs==2);
    delta=(encoder_front_counts_t){1500,1700};
    assert(see(420,160,175,1)==FORWARD && a.mm==201);
    assert(see(470,160,196,1)==FORWARD);
    assert(see(520,160,197,1)==FORWARD && a.phase==FINAL_RUN && syncs==2);
    delta=(encoder_front_counts_t){17508,17508};
    assert(see(550,0,0,0)==STOP && a.phase==DONE && a.mm==1301);
    assert(see(570,160,180,1)==STOP);
    straight();
    assert(see(170,0,0,0)==STOP);
    assert(see(220,160,155,1)==FORWARD);
    for(int i=1;i<=3;i++) assert(see(220+50*i,160,155,2)==STOP);
    assert(t.state==TARGET_LOCKED && a.phase==TARGET_LOST);
    assert(see(430,160,155,2)==STOP);
    straight();
    for(int i=1;i<=3;i++) assert(see(120+50*i,0,0,0)==STOP);
    assert(a.phase==TARGET_LOST);
    straight();
    for(int i=1;i<=15;i++) {
        delta.lf_count=30;
        assert(see(120+20*i,160,150,1)==(i==15?STOP:FORWARD));
    }
    assert(a.phase==STALL);
    straight();
    delta=(encoder_front_counts_t){31900,31900};
    assert(see(160,160,150,1)==STOP && a.phase==DIST_LIMIT);
    straight();
    assert(approach_step(&a,125,1,IDLE,NULL)==STOP && a.phase==KEY_STOP);
    Phase faults[]={VISION_TIMEOUT,RX_ERROR,INVALID_FRAME};
    for (int i=0;i<3;i++) {
        straight();
        assert(approach_step(&a,130,0,faults[i],NULL)==STOP && a.phase==faults[i]);
        assert(see(180,160,150,1)==STOP);
    }
    straight();
    assert(see(30110,160,150,1)==STOP && a.phase==TASK_TIMEOUT);
    start();
    assert(see(120,144,150,1)==LEFT);
    assert(see(6110,144,150,1)==STOP && a.phase==ALIGN_TIMEOUT);
    for(int i=0;i<3;i++) {
        start();
        assert(see(120,160,197,1)==FORWARD);
        assert(approach_step(&a,150,0,faults[i],NULL)==STOP && a.phase==faults[i]);
    }
    start();
    assert(see(120,160,197,1)==FORWARD);
    delta.lf_count=100;
    assert(see(420,0,0,0)==STOP && a.phase==STALL);
    start();
    assert(see(120,160,197,1)==FORWARD);
    assert(see(30110,0,0,0)==STOP && a.phase==TASK_TIMEOUT);
    start();
    assert(see(120,160,196,1)==FORWARD);
    delta=(encoder_front_counts_t){16000,16000};
    assert(see(170,160,197,1)==FORWARD);
    delta=(encoder_front_counts_t){16000,16000};
    assert(see(220,0,0,0)==STOP && a.phase==DIST_LIMIT && a.final_mm<1100);
    start();
    assert(see(120,180,196,1)==RIGHT);
    assert(see(170,160,197,1)==STOP);
    assert(see(220,160,197,1)==FORWARD && a.phase==FINAL_RUN);
    /* One click, discontinuous apparent left turn, handoff, full finish. */
    start();
    assert(see(120,60,150,2)==LEFT);
    assert(see(170,95,150,2)==STOP && t.state==TARGET_HOLD);
    assert(see(220,130,150,2)==STOP);
    assert(see(270,158,150,2)==STOP && t.state==TARGET_LOCKED && a.phase==WAIT_FRAME);
    assert(approach_step(&a,280,0,IDLE,NULL)==STOP);
    assert(see(320,160,150,2)==FORWARD && a.phase==ADVANCE && syncs==1);
    assert(see(370,160,175,2)==FORWARD);
    assert(see(420,160,197,2)==FORWARD && a.phase==FINAL_RUN);
    delta=(encoder_front_counts_t){17508,17508};
    assert(see(470,0,0,0)==STOP && a.phase==DONE);

    /* Right turn, complete loss, reacquire off centre, then near handoff. */
    start();
    assert(see(120,260,197,1)==RIGHT);
    for(int i=1;i<=4;i++) assert(see(120+50*i,0,0,0)==STOP && a.phase==WAIT_FRAME);
    assert(see(370,185,197,1)==STOP);
    assert(see(420,183,197,1)==RIGHT);
    assert(see(470,166,197,1)==STOP);
    assert(see(520,160,197,1)==FORWARD && a.phase==FINAL_RUN);

    start();
    assert(see(120,80,150,1)==LEFT);
    for(int i=1;i<=5;i++) assert(see(120+50*i,160,150,2)==STOP && a.phase==WAIT_FRAME);
    assert(see(6110,160,150,2)==STOP && a.phase==ALIGN_TIMEOUT);
    assert(see(6160,160,150,1)==STOP);
    for(int i=0;i<3;i++) {
        start();
        assert(see(120,240,150,1)==RIGHT);
        assert(see(170,0,0,0)==STOP);
        assert(approach_step(&a,180,0,faults[i],NULL)==STOP && a.phase==faults[i]);
    }
    start();
    assert(see(120,90,150,1)==LEFT);
    assert(see(170,0,0,0)==STOP);
    assert(approach_step(&a,180,1,IDLE,NULL)==STOP && a.phase==KEY_STOP);
    start();
    assert(see(120,140,150,1)==LEFT);
    assert(see(170,160,150,1)==STOP);
    assert(see(220,160,150,1)==FORWARD);
    for(int i=1;i<=3;i++) assert(see(220+50*i,0,0,0)==STOP);
    assert(a.phase==TARGET_LOST);
    puts("REACQUIRE PASS");
}



