#include "continuous.h"
#include <assert.h>
#include <stdio.h>

void yaw_at(uint32_t now, float yaw);
static Continuous s;
static unsigned syncs;
static int ticks;
static VisionFrame empty={.status=1};
static VisionFrame near_ball={.status=1,.count=1,.balls={{160,200,1}}};
static VisionFrame pair={.status=1,.count=2,.balls={{160,150,1},{230,180,2}}};

void encoder_front_sync(void) { ++syncs; }
int encoder_front_sample(encoder_front_counts_t *out) {
    *out=(encoder_front_counts_t){ticks,ticks};
    ticks=0;
    return 1;
}
static Drive step(uint32_t now,const VisionFrame *f) {
    return continuous_step(&s,now,0,IDLE,f);
}
static void click(uint32_t now) {
    assert(step(now,NULL)==STOP);
    assert(continuous_step(&s,now+10,1,IDLE,NULL)==STOP);
    assert(continuous_step(&s,now+40,1,IDLE,NULL)==STOP);
    assert(step(now+50,NULL)==STOP);
    assert(step(now+80,&near_ball)==STOP && s.state==LOOK);
}
static void start(void) {
    s=(Continuous){0};
    ticks=0;
    syncs=0;
    click(30);
}
static void pickup(uint32_t now) {
    assert(step(now,&near_ball)==FORWARD && s.ball.phase==FINAL_RUN);
    assert(!s.ball.mm && !s.ball.final_mm && s.ball.start==now);
    for(int i=1;i<=400;i++) {
        ticks=i<=92 ? 43 : 44; /* 17508 counts over 400 samples */
        Drive d=step(now+i*20,&empty);
        assert(d==(i==400?STOP:FORWARD));
    }
    assert(s.ball.phase==DONE);
}
static void scanning(void) {
    start();
    for(int i=0;i<40;i++) assert(step(120+i*50,&empty)==STOP && s.state==LOOK);
    yaw_at(2120,170);
    assert(step(2120,&empty)==LEFT && s.state==SCAN && s.scan.degrees==0);
}
int main(void) {
    start();
    assert(step(120,&empty)==STOP && step(2120,&empty)==STOP && s.state==IMU_ERROR);
    scanning();
    yaw_at(2170,-170);
    assert(step(2170,&pair)==STOP && s.scan.degrees==20);
    assert(step(2300,&near_ball)==STOP && s.scan.degrees==20);
    yaw_at(2600,-165);
    assert(step(2669,&empty)==STOP);
    assert(step(2670,NULL)==STOP);
    assert(step(2671,&empty)==LEFT && s.scan.degrees==25 && s.scan.start==2120);
    yaw_at(2700,-175);
    assert(step(2700,&near_ball)==STOP && s.scan.degrees==15);
    yaw_at(3200,-175);
    assert(step(3200,&pair)==RIGHT && s.state==RUN_BALL && s.target.last.color==2);
    scanning();
    assert(step(2620,&empty)==LEFT);
    assert(step(2621,&empty)==STOP && s.state==IMU_ERROR);
    yaw_at(2700,100);
    assert(step(2700,&near_ball)==STOP);
    scanning();
    assert(step(2140,&near_ball)==STOP);
    assert(step(2621,&near_ball)==STOP && s.state==IMU_ERROR);
    scanning();
    assert(continuous_step(&s,2150,1,IDLE,NULL)==STOP && s.ball.phase==KEY_STOP);
    scanning();
    assert(continuous_step(&s,2150,0,VISION_TIMEOUT,NULL)==STOP && s.state==ABORTED);
    scanning();
    for(int i=1;i<=500;i++) {
        yaw_at(2120+50*i,170);
        assert(step(2120+50*i,&empty)==(i==500?STOP:LEFT));
    }
    assert(s.state==SEARCH_TIMEOUT);
    scanning();
    assert(step(2170,&near_ball)==STOP);
    yaw_at(2670,175);
    pickup(2670);
    assert(s.completed==1);
    assert(step(11170,NULL)==STOP && s.state==LOOK);
    assert(step(11220,&empty)==STOP);
    yaw_at(13220,-130);
    assert(step(13220,&empty)==LEFT && s.scan.degrees==0 && s.completed==1);
    puts("SEARCH PASS");
    start();
    pickup(120);
    assert(s.state==SETTLE && s.completed==1);
    assert(step(8619,&near_ball)==STOP && s.state==SETTLE);
    assert(step(8620,&near_ball)==STOP && s.state==LOOK);
    assert(step(8621,NULL)==STOP && !s.ball.tracked);
    assert(step(8670,&pair)==RIGHT && s.target.last.color==2 && !s.ball.mm);
    assert(step(8720,&(VisionFrame){.status=1,.count=1,.balls={{201,180,2}}})==RIGHT);
    assert(step(8770,&(VisionFrame){.status=1,.count=1,.balls={{175,180,2}}})==STOP);
    assert(step(8820,&(VisionFrame){.status=1,.count=1,.balls={{160,180,2}}})==FORWARD);
    ticks=100;
    assert(step(8870,&(VisionFrame){.status=1,.count=1,.balls={{160,200,2}}})==FORWARD);
    ticks=17508;
    assert(step(8920,&empty)==STOP && s.state==SETTLE && s.completed==2);
    assert(step(9420,NULL)==STOP);
    for(int i=0;i<40;i++) assert(step(9470+i*50,&empty)==STOP && s.state==LOOK);
    yaw_at(11470,150);
    assert(step(11470,&empty)==LEFT && s.state==SCAN);
    for(int i=1;i<=18;i++) {
        yaw_at(11470+20*i,i==1?170:150+20*i-360);
        assert(step(11470+20*i,&empty)==(i==18?STOP:LEFT));
    }
    assert(s.state==EMPTY_END && s.scan.degrees==360 && s.completed==2);
    assert(step(11850,&near_ball)==STOP);
    click(11900);
    assert(s.completed==0);
    start();
    for(unsigned i=0;i<5;i++) {
        unsigned now=120+i*8600;
        pickup(now);
        assert(s.completed==i+1 && syncs==i+1);
        assert(step(now+8500,&near_ball)==STOP);
    }
    assert(s.state==COUNT_END && step(44000,&near_ball)==STOP);
    start();
    pickup(120);
    assert(continuous_step(&s,8150,1,IDLE,NULL)==STOP && s.ball.phase==KEY_STOP);
    assert(step(9000,&near_ball)==STOP && s.state==ABORTED);
    start();
    pickup(120);
    assert(continuous_step(&s,8320,0,VISION_TIMEOUT,NULL)==STOP && s.state==ABORTED);
    assert(step(9100,&near_ball)==STOP);
    start();
    assert(step(120,&empty)==STOP);
    assert(continuous_step(&s,320,0,VISION_TIMEOUT,NULL)==STOP && s.state==ABORTED);
    start();
    assert(step(120,&near_ball)==FORWARD);
    assert(step(420,&empty)==STOP && s.state==ABORTED && s.ball.phase==STALL);
    assert(step(500,&near_ball)==STOP && !s.completed);
    start();
    assert(step(120,&near_ball)==FORWARD);
    assert(step(150,&(VisionFrame){.status=4})==STOP && s.state==ABORTED);
    start();
    assert(step(120,&near_ball)==FORWARD);
    assert(continuous_step(&s,121,1,IDLE,NULL)==STOP && s.state==ABORTED);
    start();
    assert(step(120109,NULL)==STOP && s.state==LOOK);
    assert(step(120110,&near_ball)==STOP && s.state==TIME_END);
    assert(step(120160,&near_ball)==STOP);
    puts("CONTINUOUS PASS");
}


