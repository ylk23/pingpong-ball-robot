#include "motor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static TargetManager t;
static VisionFrame f={.status=1,.count=1,.balls={{119,199,2}}};

static Align started(void) {
    Align a={0};
    target_reset(&t);
    f.count=1;
    f.balls[0].cx=119;
    target_update(&t,&f);
    assert(align_step(&a,0,1,IDLE,&t)==STOP);
    align_step(&a,50,1,IDLE,&t);
    align_step(&a,60,0,IDLE,NULL);
    align_step(&a,90,0,IDLE,NULL);
    assert(a.phase==IDLE);
    align_step(&a,100,1,IDLE,NULL);
    align_step(&a,130,1,IDLE,NULL);
    align_step(&a,140,0,IDLE,NULL);
    assert(align_step(&a,170,0,IDLE,&t)==STOP && a.phase==WAIT_FRAME);
    assert(align_step(&a,180,0,IDLE,&t)==LEFT);
    return a;
}

int main(void) {
    char cmd[MOTOR_BUFFER];
    motor_frame(cmd,LEFT);
    assert(!strcmp(cmd,"{#007P1400T0000!#009P1600T0000!#006P1400T0000!#008P1400T0000!}"));
    motor_frame(cmd,RIGHT);
    assert(!strcmp(cmd,"{#007P1600T0000!#009P1400T0000!#006P1600T0000!#008P1600T0000!}"));
    motor_frame(cmd,STOP);
    assert(!strcmp(cmd,"{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}"));
    Align a=started();
    f.count=0;
    for(unsigned i=1;i<=3;i++) {
        target_update(&t,&f);
        assert(t.state==(i==3 ? TARGET_NONE : TARGET_HOLD));
        assert(align_step(&a,180+50*i,0,IDLE,&t)==STOP);
    }
    f.count=1;
    f.balls[0].cx=176;
    target_update(&t,&f);
    assert(align_step(&a,380,0,IDLE,&t)==RIGHT);
    f.balls[0].cx=175;
    target_update(&t,&f);
    assert(align_step(&a,430,0,IDLE,&t)==STOP && a.phase==DONE);
    assert(align_step(&a,480,0,IDLE,&t)==STOP);
    a=started();
    t.last.cx=144;
    assert(align_step(&a,200,0,IDLE,&t)==LEFT);
    t.last.cx=145;
    assert(align_step(&a,250,0,IDLE,&t)==STOP && a.phase==DONE);
    a=started();
    assert(align_step(&a,190,1,IDLE,NULL)==STOP && a.phase==KEY_STOP);
    align_step(&a,250,1,IDLE,&t);
    align_step(&a,260,0,IDLE,&t);
    assert(align_step(&a,300,0,IDLE,&t)==STOP && a.phase==KEY_STOP);
    Phase faults[]={RX_ERROR,INVALID_FRAME,VISION_TIMEOUT};
    for(unsigned i=0;i<3;i++) {
        a=started();
        assert(align_step(&a,190,0,faults[i],NULL)==STOP && a.phase==faults[i]);
        assert(align_step(&a,240,0,IDLE,&t)==STOP);
    }
    a=started();
    assert(align_step(&a,6169,0,IDLE,NULL)==LEFT);
    assert(align_step(&a,6170,0,IDLE,NULL)==STOP && a.phase==TASK_TIMEOUT);
    puts("ALIGN PASS");
}
