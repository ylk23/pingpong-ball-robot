#include "target_manager.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    TargetManager t = {0};
    VisionRx rx = {0};
    VisionFrame f = {0};
    const uint8_t packet[] = {0xaa,0x55,0x0e,1,0,1,2,0xa0,0,0xb4,0,1,0x2c,1,0xef,0,2,0x15,0xdb};
    for (unsigned i=0; i<sizeof packet; ++i)
        assert(vision_feed(&rx,packet[i],50,&f)==(i+1==sizeof packet));
    target_update(&t,&f);
    assert(t.state==TARGET_LOCKED && t.last.cx==300 && t.last.color==2);
    assert(vision_valid(&rx,249) && !vision_valid(&rx,250));
    f=(VisionFrame){.status=1,.count=3,.balls={{300,239,1},{280,238,2},{298,235,2}}};
    target_update(&t,&f);
    assert(t.last.cx==298);
    f.count=1;
    target_update(&t,&f);
    assert(t.state==TARGET_HOLD && t.misses==1);
    f.count=0;
    target_update(&t,&f);
    assert(t.state==TARGET_HOLD && t.misses==2);
    f.count=1;
    f.balls[0]=(Ball){268,235,2};
    target_update(&t,&f);
    assert(t.state==TARGET_LOCKED && !t.misses && t.last.cx==268);
    f.balls[0].cx=237;
    target_update(&t,&f);
    assert(t.state==TARGET_HOLD);
    target_update(&t,&f);
    target_update(&t,&f);
    assert(t.state==TARGET_LOCKED && t.last.cx==237);
    f.count=0;
    for (int i=0;i<3;i++) target_update(&t,&f);
    assert(t.state==TARGET_NONE);
    f.status=3;
    f.count=10;
    f.balls[9]=(Ball){160,239,1};
    target_update(&t,&f);
    assert(t.state==TARGET_LOCKED && t.last.cx==160);
    f=(VisionFrame){.status=4};
    target_update(&t,&f);
    assert(t.state==TARGET_INVALID);
    puts("PASS");
}
