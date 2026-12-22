#include "z_delay.h"

void tb_delay_init(void) {

}

/* 2026-11-23：忙碌循环的计数变量必须 volatile。非 volatile 的 while(t--);
   会被 GCC(-Og/-Os) 整段优化掉，tb_delay_ms() 因此瞬间返回 ——
   队友交接包里的 GCC 构建就踩了这个坑：上电自检"四轮转 2 秒"实际脉冲接近 0，
   舵机来不及动，现象是"四个轮子一个都不转"。 */
void tb_delay(u16 t) {
	volatile u16 count = t;
	while(count--) { }
	return;
}

void tb_delay_ns(u16 t) {
	volatile u16 count = t;
	while(count--) { }
	return;
}

void tb_delay_us(u16 t) {  
   while(t--) {
      tb_delay(6);    
   }	
}

void tb_delay_ms(u16 t) { 
   while(t--) {
      tb_delay_us(1000);    
   }
}


