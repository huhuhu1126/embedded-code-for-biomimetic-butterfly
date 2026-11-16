#include "delay.h"




#if OS_SUPPORT             			    								   
void delay_us(uint32_t nus)
{		
    uint32_t ticks;
    uint32_t told,tnow,tcnt=0;
    uint32_t reload=SysTick->LOAD;	// 当前定时器的重载值寄存器的值		   	 
    ticks=nus*SYS_CLK; 				// 计算设定的延时需要计数多少次 
    delay_osschedlock();			// 锁定调度		
    told=SysTick->VAL;        		// 开始延时时的计数值			
    while(1)
    {
        tnow=SysTick->VAL;			
        if(tnow!=told)				
        {	    
            if(tnow<told) tcnt+=told-tnow;  // 将两差值累加进tcnt(计数器没溢出)
            else tcnt+=reload-tnow+told;    // 将两差值累加进tcnt(计数器溢出)
            told=tnow;                      // 更新told
            if(tcnt>=ticks) break;          // 达到预定的时钟周期数时退出
        }  
    };
    delay_osschedunlock();			// 释放调度锁												    
}  
#else  
void delay_us(uint32_t nus)			
{								
    uint32_t ticks;				    
    uint32_t told,tnow,tcnt=0;        
    uint32_t reload=SysTick->LOAD;	 // 当前定时器的重载值寄存器的值
    tcnt = 0;
    ticks=nus*SYS_CLK; 			     // 计算设定的延时需要计数多少次	
    told=SysTick->VAL;    		     // 开始延时时的计数值		100 000 000/s  100 000/ms 100/us
    while(1)   
    {                                   
        tnow=SysTick->VAL;		    	  
        if(tnow!=told)      
        {	           
            if(tnow<told) tcnt+=told-tnow;   // 将两差值累加进tcnt(计数器没溢出)
            else tcnt+=reload-tnow+told;     // 将两差值累加进tcnt(计数器溢出) 
            told=tnow;						 // 更新told
            if(tcnt>=ticks) break;  	 // 达到预定的时钟周期数时退出  
        }  
    }
}
#endif

void delay_ms(uint32_t nms)
{
    while(nms--)
        delay_us(1000);
}

