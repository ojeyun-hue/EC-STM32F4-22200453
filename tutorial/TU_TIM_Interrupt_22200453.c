/*----------------------------------------------------------------@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 10-13-2026
Modified         : 01-11-2026 [WRITE THE DATE!!!!]
Language/ver     : C in VS Code

Description      : Tutorial - PWM
                   PA_5 (TIM2_CH1, Nucleo LD2) : 100 Hz, duty sweep 0 -> 100%                   
/----------------------------------------------------------------*/

// #include "ecSTM32F411.h"
#include "ecGPIO2.h"
#include "ecSysTick2.h"
#include "ecRCC2.h"
#include "ecTIM2.h"
#include "ecPWM2.h"

// Button Pin & PWM Pin
#define PWM_LED PA_5

// Initialiization 
void setup(void) {	
	RCC_PLL_init();
	SysTick_init();
		
	// PWM of 10 msec:  TIM2_CH1 (PA_5)	
	PWM_init(PWM_LED, 10);			// 10 msec period -> 100 Hz	
	PWM_duty(PWM_LED, 0.2f);		// 20% of duty
	// PWM_pulsewidth(PWM_LED, 2); //  a Pulse of 2msec =(duty=1/10=20%)

	// PWM of 1 msec:  TIM2_CH1 (PA_5)	
	// PWM_init_us(PWM_LED, 1000);		// 1 msec period -> 1 kHz
	// PWM_duty(PWM_LED, 0.2f);		// 20% of duty	
}



int main(void) {
	// Initialization --------------------------------------------------
	setup();	
	
	// Infinite Loop ---------------------------------------------------
	while(1){		
		for (int i=0; i<5; i++) {						
			PWM_duty(PWM_LED, (float)0.2*i);					
			delay_ms(1000);
		}		
	}
}

/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : [ YOUR NAME GOES HERE !!!!!]
Created          : 05-03-2021
Modified         : 09-03-2026 [WRITE THE DATE!!!!]
Language/ver     : C++ in VS Code

Description      : [Write description here!!]
/----------------------------------------------------------------*/


// #include "ecSTM32F411.h"
#include "stm32f411xe.h"
#include "ecRCC2.h"
#include "ecGPIO2.h"
#include "ecSysTick2.h"
#include "ecTIM2.h"


#define LD2_PIN	PA_5
uint32_t _count = 0;
// led_toggle() function should have been defined in ecGPIO2.c


// Initialization
void setup(void){
	RCC_PLL_init();
    SysTick_init();
	GPIO_init(LD2_PIN, OUTPUT);
	
	// TIM2 Update-Event Interrupt every 1 msec
	TIM_UI_init(TIM2, 1);			// UEV every 1 msec
	//TIM_UI_init_us(TIM2, 1000); 	// UEV every 1000usec=1msec
}

int main(void) {
	// Initialization --------------------------------------------------
	setup();

	// Infinite Loop ---------------------------------------------------
	while(1){}
}


// TIM2 Update Interrupt Handler
void TIM2_IRQHandler(void){
	if(is_UIF(TIM2)){			// Check UIF(update interrupt flag)
        _count++;
		if (_count > 1000) {
		    led_toggle(LD2_PIN);	// Toggle every 1000 msec
			_count = 0;
		}
        clear_UIF(TIM2); 		// Clear TIM_UI flag
	}
}