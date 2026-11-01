/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 04-10-2026
Language/ver     : C++ in VS Code

Description      : LAB - EXTI(1 minit up counter using 7-segment in JKIT) 
/----------------------------------------------------------------*/


#include "ecSTM32F4v2.h"

volatile uint8_t counter = 0;
volatile uint8_t reset_flag = 0;
volatile uint8_t paused = 0;
volatile uint8_t delay = 2;



// Initialiization 
void setup(void)
{
  MCU_init();
}
// MAIN  ----------------------------------------
int main(void) {
	setup();
	while (1){
			FND_select(0);
			FND_display(counter%10);
			delay_ms(1000);
		
		if(reset_flag){
			reset_flag = 0;
		}
		else if(!paused){
			counter++;
			if(counter>T_final) counter = 0;
		}
	}
}


void EXTI2_IRQHandler(void) {
	if (is_pending_EXTI(SW1_PIN)) {
		counter = 0;
		reset_flag = 1;
		clear_pending_EXTI(SW1_PIN);
	}
}

void EXTI4_IRQHandler(void) {
	if (is_pending_EXTI(SW2_PIN)) {
		paused =! paused;
		clear_pending_EXTI(SW2_PIN);
	}
}