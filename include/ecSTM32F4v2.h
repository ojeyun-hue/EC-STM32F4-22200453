//ecSTM32F4v2.h

/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 04-10-2026 
Language/ver     : C++ in VS Code

Description      : ecSTM32F4v2 Library. 
/----------------------------------------------------------------*/
#ifndef __EC_STM_H
#define __EC_STM_H

// STM built-In Library
#include "stm32f4xx.h"
#include "stm32f411xe.h"
#include "math.h"

// EC course Library
#include "ecPinNames.h"
#include "ecRCC2.h"
#include "ecGPIO2.h"
#include "ecEXTI2.h"
#include "ecSysTick2.h"
//#include "ecTIM2.h"
//#include "ecPWM2.h"
//#include "ecStepper2.h"
//#include "ecADC2.h"
//#include "ecUART2.h"

#endif

#define LED0_PIN   PB_12 		//EVAL board JKIT LED0
#define SW1_PIN    PD_2			//EVAL board JKIT SW2
#define SW2_PIN    PA_4			//EVAL board JKIT SW2
#define T_final    9

volatile uint8_t counter = 0;               
volatile uint8_t reset_flag = 0;
volatile uint8_t paused = 0;   
volatile uint8_t delay = 2;

PinName_t pinFND[8]    = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};

void MCU_init(void){
    // CLOCK PLL 84MHz
    RCC_PLL_init();
    
    // SysTick 1msec
    SysTick_init();    
    
    // LED PC12
    GPIO_init(LED0_PIN, OUTPUT);
    //GPIO_pupd(LED0_PIN, PULL_DOWN);    
    
    // Button PA5
    GPIO_init(SW1_PIN, INPUT);
    GPIO_pupd(SW1_PIN, PULL_UP);  // PULL-UP for EVAL board

    GPIO_init(SW2_PIN, INPUT);
    GPIO_pupd(SW2_PIN, PULL_UP);  // PULL-UP for EVAL board

    FND_init(pinFND);
    FND_select_init(selectFND);

    // Initialize EXTI PD_2, PA_4
    EXTI_init(SW1_PIN, FALL, 10);
	EXTI_init(SW2_PIN, FALL, 10);


    // TIMx Default Initialization
    // ...
    // PWM Default Initialization
    // ...        
    // USART Default Initialization
    // ...
    // Others
}

        


 