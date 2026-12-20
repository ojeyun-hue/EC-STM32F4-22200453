/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 10-05-2026
Language/ver     : C++ in VS Code
Description      : LAB - PWM RC Servo Motor Control
/----------------------------------------------------------------*/

#include "ecSTM32F4v2.h"

#define PWM_PIN             PC_7        // TIM2_CH2 (PA1)
#define BUTTON_PIN          PC_13       // B1 Button (EXTI15_10)

static volatile int direction = 1;
static volatile uint32_t angle = 0;

// Convert Angle (0 ~ 180 deg) to Pulse Width (500 ~ 2500 us)
void angle_2_pulseWidth(int deg){
    // Corrected float-to-integer pulse width calculation
    uint32_t pulsewidth = 500 + (uint32_t)(deg * 2000.0f / 180.0f);
    PWM_pulsewidth_us(PWM_PIN, pulsewidth);
}

// Hardware Initialization
void setup(void){
    RCC_PLL_init();
    SysTick_init();

    // Button B1 (PC13) EXTI Setup
    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);
    EXTI_init(BUTTON_PIN, FALL, 3); 
    
    // PWM TIM2_CH2 (PA1) Period: 20 ms (50 Hz)
    PWM_init(PWM_PIN, 20);
    angle_2_pulseWidth(angle);

    // TIM3 Update Interrupt every 500 ms
    TIM_UI_init(TIM3, 500); 
}

int main(void) {
    setup();

    while(1){ 
        // Main loop remains empty; logic is handled via interrupts
    }
}

// TIM3 Interrupt Handler (Every 500 ms)
void TIM3_IRQHandler(void) {
    if (is_UIF(TIM3)) {
        angle += direction * 10;
        
        if (angle >= 180) {
            angle = 180;
            direction = -1;
        } 
        else if (angle <= 0) {
            angle = 0;
            direction = 1;
        }

        angle_2_pulseWidth(angle);
        clear_UIF(TIM3);
    }
}

// Button B1 External Interrupt Handler (PC13 -> EXTI15_10)
void EXTI15_10_IRQHandler(void) {
    if (is_pending_EXTI(BUTTON_PIN)) {
        angle = 0;
        direction = 1;
        angle_2_pulseWidth(angle);
        clear_pending_EXTI(BUTTON_PIN);
    }
}