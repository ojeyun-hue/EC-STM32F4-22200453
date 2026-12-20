/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 10-10-2026
Language/ver     : C++ in VS Code
Description      : LAB - Timer Input Capture (Ultrasonic Sensor HC-SR04)
/----------------------------------------------------------------*/

#include "ecSTM32F4v2.h"

#define TRIG_PIN    PA_6    // TIM3_CH1 (PWM Output)
#define ECHO_PIN    PB_6    // TIM4_CH1 (Input Capture)

static volatile uint32_t t1 = 0;           // Rising edge capture time
static volatile uint32_t t2 = 0;           // Falling edge capture time
static volatile uint32_t timeInterval = 0; // Pulse width in ticks
static volatile float distance = 0.0f;     // Calculated distance (cm)
static volatile uint32_t ovf_cnt = 0;      // Timer overflow counter

// Hardware Initialization
void setup(void) {
    RCC_PLL_init();
    SysTick_init();
    USART2_init(); // Serial output for Tera Term

    // 1. PWM Configuration (PA6 - TRIG Pin)
    // Set PWM period to 50 ms (50,000 us) to ensure 1 MHz counter clock (1 tick = 1 us)
    PWM_init_us(TRIG_PIN, 50000);       
    PWM_pulsewidth_us(TRIG_PIN, 10);    // Generate 10 us HIGH pulse (10 ticks)

    // 2. Input Capture Configuration (PB6 - ECHO Pin)
    ICAP_init(ECHO_PIN, IC_RISE); 
    ICAP_ICn_init(ECHO_PIN, IC_FALL, IC_2); 
    ICAP_tick(ECHO_PIN, 10); // 10 us tick interval (0.1 MHz counter clock)
}

int main(void) {
    setup();

    printf("--- Ultrasonic Distance Sensor (HC-SR04) Start ---\r\n");

    while (1) {
        // Print measured distance every 500 ms
        printf("Dist: %.2f cm\r\n", distance);
        delay_ms(500);
    }
}

// TIM4 Interrupt Handler (Input Capture & Overflow)
void TIM4_IRQHandler(void) {
    // Timer Overflow Handling
    if (is_UIF(TIM4)) {
        ovf_cnt++;
        clear_UIF(TIM4);
    }

    // IC1 Interrupt: Rising Edge Detected
    if (is_CCIF(TIM4, IC_1)) {
        t1 = ICAP_read(ECHO_PIN, IC_1);
        ovf_cnt = 0; // Reset overflow counter at start of echo pulse
        clear_CCIF(TIM4, IC_1);
    }

    // IC2 Interrupt: Falling Edge Detected
    if (is_CCIF(TIM4, IC_2)) {
        t2 = ICAP_read(ECHO_PIN, IC_2);

        // 1. Time Span Calculation (Total Counter Ticks)
        timeInterval = (t2 + (ovf_cnt * (TIM4->ARR + 1))) - t1;

        // 2. Distance Calculation
        // ICAP_tick(ECHO_PIN, 10) configured: 1 tick = 10 us
        // Total time (us) = timeInterval * 10 us
        // Distance (cm) = Total time (us) / 58.0f
        distance = (float)(timeInterval * 10) / 58.0f;

        clear_CCIF(TIM4, IC_2);
    }
}