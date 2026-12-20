/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 02-11-2026
Language/ver     : C++ in VS Code
Description      : LAB - PWM DC Smart Mini-Fan FSM
/----------------------------------------------------------------*/

#include "ecSTM32F4v2.h"

// Pin Definitions
#define DIR_PIN             PA_6     
#define PWM_PIN             PA_7
#define BUTTON_PIN          PC_13       // B1 Button (EXTI15_10)
#define IR_PIN              PA_4        // IR Proximity Sensor
#define LED_PIN             PA_5        // System LED

#define MOTOR_DIR           1           // 0 or 1 (automatically handled by compensation formula)
#define PWM_PERIOD_US       1000        // 1 msec = 1 kHz

// State Definition
typedef enum {
    S_OFF = 0,
    S_MID,
    S_HIGH,
    S_PAUSE
} State_t;

// FSM Variables
static volatile State_t state = S_OFF;
static volatile State_t prev_state = S_OFF; // Save previous state for PAUSE restoration

// Timer Interrupt Counter for 2-second serial output
static volatile uint32_t timer_count = 0;

// Function Prototypes
void setup(void);
void FSM_update(void);

// Hardware Initialization
void setup(void) {
    // 1. System clock 84 MHz, SysTick 1 ms, USART2
    RCC_PLL_init();
    SysTick_init();
    USART2_init(); 

    // 2. LED Pin
    GPIO_init(LED_PIN, OUTPUT);
    GPIO_otype(LED_PIN, PUSH_PULL);
    GPIO_write(LED_PIN, LOW);

    // 3. Button B1 (PC13) : Pull-up + Falling Edge EXTI
    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);
    EXTI_init(BUTTON_PIN, FALL, 3); // Priority 3

    // 4. IR Proximity Sensor (PA4) : Pull-up
    GPIO_init(IR_PIN, INPUT);
    GPIO_pupd(IR_PIN, PULL_UP);

    // 5. Motor Direction Pin (PC2) : Output Push-Pull
    GPIO_init(DIR_PIN, OUTPUT);
    GPIO_otype(DIR_PIN, PUSH_PULL);
    GPIO_write(DIR_PIN, MOTOR_DIR); 

    // 6. PWM: TIM2_CH1 (PA0), Period 1ms, Initial Duty 0%
    PWM_init_us(PWM_PIN, PWM_PERIOD_US);
    
    // Set initial duty ratio using troubleshooting compensation formula
    float initial_duty = fabsf((float)MOTOR_DIR - 0.0f);
    PWM_duty(PWM_PIN, initial_duty);

    // 7. TIM3 Update Interrupt (500 ms Period)
    TIM_UI_init(TIM3, 500);
}

// FSM Output Update Function (Applying troubleshooting compensation formula)
void FSM_update(void) {
    float targetPWM = 0.0f;

    switch (state) {
        case S_OFF:
            targetPWM = 0.0f;          // Target speed: 0%
            GPIO_write(LED_PIN, LOW);  // LED OFF
            break;

        case S_MID:
            targetPWM = 0.5f;          // Target speed: 50%
            GPIO_write(LED_PIN, HIGH); // LED ON
            break;

        case S_HIGH:
            targetPWM = 1.0f;          // Target speed: 100%
            GPIO_write(LED_PIN, HIGH); // LED ON
            break;

        case S_PAUSE:
            targetPWM = 0.0f;          // Target speed: 0% (PAUSE)
            break;

        default:
            break;
    }

    // [Troubleshooting 1] Apply duty compensation formula based on DIR setting
    float duty = fabsf((float)MOTOR_DIR - targetPWM);
    PWM_duty(PWM_PIN, duty);
}

int main(void) {
    // Initialization
    setup();

    // Main Loop
    while(1) {
        // 1. Read IR sensor (Active-LOW when object detected)
        if (GPIO_read(IR_PIN) == HIGH) { 
            if (state != S_PAUSE) {
                prev_state = state; // Save state before object detection
                state = S_PAUSE;
            }
        } 
        else { 
            if (state == S_PAUSE) {
                state = prev_state; // Restore to previous state when object moves away
            }
        }

        // 2. Update hardware output (PWM/LED) according to FSM state
        FSM_update();
    }
}

// Button B1 External Interrupt Handler (PC13 -> EXTI15_10)
void EXTI15_10_IRQHandler(void) {
    if (is_pending_EXTI(BUTTON_PIN)) {
        // Ignore button inputs during PAUSE state
        if (state != S_PAUSE) {
            if (state == S_OFF)        state = S_MID;
            else if (state == S_MID)   state = S_HIGH;
            else if (state == S_HIGH)  state = S_OFF;
        }
        clear_pending_EXTI(BUTTON_PIN);
    }
}

// TIM3 Interrupt Handler (Every 500ms)
void TIM3_IRQHandler(void) {
    if (is_UIF(TIM3)) {
        timer_count++;

        // 1. Toggle LED every 500ms during PAUSE state (1 sec period blinking)
        if (state == S_PAUSE) {
            uint32_t current_led = GPIO_read(LED_PIN);
            GPIO_write(LED_PIN, !current_led); 
        }

        // 2. Print to serial monitor every 2 seconds (500ms * 4 = 2000ms)
        if (timer_count % 4 == 0) {
            const char* state_str[] = { "OFF", "MID", "HIGH", "PAUSE" };
            float duty_percent = 0.0f;

            if (state == S_MID)       duty_percent = 50.0f;
            else if (state == S_HIGH) duty_percent = 100.0f;

            printf("State: %-5s | Duty Ratio: %3.0f%%\r\n", state_str[state], duty_percent);
        }

        clear_UIF(TIM3);
    }
}