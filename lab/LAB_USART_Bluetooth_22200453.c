/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 17-10-2026
Modified         : 20-10-2026
Language/ver     : C in VS Code

Description      : LAB_USART_Bluetooth - Bluetooth wireless stepper motor
                   (2 revolutions) and LED control
/----------------------------------------------------------------*/
#include "ecSTM32F4v2.h"

#define LED_PIN       PA_5
#define TARGET_STEPS  (STEP_PER_REV * 2)   // 2 revolutions = 4096 full steps

#define MODE_STOP  0
#define MODE_CW    1
#define MODE_CCW   2

static volatile uint8_t  motorMode = MODE_STOP;
static volatile uint32_t current_step = 0;
static volatile uint8_t  LED_state = LOW;
static volatile uint8_t  BT_Data = 0;
static volatile uint8_t  bt_new = 0;       // New BT command received flag

PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};

void setup(void){
    RCC_PLL_init();
    SysTick_init();

    // USART1: Bluetooth (HC-06), 9600 baud
    USART1_init();
    USART1_baud(BAUD_9600);

    // USART2: PC log, 9600 baud
    USART2_init();
    USART2_baud(BAUD_9600);

    // LED
    GPIO_init(LED_PIN, OUTPUT);
    GPIO_write(LED_PIN, LOW);

    // Stepper: full-step, 10 RPM
    stepper_init(FULL, pinStepper);
    stepper_speed(10);
}

int main(void){
    setup();
    printf("MCU Initialized\r\n");

    while(1){
        // 1) Stepper: one step per loop (non-blocking)
        if(motorMode == MODE_CW || motorMode == MODE_CCW){
            if(current_step < TARGET_STEPS){
                stepper_step(1, (motorMode == MODE_CW) ? DIR_CW : DIR_CCW);
                current_step++;
            }
            else{
                stepper_stop();           // 2 revolutions done
                motorMode = MODE_STOP;
                current_step = 0;
                printf("Rotation done\r\n");
            }
        }
        else{
            stepper_stop();               // STOP: de-energize coils
            current_step = 0;
        }

        // 2) LED update
        GPIO_write(LED_PIN, LED_state);

        // 3) Log the received BT command (outside the ISR)
        if(bt_new){
            bt_new = 0;
            printf("[BT] %c\r\n", BT_Data);
        }
    }
}

/*================ USART1 RX Interrupt (Bluetooth) ================*/
void USART1_IRQHandler(void){
    if(is_USART1_RXNE()){
        BT_Data = USART1_read();
        bt_new = 1;

        switch(BT_Data){
            case 'J': case 'j': motorMode = MODE_CW;   current_step = 0; break;
            case 'K': case 'k': motorMode = MODE_CCW;  current_step = 0; break;
            case 'P': case 'p': motorMode = MODE_STOP; current_step = 0; break;  // Emergency STOP
            case 'H': case 'h': LED_state = HIGH; break;
            case 'L': case 'l': LED_state = LOW;  break;
            default: break;   // Ignore CR/LF and other keys
        }
    }
}

/*================ USART2 RX Interrupt (PC) ================*/
void USART2_IRQHandler(void){
    if(is_USART2_RXNE()){
        uint8_t PC_data = USART2_read();
        USART2_write(&PC_data, 1);   // Echo
    }
}