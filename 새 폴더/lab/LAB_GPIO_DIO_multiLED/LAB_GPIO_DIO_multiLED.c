/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 16-09-2026
Language/ver     : C++ in VS Code

Description      : LAB_GPIO_DIO_multiLED
/----------------------------------------------------------------*/

#include "ecRCC2.h"
#include "ecGPIO2.h"

#define LED0 PB_12
#define LED1 PB_13
#define LED2 PB_14
#define LED3 PB_15

#define BUTTON_PIN PA_4
#define OPEN_DRAIN 1

// LED Pins Array for Loop Operations
PinName_t LED[4] = {LED0, LED1, LED2, LED3};

// Initialization 
void setup(void) {
    RCC_HSI_init();

    // 1. Pushbutton pin setup (Input, Pull-Up)
    GPIO_init(BUTTON_PIN, INPUT);  
    GPIO_pupd(BUTTON_PIN, PULL_UP); // [수정] GPIO_init -> GPIO_pupd 사용

    // 2. LED pins setup (Output, Open-Drain, Pull-Up, Medium Speed)
    for(int i = 0; i < 4; i++){
        GPIO_init(LED[i], OUTPUT);          
        GPIO_otype(LED[i], OPEN_DRAIN);      
        GPIO_pupd(LED[i], PULL_UP);          
        GPIO_ospeed(LED[i], MEDIUM_SPEED);   
    }

    // 3. [추가] 초기 상태: 전원 켜짐 직후 LED0만 ON (LOW)
    for(int i = 0; i < 4; i++){
        GPIO_write(LED[i], (i != 0) ? LOW : HIGH);
    }
}
    
int main(void) {
    setup();

    int counter = 0;            // 현재 켜진 LED 번호 (0 ~ 3)
    int buttonState = HIGH;     // 현재 버튼 상태
    int lastButtonState = HIGH; // 이전 버튼 상태

    while(1){
        // 1. 버튼 상태 읽기 (PA_4 비트 정규화)
        buttonState = (GPIO_read(BUTTON_PIN) != 0) ? HIGH : LOW;

        // 2. 버튼이 '막 눌린 순간(Falling Edge)' 감지
        if (buttonState == LOW && lastButtonState == HIGH) {

            delay_ms_HSI(30); // 소프트웨어 디바운싱 대기

            // 3. counter 값 1 증가 및 순환 처리 (0 -> 1 -> 2 -> 3 -> 0)
            counter = (counter + 1) % 4; // [수정] == 연산자를 = 대입 연산자로 변경

            // 4. 4개 LED 전체 상태 갱신
            for(int i = 0; i < 4; i++){
                if (i == counter) {
                    GPIO_write(LED[i], HIGH);  // 선택된 LED ON
                } else {
                    GPIO_write(LED[i], LOW); // 나머지 LED OFF
                }
            }
        }

        // 5. 다음 루프 비교를 위해 이전 버튼 상태 업데이트
        lastButtonState = buttonState; // [수정] == 연산자를 = 대입 연산자로 변경

        delay_ms_HSI(10);
    }
}