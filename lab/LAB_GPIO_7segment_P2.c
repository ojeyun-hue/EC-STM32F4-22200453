/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 22-09-2026
Language/ver     : C++ in VS Code

Description      : LAB_GPIO_7segment_2
/----------------------------------------------------------------*/
#include "stm32f4xx.h"
#include "ecGPIO2.h"
#include "ecRCC2.h"

PinName_t pinFND[8] = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};
// [YOUR CODE GOES HERE]

void setup(void){
    // Intialize System Clock
    RCC_HSI_init();    
    // Intialize FND pins and Others
    FND_init(pinFND);
    FND_select_init(selectFND);   

    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);

    FND_select(0);          // FND_0 (PA_10) 선택
    FND_display(0);   // 카운트된 숫자 출력

   
};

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

            // 3. counter 값 1 증가 및 순환 처리 (0 -> 1 -> ... -> 9 -> 0)
            counter = (counter + 1) % 10;

            // 4. 7-segment 디스플레이 갱신
            FND_select(0);          // FND_0 (PA_10) 선택
            FND_display(counter);   // 카운트된 숫자 출력
        }

        // 5. 다음 루프 비교를 위해 이전 버튼 상태 업데이트
        lastButtonState = buttonState;

        // 6. 루프 지연
        delay_ms_HSI(10);
    }
}

