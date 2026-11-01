/*======================================================================
  EC 중간고사 복붙용 코드 모음  (내 LAB/TU main 기반으로 정리)
  ----------------------------------------------------------------------
  ★ 쓰는 법
    - 각 블록은 "그대로 돌아가는 완성 main" 이다.
    - 필요한 블록을 통째로 복사 -> main.c 에 붙여넣고 "▼ 수정" 표시만 바꾸기
    - 이 파일 자체를 main.c 로 쓰면 SNIPPET 번호로 골라서 바로 빌드 가능
    - ※ 고친 라이브러리 기준 (GPIO_read 0/1 반환, GPIO_toggle, stepper_toggle_pause 등)

  ★ 목차
   [GPIO / Polling]
     1  LED 깜빡이기 (delay_ms)                         <- TU_SysTick
     2  버튼/센서 누르는 동안 LED ON (polling)           <- TU_GPIO_InOut, Photosensor
     3  버튼 누를 때마다 LED 4개 순서대로 (엣지검출)      <- LAB_multiLED, 7segment_P2
   [EXTI]
     4  EXTI 버튼 -> LED 토글 (+디바운스)                <- TU_EXTI
     5  두 버튼 EXTI: 1초 업카운터 리셋/일시정지 (FND)   <- LAB_EXTI (논블로킹 개선판)
     6  누르는 동안만 동작 / 짧게-길게 누르기 (BOTH)
     7  EXTI9_5 / EXTI15_10 공유 핸들러 (핀 여러 개)
   [SysTick / 시간]
     8  delay 없이 여러 주기 작업 동시에 (msTicks)
   [FND]
     9  FND 여러 자리 표시 (멀티플렉싱) + 카운터          <- 7segment_P1
   [Stepper]
    10  N바퀴 CW -> 대기 -> CCW 반복 + 버튼 일시정지      <- LAB_Stepper (수정판)
    11  버튼 누르면 방향 반대로 (연속 회전)
    12  버튼으로 속도 단계 변경 + UART로 ON/OFF          <- prepare_the_midturm (수정판)
    13  각도/바퀴 지정 회전 + 비상정지
   [UART]
    14  printf / sprintf 출력, 주기적 상태 출력           <- TU_USART_1
    15  키보드 에코 + 한 글자 명령 (switch)              <- TU_USART_2
    16  엔터까지 문자열 받아서 명령 해석 (LED ON, CW 90)
    17  MCU <-> MCU (USART1) 메시지 전달 + LED 원격제어   <- LAB_USART_LED (수정판)
    18  블루투스(USART1) 명령으로 모터 + LED              <- LED_USART_Bluetooth
   [종합]
    19  상태머신: 버튼 + UART + 모터 + LED

  ★ 핀 / 핸들러 빠른 참고
    JKIT  : LED0~3 = PB_12~15, SW1 = PD_2 (EXTI2), SW2 = PA_4 (EXTI4)
            FND seg = PB_0~PB_7, FND sel = PA_10, PA_11, PC_4, PC_3
    Nucleo: LD2 = PA_5 (LED_PIN), B1 = PC_13 (BUTTON_PIN, EXTI15_10)
    Stepper(lab) = PB_10, PB_4, PB_5, PB_3   ※ FND(PB_3~5)와 겹침 -> 같이 못 씀
    USART2 = PA_2/PA_3 (PC)   USART1 = PA_9/PA_10 (BT, MCU)  ※ PA_10 = FND sel0 와 겹침
    핸들러: 핀번호 0~4 -> EXTIn_IRQHandler, 5~9 -> EXTI9_5, 10~15 -> EXTI15_10
            USART2_IRQHandler, USART1_IRQHandler
    우선순위: USART 1 > EXTI(설정값) > SysTick 15
      -> ISR 안에서 delay_ms / delay_us / stepper_step 금지 (멈춤)
      -> ISR 에서는 "변수(flag)만 바꾸고" 실제 동작은 main while 에서

  ★ 공통 규칙
    - ISR이 바꾸는 전역변수는 volatile
    - EXTI 핸들러 마지막에 clear_pending_EXTI()
    - USART2_init()/USART1_init() 쓰면 해당 IRQHandler 필수 (안 쓰면 키 입력 시 멈춤)
    - MCU_init() 쓰면 EXTI2_IRQHandler, EXTI4_IRQHandler 둘 다 필수
  ======================================================================*/
/*======================================================================
  ★★ 목차 (Ctrl+F) ★★
  예제로 이동 : "SNIPPET == 번호" 검색
  ----------------------------------------------------------------------
  번호 | 제목                              | 언제 쓰나 / 핵심 함수 / 핸들러
  ----------------------------------------------------------------------
  [GPIO / Polling]
   1  | LED 깜빡이기                       | LED 주기적으로 ON/OFF
      |                                    | GPIO_toggle, delay_ms
   2  | 누르는 동안 LED ON                 | 버튼/포토센서 값 그대로 LED에 반영
      |                                    | GPIO_read, GPIO_write, GPIO_pupd
   3  | 누를 때마다 LED 4개 순서대로        | polling 엣지검출, 30ms 디바운스, LED shift
      |                                    | GPIO_read, GPIO_otype(OPEN_DRAIN), FND 버전 주석

  [EXTI]
   4  | EXTI 버튼 -> LED 토글              | 인터럽트 기본형, msTicks 200ms 디바운스
      |                                    | EXTI_init, GPIO_toggle / EXTI4_IRQHandler
   5  | FND 1초 업카운터 + 리셋/일시정지    | 버튼 2개 각각 다른 동작, MCU_init 사용
      |                                    | FND_display, msTicks / EXTI2 + EXTI4_IRQHandler
   6  | 누르는 동안만 / 짧게-길게 누르기    | BOTH 엣지, 누른 시간 재기
      |                                    | EXTI_init(BOTH), GPIO_read / EXTI4_IRQHandler
   7  | 공유 핸들러 (핀 여러 개)            | 핀 5~9, 10~15 버튼 여러 개
      |                                    | is_pending_EXTI 로 구분 / EXTI9_5, EXTI15_10

  [SysTick / 시간]
   8  | delay 없이 여러 주기 작업           | LED 2개 다른 주기 + 1초마다 printf
      |                                    | msTicks (논블로킹 패턴)

  [FND]
   9  | FND 여러 자리 (멀티플렉싱)          | 2~4자리 숫자 표시, 0.1초 카운터
      |                                    | FND_show(직접 만든 함수), FND_select

  [Stepper]
  10  | N바퀴 CW -> 대기 -> CCW 반복        | 회전수 지정 왕복 + 버튼 일시정지/재개
      |                                    | stepper_step, stepper_toggle_pause / EXTI15_10
  11  | 버튼 누르면 방향 반대로             | 연속 회전 중 방향 전환
      |                                    | stepper_step(1, dir), dir ^= 1 / EXTI15_10
  12  | 버튼 속도 단계 + UART ON/OFF        | 속도표 순환, '1' 출발 '0' 정지 'r' 방향
      |                                    | stepper_speed(ISR OK) / EXTI15_10 + USART2
  13  | 각도/바퀴 회전 + 비상정지           | 90도, 180도, 2바퀴 / 버튼으로 즉시 중단
      |                                    | angle_to_steps, stepper_stop / EXTI15_10

  [UART]
  14  | printf / sprintf 출력              | 문자열, 숫자, 소수(float) 출력
      |                                    | printf, sprintf, USART2_write
  15  | 키보드 에코 + 한 글자 명령          | 'H' 'L' 'T' 로 LED 제어
      |                                    | switch, USART2_read / USART2_IRQHandler
  16  | 엔터까지 문자열 명령                | "LED ON", "CW 90", "SPEED 12"
      |                                    | strcmp, sscanf, 백스페이스 / USART2_IRQHandler
  17  | MCU <-> MCU 통신                   | PC 입력 -> 상대 MCU, 받은 H/L 로 LED
      |                                    | USART1_write / USART1 + USART2_IRQHandler
  18  | 블루투스로 모터 + LED              | J:CW K:CCW P:정지 H/L:LED, 남은 스텝 세기
      |                                    | USART1_read, switch / USART1 + USART2_IRQHandler

  [종합]
  19  | 상태머신 (STOP -> CW -> CCW)       | 버튼으로 상태 전환, UART 속도, 1초 상태 출력
      |                                    | typedef enum, switch / EXTI15_10 + USART2

  ----------------------------------------------------------------------
  ■ 하고 싶은 동작 -> 번호
    LED 깜빡/토글 ......... 1 4 8 15      누르는 동안만 ......... 2 6
    버튼 순서대로 LED ..... 3             짧게/길게 누르기 ...... 6
    디바운스(ISR) ......... 4 5 10~13 19  디바운스(polling) ..... 3
    리셋 버튼 ............. 5             일시정지/재개 ......... 5 10
    delay 없이 주기작업 ... 5 8 9 19      버튼 여러 개 .......... 5 7
    FND 한 자리 ........... 3 5           FND 여러 자리 ......... 9
    모터 N바퀴/왕복 ....... 10 13 18      모터 방향 반전 ........ 11 12 19
    모터 속도 변경 ........ 12 16 19      모터 각도 ............. 13 16
    모터 비상정지 ......... 13 18         모터 연속 회전 ........ 11 12 18 19
    키보드 에코 ........... 12 15 16 17   한 글자 명령 .......... 12 15 18 19
    문자열 명령 ........... 16 17         소수 출력 ............. 14
    MCU 간 통신 ........... 17            블루투스 .............. 18
    상태머신 .............. 19

  ■ 함수 -> 번호
    MCU_init 5                 SysTick_init / RCC_PLL_init  1~19 전부
    delay_ms 1 2 3 9 10 13 14  msTicks 4 5 6 8 9 10 11 12 13 19
    GPIO_read 2 3 6            GPIO_write 1 2 3 6 15~19
    GPIO_toggle 1 4 8 15       GPIO_pupd 2 3 4 6 7 10~13 19
    GPIO_otype / ospeed 1 3    FND_select / FND_display 3 5 9
    EXTI_init 4 6 7 10~13 19   is_pending / clear_pending_EXTI 4~7 10~13 19
    stepper_init / speed / step 10~13 16 18 19
    stepper_stop 12 13 18 19   stepper_toggle_pause 10
    USART2_init 6 8 12 14~19   USART1_init 17 18
    USART2_write 12 14~17      USART1_write 17 18
    printf 6 8 12 14~19        sprintf 14     sscanf / strcmp 16
    switch 15 18 19            typedef enum 19

  ■ 핸들러 -> 번호
    EXTI2_IRQHandler (SW1 PD_2) ....... 5
    EXTI4_IRQHandler (SW2 PA_4) ....... 4 5 6
    EXTI9_5_IRQHandler (핀 5~9) ....... 7
    EXTI15_10_IRQHandler (PC_13) ...... 7 10 11 12 13 19
    USART2_IRQHandler (PC) ............ 6 8 12 14~19
    USART1_IRQHandler (BT/MCU) ........ 17 18
  ======================================================================*/
  #define SNIPPET 1

#include "ecSTM32F4v2.h"
#include <string.h>
#include <stdlib.h>



/*======================================================================
  1. LED 깜빡이기 (delay_ms)
  ======================================================================*/
#if SNIPPET == 1
#define MY_LED    PB_12             // ▼ 수정: LED 핀
#define BLINK_MS  1000              // ▼ 수정: 주기

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(MY_LED, OUTPUT);
    GPIO_otype(MY_LED, PUSH_PULL);
}

int main(void){
    setup();
    while(1){
        GPIO_toggle(MY_LED);        // 또는 GPIO_write(MY_LED, HIGH); delay; GPIO_write(MY_LED, LOW);
        delay_ms(BLINK_MS);
    }
}
#endif



/*======================================================================
  2. 버튼/센서 누르는 동안 LED ON (polling)
     - PULL_UP 버튼 : 안 누르면 1, 누르면 0
     - 포토센서처럼 외부 모듈이면 PUPD 필요 없을 수 있음 (NO_PUPD)
  ======================================================================*/
#if SNIPPET == 2
#define IN_PIN   SW2_PIN            // ▼ 수정: 입력 핀 (센서면 PA_0 등)
#define OUT_PIN  LED0_PIN           // ▼ 수정: 출력 핀

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(IN_PIN, INPUT);
    GPIO_pupd(IN_PIN, PULL_UP);     // ▼ 수정: PULL_UP / PULL_DOWN / NO_PUPD
    GPIO_init(OUT_PIN, OUTPUT);
}

int main(void){
    setup();
    while(1){
        if (GPIO_read(IN_PIN) == 0) GPIO_write(OUT_PIN, HIGH);   // 눌림(=0) -> ON
        else                        GPIO_write(OUT_PIN, LOW);
        // 반대 동작이면 HIGH/LOW 바꾸기
        delay_ms(10);
    }
}
#endif



/*======================================================================
  3. 버튼 누를 때마다 LED 4개 순서대로 (polling + 엣지검출 + 디바운스)
     - 같은 구조로 FND 숫자 증가도 가능 (아래 주석)
  ======================================================================*/
#if SNIPPET == 3
#define BTN  SW2_PIN                                    // ▼ 수정
PinName_t LED[4] = {PB_12, PB_13, PB_14, PB_15};        // ▼ 수정
#define N_LED 4

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(BTN, INPUT);
    GPIO_pupd(BTN, PULL_UP);
    for (int i = 0; i < N_LED; i++){
        GPIO_init(LED[i], OUTPUT);
        GPIO_otype(LED[i], PUSH_PULL);      // ▼ 수정: 문제에서 OPEN_DRAIN 요구하면 변경
        GPIO_ospeed(LED[i], MEDIUM_SPEED);
        GPIO_write(LED[i], (i == 0) ? HIGH : LOW);
    }
}

int main(void){
    setup();
    uint32_t counter = 0;
    uint32_t last = HIGH;

    while(1){
        uint32_t now = GPIO_read(BTN);
        if (last == HIGH && now == LOW){            // 막 눌린 순간 (falling edge)
            delay_ms(30);                           // 디바운스
            if (GPIO_read(BTN) == LOW){
                counter = (counter + 1) % N_LED;
                for (int i = 0; i < N_LED; i++)
                    GPIO_write(LED[i], (i == counter) ? HIGH : LOW);
                // FND 버전:  counter = (counter + 1) % 10;  FND_select(0); FND_display(counter);
            }
        }
        last = now;
        delay_ms(10);
    }
}
#endif



/*======================================================================
  4. EXTI 버튼 -> LED 토글 (+디바운스)
  ======================================================================*/
#if SNIPPET == 4
#define BTN      SW2_PIN            // ▼ 수정 (핀 바꾸면 핸들러 이름도!)
#define MY_LED   LED0_PIN           // ▼ 수정

volatile uint32_t lastPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(MY_LED, OUTPUT);
    GPIO_init(BTN, INPUT);
    GPIO_pupd(BTN, PULL_UP);
    EXTI_init(BTN, FALL, 10);       // ▼ 수정: FALL(누를때) / RISE(뗄때) / BOTH
}

int main(void){
    setup();
    while(1){ }                     // main은 다른 일 해도 됨
}

void EXTI4_IRQHandler(void){        // PA_4 -> pin4 -> EXTI4   ▼ 수정
    if (is_pending_EXTI(BTN)){
        if (msTicks - lastPress > 200){      // 200ms 디바운스
            GPIO_toggle(MY_LED);
            lastPress = msTicks;
        }
        clear_pending_EXTI(BTN);
    }
}
#endif



/*======================================================================
  5. 두 버튼 EXTI : FND 1초 업카운터, SW1 = 리셋, SW2 = 일시정지/재개
     (LAB_EXTI 개선판: delay_ms(1000) 대신 msTicks -> 버튼 반응 즉시)
  ======================================================================*/
#if SNIPPET == 5
#define PERIOD_MS  1000             // ▼ 수정: 카운트 주기
#define MAX_CNT    T_final          // ▼ 수정: 9 -> 0~9

volatile uint32_t counter = 0;
volatile uint32_t paused  = 0;
volatile uint32_t tPrev   = 0;
volatile uint32_t last1 = 0, last2 = 0;

void setup(void){
    MCU_init();                     // PLL, SysTick, LED0, SW1/SW2(EXTI FALL), FND 전부
}

int main(void){
    setup();
    tPrev = msTicks;
    while(1){
        if (!paused && (msTicks - tPrev >= PERIOD_MS)){
            tPrev += PERIOD_MS;
            counter++;
            if (counter > MAX_CNT) counter = 0;
        }
        FND_select(0);
        FND_display(counter % 10);
    }
}

void EXTI2_IRQHandler(void){        // SW1 (PD_2) : 리셋
    if (is_pending_EXTI(SW1_PIN)){
        if (msTicks - last1 > 200){
            counter = 0;
            tPrev = msTicks;        // 리셋 후 1초 다시 셈
            last1 = msTicks;
        }
        clear_pending_EXTI(SW1_PIN);
    }
}

void EXTI4_IRQHandler(void){        // SW2 (PA_4) : 일시정지 토글
    if (is_pending_EXTI(SW2_PIN)){
        if (msTicks - last2 > 200){
            paused = !paused;
            if (!paused) tPrev = msTicks;
            last2 = msTicks;
        }
        clear_pending_EXTI(SW2_PIN);
    }
}
#endif



/*======================================================================
  6. BOTH 엣지 : 누르는 동안만 LED ON / 짧게-길게 누르기 구분
  ======================================================================*/
#if SNIPPET == 6
#define BTN       SW2_PIN           // ▼ 수정
#define MY_LED    LED0_PIN          // ▼ 수정
#define LONG_MS   1000              // ▼ 수정: 길게 누르기 기준

volatile uint32_t pressTime = 0;
volatile uint32_t shortPress = 0, longPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(MY_LED, OUTPUT);
    GPIO_init(BTN, INPUT);
    GPIO_pupd(BTN, PULL_UP);
    EXTI_init(BTN, BOTH, 10);       // 누를 때 + 뗄 때 둘 다
}

int main(void){
    setup();
    while(1){
        if (shortPress){ shortPress = 0; printf("short\r\n"); }   // ▼ 수정: 짧게 눌렀을 때 동작
        if (longPress) { longPress  = 0; printf("long\r\n");  }   // ▼ 수정: 길게 눌렀을 때 동작
    }
}

void EXTI4_IRQHandler(void){
    if (is_pending_EXTI(BTN)){
        if (GPIO_read(BTN) == 0){               // 눌림 (falling)
            GPIO_write(MY_LED, HIGH);           // 누르는 동안 ON
            pressTime = msTicks;
        } else {                                // 뗌 (rising)
            GPIO_write(MY_LED, LOW);
            uint32_t dt = msTicks - pressTime;
            if      (dt >= LONG_MS) longPress  = 1;
            else if (dt >= 30)      shortPress = 1;   // 30ms 미만은 채터링으로 무시
        }
        clear_pending_EXTI(BTN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  7. 공유 핸들러 : 핀 5~9 -> EXTI9_5,  핀 10~15 -> EXTI15_10
     - 핸들러 하나에 여러 핀 -> is_pending_EXTI 로 어느 핀인지 구분
     - 같은 "핀 번호"는 포트 달라도 동시에 EXTI 불가 (PA_8, PB_8 동시 X)
  ======================================================================*/
#if SNIPPET == 7
#define BTN_A   PB_8                // ▼ 수정 (5~9 중)
#define BTN_B   PB_9                // ▼ 수정 (5~9 중)
#define BTN_C   BUTTON_PIN          // PC_13 (10~15)

volatile uint32_t cntA = 0, cntB = 0, cntC = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    PinName_t btns[3] = {BTN_A, BTN_B, BTN_C};
    for (int i = 0; i < 3; i++){
        GPIO_init(btns[i], INPUT);
        GPIO_pupd(btns[i], PULL_UP);
        EXTI_init(btns[i], FALL, 10);
    }
}

int main(void){
    setup();
    while(1){ }
}

void EXTI9_5_IRQHandler(void){
    if (is_pending_EXTI(BTN_A)){ cntA++; clear_pending_EXTI(BTN_A); }
    if (is_pending_EXTI(BTN_B)){ cntB++; clear_pending_EXTI(BTN_B); }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(BTN_C)){ cntC++; clear_pending_EXTI(BTN_C); }
}
#endif



/*======================================================================
  8. delay 없이 여러 주기 작업 동시에 (msTicks 타임스탬프)
     - delay_ms 쓰면 그동안 아무것도 못 함 -> 이 패턴으로 대체
  ======================================================================*/
#if SNIPPET == 8
#define LED_A   PB_12               // ▼ 수정
#define LED_B   PB_13               // ▼ 수정

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(LED_A, OUTPUT);
    GPIO_init(LED_B, OUTPUT);
}

int main(void){
    setup();
    uint32_t tA = msTicks, tB = msTicks, tP = msTicks;
    uint32_t sec = 0;

    while(1){
        if (msTicks - tA >= 500){  tA += 500;  GPIO_toggle(LED_A); }     // 0.5초마다
        if (msTicks - tB >= 200){  tB += 200;  GPIO_toggle(LED_B); }     // 0.2초마다
        if (msTicks - tP >= 1000){ tP += 1000; printf("t = %lu s\r\n", (unsigned long)++sec); }
        // 여기서 버튼 검사, FND 갱신 등 계속 가능
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  9. FND 여러 자리 표시 (멀티플렉싱) + 0.1초마다 카운트
     - 한 번에 한 자리만 켤 수 있음 -> 빠르게 돌려가며 켜기
     - 자리 순서가 반대면 FND_show() 안의 digit 번호만 바꾸기
  ======================================================================*/
#if SNIPPET == 9
#define N_DIGIT  4                  // ▼ 수정: 사용할 자리 수 (1~4)

// num 을 N_DIGIT 자리로 한 바퀴 표시 (약 N_DIGIT*2 ms 걸림) -> while 안에서 계속 호출
void FND_show(uint32_t num){
    for (int d = 0; d < N_DIGIT; d++){
        FND_display(11);            // 잔상 방지: 끄고
        FND_select(d);              // d=0 이 일의 자리 (반대면 N_DIGIT-1-d)
        FND_display(num % 10);
        num /= 10;
        delay_ms(2);
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    FND_init(pinFND);
    FND_select_init(selectFND);
}

int main(void){
    setup();
    uint32_t cnt = 0, t0 = msTicks;
    while(1){
        if (msTicks - t0 >= 100){ t0 += 100; cnt = (cnt + 1) % 10000; }   // ▼ 수정
        FND_show(cnt);
        // 고정 두 숫자(LAB P1): FND_select(0); FND_display(0); delay_ms(1);
        //                       FND_select(1); FND_display(5); delay_ms(1);
    }
}
#endif



/*======================================================================
  10. N바퀴 CW -> 대기 -> CCW 반복 + 버튼으로 일시정지/재개
      (LAB_Stepper 수정판: paused 직접 접근 X -> stepper_toggle_pause())
  ======================================================================*/
#if SNIPPET == 10
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정: {A, B, A', B'}
#define REV     1                   // ▼ 수정: 바퀴 수
#define RPM     6                   // ▼ 수정: 속도
#define MODE    FULL                // ▼ 수정: FULL / HALF

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);
    EXTI_init(BUTTON_PIN, FALL, 0);
    stepper_init(MODE, pinStepper);
    stepper_speed(RPM);
}

int main(void){
    setup();
    uint32_t steps = ((MODE == HALF) ? STEP_PER_REV_HALF : STEP_PER_REV) * REV;
    while(1){
        stepper_step(steps, DIR_CW);
        delay_ms(2000);
        stepper_step(steps, DIR_CCW);
        delay_ms(2000);
    }
}

volatile uint32_t lastPress = 0;
void EXTI15_10_IRQHandler(void){    // PC_13
    if (is_pending_EXTI(BUTTON_PIN)){
        if (msTicks - lastPress > 200){
            stepper_toggle_pause(); // 멈췄다가 다시 누르면 남은 스텝 이어서 회전
            lastPress = msTicks;
        }
        clear_pending_EXTI(BUTTON_PIN);
    }
}
#endif



/*======================================================================
  11. 버튼 누르면 모터 방향 반대로 (연속 회전)
      - stepper_step(1, dir) 를 계속 호출해야 방향이 바로 바뀜
  ======================================================================*/
#if SNIPPET == 11
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정
#define BTN  BUTTON_PIN                                // ▼ 수정 (SW1_PIN 이면 EXTI2)

volatile uint32_t dir = DIR_CW;
volatile uint32_t lastPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(BTN, INPUT);
    GPIO_pupd(BTN, PULL_UP);
    EXTI_init(BTN, FALL, 0);
    stepper_init(FULL, pinStepper);
    stepper_speed(10);
}

int main(void){
    setup();
    while(1){
        stepper_step(1, dir);
    }
}

void EXTI15_10_IRQHandler(void){    // ▼ 수정: 핀에 맞는 핸들러
    if (is_pending_EXTI(BTN)){
        if (msTicks - lastPress > 200){
            dir ^= 1;               // DIR_CW(0) <-> DIR_CCW(1)
            lastPress = msTicks;
        }
        clear_pending_EXTI(BTN);
    }
}
#endif



/*======================================================================
  12. 버튼으로 속도 단계 변경 + UART('1' 출발 / '0' 정지)
      (prepare_the_midturm 수정판: 속도 바꾸면 stepper_speed() 꼭 호출!)
  ======================================================================*/
#if SNIPPET == 12
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정
const uint32_t speedTable[] = {2, 5, 10, 15};          // ▼ 수정: 속도 단계 [RPM]
#define N_SPEED (sizeof(speedTable)/sizeof(speedTable[0]))

volatile uint32_t dir = DIR_CW;
volatile uint32_t motor_run = 0;
volatile uint32_t speedIdx = 0;
volatile uint32_t lastPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);
    EXTI_init(BUTTON_PIN, FALL, 10);
    stepper_init(FULL, pinStepper);
    stepper_speed(speedTable[speedIdx]);
}

int main(void){
    setup();
    printf("1:run 0:stop  button:speed\r\n");
    while(1){
        if (motor_run) stepper_step(1, dir);
        else           stepper_stop();
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(BUTTON_PIN)){
        if (msTicks - lastPress > 200){
            speedIdx = (speedIdx + 1) % N_SPEED;
            stepper_speed(speedTable[speedIdx]);    // 계산만 하는 함수라 ISR에서 호출 OK
            printf("speed = %lu RPM\r\n", (unsigned long)speedTable[speedIdx]);
            lastPress = msTicks;
        }
        clear_pending_EXTI(BUTTON_PIN);
    }
}

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();
        USART2_write(&c, 1);                        // echo
        if      (c == '1') motor_run = 1;
        else if (c == '0') motor_run = 0;
        else if (c == 'r') dir ^= 1;                // ▼ 필요하면 명령 추가
    }
}
#endif



/*======================================================================
  13. 각도/바퀴 지정 회전 + 비상정지
      - 스텝 수 = 각도 * STEP_PER_REV / 360
      - ISR 에서 stepper_stop() 하면 진행 중인 stepper_step() 이 즉시 끝남
  ======================================================================*/
#if SNIPPET == 13
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정

uint32_t angle_to_steps(uint32_t deg){ return deg * STEP_PER_REV / 360; }   // FULL 기준

volatile uint32_t lastPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    GPIO_init(BUTTON_PIN, INPUT);
    GPIO_pupd(BUTTON_PIN, PULL_UP);
    EXTI_init(BUTTON_PIN, FALL, 0);
    stepper_init(FULL, pinStepper);
    stepper_speed(10);
}

int main(void){
    setup();
    while(1){
        stepper_step(angle_to_steps(90),  DIR_CW);   // ▼ 수정: 90도 CW
        delay_ms(1000);
        stepper_step(angle_to_steps(180), DIR_CCW);  // ▼ 수정: 180도 CCW
        delay_ms(1000);
        stepper_step(STEP_PER_REV * 2, DIR_CW);      // ▼ 수정: 2바퀴
        delay_ms(1000);
    }
}

void EXTI15_10_IRQHandler(void){    // 비상정지: 현재 회전만 중단
    if (is_pending_EXTI(BUTTON_PIN)){
        if (msTicks - lastPress > 200){
            stepper_stop();
            lastPress = msTicks;
        }
        clear_pending_EXTI(BUTTON_PIN);
    }
}
#endif



/*======================================================================
  14. printf / sprintf 출력, 주기적 상태 출력  (TU_USART_1)
      - Tera Term : 9600bps, 수신 줄바꿈 CR 이면 "\r\n" 으로 출력
      - %f 는 안 될 수 있음 -> 정수로 쪼개서 출력
  ======================================================================*/
#if SNIPPET == 14
uint8_t PC_string[] = "Hello Handong\r\n";
uint8_t buf[64];

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
}

int main(void){
    setup();
    printf("MCU Initialized\r\n");                       // 방법 1: printf
    USART2_write(PC_string, sizeof(PC_string) - 1);      // 방법 2: 문자열 그대로 (-1: '\0' 제외)

    uint32_t loop = 0;
    float v = 3.14f;
    while(1){
        int n = sprintf((char*)buf, "Loop: %lu\r\n", (unsigned long)loop);   // 방법 3: sprintf + write
        USART2_write(buf, n);
        int vi = (int)(v * 100);                          // 소수 출력: 3.14 -> "3.14"
        printf("v = %d.%02d\r\n", vi / 100, vi % 100);
        loop++;
        delay_ms(2000);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  15. 키보드 에코 + 한 글자 명령 (switch)  (TU_USART_2)
  ======================================================================*/
#if SNIPPET == 15
#define MY_LED  LED_PIN             // ▼ 수정 (PA_5 = LD2)

volatile uint8_t cmd = 0;           // ISR -> main 전달용

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(MY_LED, OUTPUT);
}

int main(void){
    setup();
    printf("H:LED ON  L:LED OFF  T:toggle\r\n");
    while(1){
        if (cmd){
            uint8_t c = cmd;  cmd = 0;
            switch (c){                                   // ▼ 수정: 명령 추가
                case 'H': case 'h': GPIO_write(MY_LED, HIGH); printf("LED ON\r\n");  break;
                case 'L': case 'l': GPIO_write(MY_LED, LOW);  printf("LED OFF\r\n"); break;
                case 'T': case 't': GPIO_toggle(MY_LED);      printf("toggle\r\n");  break;
                default: break;
            }
        }
    }
}

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();  // 읽어야 RXNE 클리어
        USART2_write(&c, 1);        // echo
        cmd = c;
    }
}
#endif



/*======================================================================
  16. 엔터까지 문자열 받아서 명령 해석
      예) "LED ON", "LED OFF", "CW 90", "CCW 360", "SPEED 12"
  ======================================================================*/
#if SNIPPET == 16
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정
#define MY_LED   LED_PIN
#define MAX_BUF  32

volatile char     rxBuf[MAX_BUF];
volatile uint32_t rxIdx = 0;
volatile uint32_t lineReady = 0;
char line[MAX_BUF];

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(MY_LED, OUTPUT);
    stepper_init(FULL, pinStepper);
    stepper_speed(10);
}

int main(void){
    setup();
    printf("cmd> ");
    while(1){
        if (lineReady){
            strcpy(line, (char*)rxBuf);
            lineReady = 0;

            int val = 0;
            if      (strcmp(line, "LED ON")  == 0) { GPIO_write(MY_LED, HIGH); printf("ok\r\n"); }
            else if (strcmp(line, "LED OFF") == 0) { GPIO_write(MY_LED, LOW);  printf("ok\r\n"); }
            else if (sscanf(line, "CW %d",    &val) == 1) stepper_step((uint32_t)val * STEP_PER_REV / 360, DIR_CW);
            else if (sscanf(line, "CCW %d",   &val) == 1) stepper_step((uint32_t)val * STEP_PER_REV / 360, DIR_CCW);
            else if (sscanf(line, "SPEED %d", &val) == 1) { stepper_speed(val); printf("speed %d\r\n", val); }
            else printf("unknown: %s\r\n", line);
            printf("cmd> ");
        }
    }
}

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();
        if (lineReady) return;                      // 이전 줄 처리 전이면 무시
        USART2_write(&c, 1);                        // echo
        if (c == '\r' || c == '\n'){                // 엔터
            if (rxIdx > 0){
                rxBuf[rxIdx] = '\0';
                lineReady = 1;
                printf("\r\n");
            }
            rxIdx = 0;
        } else if (c == '\b' || c == 127){          // 백스페이스
            if (rxIdx > 0) rxIdx--;
        } else if (rxIdx < MAX_BUF - 1){
            rxBuf[rxIdx++] = c;
        }
    }
}
#endif



/*======================================================================
  17. MCU <-> MCU (USART1) 메시지 전달 + LED 원격제어  (LAB_USART_LED 수정판)
      - PC(USART2)에 입력한 줄 -> USART1 로 상대 MCU에 전송
      - 상대 MCU에서 받은 줄 -> PC에 출력, "H"/"L" 이면 LED 제어
      - 결선: 내 PA_9(TX) -> 상대 PA_10(RX), 내 PA_10(RX) <- 상대 PA_9(TX), GND 연결
      ※ 원본은 MCU_init() 사용 -> EXTI 핸들러 없어서 버튼 누르면 멈춤,
        FND sel(PA_10)과 USART1 RX 충돌 -> 여기서는 MCU_init 안 씀
  ======================================================================*/
#if SNIPPET == 17
#define MY_LED    LED_PIN
#define MAX_BUF   64
#define END_CHAR  '\r'

volatile uint8_t  pcBuf[MAX_BUF],  mcuBuf[MAX_BUF];
volatile uint32_t pcIdx = 0, mcuIdx = 0;
volatile uint32_t pcLen = 0, mcuLen = 0;
volatile uint32_t pcReady = 0, mcuReady = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();                  // PC
    USART1_init();                  // 상대 MCU (9600)
    GPIO_init(MY_LED, OUTPUT);
    GPIO_write(MY_LED, LOW);
}

int main(void){
    setup();
    uint8_t msg[MAX_BUF];
    uint8_t endc = END_CHAR;
    printf("MCU Initialized\r\n");

    while(1){
        if (pcReady){                               // PC -> 상대 MCU
            uint32_t len = pcLen;
            for (uint32_t i = 0; i < len; i++) msg[i] = pcBuf[i];
            pcReady = 0;
            USART1_write(msg, len);
            USART1_write(&endc, 1);
        }
        if (mcuReady){                              // 상대 MCU -> PC + LED
            uint32_t len = mcuLen;
            for (uint32_t i = 0; i < len; i++) msg[i] = mcuBuf[i];
            mcuReady = 0;
            USART2_write((uint8_t*)"RX: ", 4);
            USART2_write(msg, len);
            USART2_write((uint8_t*)"\r\n", 2);
            if (len == 1 && (msg[0] == 'H' || msg[0] == 'h')) { GPIO_write(MY_LED, HIGH); printf("LED ON\r\n"); }
            if (len == 1 && (msg[0] == 'L' || msg[0] == 'l')) { GPIO_write(MY_LED, LOW);  printf("LED OFF\r\n"); }
        }
    }
}

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();
        if (pcReady) return;
        USART2_write(&c, 1);
        if (c == END_CHAR){
            USART2_write((uint8_t*)"\n", 1);
            if (pcIdx > 0){ pcLen = pcIdx; pcReady = 1; }
            pcIdx = 0;
        } else if (pcIdx < MAX_BUF){
            pcBuf[pcIdx++] = c;
        }
    }
}

void USART1_IRQHandler(void){
    if (is_USART1_RXNE()){
        uint8_t c = USART1_read();
        if (mcuReady) return;
        if (c == END_CHAR){
            if (mcuIdx > 0){ mcuLen = mcuIdx; mcuReady = 1; }
            mcuIdx = 0;
        } else if (mcuIdx < MAX_BUF){
            mcuBuf[mcuIdx++] = c;
        }
    }
}
#endif



/*======================================================================
  18. 블루투스(USART1) 명령으로 모터 + LED  (LED_USART_Bluetooth)
      J: CW 2바퀴, K: CCW 2바퀴, P: 정지, H: LED ON, L: LED OFF
      - 1스텝씩 돌리며 남은 스텝 세기 -> 도중에 명령 바로 반영
  ======================================================================*/
#if SNIPPET == 18
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정
#define MY_LED        LED_PIN
#define TARGET_STEPS  (STEP_PER_REV * 2)               // ▼ 수정: 2바퀴

volatile uint32_t motorMode = 0;     // 0 STOP, 1 CW, 2 CCW
volatile uint32_t remain = 0;        // 남은 스텝
volatile uint32_t btCmd = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART1_init();                   // BT (HC-06 등: PA_9 TX -> BT RX, PA_10 RX <- BT TX)
    USART2_init();                   // PC
    GPIO_init(MY_LED, OUTPUT);
    stepper_init(FULL, pinStepper);
    stepper_speed(10);
}

int main(void){
    setup();
    printf("MCU Initialized\r\n");
    while(1){
        if (btCmd){                                 // 출력은 main에서
            printf("[BT Recv]: %c\r\n", (char)btCmd);
            btCmd = 0;
        }
        if (motorMode != 0 && remain > 0){
            stepper_step(1, (motorMode == 1) ? DIR_CW : DIR_CCW);
            remain--;
        } else {
            motorMode = 0;
            stepper_stop();
        }
    }
}

void USART1_IRQHandler(void){
    if (is_USART1_RXNE()){
        uint8_t c = USART1_read();
        btCmd = c;
        switch (c){                                 // ▼ 수정: 명령
            case 'J': case 'j': motorMode = 1; remain = TARGET_STEPS; break;
            case 'K': case 'k': motorMode = 2; remain = TARGET_STEPS; break;
            case 'P': case 'p': motorMode = 0; remain = 0;            break;
            case 'H': case 'h': GPIO_write(MY_LED, HIGH);             break;
            case 'L': case 'l': GPIO_write(MY_LED, LOW);              break;
            default: break;
        }
    }
}

void USART2_IRQHandler(void){        // PC에서 친 글자를 BT로 전달
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();
        USART1_write(&c, 1);
    }
}
#endif



/*======================================================================
  19. 종합 상태머신 : 버튼 + UART + 모터 + LED
      상태: STOP -> CW -> CCW -> STOP ... (버튼 누를 때마다)
      UART: 's' 정지, 'f' 빠르게, 'w' 느리게
      LED : 돌 때 ON, 정지 시 OFF / 1초마다 상태 출력
  ======================================================================*/
#if SNIPPET == 19
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};   // ▼ 수정
#define MY_LED  LED_PIN
#define BTN     BUTTON_PIN

typedef enum { ST_STOP = 0, ST_CW, ST_CCW } State_t;
const char *stName[] = {"STOP", "CW", "CCW"};

volatile State_t st = ST_STOP;
volatile uint32_t rpm = 10;
volatile uint32_t lastPress = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();
    GPIO_init(MY_LED, OUTPUT);
    GPIO_init(BTN, INPUT);
    GPIO_pupd(BTN, PULL_UP);
    EXTI_init(BTN, FALL, 10);
    stepper_init(FULL, pinStepper);
    stepper_speed(rpm);
}

int main(void){
    setup();
    uint32_t tP = msTicks;
    while(1){
        switch (st){                                // 상태별 동작
            case ST_CW:   GPIO_write(MY_LED, HIGH); stepper_step(1, DIR_CW);  break;
            case ST_CCW:  GPIO_write(MY_LED, HIGH); stepper_step(1, DIR_CCW); break;
            case ST_STOP:
            default:      GPIO_write(MY_LED, LOW);  stepper_stop();           break;
        }
        if (msTicks - tP >= 1000){
            tP += 1000;
            printf("state=%s rpm=%lu\r\n", stName[st], (unsigned long)rpm);
        }
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(BTN)){
        if (msTicks - lastPress > 200){
            st = (State_t)((st + 1) % 3);           // 다음 상태
            lastPress = msTicks;
        }
        clear_pending_EXTI(BTN);
    }
}

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();
        if      (c == 's') st = ST_STOP;
        else if (c == 'f' && rpm < 15) { rpm++; stepper_speed(rpm); }
        else if (c == 'w' && rpm > 1)  { rpm--; stepper_speed(rpm); }
    }
}
#endif