/*======================================================================
  EC 기말/실전 프로그래밍 테스트 올인원 코드 모음 (STM32F411RE)
  ----------------------------------------------------------------------
  ★ 사용 방법
    1. 아래 "#define SNIPPET 7" 의 숫자만 원하는 예제 번호(1 ~ 19)로 바꾸면
       해당 블록 전체가 독립된 main.c 로 즉시 빌드·실행됩니다.
    2. 각 코드 내부의 "// ▼ 수정:" 주석을 보고 시험 문제의 핀 번호,
       임계값, 대기 시간, 동작 조건에 맞게 숫자만 수정하세요.
    3. 모든 코드는 메인 루프에서 delay_ms() 블로킹 없이 TIM1 인터럽트
       기반(500 ms 또는 10 ms 베이스 틱)으로 비블로킹 동작합니다.

  ★ 전체 목차 (Ctrl+F 로 "SNIPPET == 번호" 검색)
  ----------------------------------------------------------------------
  [Part 1. 핵심 기능별 단위 블록 — 필요한 부분만 빠르게 복붙용]
   1 | JADC 2채널(조도 + 아날로그 IR) + 채널별 고장(Fault) 검출 & 로그 출력
   2 | 초음파(TIM4 ICAP + 타임아웃) + 디지털 IR 근접 센서(EXTI/폴링) 동시 측정
   3 | 선형 비례 PWM + 히스테리시스 + 최소 유지 시간 + DC모터 방향보상
   4 | 비블로킹 스탭퍼 모터(10ms 틱) + RC 서보 게이트(50Hz) 동시 제어
   5 | 블루투스(USART6) 비블로킹 문자열/숫자 파서 + 알람 확인(Ack)
   6 | JKIT FND(상태/카운트다운) + 4-Bit LED 바(단계 게이지/알람 점멸)

  [Part 2. 실전 기출 변형 종합 풀코드 — Smart-Farm × Smart-Home 융합]
   7 | [종합 1] JADC(조도+아날로그IR) + DC팬 + 서보 + PWM조명LED + BT
   8 | [종합 2] 초음파 + IR 중심 실전형 (HOME / AWAY 퇴실지연 / ALARM)
   9 | [종합 3] JKIT FND + 4-LED + 버튼(SW1,SW2) + BT(PC_6/PC_7) 종합형
  10 | [종합 4] 서보 대신 비블로킹 스탭퍼 게이트 + 초음파/IR 종합형
  11 | [종합 5] Smart-Farm × pre_test2 융합형 (JADC + PWM 3종 + BT 'K')
  12 | [종합 6] pre_test2 × Smart-Farm 풀조합 (초음파 ICAP + JADC 2채널)
  13 | [종합 7] Smart-Home 3색 RGB LED × 방범/편의 융합형 (HOME/AWAY/ALARM)
  14 | [종합 8] JKIT 풀옵션 + 비블로킹 스탭퍼 + JADC + BT(PC_6/PC_7)

  [Part 3. 출제 유형 확장 예상문제 & 시험장 만능 뼈대]
  15 | [예상 1] Regular ADC 2채널(TIM3 TRGO) + 좌/우 아날로그 IR 차동 제어
  16 | [예상 2] 다단계 속도(OFF/LOW/MID/HIGH) + 안전 인터락(PAUSE -> 직전속도 복귀)
  17 | [예상 3] Input Capture(TIM4) 엔코더/펄스 주기·RPM 계측 + 목표 속도 P-제어
  18 | [예상 4] 하드웨어 PWM 초음파 트리거(TIM3) + JADC 2채널 + 듀얼 UART 완결형
  19 | [예상 5] 시험장 만능 빈칸 뼈대 (Master Exam Skeleton)

  ★ 실전 감점 방지: 핀 / 타이머 충돌 체크리스트 (ecSTM32F4v2 기준)
  ----------------------------------------------------------------------
  1. [가장 흔한 실수] JADC(PA_0)를 쓸 때 DC 팬 PWM도 PA_0(TIM2_CH1)에
     연결하면 핀이 겹칩니다! -> JADC가 PA_0을 쓰면 DC 팬 PWM은 반드시
     PA_15(TIM2_CH1)로 옮기세요. (SNIPPET 7, 11, 12 참고)
  2. [JKIT FND 충돌] JKIT FND는 PA_10, PA_11과 PB_0~PB_7을 사용합니다.
     따라서 JKIT FND를 꽂았을 때는 블루투스(USART6) 기본 핀(PA_11/PA_12)
     대신 옵션 핀 PC_6(TX), PC_7(RX)을 사용해야 합니다! (SNIPPET 9, 14)
  3. [서보 vs USART6 옵션핀] PC_7은 TIM3_CH2(서보)와 USART6_RX가 겹칩니다.
     PC_6/PC_7을 블루투스로 쓰면 서보는 PA_6(TIM3_CH1)으로 옮기세요.
  4. [ecPWM2.c 지원 타이머] PWM_pinmap()은 TIM1~TIM4만 지원합니다.
     PA_1은 TIM5가 아니라 TIM2_CH2에 매핑되므로 주의하세요!
  5. [USART6 인터럽트] ecUART2.c는 USART1/2 NVIC만 켜주므로 USART6 사용 시
     반드시 NVIC_SetPriority(USART6_IRQn, 2); NVIC_EnableIRQ(USART6_IRQn);
     두 줄을 setup()에 직접 넣어야 수신 인터럽트가 동작합니다.
  ======================================================================*/

#define SNIPPET 7   // ▼ 수정: 실행할 예제 번호 선택 (1 ~ 19)

#include "stm32f411xe.h"
#include "ecSTM32F4v2.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>


/*======================================================================
  [SNIPPET 1] JADC 2채널(조도 + 아날로그 IR) + 채널별 센서 고장(Fault) 검출
  - 하드웨어: PA_0(ADC1_IN0 -> JDR1), PA_1(ADC1_IN1 -> JDR2)
  - 트리거  : TIM5 TRGO(125 ms 주기) 자동 변환 -> 완료 시 ADC_IRQHandler 호출
  - 고장판정: 채널별로 5 미만(GND 단락) 또는 4090 초과(VCC 단락/단선) 시
              해당 채널만 이전 정상값을 유지하고 고장 카운트를 증가시킴
  ======================================================================*/
#if SNIPPET == 1
#include "ecADC2.h"

#define LIGHT_ADC_PIN       PA_0    // ▼ 수정: 조도 센서 핀 (ADC1_IN0 -> JDR1)
#define IR_ADC_PIN          PA_1    // ▼ 수정: 아날로그 IR 센서 핀 (ADC1_IN1 -> JDR2)
#define JADC_TRIG_MS        125     // ▼ 수정: JADC 샘플링 주기 [ms]

// ▼ 수정: 센서 극성 반전 (1: 어두울수록/가까울수록 값 증가, 0: 원시값 그대로)
#define LIGHT_INVERT        1
#define IR_INVERT           0

volatile uint32_t raw_jdr1 = 2000, raw_jdr2 = 2000;
volatile uint32_t light_val = 2000, ir_val = 2000;
volatile uint32_t fault_ch1 = 0, fault_ch2 = 0;

void setup(void){
    RCC_PLL_init();                         // 시스템 클럭 84 MHz (APB1=42MHz, APB2=84MHz)
    SysTick_init();                         // 1 ms 시스템 틱(msTicks) 초기화
    USART2_init();                          // PC 시리얼 모니터(PA_2/PA_3, 9600 bps)

    // 1. JADC 2채널 시퀀스 초기화 (배열 순서대로 JDR1, JDR2에 독립 저장됨)
    PinName_t seqCHn[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(seqCHn, 2);

    // 2. TIM5 TRGO 하드웨어 트리거 설정 (125 ms마다 자동 변환 + JEOC 인터럽트 활성)
    JADC_trigger_init(TIM5, JADC_TRIG_MS, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);
}

int main(void){
    setup();
    uint32_t t_print = msTicks;

    while(1){
        // 500 ms마다 현재 센서 값 및 채널별 고장 카운트 출력
        if (msTicks - t_print >= 500){
            t_print += 500;
            printf("[JADC] light=%4lu(raw:%4lu,err:%lu) | IR=%4lu(raw:%4lu,err:%lu)\r\n",
                   (unsigned long)light_val, (unsigned long)raw_jdr1, (unsigned long)fault_ch1,
                   (unsigned long)ir_val,    (unsigned long)raw_jdr2, (unsigned long)fault_ch2);
        }
    }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()){
        uint32_t r1 = JADC_read(1);         // Rank 1 결과 (PA_0 -> JDR1)
        uint32_t r2 = JADC_read(2);         // Rank 2 결과 (PA_1 -> JDR2)

        // 채널 1(조도) 개별 유효성 검사 (단선/포화 시 이전 정상값 유지)
        if (r1 < 5 || r1 > 4090) {
            fault_ch1++;
        } else {
            raw_jdr1  = r1;
            light_val = LIGHT_INVERT ? (4095 - r1) : r1;
        }

        // 채널 2(IR) 개별 유효성 검사
        if (r2 < 5 || r2 > 4090) {
            fault_ch2++;
        } else {
            raw_jdr2 = r2;
            ir_val   = IR_INVERT ? (4095 - r2) : r2;
        }

        clear_ADC_JEOC();                   // JADC는 JDR 읽기만으로 JEOC가 안 지워지므로 필수!
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 2] 초음파(TIM4 ICAP + 타임아웃) + 디지털 IR 근접 센서(EXTI/폴링)
  - 초음파: PA_1(TRIG)에서 500 ms마다 10 us 트리거 펄스를 출력하고,
            PB_6(TIM4_CH1 상승 / CH2 하강 에지)에서 왕복 시간으로 거리(cm) 계산
  - 안전장치: 에코가 돌아오지 않는 단선/타임아웃(3회 연속 미수신) 시 안전값 복귀
  - 디지털 IR: PA_4(EXTI4 양쪽 에지 + 주기적 레벨 동기화)로 채터링·누락 방지
  ======================================================================*/
#if SNIPPET == 2

#define ULTRA_TRIG_PIN      PA_1            // ▼ 수정: 초음파 Trigger 출력 핀
#define ULTRA_ECHO_PIN      PB_6            // ▼ 수정: 초음파 Echo 핀 (TIM4_CH1 권장)
#define IR_DIG_PIN          PA_4            // ▼ 수정: 디지털 IR 센서 핀 (PA_4 -> EXTI4)
#define IR_ACTIVE_LEVEL     0               // ▼ 수정: 0 = 감지 시 LOW(Active-LOW), 1 = HIGH

volatile uint32_t ovf_cnt          = 0;
volatile uint32_t time1            = 0;
volatile uint32_t time2            = 0;
volatile float    distance_cm      = 50.0f;
volatile uint32_t ultra_fault      = 0;
volatile uint8_t  ultra_rx_flag    = 0;
uint8_t           ultra_miss_cnt   = 0;

volatile uint8_t  ir_detected      = 0;
volatile uint32_t ir_edge_cnt      = 0;

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);                           // HC-SR04 최소 10 us 트리거 펄스
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    // 1. 초음파 Trigger 핀 (Digital Output, Push-Pull)
    GPIO_init(ULTRA_TRIG_PIN, OUTPUT);
    GPIO_otype(ULTRA_TRIG_PIN, PUSH_PULL);
    GPIO_write(ULTRA_TRIG_PIN, LOW);

    // 2. 초음파 Echo Input Capture (PB_6 = TIM4_CH1 상승, CH2 하강, 10 us tick)
    // ※ 주의: ecICAP2 규칙상 ICAP_tick()은 반드시 가장 마지막에 호출해야 분주비가 유지됨
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);         // 마이크로초 캡처 정밀도를 위해 최상위 우선순위

    // 3. 디지털 IR 센서 (양쪽 에지 EXTI로 진입/이탈 즉시 감지)
    GPIO_init(IR_DIG_PIN, INPUT);
    GPIO_pupd(IR_DIG_PIN, PULL_UP);
    EXTI_init(IR_DIG_PIN, BOTH, 1);
}

int main(void){
    setup();
    uint32_t t_loop = msTicks;
    trigger_Ultrasonic();

    while(1){
        if (msTicks - t_loop >= 500){
            t_loop += 500;

            // 초음파 에코 타임아웃 감시 (3회 연속 미수신 시 단선/오류 판정)
            if (!ultra_rx_flag){
                if (++ultra_miss_cnt >= 3){
                    ultra_fault++;
                    distance_cm = 50.0f;    // 마지막 근접값 고착 방지용 안전 거리 복귀
                }
            } else {
                ultra_miss_cnt = 0;
            }
            ultra_rx_flag = 0;

            // 레벨 폴링 동기화 (빠른 채터링으로 EXTI 에지 상태가 어긋나는 것 방지)
            uint8_t pin_high = (GPIO_read(IR_DIG_PIN) != 0) ? 1 : 0;
            ir_detected = (pin_high == IR_ACTIVE_LEVEL) ? 1 : 0;

            printf("[SENS] dist=%5.1f cm (fault=%lu) | IR_detect=%d (edges=%lu)\r\n",
                   distance_cm, (unsigned long)ultra_fault,
                   ir_detected, (unsigned long)ir_edge_cnt);

            trigger_Ultrasonic();
        }
    }
}

void TIM4_IRQHandler(void){
    // [중요] 상승 에지(CCIF 1)를 UIF(오버플로우)보다 먼저 확인하여 캡처 직후 오버플로우 유실 방지
    if (is_CCIF(TIM4, 1)){                  // 상승 에지 (Echo HIGH 시작)
        time1   = TIM4->CCR1;
        ovf_cnt = 0;
        clear_CCIF(TIM4, 1);
    }
    if (is_UIF(TIM4)){                      // 16-bit 타이머 오버플로우 (65536 * 10 us = 655.36 ms)
        ovf_cnt++;
        clear_UIF(TIM4);
    }
    if (is_CCIF(TIM4, 2)){                  // 하강 에지 (Echo LOW 종료)
        time2 = TIM4->CCR2;
        uint32_t diff_ticks = (time2 - time1) + (ovf_cnt * 65536U);
        float d = ((float)diff_ticks * 10.0f) / 58.0f;  // 왕복시간[us] / 58 = 거리[cm]

        if (d >= 2.0f && d <= 400.0f){
            distance_cm   = d;
            ultra_rx_flag = 1;
        } else {
            ultra_fault++;
        }
        clear_CCIF(TIM4, 2);
    }
}

void EXTI4_IRQHandler(void){                // PA_4 -> EXTI4 (핀 변경 시 핸들러 이름도 변경!)
    if (is_pending_EXTI(IR_DIG_PIN)){
        uint8_t pin_high = (GPIO_read(IR_DIG_PIN) != 0) ? 1 : 0;
        ir_detected = (pin_high == IR_ACTIVE_LEVEL) ? 1 : 0;
        ir_edge_cnt++;
        clear_pending_EXTI(IR_DIG_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 3] 선형 비례 PWM + 히스테리시스 + 최소 유지 시간 + 방향보상
  - 경계값 떨림(채터링) 방지용 히스테리시스(ON_THRESHOLD vs OFF_THRESHOLD)
  - 한 번 켜지면 최소 N초 동안 꺼지지 않는 최소 유지 시간(min_ticks)
  - DC 모터 드라이버 방향(MOTOR_DIR)에 따른 듀티 보정: |DIR - Target Duty|
  ======================================================================*/
#if SNIPPET == 3

#define FAN_PWM_PIN         PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN         PC_2            // DC 모터 방향 핀
#define LED_PWM_PIN         PB_7            // TIM4_CH2 (1 kHz)

#define MOTOR_DIR           1               // ▼ 수정: DC 모터 방향 (0 또는 1)
#define ON_THRESHOLD        13.0f           // ▼ 수정: 정지 -> 가동 진입 임계값
#define OFF_THRESHOLD       10.0f           // ▼ 수정: 가동 -> 정지 복귀 임계값 (히스테리시스)
#define FULL_THRESHOLD      40.0f           // ▼ 수정: 100% 최대 출력 임계값
#define MIN_RUN_TICKS       4               // ▼ 수정: 4틱 * 500 ms = 최소 2.0초 강제 유지
#define MIN_RUN_DUTY        0.50f           // ▼ 수정: 소형 DC모터 기동 마찰 극복 최소 듀티(50%)

volatile uint8_t tick_500ms = 0;
uint8_t is_running = 0;
uint8_t min_ticks  = 0;

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;

    // 핵심 수식: DIR=1일 때 PWM 핀이 LOW인 구간이 구동 구간이므로 (1.0 - duty)로 반전
    float pin_duty = fabsf((float)MOTOR_DIR - target_duty);
    PWM_duty(FAN_PWM_PIN, pin_duty);
}

void set_Led_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    PWM_duty(LED_PWM_PIN, target_duty);     // LED는 Active-High 직접 출력
}

// 센서 입력값(val)에 따른 비례 + 히스테리시스 + 최소 유지 시간 계산
float compute_Proportional_Duty(float val){
    float duty = 0.0f;

    // 1) 정지 상태 -> ON 임계값 이상일 때만 기동 및 최소 유지 타이머 장전
    if (!is_running){
        if (val >= ON_THRESHOLD){
            is_running = 1;
            min_ticks  = MIN_RUN_TICKS;
        }
    }

    // 2) 가동 상태 -> 선형 비례 매핑 및 최소 유지 시간 보장
    if (is_running){
        if (val >= FULL_THRESHOLD){
            duty = 1.0f;
        } else if (val > OFF_THRESHOLD){
            duty = (val - OFF_THRESHOLD) / (FULL_THRESHOLD - OFF_THRESHOLD);
            if (duty < MIN_RUN_DUTY) duty = MIN_RUN_DUTY;
        } else {
            duty = 0.0f;
        }

        // 최소 유지 시간이 남아있으면 값이 낮아져도 최소 듀티로 강제 유지
        if (min_ticks > 0){
            min_ticks--;
            if (duty < MIN_RUN_DUTY) duty = MIN_RUN_DUTY;
        } else if (val <= OFF_THRESHOLD){
            is_running = 0;
            duty = 0.0f;
        }
    }
    return duty;
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);

    PWM_init_us(FAN_PWM_PIN, 1000);         // 1 kHz (1000 us)
    PWM_init_us(LED_PWM_PIN, 1000);         // 1 kHz (1000 us)
    set_Fan_Duty(0.0f);
    set_Led_Duty(0.0f);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    float sim_val = 8.0f, step = 2.0f;

    while(1){
        if (tick_500ms){
            tick_500ms = 0;

            sim_val += step;
            if (sim_val >= 44.0f || sim_val <= 8.0f) step = -step;

            float d = compute_Proportional_Duty(sim_val);
            set_Fan_Duty(d);
            set_Led_Duty(d);

            printf("val=%4.1f | run=%d | min_ticks=%d | duty=%3d%%\r\n",
                   sim_val, is_running, min_ticks, (int)(d * 100.0f + 0.5f));
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}
void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 4] 비블로킹 스탭퍼 모터(10ms 틱) + RC 서보 게이트(50Hz)
  - ecStepper2.h의 stepper_step(1, dir)은 내부에서 delay_us(_step_delay)를 호출함.
  - ecSysTick2.c의 usTicks는 1 ms(1000 us) 단위로 증가하므로, 10 ms 베이스 틱
    내에서 1스텝씩 끊어 돌리려면 STEPPER_RPM을 8 ~ 14 RPM 범위로 설정할 것!
    (10 RPM -> _step_delay = 2929 us -> 3 ms 소요, 10 ms 주기 내 여유 있게 완료)
  ======================================================================*/
#if SNIPPET == 4
#include "ecStepper2.h"

#define SERVO_PWM_PIN       PC_7            // TIM3_CH2 (50 Hz = 20 ms)
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};  // ▼ 수정: {A, B, A', B'}

#define STEPPER_RPM         10              // ▼ 수정: 권장 8~14 RPM (10 ms 틱 오버런 방지)
#define GATE_OPEN_STEPS     (STEP_PER_REV / 4)  // 2048 / 4 = 512 스텝 (90도 개방)
#define GATE_CLOSE_STEPS    0                   // 0 스텝 (0도 원점 복귀)

volatile uint8_t tick_10ms     = 0;
volatile int32_t current_steps = 0;
volatile int32_t target_steps  = 0;

void set_Servo_Angle(int deg){
    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;
    // 표준 RC 서보: 0도 = 500 us, 90도 = 1500 us, 180도 = 2500 us
    uint32_t pulse_us = 500 + (uint32_t)((deg * 2000) / 180);
    PWM_pulsewidth_us(SERVO_PWM_PIN, pulse_us);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    PWM_init(SERVO_PWM_PIN, 20);            // 20 ms (50 Hz)
    set_Servo_Angle(90);

    stepper_init(FULL, pinStepper);         // FULL 스텝(2048 step/rev) 초기화
    stepper_speed(STEPPER_RPM);             // 스텝당 지연시간(_step_delay) 계산

    TIM_UI_init(TIM1, 10);                  // 10 ms 베이스 틱
}

int main(void){
    setup();
    uint16_t cnt_10ms = 0;
    uint8_t  toggle = 0;

    while(1){
        if (tick_10ms){
            tick_10ms = 0;

            // 1) 매 10 ms마다 스탭퍼 1스텝씩 비블로킹 추종
            if (current_steps < target_steps){
                stepper_step(1, DIR_CW);
                current_steps++;
            } else if (current_steps > target_steps){
                stepper_step(1, DIR_CCW);
                current_steps--;
            } else {
                stepper_stop();             // 목표 위치 도달 시 코일 전류 차단(발열 방지)
            }

            // 2) 5초(500 * 10 ms)마다 개폐 테스트
            if (++cnt_10ms >= 500){
                cnt_10ms = 0;
                toggle ^= 1;
                target_steps = toggle ? GATE_OPEN_STEPS : GATE_CLOSE_STEPS;
                set_Servo_Angle(toggle ? 0 : 90);
                printf("Target=%ld steps | Servo=%d deg\r\n",
                       (long)target_steps, toggle ? 0 : 90);
            }
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_10ms = 1; clear_UIF(TIM1); }
}
void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 5] 블루투스(USART6) 비블로킹 문자열/숫자 파서 + 알람 확인(Ack)
  - 단일 문자 명령('A', 'M', 'F', 'f', 'W', 'w', 'K')과
    줄바꿈(\r 또는 \n)으로 끝나는 숫자 명령("F75\n", "L40\n", "W30\n")을
    인터럽트 내부에서 대기 없이 비블로킹으로 파싱합니다.
  ======================================================================*/
#if SNIPPET == 5

#define BT_TX_PIN           PA_11           // ▼ 수정: JKIT FND 미사용 시 PA_11 / PA_12
#define BT_RX_PIN           PA_12           //         JKIT FND 사용 시 PC_6 / PC_7 로 변경!

volatile uint8_t mode_auto    = 0;          // 0: MANUAL, 1: AUTO
volatile uint8_t alarm_active = 0;          // 1: 알람 발동 중
volatile uint8_t alarm_muted  = 0;          // 1: 'K' 키로 경보 메시지 음소거됨

volatile int manual_fan_pct   = 0;          // 0 ~ 100 %
volatile int manual_led_pct   = 0;          // 0 ~ 100 %
volatile int manual_servo_deg = 90;         // 0 ~ 180 deg

volatile char bt_cmd_char = 0;
volatile int  bt_cmd_num  = -1;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);       // 타이머/캡처보다 낮은 우선순위 부여
    NVIC_EnableIRQ(USART6_IRQn);
}

int main(void){
    setup();
    uint32_t t_msg = msTicks;
    BT_send_str("[MANUAL] BT PARSER READY\r\n");

    while(1){
        // 1초마다 알람 메시지 반복 송신 ('K'로 Ack 된 경우 송신 중단)
        if (msTicks - t_msg >= 1000){
            t_msg += 1000;
            if (alarm_active && !alarm_muted){
                BT_send_str("[ALARM ] WARNING! PRESS 'K' TO ACKNOWLEDGE\r\n");
            }
        }
    }
}

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)){
        uint8_t ch = USART_read(USART6);

        // 1) 줄바꿈(\r, \n) 수신 시 누적된 숫자 명령 확정 (예: "F75\n", "W30\n")
        if (ch == '\r' || ch == '\n'){
            if (bt_cmd_char != 0 && bt_cmd_num >= 0 && !mode_auto && !alarm_active){
                char msg[48];
                if (bt_cmd_char == 'F' || bt_cmd_char == 'f'){
                    manual_fan_pct = (bt_cmd_num > 100) ? 100 : bt_cmd_num;
                    sprintf(msg, "[MANUAL] FAN=%d%%\r\n", manual_fan_pct);
                    BT_send_str(msg);
                } else if (bt_cmd_char == 'L' || bt_cmd_char == 'l'){
                    manual_led_pct = (bt_cmd_num > 100) ? 100 : bt_cmd_num;
                    sprintf(msg, "[MANUAL] LED=%d%%\r\n", manual_led_pct);
                    BT_send_str(msg);
                } else if (bt_cmd_char == 'W' || bt_cmd_char == 'w'){
                    manual_servo_deg = (bt_cmd_num > 180) ? 180 : bt_cmd_num;
                    sprintf(msg, "[MANUAL] WINDOW=%d deg\r\n", manual_servo_deg);
                    BT_send_str(msg);
                }
            }
            bt_cmd_char = 0;
            bt_cmd_num  = -1;
            return;
        }

        // 2) 숫자 입력 중이면 자릿수 누적 (과도한 자릿수 오버플로우 방지)
        if (ch >= '0' && ch <= '9'){
            if (bt_cmd_char != 0){
                if (bt_cmd_num < 0) bt_cmd_num = 0;
                if (bt_cmd_num < 1000) bt_cmd_num = bt_cmd_num * 10 + (ch - '0');
            }
            return;
        }

        // 3) 새 명령 문자 처리
        bt_cmd_char = (char)ch;
        bt_cmd_num  = -1;

        if (ch == 'A' || ch == 'a'){
            mode_auto = 1;
            BT_send_str("[AUTO  ] MODE SELECTED\r\n");
        } else if (ch == 'M' || ch == 'm'){
            mode_auto = 0;
            BT_send_str("[MANUAL] MODE SELECTED\r\n");
        } else if (ch == 'K' || ch == 'k'){
            if (alarm_active){
                alarm_muted = 1;
                BT_send_str("[ALARM ] ACKNOWLEDGED (MUTED)\r\n");
            }
        } else if (ch == 'T'){
            alarm_active = 1; alarm_muted = 0;
            BT_send_str("[ALARM ] TRIGGERED\r\n");
        } else if (ch == 't'){
            alarm_active = 0; alarm_muted = 0;
            BT_send_str("[ALARM ] CLEARED\r\n");
        } else if (!mode_auto && !alarm_active){
            if      (ch == 'F') { manual_fan_pct = 100; BT_send_str("[MANUAL] FAN=100%\r\n"); }
            else if (ch == 'f') { manual_fan_pct = 0;   BT_send_str("[MANUAL] FAN=0%\r\n"); }
            else if (ch == 'W') { manual_servo_deg = 0; BT_send_str("[MANUAL] WINDOW OPEN\r\n"); }
            else if (ch == 'w') { manual_servo_deg = 90;BT_send_str("[MANUAL] WINDOW CLOSE\r\n"); }
        }
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 6] JKIT FND(상태/카운트다운) + 4-Bit LED 바(단계/알람 점멸)
  - ecGPIO2.c의 numberFND[12][8] 배열은 인덱스 0~11까지만 정의되어 있음:
    * 0 ~ 9 : 숫자 '0' ~ '9'
    * 10    : 소수점(dot, dp만 점등)
    * 11    : 전체 소등(blank)
    (※ 12 이상을 넣으면 배열 범위 초과이므로 절대 금지!)
  ======================================================================*/
#if SNIPPET == 6

PinName_t pinFND[8]    = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};
PinName_t ledBar[4]    = {PB_12, PB_13, PB_14, PB_15};

volatile uint8_t tick_500ms = 0;

void set_LED_Bar_Level(uint8_t level){
    for (int i = 0; i < 4; i++){
        GPIO_write(ledBar[i], (i < level) ? HIGH : LOW);
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();

    FND_init(pinFND);
    FND_select_init(selectFND);
    FND_select(0);                          // 0번 자릿수(FND0) 선택 활성화
    FND_display(0);

    for (int i = 0; i < 4; i++){
        GPIO_init(ledBar[i], OUTPUT);
        GPIO_otype(ledBar[i], PUSH_PULL);
        GPIO_write(ledBar[i], LOW);
    }

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    uint8_t demo_step = 0;
    uint8_t blink = 0;

    while(1){
        if (tick_500ms){
            tick_500ms = 0;
            blink ^= 1;

            // 데모: 0(MANUAL) -> 5~1(AUTO 카운트다운) -> 6~9(ALARM 점멸)
            if (demo_step == 0){
                FND_display(0);             // MANUAL 상태 '0'
                set_LED_Bar_Level(0);
            } else if (demo_step <= 5){
                uint8_t remain = 6 - demo_step; // 5 -> 4 -> 3 -> 2 -> 1
                FND_display(remain);
                set_LED_Bar_Level(4 - (remain % 4));
            } else {
                // ALARM 상태: FND 점(10)/공백(11) 및 4-LED 전체 1 Hz 점멸
                FND_display(blink ? 10 : 11);
                set_LED_Bar_Level(blink ? 4 : 0);
            }
            demo_step = (demo_step + 1) % 10;
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}
#endif



/*======================================================================
  [SNIPPET 7] [종합 1] JADC(조도 + 아날로그 IR) + DC팬 + 서보 + PWM조명LED + BT
  ----------------------------------------------------------------------
  ★ 가장 출제 확률이 높은 Smart-Farm × Smart-Home 통합형 풀코드
  1. 센서: PA_0(조도 -> JDR1), PA_1(아날로그 IR -> JDR2), TIM5 TRGO 125 ms
           + 채널별 이상치(단선/포화) 검출 및 고장 보고(Fault Handling)
  2. 액추에이터 (핀 충돌 0% 확정 배선):
     - DC 팬 PWM : PA_15 (TIM2_CH1, 1 kHz) + PC_2 (DIR)  ※ PA_0과 충돌 회피!
     - 서보 게이트: PC_7  (TIM3_CH2, 50 Hz)
     - PWM 조명LED: PB_7  (TIM4_CH2, 1 kHz) -> ALARM 시 OUTPUT 모드 전환 1 Hz 점멸
  ======================================================================*/
#if SNIPPET == 7
#include "ecADC2.h"

// === 핀 정의 ===
#define MODE_BTN_PIN        PC_13           // B1 버튼 (EXTI15_10)
#define FAN_PWM_PIN         PA_15           // TIM2_CH1 (1 kHz) - PA_0(JADC)과 충돌 방지!
#define FAN_DIR_PIN         PC_2            // DC 팬 방향 핀
#define SERVO_PWM_PIN       PC_7            // TIM3_CH2 (50 Hz)
#define LED_PWM_PIN         PB_7            // TIM4_CH2 (1 kHz) - 조명 및 알람 점멸 LED
#define LIGHT_ADC_PIN       PA_0            // JADC1 JDR1 (조도 센서)
#define IR_ADC_PIN          PA_1            // JADC1 JDR2 (아날로그 IR 센서)
#define BT_TX_PIN           PA_11           // USART6 TX
#define BT_RX_PIN           PA_12           // USART6 RX

// === 튜닝 파라미터 (▼ 수정: 문제 조건에 맞춰 숫자만 변경) ===
#define MOTOR_DIR           1               // DC 팬 방향 (0 또는 1)
#define GATE_OPEN_DEG       0               // 서보 열림 각도 [deg]
#define GATE_CLOSE_DEG      90              // 서보 닫힘 각도 [deg]
#define AUTO_DELAY_TICKS    10              // AUTO 진입 대기 시간: 10틱 * 500ms = 5초
#define ALARM_HOLD_TICKS    10              // 알람 진입/해제 지속 판정: 10틱 * 500ms = 5초
#define ALARM_STOPS_MOTORS  1               // 1: 알람 시 팬/서보 정지, 0: 기존 규칙 유지

// ▼ 수정: 조도 센서 설정 (1: 어두울수록 ADC 증가, 0: 밝을수록 ADC 증가)
#define LIGHT_INVERT        1
#define LIGHT_DARK_TH       3200            // 이 값 이상 어두우면 LED 100%
#define LIGHT_BRIGHT_ON     1200            // 소등 상태에서 이 값 이상 어두워져야 점등 시작
#define LIGHT_BRIGHT_OFF    900             // 점등 상태에서 이 값 미만으로 밝아져야 소등
#define LED_MIN_ON_TICKS    4               // LED 최소 점등 유지: 4틱 * 500ms = 2초

// ▼ 수정: 아날로그 IR 센서 설정 (값이 클수록 물체가 가까움)
#define IR_VENT_ON_TH       1500            // 팬 가동 시작 임계값
#define IR_VENT_OFF_TH      1200            // 팬 정지 임계값 (히스테리시스)
#define IR_VENT_FULL_TH     3000            // 팬 100% 및 알람 위험 임계값
#define FAN_MIN_RUN_TICKS   4               // 팬 최소 가동 유지: 4틱 * 500ms = 2초
#define FAN_MIN_RUN_DUTY    0.50f           // DC 팬 정지 마찰 방지 최소 듀티 (50%)

typedef enum { STATE_AUTO = 0, STATE_MANUAL = 1, STATE_ALARM = 2 } FSM_State_t;

volatile FSM_State_t selected_mode = STATE_MANUAL;
FSM_State_t current_state          = STATE_MANUAL;

volatile uint8_t  tick_500ms       = 0;
volatile uint8_t  auto_delay_ticks = 0;
volatile uint32_t last_btn_ms      = 0;

volatile uint32_t light_val = 500, ir_val = 500;
volatile uint32_t adc_fault_cnt = 0;

float   led_duty     = 0.0f;
float   fan_duty     = 0.0f;
int     window_angle = GATE_CLOSE_DEG;

uint8_t led_active   = 0, led_min_ticks = 0;
uint8_t fan_running  = 0, fan_min_ticks = 0;
uint8_t prev_fan_on  = 0;
int     prev_gate    = GATE_CLOSE_DEG;

uint8_t alarm_active      = 0;
uint8_t alarm_muted       = 0;
uint8_t alarm_detect_cnt  = 0;
uint8_t alarm_recover_cnt = 0;
uint8_t led_is_gpio_mode  = 0;              // PWM(AF) <-> GPIO(OUTPUT) 모드 추적 플래그

volatile char bt_cmd_char = 0;
volatile int  bt_cmd_num  = -1;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    float pin_duty = fabsf((float)MOTOR_DIR - target_duty);
    PWM_duty(FAN_PWM_PIN, pin_duty);
}

void set_Servo_Angle(int deg){
    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;
    window_angle = deg;
    uint32_t pulse_us = 500 + (uint32_t)((deg * 2000) / 180);
    PWM_pulsewidth_us(SERVO_PWM_PIN, pulse_us);
}

void set_Led_PWM_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    led_duty = target_duty;

    // ALARM 점멸용 OUTPUT 모드였다면 다시 TIM4 PWM(AF) 모드로 1회만 복구
    if (led_is_gpio_mode){
        GPIO_mode(LED_PWM_PIN, AF);
        led_is_gpio_mode = 0;
    }
    PWM_duty(LED_PWM_PIN, target_duty);
}

void update_Alarm(void){
    uint8_t danger = (ir_val >= IR_VENT_FULL_TH) ? 1 : 0;

    if (!alarm_active){
        if (danger){
            if (++alarm_detect_cnt >= ALARM_HOLD_TICKS){
                alarm_active     = 1;
                alarm_muted      = 0;
                alarm_detect_cnt = 0;
                BT_send_str("[ALARM ] DANGER DETECTED! (Press 'K' to mute)\r\n");
            }
        } else {
            alarm_detect_cnt = 0;
        }
    } else {
        if (!danger){
            if (++alarm_recover_cnt >= ALARM_HOLD_TICKS){
                alarm_active      = 0;
                alarm_muted       = 0;
                alarm_recover_cnt = 0;
                BT_send_str("[ALARM ] CLEARED -> RESUME PREVIOUS MODE\r\n");
            }
        } else {
            alarm_recover_cnt = 0;
        }
    }
}

void update_Auto_Lighting(void){
    float target_led = 0.0f;

    if (!led_active){
        if (light_val >= LIGHT_BRIGHT_ON){
            led_active    = 1;
            led_min_ticks = LED_MIN_ON_TICKS;
        }
    }

    if (led_active){
        if (light_val >= LIGHT_DARK_TH){
            target_led = 1.0f;
        } else if (light_val > LIGHT_BRIGHT_OFF){
            target_led = (float)(light_val - LIGHT_BRIGHT_OFF) /
                         (float)(LIGHT_DARK_TH - LIGHT_BRIGHT_OFF);
        } else {
            target_led = 0.0f;
        }

        if (led_min_ticks > 0){
            led_min_ticks--;
            if (target_led < 0.20f) target_led = 0.20f;
        } else if (light_val <= LIGHT_BRIGHT_OFF){
            led_active = 0;
            target_led = 0.0f;
        }
    }
    set_Led_PWM_Duty(target_led);
}

void update_Auto_Ventilation(void){
    float target_fan = 0.0f;

    if (!fan_running){
        if (ir_val >= IR_VENT_ON_TH){
            fan_running   = 1;
            fan_min_ticks = FAN_MIN_RUN_TICKS;
        }
    }

    if (fan_running){
        if (ir_val >= IR_VENT_FULL_TH){
            target_fan = 1.0f;
        } else if (ir_val > IR_VENT_OFF_TH){
            target_fan = (float)(ir_val - IR_VENT_OFF_TH) /
                         (float)(IR_VENT_FULL_TH - IR_VENT_OFF_TH);
            if (target_fan < FAN_MIN_RUN_DUTY) target_fan = FAN_MIN_RUN_DUTY;
        } else {
            target_fan = 0.0f;
        }

        if (fan_min_ticks > 0){
            fan_min_ticks--;
            if (target_fan < FAN_MIN_RUN_DUTY) target_fan = FAN_MIN_RUN_DUTY;
        } else if (ir_val <= IR_VENT_OFF_TH){
            fan_running = 0;
            target_fan  = 0.0f;
        }
    }
    set_Fan_Duty(target_fan);

    if (fan_running && !prev_fan_on)       BT_send_str("[AUTO  ] FAN ON\r\n");
    else if (!fan_running && prev_fan_on)  BT_send_str("[AUTO  ] FAN OFF\r\n");
    prev_fan_on = fan_running;

    int target_gate = fan_running ? GATE_OPEN_DEG : GATE_CLOSE_DEG;
    set_Servo_Angle(target_gate);
    if (target_gate != prev_gate){
        BT_send_str((target_gate == GATE_OPEN_DEG) ? "[AUTO  ] GATE OPEN\r\n"
                                                   : "[AUTO  ] GATE CLOSE\r\n");
        prev_gate = target_gate;
    }
}

void control_FSM(void){
    switch (current_state){
        case STATE_AUTO:
            if (auto_delay_ticks > 0){
                auto_delay_ticks--;
                led_active = 0; led_min_ticks = 0;
                fan_running = 0; fan_min_ticks = 0;
                prev_fan_on = 0; prev_gate = GATE_CLOSE_DEG;
                set_Led_PWM_Duty(0.0f);
                set_Fan_Duty(0.0f);
                set_Servo_Angle(GATE_CLOSE_DEG);
                if (auto_delay_ticks == 0) BT_send_str("[AUTO  ] 5s DELAY DONE -> ACTIVE\r\n");
            } else {
                update_Auto_Lighting();
                update_Auto_Ventilation();
            }
            break;

        case STATE_MANUAL:
            auto_delay_ticks = 0;
            led_active = 0; led_min_ticks = 0;
            fan_running = 0; fan_min_ticks = 0;
            prev_fan_on = 0; prev_gate = GATE_CLOSE_DEG;
            set_Led_PWM_Duty(led_duty);
            set_Fan_Duty(fan_duty);
            set_Servo_Angle(window_angle);
            break;

        case STATE_ALARM:
            // LED 핀을 OUTPUT 모드로 1회 전환해 500 ms마다 토글 (1 Hz 점멸)
            if (!led_is_gpio_mode){
                GPIO_mode(LED_PWM_PIN, OUTPUT);
                GPIO_write(LED_PWM_PIN, LOW);
                led_is_gpio_mode = 1;
            }
            GPIO_write(LED_PWM_PIN, (GPIO_read(LED_PWM_PIN) == 0) ? HIGH : LOW);

#if ALARM_STOPS_MOTORS
            fan_running = 0; fan_min_ticks = 0;
            prev_fan_on = 0; prev_gate = GATE_CLOSE_DEG;
            set_Fan_Duty(0.0f);
            set_Servo_Angle(GATE_CLOSE_DEG);
#else
            if (selected_mode == STATE_AUTO) update_Auto_Ventilation();
            else { set_Fan_Duty(fan_duty); set_Servo_Angle(window_angle); }
#endif
            break;
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    set_Fan_Duty(0.0f);

    PWM_init(SERVO_PWM_PIN, 20);
    set_Servo_Angle(GATE_CLOSE_DEG);

    PWM_init_us(LED_PWM_PIN, 1000);
    set_Led_PWM_Duty(0.0f);

    PinName_t seqCHn[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(seqCHn, 2);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    GPIO_init(MODE_BTN_PIN, INPUT);
    GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    uint8_t alarm_msg_div = 0;
    BT_send_str("[MANUAL] SYSTEM READY\r\n");

    while(1){
        if (tick_500ms){
            tick_500ms = 0;

            update_Alarm();
            current_state = alarm_active ? STATE_ALARM : selected_mode;
            control_FSM();

            if (alarm_active && !alarm_muted){
                if (++alarm_msg_div >= 4){
                    alarm_msg_div = 0;
                    BT_send_str("[ALARM ] ACTIVE! (Send 'K' to Acknowledge)\r\n");
                }
            } else {
                alarm_msg_div = 0;
            }

            const char *st_str   = (current_state == STATE_ALARM)  ? "ALARM " :
                                   (current_state == STATE_AUTO)   ? "AUTO  " : "MANUAL";
            const char *mode_str = (selected_mode == STATE_AUTO)   ? "AUTO  " : "MANUAL";

            printf("[%s | MODE:%s] light=%4lu IR=%4lu LED=%3d%% fan=%3d%% gate=%3d fault=%lu\r\n",
                   st_str, mode_str, (unsigned long)light_val, (unsigned long)ir_val,
                   (int)(led_duty * 100.0f + 0.5f), (int)(fan_duty * 100.0f + 0.5f),
                   window_angle, (unsigned long)adc_fault_cnt);
        }
    }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()){
        uint32_t r1 = JADC_read(1);
        uint32_t r2 = JADC_read(2);

        // 채널별 독립 고장 판정 (한쪽 센서 미연결 시에도 정상 채널은 계속 갱신)
        if (r1 < 5 || r1 > 4090) adc_fault_cnt++;
        else                     light_val = LIGHT_INVERT ? (4095 - r1) : r1;

        if (r2 < 5 || r2 > 4090) adc_fault_cnt++;
        else                     ir_val = r2;

        clear_ADC_JEOC();
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)){
        if (msTicks - last_btn_ms > 200){   // 200 ms 소프트웨어 디바운싱
            last_btn_ms = msTicks;
            if (selected_mode == STATE_MANUAL){
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = AUTO_DELAY_TICKS;
                BT_send_str("[AUTO  ] MODE SELECTED (5s delay)\r\n");
            } else {
                selected_mode = STATE_MANUAL;
                BT_send_str("[MANUAL] MODE SELECTED\r\n");
            }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)){
        uint8_t ch = USART_read(USART6);

        if (ch == '\r' || ch == '\n'){
            if (bt_cmd_char != 0 && bt_cmd_num >= 0 && selected_mode == STATE_MANUAL && !alarm_active){
                char msg[48];
                if (bt_cmd_char == 'F' || bt_cmd_char == 'f'){
                    int pct = (bt_cmd_num > 100) ? 100 : bt_cmd_num;
                    set_Fan_Duty((float)pct / 100.0f);
                    sprintf(msg, "[MANUAL] FAN=%d%%\r\n", pct);
                    BT_send_str(msg);
                } else if (bt_cmd_char == 'L' || bt_cmd_char == 'l'){
                    int pct = (bt_cmd_num > 100) ? 100 : bt_cmd_num;
                    set_Led_PWM_Duty((float)pct / 100.0f);
                    sprintf(msg, "[MANUAL] LED=%d%%\r\n", pct);
                    BT_send_str(msg);
                } else if (bt_cmd_char == 'W' || bt_cmd_char == 'w'){
                    int deg = (bt_cmd_num > 180) ? 180 : bt_cmd_num;
                    set_Servo_Angle(deg);
                    sprintf(msg, "[MANUAL] GATE=%d deg\r\n", deg);
                    BT_send_str(msg);
                }
            }
            bt_cmd_char = 0;
            bt_cmd_num  = -1;
            return;
        }

        if (ch >= '0' && ch <= '9'){
            if (bt_cmd_char != 0){
                if (bt_cmd_num < 0) bt_cmd_num = 0;
                if (bt_cmd_num < 1000) bt_cmd_num = bt_cmd_num * 10 + (ch - '0');
            }
            return;
        }

        bt_cmd_char = (char)ch;
        bt_cmd_num  = -1;

        if (ch == 'A' || ch == 'a'){
            if (selected_mode != STATE_AUTO){
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = AUTO_DELAY_TICKS;
            }
            BT_send_str("[AUTO  ] MODE SELECTED (5s delay)\r\n");
        } else if (ch == 'M' || ch == 'm'){
            selected_mode = STATE_MANUAL;
            BT_send_str("[MANUAL] MODE SELECTED\r\n");
        } else if (ch == 'K' || ch == 'k'){
            if (alarm_active){
                alarm_muted = 1;
                BT_send_str("[ALARM ] ACKNOWLEDGED\r\n");
            }
        } else if (alarm_active){
            BT_send_str("[ALARM ] LOCKED\r\n");
        } else if (selected_mode == STATE_MANUAL){
            if      (ch == 'F') { set_Fan_Duty(1.0f); BT_send_str("[MANUAL] FAN=100%\r\n"); }
            else if (ch == 'h') { set_Fan_Duty(0.5f); BT_send_str("[MANUAL] FAN=50%\r\n"); }
            else if (ch == 'f') { set_Fan_Duty(0.0f); BT_send_str("[MANUAL] FAN=0%\r\n"); }
            else if (ch == 'L') { set_Led_PWM_Duty(1.0f); BT_send_str("[MANUAL] LED=100%\r\n"); }
            else if (ch == 'l') { set_Led_PWM_Duty(0.0f); BT_send_str("[MANUAL] LED=0%\r\n"); }
            else if (ch == 'W' || ch == 'O') { set_Servo_Angle(GATE_OPEN_DEG);  BT_send_str("[MANUAL] GATE OPEN\r\n"); }
            else if (ch == 'w' || ch == 'C') { set_Servo_Angle(GATE_CLOSE_DEG); BT_send_str("[MANUAL] GATE CLOSE\r\n"); }
        }
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 8] [종합 2] 초음파 + IR 중심 실전형 (HOME / AWAY / ALARM 융합)
  - HOME: IR 감지 시 LD2 3초 점등, 초음파 거리(10~40 cm) 비례 환기 팬 & 서보 게이트
  - AWAY: 5초 퇴실 카운트다운 후 IR 감지 또는 초음파 근접(<= 15 cm) 시 즉시 ALARM 잠금
  - ALARM: LD2 1 Hz 점멸, 액추에이터 폐쇄 정지, BT 'R' 수신 전까지 해제 불가
  ======================================================================*/
#if SNIPPET == 8

#define MODE_BTN_PIN        PC_13           // B1 버튼 (HOME <-> AWAY 토글)
#define FAN_PWM_PIN         PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN         PC_2            // DC 팬 방향 핀
#define SERVO_PWM_PIN       PC_7            // TIM3_CH2 (50 Hz)
#define ULTRA_TRIG_PIN      PA_1            // 초음파 TRIG
#define ULTRA_ECHO_PIN      PB_6            // 초음파 ECHO (TIM4 ICAP)
#define IR_SENSOR_PIN       PA_4            // 디지털 IR 센서 (Active-LOW)
#define STATUS_LED_PIN      PA_5            // 온보드 LD2 (편의점등 / 경보점멸)
#define BT_TX_PIN           PA_11           // USART6 TX
#define BT_RX_PIN           PA_12           // USART6 RX

#define MOTOR_DIR           1               // ▼ 수정: DC 모터 방향 (0 또는 1)
#define GATE_OPEN_DEG       0
#define GATE_CLOSE_DEG      90
#define EXIT_DELAY_TICKS    10              // ▼ 수정: AWAY 퇴실 카운트다운 (10틱 * 500ms = 5초)
#define HOME_LIGHT_TICKS    6               // ▼ 수정: HOME에서 IR 감지 시 점등 유지 (6틱 = 3초)
#define INTRUSION_DIST_CM   15.0f           // ▼ 수정: AWAY 모드 초음파 침입 판정 거리 [cm]
#define FAN_MIN_RUN_DUTY    0.50f

typedef enum { STATE_HOME = 0, STATE_AWAY = 1, STATE_ALARM = 2 } Home_State_t;

volatile Home_State_t selected_mode = STATE_HOME;
Home_State_t current_state          = STATE_HOME;

volatile uint8_t  tick_500ms       = 0;
volatile uint8_t  exit_delay_ticks = 0;
volatile uint8_t  home_light_ticks = 0;
volatile uint8_t  alarm_locked     = 0;
volatile uint32_t last_btn_ms      = 0;

volatile uint32_t ovf_cnt     = 0, time1 = 0, time2 = 0;
volatile float    distance_cm = 50.0f;
volatile uint8_t  ultra_rx_ok = 0;
uint8_t           ultra_miss  = 0;

float   fan_duty     = 0.0f;
int     window_angle = GATE_CLOSE_DEG;
uint8_t fan_running  = 0, fan_min_ticks = 0;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0; if (deg > 180) deg = 180;
    window_angle = deg;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void update_Home_Ventilation(void){
    float target = 0.0f;
    if (!fan_running && distance_cm >= 13.0f){ fan_running = 1; fan_min_ticks = 4; }
    if (fan_running){
        if      (distance_cm >= 40.0f) target = 1.0f;
        else if (distance_cm >  10.0f){
            target = (distance_cm - 10.0f) / 30.0f;
            if (target < FAN_MIN_RUN_DUTY) target = FAN_MIN_RUN_DUTY;
        }
        if (fan_min_ticks > 0){ fan_min_ticks--; if (target < FAN_MIN_RUN_DUTY) target = FAN_MIN_RUN_DUTY; }
        else if (distance_cm <= 10.0f){ fan_running = 0; target = 0.0f; }
    }
    set_Fan_Duty(target);

    if (distance_cm > 10.0f && distance_cm <= 20.0f) set_Servo_Angle(GATE_OPEN_DEG);
    else if (distance_cm > 25.0f)                    set_Servo_Angle(GATE_CLOSE_DEG);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(FAN_DIR_PIN, OUTPUT); GPIO_otype(FAN_DIR_PIN, PUSH_PULL); GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000); set_Fan_Duty(0.0f);
    PWM_init(SERVO_PWM_PIN, 20);    set_Servo_Angle(GATE_CLOSE_DEG);

    GPIO_init(STATUS_LED_PIN, OUTPUT); GPIO_write(STATUS_LED_PIN, LOW);
    GPIO_init(IR_SENSOR_PIN, INPUT);   GPIO_pupd(IR_SENSOR_PIN, PULL_UP);

    GPIO_init(ULTRA_TRIG_PIN, OUTPUT); GPIO_write(ULTRA_TRIG_PIN, LOW);
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(MODE_BTN_PIN, INPUT); GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    trigger_Ultrasonic();
    BT_send_str("[HOME  ] SYSTEM READY\r\n");

    while(1){
        if (tick_500ms){
            tick_500ms = 0;

            // 초음파 타임아웃 보호 (에코 미수신 시 거짓 침입 오경보 방지)
            if (!ultra_rx_ok){
                if (++ultra_miss >= 3) distance_cm = 50.0f;
            } else {
                ultra_miss = 0;
            }
            ultra_rx_ok = 0;

            uint8_t ir_detect = (GPIO_read(IR_SENSOR_PIN) == 0) ? 1 : 0; // Active-LOW

            // AWAY 모드(퇴실 카운트다운 종료 후)에서 침입 감지 시 즉시 ALARM 잠금
            if (selected_mode == STATE_AWAY && exit_delay_ticks == 0 && !alarm_locked){
                if (ir_detect || distance_cm <= INTRUSION_DIST_CM){
                    alarm_locked = 1;
                    BT_send_str("[ALARM ] INTRUSION DETECTED! (Send 'R' to Reset)\r\n");
                }
            }

            current_state = alarm_locked ? STATE_ALARM : selected_mode;

            switch (current_state){
                case STATE_HOME:
                    exit_delay_ticks = 0;
                    if (ir_detect) home_light_ticks = HOME_LIGHT_TICKS;
                    if (home_light_ticks > 0){
                        home_light_ticks--;
                        GPIO_write(STATUS_LED_PIN, HIGH);
                    } else {
                        GPIO_write(STATUS_LED_PIN, LOW);
                    }
                    update_Home_Ventilation();
                    break;

                case STATE_AWAY:
                    home_light_ticks = 0;
                    fan_running = 0; fan_min_ticks = 0;
                    set_Fan_Duty(0.0f);
                    set_Servo_Angle(GATE_CLOSE_DEG);

                    if (exit_delay_ticks > 0){
                        GPIO_write(STATUS_LED_PIN, HIGH);
                        exit_delay_ticks--;
                        if (exit_delay_ticks == 0){
                            GPIO_write(STATUS_LED_PIN, LOW);
                            BT_send_str("[AWAY  ] ARMED! MONITORING ACTIVE\r\n");
                        }
                    } else {
                        GPIO_write(STATUS_LED_PIN, LOW);
                    }
                    break;

                case STATE_ALARM:
                    GPIO_write(STATUS_LED_PIN, (GPIO_read(STATUS_LED_PIN) == 0) ? HIGH : LOW);
                    fan_running = 0; fan_min_ticks = 0;
                    set_Fan_Duty(0.0f);
                    set_Servo_Angle(GATE_CLOSE_DEG);
                    break;
            }

            const char *st_str = (current_state == STATE_ALARM) ? "ALARM" :
                                 (current_state == STATE_AWAY)  ? "AWAY " : "HOME ";
            printf("[%s] dist=%5.1fcm IR=%d fan=%3d%% gate=%3d exit_cnt=%d\r\n",
                   st_str, distance_cm, ir_detect,
                   (int)(fan_duty * 100.0f + 0.5f), window_angle, exit_delay_ticks);

            trigger_Ultrasonic();
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)){ time1 = TIM4->CCR1; ovf_cnt = 0; clear_CCIF(TIM4, 1); }
    if (is_UIF(TIM4)){ ovf_cnt++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)){
        time2 = TIM4->CCR2;
        float d = ((float)((time2 - time1) + (ovf_cnt * 65536U)) * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f){ distance_cm = d; ultra_rx_ok = 1; }
        clear_CCIF(TIM4, 2);
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)){
        if (!alarm_locked && (msTicks - last_btn_ms > 200)){
            last_btn_ms = msTicks;
            if (selected_mode == STATE_HOME){
                selected_mode    = STATE_AWAY;
                exit_delay_ticks = EXIT_DELAY_TICKS;
                BT_send_str("[AWAY  ] EXIT COUNTDOWN 5s\r\n");
            } else {
                selected_mode = STATE_HOME;
                BT_send_str("[HOME  ] MODE SELECTED\r\n");
            }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)){
        uint8_t ch = USART_read(USART6);
        if (ch == 'R' || ch == 'r'){
            alarm_locked = 0;
            BT_send_str("[ALARM ] RESET BY REMOTE\r\n");
        } else if (!alarm_locked){
            if (ch == 'W' || ch == 'w'){
                selected_mode = STATE_AWAY; exit_delay_ticks = EXIT_DELAY_TICKS;
                BT_send_str("[AWAY  ] EXIT COUNTDOWN 5s\r\n");
            } else if (ch == 'H' || ch == 'h'){
                selected_mode = STATE_HOME;
                BT_send_str("[HOME  ] MODE SELECTED\r\n");
            }
        }
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 9] [종합 3] JKIT FND + 4-LED + 버튼(SW1,SW2) + BT(PC_6/PC_7)
  - JKIT FND가 PA_10, PA_11을 사용하므로 USART6는 옵션 핀 PC_6(TX), PC_7(RX) 사용
  - PC_7이 블루투스 RX이므로 서보 모터는 PA_6 (TIM3_CH1)으로 이동해 충돌 회피
  ======================================================================*/
#if SNIPPET == 9

PinName_t pinFND[8]    = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};
PinName_t ledBar[4]    = {PB_12, PB_13, PB_14, PB_15};

#define JKIT_SW1_PIN        PD_2            // EXTI2
#define JKIT_SW2_PIN        PA_4            // EXTI4
#define FAN_PWM_PIN         PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN         PC_2            // DC 팬 방향
#define SERVO_PWM_PIN       PA_6            // TIM3_CH1 (50 Hz) - PC_7과 충돌 방지!
#define BT_TX_PIN           PC_6            // USART6 Option TX
#define BT_RX_PIN           PC_7            // USART6 Option RX

#define MOTOR_DIR           1
#define AUTO_DELAY_TICKS    10              // 5초 대기

typedef enum { STATE_AUTO = 0, STATE_MANUAL = 1, STATE_ALARM = 2 } JKIT_State_t;

volatile JKIT_State_t selected_mode = STATE_MANUAL;
volatile uint8_t alarm_flag       = 0;
volatile uint8_t manual_level     = 0;      // 0 ~ 3 단계
volatile uint8_t auto_delay_ticks = 0;
volatile uint8_t tick_500ms       = 0;
volatile uint32_t last_sw1 = 0, last_sw2 = 0;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0; if (deg > 180) deg = 180;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void set_LED_Bar(uint8_t count){
    for (int i = 0; i < 4; i++) GPIO_write(ledBar[i], (i < count) ? HIGH : LOW);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    FND_init(pinFND);
    FND_select_init(selectFND);
    FND_select(0);
    FND_display(0);

    for (int i = 0; i < 4; i++){
        GPIO_init(ledBar[i], OUTPUT);
        GPIO_otype(ledBar[i], PUSH_PULL);
        GPIO_write(ledBar[i], LOW);
    }

    GPIO_init(FAN_DIR_PIN, OUTPUT); GPIO_otype(FAN_DIR_PIN, PUSH_PULL); GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000); set_Fan_Duty(0.0f);
    PWM_init(SERVO_PWM_PIN, 20);    set_Servo_Angle(90);

    GPIO_init(JKIT_SW1_PIN, INPUT); GPIO_pupd(JKIT_SW1_PIN, PULL_UP);
    GPIO_init(JKIT_SW2_PIN, INPUT); GPIO_pupd(JKIT_SW2_PIN, PULL_UP);
    EXTI_init(JKIT_SW1_PIN, FALL, 1);
    EXTI_init(JKIT_SW2_PIN, FALL, 1);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    uint8_t auto_cycle = 0, blink = 0;
    const float level_duty[4] = {0.0f, 0.50f, 0.75f, 1.0f};
    const int   level_deg[4]  = {90,   60,    30,    0};

    BT_send_str("[MANUAL] JKIT SYSTEM READY\r\n");

    while(1){
        if (tick_500ms){
            tick_500ms = 0;
            blink ^= 1;

            JKIT_State_t st = alarm_flag ? STATE_ALARM : selected_mode;

            if (st == STATE_ALARM){
                FND_display(blink ? 10 : 11);   // FND 점(10)/공백(11) 1 Hz 점멸
                set_LED_Bar(blink ? 4 : 0);     // 4-LED 전체 1 Hz 점멸
                set_Fan_Duty(0.0f);
                set_Servo_Angle(90);
            } else if (st == STATE_MANUAL){
                FND_display(manual_level);
                set_LED_Bar(manual_level);
                set_Fan_Duty(level_duty[manual_level]);
                set_Servo_Angle(level_deg[manual_level]);
            } else {
                if (auto_delay_ticks > 0){
                    uint8_t sec = (auto_delay_ticks + 1) / 2; // 5 -> 4 -> 3 -> 2 -> 1
                    FND_display(sec);
                    set_LED_Bar(0);
                    set_Fan_Duty(0.0f);
                    set_Servo_Angle(90);
                    auto_delay_ticks--;
                } else {
                    uint8_t lv = (auto_cycle / 4) % 3 + 1;
                    auto_cycle++;
                    FND_display(lv);
                    set_LED_Bar(lv);
                    set_Fan_Duty(level_duty[lv]);
                    set_Servo_Angle(level_deg[lv]);
                }
            }
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}

void EXTI2_IRQHandler(void){                // SW1 (PD_2): 알람 해제 또는 모드 전환
    if (is_pending_EXTI(JKIT_SW1_PIN)){
        if (msTicks - last_sw1 > 200){
            last_sw1 = msTicks;
            if (alarm_flag){
                alarm_flag = 0;
                BT_send_str("[ALARM ] CLEARED BY SW1\r\n");
            } else if (selected_mode == STATE_MANUAL){
                selected_mode = STATE_AUTO; auto_delay_ticks = AUTO_DELAY_TICKS;
                BT_send_str("[AUTO  ] MODE SELECTED\r\n");
            } else {
                selected_mode = STATE_MANUAL;
                BT_send_str("[MANUAL] MODE SELECTED\r\n");
            }
        }
        clear_pending_EXTI(JKIT_SW1_PIN);
    }
}

void EXTI4_IRQHandler(void){                // SW2 (PA_4): MANUAL 단계 순환 / AUTO 비상정지
    if (is_pending_EXTI(JKIT_SW2_PIN)){
        if (msTicks - last_sw2 > 200){
            last_sw2 = msTicks;
            if (selected_mode == STATE_MANUAL && !alarm_flag){
                manual_level = (manual_level + 1) % 4;
            } else if (selected_mode == STATE_AUTO){
                alarm_flag = 1;
                BT_send_str("[ALARM ] TRIGGERED BY SW2\r\n");
            }
        }
        clear_pending_EXTI(JKIT_SW2_PIN);
    }
}

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)){
        uint8_t ch = USART_read(USART6);
        if      (ch == 'A' || ch == 'a'){ selected_mode = STATE_AUTO; auto_delay_ticks = AUTO_DELAY_TICKS; }
        else if (ch == 'M' || ch == 'm'){ selected_mode = STATE_MANUAL; }
        else if (ch == 'R' || ch == 'r'){ alarm_flag = 0; }
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 10] [종합 4] 비블로킹 스탭퍼 게이트 + DC팬 + 초음파/IR 종합형
  - TIM1을 10 ms 주기로 돌리며:
    * 매 10 ms(1틱)마다: 스탭퍼 목표 스텝까지 1스텝씩 비블로킹 이동
    * 매 500 ms(50틱)마다: 센서 판정, FSM 전이, DC 팬 제어, 초음파 트리거
  ======================================================================*/
#if SNIPPET == 10
#include "ecStepper2.h"

#define MODE_BTN_PIN        PC_13
#define FAN_PWM_PIN         PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN         PC_2
#define ULTRA_TRIG_PIN      PA_1
#define ULTRA_ECHO_PIN      PB_6            // TIM4 ICAP
#define IR_SENSOR_PIN       PA_4            // 디지털 IR (Active-LOW -> 5초 지속 시 ALARM)
#define ALARM_LED_PIN       PA_5
#define BT_TX_PIN           PA_11
#define BT_RX_PIN           PA_12
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};

#define MOTOR_DIR           1
#define GATE_OPEN_STEPS     (STEP_PER_REV / 4)  // 512 스텝 (90도 개방)
#define GATE_CLOSE_STEPS    0                   // 0 스텝 (닫힘)
#define FAN_MIN_RUN_DUTY    0.50f

typedef enum { STATE_AUTO = 0, STATE_MANUAL = 1, STATE_ALARM = 2 } Gate_State_t;

volatile Gate_State_t selected_mode = STATE_MANUAL;
Gate_State_t current_state          = STATE_MANUAL;

volatile uint8_t  tick_10ms        = 0;
volatile uint8_t  auto_delay_ticks = 0;
volatile int32_t  current_steps    = 0;
volatile int32_t  target_steps     = 0;
volatile uint32_t last_btn_ms      = 0;

volatile uint32_t ovf_cnt = 0, time1 = 0, time2 = 0;
volatile float    distance_cm = 50.0f;
volatile uint8_t  ultra_rx_ok = 0;
uint8_t           ultra_miss  = 0;

float   fan_duty = 0.0f;
uint8_t fan_running = 0, fan_min_ticks = 0;
uint8_t alarm_active = 0, alarm_det_cnt = 0, alarm_rec_cnt = 0;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(FAN_DIR_PIN, OUTPUT); GPIO_otype(FAN_DIR_PIN, PUSH_PULL); GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000); set_Fan_Duty(0.0f);

    stepper_init(FULL, pinStepper);
    stepper_speed(10);                      // 10 RPM (10 ms 틱 주기 내 안전 동작)

    GPIO_init(ALARM_LED_PIN, OUTPUT); GPIO_write(ALARM_LED_PIN, LOW);
    GPIO_init(IR_SENSOR_PIN, INPUT);  GPIO_pupd(IR_SENSOR_PIN, PULL_UP);

    GPIO_init(ULTRA_TRIG_PIN, OUTPUT); GPIO_write(ULTRA_TRIG_PIN, LOW);
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(MODE_BTN_PIN, INPUT); GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    TIM_UI_init(TIM1, 10);                  // 10 ms 베이스 틱
}

int main(void){
    setup();
    uint8_t div_500ms = 0;
    trigger_Ultrasonic();
    BT_send_str("[MANUAL] STEPPER GATE READY\r\n");

    while(1){
        if (tick_10ms){
            tick_10ms = 0;

            // [10 ms 태스크] 스탭퍼 모터 1스텝 비블로킹 추종
            if (current_steps < target_steps){
                stepper_step(1, DIR_CW);
                current_steps++;
            } else if (current_steps > target_steps){
                stepper_step(1, DIR_CCW);
                current_steps--;
            } else {
                stepper_stop();
            }

            // [500 ms 태스크] 50틱마다 FSM 및 센서 판정
            if (++div_500ms >= 50){
                div_500ms = 0;

                if (!ultra_rx_ok){
                    if (++ultra_miss >= 3) distance_cm = 50.0f;
                } else {
                    ultra_miss = 0;
                }
                ultra_rx_ok = 0;

                uint8_t ir_det = (GPIO_read(IR_SENSOR_PIN) == 0) ? 1 : 0;
                if (!alarm_active){
                    if (ir_det){ if (++alarm_det_cnt >= 10){ alarm_active = 1; alarm_det_cnt = 0; BT_send_str("[ALARM ] IR BLOCKED\r\n"); } }
                    else alarm_det_cnt = 0;
                } else {
                    if (!ir_det){ if (++alarm_rec_cnt >= 10){ alarm_active = 0; alarm_rec_cnt = 0; BT_send_str("[ALARM ] CLEARED\r\n"); } }
                    else alarm_rec_cnt = 0;
                }

                current_state = alarm_active ? STATE_ALARM : selected_mode;

                if (current_state == STATE_AUTO){
                    GPIO_write(ALARM_LED_PIN, LOW);
                    if (auto_delay_ticks > 0){
                        auto_delay_ticks--;
                        set_Fan_Duty(0.0f);
                        target_steps = GATE_CLOSE_STEPS;
                    } else {
                        float td = 0.0f;
                        if (!fan_running && distance_cm >= 13.0f){ fan_running = 1; fan_min_ticks = 4; }
                        if (fan_running){
                            if (distance_cm >= 40.0f) td = 1.0f;
                            else if (distance_cm > 10.0f){
                                td = (distance_cm - 10.0f) / 30.0f;
                                if (td < FAN_MIN_RUN_DUTY) td = FAN_MIN_RUN_DUTY;
                            }
                            if (fan_min_ticks > 0){ fan_min_ticks--; if (td < FAN_MIN_RUN_DUTY) td = FAN_MIN_RUN_DUTY; }
                            else if (distance_cm <= 10.0f){ fan_running = 0; td = 0.0f; }
                        }
                        set_Fan_Duty(td);

                        if (distance_cm > 10.0f && distance_cm <= 20.0f) target_steps = GATE_OPEN_STEPS;
                        else if (distance_cm > 25.0f)                    target_steps = GATE_CLOSE_STEPS;
                    }
                } else if (current_state == STATE_MANUAL){
                    auto_delay_ticks = 0; fan_running = 0; fan_min_ticks = 0;
                    GPIO_write(ALARM_LED_PIN, LOW);
                    set_Fan_Duty(fan_duty);
                } else {
                    GPIO_write(ALARM_LED_PIN, (GPIO_read(ALARM_LED_PIN) == 0) ? HIGH : LOW);
                    fan_running = 0; fan_min_ticks = 0;
                    set_Fan_Duty(0.0f);
                    target_steps = GATE_CLOSE_STEPS;
                }

                const char *st_str = (current_state == STATE_ALARM) ? "ALARM " :
                                     (current_state == STATE_AUTO)  ? "AUTO  " : "MANUAL";
                printf("[%s] dist=%5.1fcm fan=%3d%% steps=%ld/%ld\r\n",
                       st_str, distance_cm, (int)(fan_duty * 100.0f + 0.5f),
                       (long)current_steps, (long)target_steps);

                trigger_Ultrasonic();
            }
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_10ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)){ time1 = TIM4->CCR1; ovf_cnt = 0; clear_CCIF(TIM4, 1); }
    if (is_UIF(TIM4)){ ovf_cnt++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)){
        time2 = TIM4->CCR2;
        float d = ((float)((time2 - time1) + (ovf_cnt * 65536U)) * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f){ distance_cm = d; ultra_rx_ok = 1; }
        clear_CCIF(TIM4, 2);
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)){
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            if (selected_mode == STATE_MANUAL){ selected_mode = STATE_AUTO; auto_delay_ticks = 10; }
            else selected_mode = STATE_MANUAL;
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)){
        uint8_t ch = USART_read(USART6);
        if      (ch == 'A' || ch == 'a'){ selected_mode = STATE_AUTO; auto_delay_ticks = 10; BT_send_str("[AUTO  ] SELECTED\r\n"); }
        else if (ch == 'M' || ch == 'm'){ selected_mode = STATE_MANUAL; BT_send_str("[MANUAL] SELECTED\r\n"); }
        else if (!alarm_active && selected_mode == STATE_MANUAL){
            if      (ch == 'F') { set_Fan_Duty(1.0f); BT_send_str("[MANUAL] FAN=100%\r\n"); }
            else if (ch == 'f') { set_Fan_Duty(0.0f); BT_send_str("[MANUAL] FAN=0%\r\n"); }
            else if (ch == 'W') { target_steps = GATE_OPEN_STEPS;  BT_send_str("[MANUAL] GATE OPEN\r\n"); }
            else if (ch == 'w') { target_steps = GATE_CLOSE_STEPS; BT_send_str("[MANUAL] GATE CLOSE\r\n"); }
        }
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 11] [종합 5] Smart-Farm × pre_test2 융합형 (JADC + PWM 3종 + BT 'K')
  - 수정사항: #if 전처리기 문법 교정, #include "ecADC2.h" 추가,
    LED_PWM_PIN 모드 전환 플래그(led_is_gpio_mode) 및 버튼 디바운싱 추가
  ======================================================================*/
#if SNIPPET == 11
#include "ecADC2.h"

#define LIGHT_ADC_PIN        PA_0
#define IR_ADC_PIN           PA_1
#define FAN_PWM_PIN          PA_15           // TIM2_CH1 (PA_0 JADC와 충돌 회피)
#define FAN_DIR_PIN          PC_2
#define SERVO_PWM_PIN        PC_7            // TIM3_CH2 (50 Hz)
#define LED_PWM_PIN          PB_7            // TIM4_CH2 (1 kHz)
#define MODE_BTN_PIN         PC_13
#define BT_TX_PIN            PA_11
#define BT_RX_PIN            PA_12

#define MOTOR_DIR            0
#define PWM_PERIOD_US        1000
#define GATE_CLOSE_DEG       90
#define GATE_OPEN_DEG        30

#define STATE_MANUAL         0
#define STATE_AUTO           1
#define STATE_ALARM          2

#define AUTO_DELAY_TICKS     10              // 5.0 s (10 * 500 ms)
#define ALARM_HOLD_TICKS     10              // 5.0 s 연속 감지/해제
#define LED_MIN_ON_TICKS     4               // 2.0 s 최소 점등 유지
#define LIGHT_DARK_TH        500
#define LIGHT_BRIGHT_TH      3500
#define LIGHT_HYST           200
#define IR_ALARM_TH          2400

volatile uint8_t  tick_500ms        = 0;
volatile uint16_t raw_light         = 2000;
volatile uint16_t raw_ir            = 0;
volatile uint32_t last_btn_ms       = 0;

volatile uint8_t  selected_mode     = STATE_MANUAL;
volatile uint8_t  current_state     = STATE_MANUAL;
volatile uint8_t  auto_delay_ticks  = 0;

volatile uint8_t  alarm_active      = 0;
volatile uint8_t  bt_alarm_muted    = 0;
uint8_t           alarm_det_cnt     = 0;
uint8_t           alarm_rec_cnt     = 0;
uint8_t           sensor_fault      = 0;
uint8_t           fault_streak      = 0;

volatile float    fan_duty          = 0.0f;
volatile float    led_duty          = 0.0f;
volatile int      gate_angle        = GATE_CLOSE_DEG;
uint8_t           led_is_on         = 0;
uint8_t           led_on_ticks      = 0;
uint8_t           alarm_blink_state = 0;
uint8_t           led_is_gpio_mode  = 0;

volatile char     bt_cmd_type       = 0;
volatile int      bt_cmd_val        = -1;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    gate_angle = deg;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void set_LED_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    led_duty = target_duty;
    if (led_is_gpio_mode){
        GPIO_mode(LED_PWM_PIN, AF);
        led_is_gpio_mode = 0;
    }
    PWM_duty(LED_PWM_PIN, target_duty);
}

void update_Sensors_and_Alarm(void){
    uint16_t l = raw_light;
    uint16_t ir = raw_ir;

    if (l < 5 || l > 4090 || ir < 5 || ir > 4090) {
        if (++fault_streak >= 2) sensor_fault = 1;
    } else {
        fault_streak = 0;
        sensor_fault = 0;
    }

    uint8_t detected = (!sensor_fault && (ir >= IR_ALARM_TH)) ? 1 : 0;
    if (!alarm_active) {
        if (detected) {
            if (++alarm_det_cnt >= ALARM_HOLD_TICKS) {
                alarm_active   = 1;
                bt_alarm_muted = 0;
                alarm_det_cnt  = 0;
            }
        } else {
            alarm_det_cnt = 0;
        }
    } else {
        if (!detected) {
            if (++alarm_rec_cnt >= ALARM_HOLD_TICKS) {
                alarm_active   = 0;
                bt_alarm_muted = 0;
                alarm_rec_cnt  = 0;
            }
        } else {
            alarm_rec_cnt = 0;
        }
    }
}

void update_Auto_Control(void){
    if (auto_delay_ticks > 0) {
        auto_delay_ticks--;
        led_is_on = 0;
        led_on_ticks = 0;
        set_LED_Duty(0.0f);
        set_Fan_Duty(0.0f);
        set_Servo_Angle(GATE_CLOSE_DEG);
        return;
    }

    int light_val = 4095 - (int)raw_light;
    float target_led = 0.0f;

    if (!led_is_on) {
        if (light_val <= (LIGHT_BRIGHT_TH - LIGHT_HYST)) {
            led_is_on = 1;
            led_on_ticks = LED_MIN_ON_TICKS;
        }
    }

    if (led_is_on) {
        if (led_on_ticks > 0) led_on_ticks--;
        if (light_val >= LIGHT_BRIGHT_TH && led_on_ticks == 0) {
            led_is_on = 0;
            target_led = 0.0f;
        } else if (light_val <= LIGHT_DARK_TH) {
            target_led = 1.0f;
        } else if (light_val >= LIGHT_BRIGHT_TH) {
            target_led = 0.05f;
        } else {
            target_led = (float)(LIGHT_BRIGHT_TH - light_val) / (float)(LIGHT_BRIGHT_TH - LIGHT_DARK_TH);
        }
    }
    set_LED_Duty(target_led);

    if (sensor_fault || raw_ir >= 1800) {
        set_Fan_Duty(1.0f);
        set_Servo_Angle(GATE_OPEN_DEG);
    } else if (raw_ir < 1500) {
        set_Fan_Duty(0.0f);
        set_Servo_Angle(GATE_CLOSE_DEG);
    }
}

void control_FSM(void){
    if (current_state == STATE_ALARM) {
        if (!led_is_gpio_mode){
            GPIO_mode(LED_PWM_PIN, OUTPUT);
            led_is_gpio_mode = 1;
        }
        alarm_blink_state ^= 1;
        GPIO_write(LED_PWM_PIN, alarm_blink_state);

        if (selected_mode == STATE_AUTO) {
            set_Fan_Duty(1.0f);
            set_Servo_Angle(GATE_OPEN_DEG);
        } else {
            set_Fan_Duty(fan_duty);
            set_Servo_Angle(gate_angle);
        }

        if (!bt_alarm_muted) {
            BT_send_str("[ALARM] ADD WATER / IR ALERT! (Send 'K' to mute)\r\n");
        }
        return;
    }

    alarm_blink_state = 0;

    if (current_state == STATE_AUTO) {
        update_Auto_Control();
    } else {
        set_LED_Duty(led_duty);
        set_Fan_Duty(fan_duty);
        set_Servo_Angle(gate_angle);
    }
}

void process_BT_char(uint8_t ch){
    if (ch == '\r' || ch == '\n') {
        if (bt_cmd_type != 0 && bt_cmd_val >= 0 && selected_mode == STATE_MANUAL && !alarm_active) {
            if (bt_cmd_type == 'L' || bt_cmd_type == 'l') {
                int pct = (bt_cmd_val > 100) ? 100 : bt_cmd_val;
                led_duty = (float)pct / 100.0f;
            } else if (bt_cmd_type == 'F' || bt_cmd_type == 'f') {
                int pct = (bt_cmd_val > 100) ? 100 : bt_cmd_val;
                fan_duty = (float)pct / 100.0f;
            } else if (bt_cmd_type == 'W' || bt_cmd_type == 'w') {
                int ang = (bt_cmd_val > 180) ? 180 : bt_cmd_val;
                gate_angle = ang;
            }
        }
        bt_cmd_type = 0;
        bt_cmd_val  = -1;
        return;
    }

    if (ch >= '0' && ch <= '9') {
        if (bt_cmd_type != 0) {
            if (bt_cmd_val < 0) bt_cmd_val = 0;
            if (bt_cmd_val < 1000) bt_cmd_val = bt_cmd_val * 10 + (ch - '0');
        }
        return;
    }

    bt_cmd_type = (char)ch;
    bt_cmd_val  = -1;

    switch (ch) {
        case 'A': case 'a':
            if (selected_mode != STATE_AUTO) {
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = AUTO_DELAY_TICKS;
                BT_send_str("MODE: AUTO (5s delay)\r\n");
            }
            break;
        case 'M': case 'm':
            selected_mode    = STATE_MANUAL;
            auto_delay_ticks = 0;
            BT_send_str("MODE: MANUAL\r\n");
            break;
        case 'K': case 'k':
            if (alarm_active && !bt_alarm_muted) {
                bt_alarm_muted = 1;
                BT_send_str("[USART6] Alarm message muted.\r\n");
            }
            break;
        default:
            if (!alarm_active && selected_mode == STATE_MANUAL){
                if      (ch == 'F') fan_duty = 1.0f;
                else if (ch == 'f') fan_duty = 0.0f;
                else if (ch == 'L') led_duty = 1.0f;
                else if (ch == 'l') led_duty = 0.0f;
                else if (ch == 'W' || ch == 'O') gate_angle = GATE_OPEN_DEG;
                else if (ch == 'w' || ch == 'C') gate_angle = GATE_CLOSE_DEG;
            }
            break;
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);

    PWM_init_us(FAN_PWM_PIN, PWM_PERIOD_US);
    PWM_init_us(LED_PWM_PIN, PWM_PERIOD_US);
    PWM_init(SERVO_PWM_PIN, 20);
    set_Fan_Duty(0.0f);
    set_LED_Duty(0.0f);
    set_Servo_Angle(GATE_CLOSE_DEG);

    GPIO_init(MODE_BTN_PIN, INPUT);
    GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    PinName_t adc_pins[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(adc_pins, 2);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    const char *state_str[3] = {"MANUAL", "AUTO  ", "ALARM "};

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            update_Sensors_and_Alarm();
            current_state = alarm_active ? STATE_ALARM : selected_mode;
            control_FSM();

            printf("[STATE=%s | SEL=%d] Light=%4u  IR=%4u  LED=%3d%%  Fan=%3d%%  Gate=%3d deg  Fault=%d\r\n",
                   state_str[current_state], selected_mode, raw_light, raw_ir,
                   (int)(led_duty * 100.0f + 0.5f), (int)(fan_duty * 100.0f + 0.5f),
                   gate_angle, sensor_fault);
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_500ms = 1; clear_UIF(TIM1); }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()) {
        raw_light = JADC_read(1);
        raw_ir    = JADC_read(2);
        clear_ADC_JEOC();
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)) {
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            if (selected_mode == STATE_MANUAL) {
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = AUTO_DELAY_TICKS;
            } else {
                selected_mode    = STATE_MANUAL;
                auto_delay_ticks = 0;
            }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
void USART6_IRQHandler(void){ if (is_USART_RXNE(USART6)) process_BT_char(USART_read(USART6)); }
#endif



/*======================================================================
  [SNIPPET 12] [종합 6] pre_test2 × Smart-Farm 풀조합 (초음파 ICAP + JADC 2채널)
  - 수정사항: #if 전처리기 문법 교정, #include "ecADC2.h" 추가,
    LED_PWM_PIN(PB_3) 모드 전환 플래그, ALARM 중 수동 제어 잠금 및 디바운싱 추가
  ======================================================================*/
#if SNIPPET == 12
#include "ecADC2.h"

#define LIGHT_ADC_PIN        PA_0
#define IR_ADC_PIN           PB_0
#define ULTRA_TRIG_PIN       PA_1
#define ULTRA_ECHO_PIN       PB_6
#define FAN_PWM_PIN          PA_15           // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN          PC_2
#define LED_PWM_PIN          PB_3            // TIM2_CH2 (1 kHz, TIM4 초음파와 충돌 회피)
#define SERVO_PWM_PIN        PC_7            // TIM3_CH2 (50 Hz)
#define MODE_BTN_PIN         PC_13
#define BT_TX_PIN            PA_11
#define BT_RX_PIN            PA_12

#define MOTOR_DIR            0
#define PWM_PERIOD_US        1000
#define GATE_CLOSE_DEG       90
#define GATE_OPEN_DEG        30

#define STATE_MANUAL         0
#define STATE_AUTO           1
#define STATE_ALARM          2

volatile uint8_t  tick_500ms        = 0;
volatile uint16_t raw_light         = 2000;
volatile uint16_t raw_ir            = 0;
volatile uint32_t last_btn_ms       = 0;

volatile uint32_t ic_t1             = 0;
volatile uint32_t ic_t2             = 0;
volatile uint32_t ic_ovf            = 0;
volatile uint8_t  ultra_updated     = 0;
float             distance_cm       = 50.0f;
uint8_t           ultra_err_streak  = 0;
uint8_t           ultra_fault       = 0;

volatile uint8_t  selected_mode     = STATE_MANUAL;
volatile uint8_t  current_state     = STATE_MANUAL;
volatile uint8_t  auto_delay_ticks  = 0;

volatile uint8_t  alarm_active      = 0;
volatile uint8_t  bt_alarm_muted    = 0;
uint8_t           alarm_det_cnt     = 0;
uint8_t           alarm_rec_cnt     = 0;

volatile float    fan_duty          = 0.0f;
volatile float    led_duty          = 0.0f;
volatile int      gate_angle        = GATE_CLOSE_DEG;
uint8_t           vent_active       = 0;
uint8_t           alarm_blink       = 0;
uint8_t           led_is_gpio_mode  = 0;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    gate_angle = deg;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void set_LED_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    led_duty = target_duty;
    if (led_is_gpio_mode){
        GPIO_mode(LED_PWM_PIN, AF);
        led_is_gpio_mode = 0;
    }
    PWM_duty(LED_PWM_PIN, target_duty);
}

void evaluate_Ultrasonic_and_Alarm(void){
    if (!ultra_updated) {
        if (++ultra_err_streak >= 2) ultra_fault = 1;
    }
    ultra_updated = 0;

    uint8_t detected = (raw_ir >= 2400) ? 1 : 0;
    if (!alarm_active) {
        if (detected) {
            if (++alarm_det_cnt >= 10) {
                alarm_active   = 1;
                bt_alarm_muted = 0;
                alarm_det_cnt  = 0;
            }
        } else {
            alarm_det_cnt = 0;
        }
    } else {
        if (!detected) {
            if (++alarm_rec_cnt >= 10) {
                alarm_active   = 0;
                bt_alarm_muted = 0;
                alarm_rec_cnt  = 0;
            }
        } else {
            alarm_rec_cnt = 0;
        }
    }
}

void run_Auto_Logic(void){
    if (auto_delay_ticks > 0) {
        auto_delay_ticks--;
        vent_active = 0;
        set_LED_Duty(0.0f);
        set_Fan_Duty(0.0f);
        set_Servo_Angle(GATE_CLOSE_DEG);
        return;
    }

    int light_val = 4095 - (int)raw_light;
    if (light_val <= 500)       set_LED_Duty(1.0f);
    else if (light_val >= 3500) set_LED_Duty(0.0f);
    else                        set_LED_Duty((float)(3500 - light_val) / 3000.0f);

    if (ultra_fault || distance_cm < 15.0f) {
        vent_active = 1;
    } else if (distance_cm > 20.0f) {
        vent_active = 0;
    }

    if (vent_active) {
        set_Fan_Duty(1.0f);
        set_Servo_Angle(GATE_OPEN_DEG);
    } else {
        set_Fan_Duty(0.0f);
        set_Servo_Angle(GATE_CLOSE_DEG);
    }
}

void control_FSM(void){
    if (current_state == STATE_ALARM) {
        if (!led_is_gpio_mode){
            GPIO_mode(LED_PWM_PIN, OUTPUT);
            led_is_gpio_mode = 1;
        }
        alarm_blink ^= 1;
        GPIO_write(LED_PWM_PIN, alarm_blink);

        if (selected_mode == STATE_AUTO) {
            set_Fan_Duty(1.0f);
            set_Servo_Angle(GATE_OPEN_DEG);
        } else {
            set_Fan_Duty(fan_duty);
            set_Servo_Angle(gate_angle);
        }

        if (!bt_alarm_muted) {
            BT_send_str("[ALARM] ADD WATER / PROXIMITY ALERT! ('K' to mute)\r\n");
        }
        return;
    }

    alarm_blink = 0;

    if (current_state == STATE_AUTO) {
        run_Auto_Logic();
    } else {
        set_LED_Duty(led_duty);
        set_Fan_Duty(fan_duty);
        set_Servo_Angle(gate_angle);
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);

    PWM_init_us(FAN_PWM_PIN, PWM_PERIOD_US);
    PWM_init_us(LED_PWM_PIN, PWM_PERIOD_US);
    PWM_init(SERVO_PWM_PIN, 20);
    set_Fan_Duty(0.0f);
    set_LED_Duty(0.0f);
    set_Servo_Angle(GATE_CLOSE_DEG);

    GPIO_init(ULTRA_TRIG_PIN, OUTPUT);
    GPIO_otype(ULTRA_TRIG_PIN, PUSH_PULL);
    GPIO_write(ULTRA_TRIG_PIN, LOW);

    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(MODE_BTN_PIN, INPUT);
    GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    PinName_t adc_pins[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(adc_pins, 2);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    trigger_Ultrasonic();
    const char *st_name[3] = {"MANUAL", "AUTO  ", "ALARM "};

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            evaluate_Ultrasonic_and_Alarm();
            current_state = alarm_active ? STATE_ALARM : selected_mode;
            control_FSM();

            printf("[STATE=%s] dist=%5.1fcm(F:%d)  Light=%4u  IR=%4u  Fan=%3d%%  Gate=%3d\r\n",
                   st_name[current_state], distance_cm, ultra_fault,
                   raw_light, raw_ir, (int)(fan_duty * 100.0f + 0.5f), gate_angle);

            trigger_Ultrasonic();
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)) {
        ic_t1 = TIM4->CCR1;
        ic_ovf = 0;
        clear_CCIF(TIM4, 1);
    }
    if (is_UIF(TIM4)) { ic_ovf++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)) {
        ic_t2 = TIM4->CCR2;
        uint32_t dt = (ic_t2 - ic_t1) + (ic_ovf * 65536U);
        float d = ((float)dt * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f) {
            distance_cm      = d;
            ultra_err_streak = 0;
            ultra_fault      = 0;
            ultra_updated    = 1;
        } else {
            if (++ultra_err_streak >= 2) ultra_fault = 1;
            ultra_updated = 1;
        }
        clear_CCIF(TIM4, 2);
    }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()) {
        raw_light = JADC_read(1);
        raw_ir    = JADC_read(2);
        clear_ADC_JEOC();
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)) {
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            if (selected_mode == STATE_MANUAL) {
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = 10;
            } else {
                selected_mode    = STATE_MANUAL;
                auto_delay_ticks = 0;
            }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if (ch == 'A' || ch == 'a') {
            if (selected_mode != STATE_AUTO) { selected_mode = STATE_AUTO; auto_delay_ticks = 10; }
        } else if (ch == 'M' || ch == 'm') {
            selected_mode = STATE_MANUAL; auto_delay_ticks = 0;
        } else if (ch == 'K' || ch == 'k') {
            if (alarm_active && !bt_alarm_muted) {
                bt_alarm_muted = 1;
                BT_send_str("[USART6] Alarm message muted.\r\n");
            }
        } else if (!alarm_active && selected_mode == STATE_MANUAL) {
            if      (ch == 'F') fan_duty = 1.0f;
            else if (ch == 'f') fan_duty = 0.0f;
            else if (ch == 'L') led_duty = 1.0f;
            else if (ch == 'l') led_duty = 0.0f;
            else if (ch == 'W' || ch == 'O') gate_angle = GATE_OPEN_DEG;
            else if (ch == 'w' || ch == 'C') gate_angle = GATE_CLOSE_DEG;
        }
    }
}
#endif



/*======================================================================
  [SNIPPET 13] [종합 7] Smart-Home RGB LED × 방범/편의 융합형 (HOME/AWAY/ALARM)
  - 수정사항: #if 전처리기 문법 교정, #include "ecADC2.h" 추가,
    버튼 디바운싱 및 초음파 타임아웃 보호 추가
  ======================================================================*/
#if SNIPPET == 13
#include "ecADC2.h"

#define LIGHT_ADC_PIN        PB_0            // JADC1 JDR1 (거실 조도 센서)
#define IR_SENSOR_PIN        PA_4            // 현관 IR 근접 센서 (Active-LOW)
#define ULTRA_TRIG_PIN       PA_1
#define ULTRA_ECHO_PIN       PB_6
#define FAN_PWM_PIN          PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN          PC_2
#define SERVO_PWM_PIN        PC_7            // TIM3_CH2 (50 Hz)

#define RGB_R_PIN            PA_5
#define RGB_G_PIN            PA_6
#define RGB_B_PIN            PA_7
#define RGB_ACTIVE_HIGH      1               // Common-Cathode=1, Common-Anode=0

#define MODE_BTN_PIN         PC_13
#define BT_TX_PIN            PA_11
#define BT_RX_PIN            PA_12

#define MOTOR_DIR            0
#define WIN_CLOSE_DEG        90
#define WIN_OPEN_DEG         20

#define MODE_HOME            0
#define MODE_AWAY            1
#define STATE_ALARM          2

volatile uint8_t  tick_500ms        = 0;
volatile uint16_t raw_light         = 2000;
volatile uint32_t ic_t1 = 0, ic_t2 = 0, ic_ovf = 0;
volatile uint8_t  ultra_rx_ok       = 0;
uint8_t           ultra_miss        = 0;
float             distance_cm       = 50.0f;
volatile uint32_t last_btn_ms       = 0;

volatile uint8_t  selected_mode     = MODE_HOME;
volatile uint8_t  current_state     = MODE_HOME;
volatile uint8_t  away_exit_ticks   = 0;
volatile uint8_t  alarm_active      = 0;
volatile uint8_t  bt_alarm_muted    = 0;

uint8_t           entrance_ticks    = 0;
uint8_t           vent_on           = 0;
uint8_t           blink_toggle      = 0;
float             fan_duty          = 0.0f;
int               win_angle         = WIN_CLOSE_DEG;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_RGB(uint8_t r, uint8_t g, uint8_t b){
    uint8_t on  = RGB_ACTIVE_HIGH ? HIGH : LOW;
    uint8_t off = RGB_ACTIVE_HIGH ? LOW  : HIGH;
    GPIO_write(RGB_R_PIN, r ? on : off);
    GPIO_write(RGB_G_PIN, g ? on : off);
    GPIO_write(RGB_B_PIN, b ? on : off);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    win_angle = deg;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void update_SmartHome(void){
    if (!ultra_rx_ok){
        if (++ultra_miss >= 3) distance_cm = 50.0f;
    } else {
        ultra_miss = 0;
    }
    ultra_rx_ok = 0;

    uint8_t ir_detected = (GPIO_read(IR_SENSOR_PIN) == LOW) ? 1 : 0;
    blink_toggle ^= 1;

    if (selected_mode == MODE_AWAY) {
        if (away_exit_ticks > 0) {
            away_exit_ticks--;
        } else if (ir_detected && !alarm_active) {
            alarm_active   = 1;
            bt_alarm_muted = 0;
        }
    }

    current_state = alarm_active ? STATE_ALARM : selected_mode;

    if (current_state == STATE_ALARM) {
        set_Fan_Duty(0.0f);
        set_Servo_Angle(WIN_CLOSE_DEG);
        set_RGB(blink_toggle, 0, 0);         // Red 점멸

        if (!bt_alarm_muted) {
            BT_send_str("[ALARM] INTRUDER DETECTED! ('K': mute msg, 'R': reset alarm)\r\n");
        }
        return;
    }

    if (current_state == MODE_AWAY) {
        vent_on = 0;
        set_Fan_Duty(0.0f);
        set_Servo_Angle(WIN_CLOSE_DEG);
        if (away_exit_ticks > 0) {
            set_RGB(1, 1, 0);                // Yellow (퇴실 대기)
        } else {
            set_RGB(0, 0, 0);
        }
        return;
    }

    if (ir_detected) {
        entrance_ticks = 6;
    } else if (entrance_ticks > 0) {
        entrance_ticks--;
    }

    if (distance_cm < 15.0f)      vent_on = 1;
    else if (distance_cm > 22.0f) vent_on = 0;

    if (vent_on) {
        set_Fan_Duty(1.0f);
        set_Servo_Angle(WIN_OPEN_DEG);
    } else {
        set_Fan_Duty(0.0f);
        set_Servo_Angle(WIN_CLOSE_DEG);
    }

    int light_val = 4095 - (int)raw_light;
    if (entrance_ticks > 0) {
        set_RGB(1, 1, 0);                    // Yellow (현관 움직임)
    } else if (vent_on) {
        set_RGB(0, blink_toggle, 0);         // Green 1 Hz 점멸 (환기 가동)
    } else if (light_val < 1800) {
        set_RGB(1, 1, 1);                    // White (야간 조명)
    } else {
        set_RGB(0, 0, 0);
    }
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(RGB_R_PIN, OUTPUT); GPIO_otype(RGB_R_PIN, PUSH_PULL);
    GPIO_init(RGB_G_PIN, OUTPUT); GPIO_otype(RGB_G_PIN, PUSH_PULL);
    GPIO_init(RGB_B_PIN, OUTPUT); GPIO_otype(RGB_B_PIN, PUSH_PULL);
    set_RGB(0, 0, 0);

    GPIO_init(IR_SENSOR_PIN, INPUT);
    GPIO_pupd(IR_SENSOR_PIN, PULL_UP);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    PWM_init(SERVO_PWM_PIN, 20);
    set_Fan_Duty(0.0f);
    set_Servo_Angle(WIN_CLOSE_DEG);

    GPIO_init(ULTRA_TRIG_PIN, OUTPUT);
    GPIO_otype(ULTRA_TRIG_PIN, PUSH_PULL);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(MODE_BTN_PIN, INPUT);
    GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    JADC_init(LIGHT_ADC_PIN);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    trigger_Ultrasonic();
    const char *st_str[3] = {"HOME ", "AWAY ", "ALARM"};

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            update_SmartHome();

            printf("[STATE=%s] Light=%4u  Dist=%5.1fcm  Fan=%3d%%  Win=%3d deg  ExitCnt=%2d\r\n",
                   st_str[current_state], raw_light, distance_cm,
                   (int)(fan_duty * 100.0f + 0.5f), win_angle, away_exit_ticks);

            trigger_Ultrasonic();
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)) { ic_t1 = TIM4->CCR1; ic_ovf = 0; clear_CCIF(TIM4, 1); }
    if (is_UIF(TIM4)) { ic_ovf++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)) {
        ic_t2 = TIM4->CCR2;
        float d = ((float)((ic_t2 - ic_t1) + (ic_ovf * 65536U)) * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f){ distance_cm = d; ultra_rx_ok = 1; }
        clear_CCIF(TIM4, 2);
    }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()) { raw_light = JADC_read(1); clear_ADC_JEOC(); }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)) {
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            if (selected_mode == MODE_HOME) {
                selected_mode   = MODE_AWAY;
                away_exit_ticks = 10;
            } else {
                selected_mode   = MODE_HOME;
                away_exit_ticks = 0;
                alarm_active    = 0;
                bt_alarm_muted  = 0;
            }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if (ch == 'H' || ch == 'h') {
            selected_mode = MODE_HOME; away_exit_ticks = 0;
            alarm_active = 0; bt_alarm_muted = 0;
            BT_send_str("MODE: HOME\r\n");
        } else if (ch == 'W' || ch == 'w') {
            if (selected_mode != MODE_AWAY) {
                selected_mode = MODE_AWAY; away_exit_ticks = 10;
                BT_send_str("MODE: AWAY (5s exit delay)\r\n");
            }
        } else if (ch == 'K' || ch == 'k') {
            if (alarm_active && !bt_alarm_muted) {
                bt_alarm_muted = 1;
                BT_send_str("[USART6] Alarm message muted.\r\n");
            }
        } else if (ch == 'R' || ch == 'r') {
            alarm_active = 0; bt_alarm_muted = 0;
            BT_send_str("ALARM RESET\r\n");
        }
    }
}
#endif



/*======================================================================
  [SNIPPET 14] [종합 8] JKIT 풀옵션 + 비블로킹 스탭퍼 + JADC + BT(PC_6/PC_7)
  - 수정사항: 구버전 FND/Stepper 함수를 ecGPIO2.h(FND_init/FND_select_init/FND_display)
    및 ecStepper2.h(stepper_init/stepper_speed/stepper_step/stepper_stop)로 전면 교체!
  - #include "ecADC2.h", #include "ecStepper2.h" 명시 및 스위치 디바운싱 추가
  ======================================================================*/
#if SNIPPET == 14
#include "ecADC2.h"
#include "ecStepper2.h"

#define LIGHT_ADC_PIN        PC_0            // ADC1_IN10
#define IR_ADC_PIN           PC_1            // ADC1_IN11
#define FAN_PWM_PIN          PA_0            // TIM2_CH1
#define FAN_DIR_PIN          PC_2
#define BT_TX_PIN            PC_6            // USART6 Option TX (PA_11 FND 충돌 회피)
#define BT_RX_PIN            PC_7            // USART6 Option RX
#define JKIT_SW1_PIN         PD_2            // EXTI2: 모드 전환 (MANUAL <-> AUTO)
#define JKIT_SW2_PIN         PA_4            // EXTI4: MANUAL 속도 순환 / 알람 음소거

#define MOTOR_DIR            0
#define STATE_MANUAL         0
#define STATE_AUTO           1
#define STATE_ALARM          2

PinName_t pinFND[8]       = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4]    = {PA_10, PA_11, PC_4, PC_3};
PinName_t jkit_leds[4]    = {PB_12, PB_13, PB_14, PB_15};
PinName_t pinStepper[4]   = {PC_8, PC_9, PC_10, PC_11};

volatile uint8_t  tick_10ms         = 0;
uint8_t           cnt_500ms         = 0;
volatile uint16_t raw_light         = 2000;
volatile uint16_t raw_ir            = 0;
volatile uint32_t last_sw1_ms       = 0;
volatile uint32_t last_sw2_ms       = 0;

volatile uint8_t  selected_mode     = STATE_MANUAL;
volatile uint8_t  current_state     = STATE_MANUAL;
volatile uint8_t  auto_delay_ticks  = 0;
volatile uint8_t  alarm_active      = 0;
volatile uint8_t  bt_alarm_muted    = 0;

uint8_t           alarm_det_cnt     = 0;
uint8_t           alarm_rec_cnt     = 0;
uint8_t           blink_flag        = 0;

volatile float    fan_duty          = 0.0f;
volatile int32_t  stepper_cur       = 0;
volatile int32_t  stepper_target    = 0;    // 0 steps = 닫힘(0도), 512 steps = 개방(90도)

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void update_JKIT_LED_Bar(uint16_t ir_val){
    int level = 1;
    if      (ir_val >= 2400) level = 4;
    else if (ir_val >= 1700) level = 3;
    else if (ir_val >= 1000) level = 2;

    for (int i = 0; i < 4; i++) {
        GPIO_write(jkit_leds[i], (i < level) ? HIGH : LOW);
    }
}

void update_JKIT_FND(void){
    // ecGPIO2.h 공식 함수 FND_display(0~9, 10=dot, 11=blank)
    if (current_state == STATE_ALARM) {
        FND_display(blink_flag ? 10 : 11);
    } else if (current_state == STATE_MANUAL) {
        FND_display(0);
    } else if (auto_delay_ticks > 0) {
        uint8_t sec_left = (auto_delay_ticks + 1) / 2;
        if (sec_left > 9) sec_left = 9;
        FND_display(sec_left);
    } else {
        uint8_t stage = (fan_duty >= 0.8f) ? 2 : (fan_duty >= 0.3f ? 1 : 0);
        FND_display(stage);
    }
}

void run_500ms_Task(void){
    blink_flag ^= 1;

    uint8_t detected = (raw_ir >= 2400) ? 1 : 0;
    if (!alarm_active) {
        if (detected) {
            if (++alarm_det_cnt >= 10) {
                alarm_active   = 1;
                bt_alarm_muted = 0;
                alarm_det_cnt  = 0;
            }
        } else {
            alarm_det_cnt = 0;
        }
    } else {
        if (!detected) {
            if (++alarm_rec_cnt >= 10) {
                alarm_active   = 0;
                bt_alarm_muted = 0;
                alarm_rec_cnt  = 0;
            }
        } else {
            alarm_rec_cnt = 0;
        }
    }

    current_state = alarm_active ? STATE_ALARM : selected_mode;

    if (current_state == STATE_ALARM) {
        stepper_target = 512;                // 알람 시 차단기/창문 90도 개방
        set_Fan_Duty(1.0f);
        if (!bt_alarm_muted) {
            BT_send_str("[ALARM] ADD WATER / SENSOR ALERT! ('K' to mute)\r\n");
        }
    } else if (current_state == STATE_AUTO) {
        if (auto_delay_ticks > 0) {
            auto_delay_ticks--;
            set_Fan_Duty(0.0f);
            stepper_target = 0;
        } else {
            int light_val = 4095 - (int)raw_light;
            if (light_val < 1200) {
                set_Fan_Duty(1.0f);
                stepper_target = 512;
            } else if (light_val < 2400) {
                set_Fan_Duty(0.5f);
                stepper_target = 256;
            } else {
                set_Fan_Duty(0.0f);
                stepper_target = 0;
            }
        }
    } else {
        set_Fan_Duty(fan_duty);
    }

    update_JKIT_LED_Bar(raw_ir);
    update_JKIT_FND();
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    // JKIT FND 초기화 (ecGPIO2.h 표준 API)
    FND_init(pinFND);
    FND_select_init(selectFND);
    FND_select(0);
    FND_display(0);

    // USART6 옵션 핀(PC_6, PC_7)으로 블루투스 연결
    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    for (int i = 0; i < 4; i++) {
        GPIO_init(jkit_leds[i], OUTPUT);
        GPIO_otype(jkit_leds[i], PUSH_PULL);
        GPIO_write(jkit_leds[i], LOW);
    }

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    set_Fan_Duty(0.0f);

    // Stepper 28BYJ-48 초기화 (ecStepper2.h 표준 API)
    stepper_init(FULL, pinStepper);
    stepper_speed(10);

    GPIO_init(JKIT_SW1_PIN, INPUT);
    GPIO_pupd(JKIT_SW1_PIN, PULL_UP);
    EXTI_init(JKIT_SW1_PIN, FALL, 1);

    GPIO_init(JKIT_SW2_PIN, INPUT);
    GPIO_pupd(JKIT_SW2_PIN, PULL_UP);
    EXTI_init(JKIT_SW2_PIN, FALL, 1);

    PinName_t adc_pins[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(adc_pins, 2);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM_UI_init(TIM1, 10);                  // 10 ms 베이스 틱
}

int main(void){
    setup();
    const char *st_str[3] = {"MANUAL", "AUTO  ", "ALARM "};

    while (1) {
        if (tick_10ms) {
            tick_10ms = 0;

            // 1. 10 ms마다 Non-blocking 1스텝 이동 (ecStepper2.h 표준 API)
            if (stepper_cur < stepper_target) {
                stepper_step(1, DIR_CW);
                stepper_cur++;
            } else if (stepper_cur > stepper_target) {
                stepper_step(1, DIR_CCW);
                stepper_cur--;
            } else {
                stepper_stop();
            }

            // 2. 500 ms(50틱)마다 센서 판정, FSM 실행 및 USART2 상시 출력
            if (++cnt_500ms >= 50) {
                cnt_500ms = 0;
                run_500ms_Task();

                printf("[STATE=%s] Light=%4u  IR=%4u  Fan=%3d%%  Step=%ld/%ld\r\n",
                       st_str[current_state], raw_light, raw_ir,
                       (int)(fan_duty * 100.0f + 0.5f), (long)stepper_cur, (long)stepper_target);
            }
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_10ms = 1; clear_UIF(TIM1); }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()) {
        raw_light = JADC_read(1);
        raw_ir    = JADC_read(2);
        clear_ADC_JEOC();
    }
}

void EXTI2_IRQHandler(void){
    if (is_pending_EXTI(JKIT_SW1_PIN)) {
        if (msTicks - last_sw1_ms > 200){
            last_sw1_ms = msTicks;
            if (selected_mode == STATE_MANUAL) {
                selected_mode    = STATE_AUTO;
                auto_delay_ticks = 10;
            } else {
                selected_mode    = STATE_MANUAL;
                auto_delay_ticks = 0;
            }
        }
        clear_pending_EXTI(JKIT_SW1_PIN);
    }
}

void EXTI4_IRQHandler(void){
    if (is_pending_EXTI(JKIT_SW2_PIN)) {
        if (msTicks - last_sw2_ms > 200){
            last_sw2_ms = msTicks;
            if (selected_mode == STATE_MANUAL && !alarm_active) {
                fan_duty = (fan_duty < 0.1f) ? 0.5f : ((fan_duty < 0.8f) ? 1.0f : 0.0f);
                stepper_target = (fan_duty > 0.1f) ? 512 : 0;
            } else if (alarm_active) {
                bt_alarm_muted = 1;
            }
        }
        clear_pending_EXTI(JKIT_SW2_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if (ch == 'A' || ch == 'a') {
            if (selected_mode != STATE_AUTO) { selected_mode = STATE_AUTO; auto_delay_ticks = 10; }
        } else if (ch == 'M' || ch == 'm') {
            selected_mode = STATE_MANUAL; auto_delay_ticks = 0;
        } else if (ch == 'K' || ch == 'k') {
            if (alarm_active && !bt_alarm_muted) {
                bt_alarm_muted = 1;
                BT_send_str("[USART6] Alarm message muted.\r\n");
            }
        } else if (!alarm_active && selected_mode == STATE_MANUAL) {
            if      (ch == 'F') fan_duty = 1.0f;
            else if (ch == 'h') fan_duty = 0.5f;
            else if (ch == 'f') fan_duty = 0.0f;
            else if (ch == 'W' || ch == 'O') stepper_target = 512;
            else if (ch == 'w' || ch == 'C') stepper_target = 0;
        }
    }
}
#endif



/*======================================================================
  [SNIPPET 15] [예상 1] Regular ADC 2채널(TIM3 TRGO) + 좌/우 아날로그 IR 차동 제어
  - 수정사항: is_ADC_OVR() 발생 시 adc_ch_idx = 0 리셋으로 좌/우 채널 역전 방지,
    B1 버튼 디바운싱 추가
  ======================================================================*/
#if SNIPPET == 15
#include "ecADC2.h"

#define IR_LEFT_PIN          PB_0            // ADC1_IN8 (Regular SQ1)
#define IR_RIGHT_PIN         PB_1            // ADC1_IN9 (Regular SQ2)
#define FAN_PWM_PIN          PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN          PC_2
#define SERVO_PWM_PIN        PB_6            // TIM4_CH1 (50 Hz) - TIM3(ADC 트리거)와 충돌 회피!

#define ALARM_LED_PIN        PA_5
#define MODE_BTN_PIN         PC_13
#define BT_TX_PIN            PA_11
#define BT_RX_PIN            PA_12

#define MOTOR_DIR            1               // ▼ 수정: DC 모터 방향 (0 또는 1)
#define IR_BLOCK_TH          2800            // ▼ 수정: 양쪽 센서 동시 차단(알람) 임계값
#define ALARM_HOLD_TICKS     6               // ▼ 수정: 6틱 * 500ms = 3초 지속 시 알람

#define STATE_MANUAL         0
#define STATE_AUTO           1
#define STATE_ALARM          2

PinName_t reg_seq[2] = {IR_LEFT_PIN, IR_RIGHT_PIN};

volatile uint8_t  tick_500ms        = 0;
volatile uint32_t ir_left           = 0;
volatile uint32_t ir_right          = 0;
volatile uint8_t  adc_ch_idx        = 0;
volatile uint32_t last_btn_ms       = 0;

volatile uint8_t  selected_mode     = STATE_MANUAL;
volatile uint8_t  current_state     = STATE_MANUAL;
volatile uint8_t  auto_delay_ticks  = 0;
volatile uint8_t  alarm_active      = 0;
volatile uint8_t  bt_alarm_muted    = 0;
uint8_t           alarm_det_cnt     = 0;
uint8_t           alarm_rec_cnt     = 0;

volatile float    fan_duty          = 0.0f;
volatile int      servo_angle       = 90;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void set_Servo_Angle(int deg){
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    servo_angle = deg;
    PWM_pulsewidth_us(SERVO_PWM_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(ALARM_LED_PIN, OUTPUT);
    GPIO_otype(ALARM_LED_PIN, PUSH_PULL);
    GPIO_write(ALARM_LED_PIN, LOW);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);          // TIM2_CH1 (1 kHz)
    PWM_init(SERVO_PWM_PIN, 20);             // TIM4_CH1 (50 Hz)
    set_Fan_Duty(0.0f);
    set_Servo_Angle(90);

    GPIO_init(MODE_BTN_PIN, INPUT);
    GPIO_pupd(MODE_BTN_PIN, PULL_UP);
    EXTI_init(MODE_BTN_PIN, FALL, 1);

    // Regular Group ADC1 2채널 초기화 + TIM3 TRGO (10 ms 주기)
    ADC_init(IR_LEFT_PIN);
    ADC_init(IR_RIGHT_PIN);
    ADC_sequence(reg_seq, 2);
    ADC_trigger_init(TIM3, 10, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    const char *st_str[3] = {"MANUAL", "AUTO  ", "ALARM "};

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            uint8_t both_blocked = (ir_left >= IR_BLOCK_TH && ir_right >= IR_BLOCK_TH) ? 1 : 0;
            if (!alarm_active) {
                if (both_blocked) {
                    if (++alarm_det_cnt >= ALARM_HOLD_TICKS) {
                        alarm_active = 1; bt_alarm_muted = 0; alarm_det_cnt = 0;
                    }
                } else alarm_det_cnt = 0;
            } else {
                if (!both_blocked) {
                    if (++alarm_rec_cnt >= ALARM_HOLD_TICKS) {
                        alarm_active = 0; bt_alarm_muted = 0; alarm_rec_cnt = 0;
                    }
                } else alarm_rec_cnt = 0;
            }

            current_state = alarm_active ? STATE_ALARM : selected_mode;

            if (current_state == STATE_ALARM) {
                GPIO_write(ALARM_LED_PIN, (GPIO_read(ALARM_LED_PIN) == 0) ? HIGH : LOW);
                set_Fan_Duty(0.0f);
                set_Servo_Angle(90);
                if (!bt_alarm_muted) {
                    BT_send_str("[ALARM] BOTH IR BLOCKED! ('K' to mute)\r\n");
                }
            } else if (current_state == STATE_AUTO) {
                GPIO_write(ALARM_LED_PIN, HIGH);
                if (auto_delay_ticks > 0) {
                    auto_delay_ticks--;
                    set_Fan_Duty(0.0f);
                    set_Servo_Angle(90);
                } else {
                    int diff = (int)ir_right - (int)ir_left;
                    int target_deg = 90 + (diff * 60) / 4095;
                    set_Servo_Angle(target_deg);

                    uint32_t avg = (ir_left + ir_right) / 2;
                    float duty = (avg > 800) ? ((float)(avg - 800) / 2200.0f) : 0.0f;
                    if (duty > 0.0f && duty < 0.50f) duty = 0.50f;
                    set_Fan_Duty(duty);
                }
            } else {
                GPIO_write(ALARM_LED_PIN, LOW);
                set_Fan_Duty(fan_duty);
                set_Servo_Angle(servo_angle);
            }

            printf("[STATE=%s] IR_L=%4lu  IR_R=%4lu  Speed=%3d%%  Angle=%3d deg\r\n",
                   st_str[current_state], (unsigned long)ir_left, (unsigned long)ir_right,
                   (int)(fan_duty * 100.0f + 0.5f), servo_angle);
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_500ms = 1; clear_UIF(TIM1); }
}

void ADC_IRQHandler(void){
    if (is_ADC_OVR()){
        clear_ADC_OVR();
        adc_ch_idx = 0;                     // 오버런 발생 시 채널 순서 재동기화!
    }
    if (is_ADC_EOC()) {
        if (adc_ch_idx == 0) {
            ir_left = ADC_read();           // Rank 1 (PB_0) 읽기 -> EOC 자동 클리어
            adc_ch_idx = 1;
        } else {
            ir_right = ADC_read();          // Rank 2 (PB_1) 읽기
            adc_ch_idx = 0;
        }
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(MODE_BTN_PIN)) {
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            if (selected_mode == STATE_MANUAL) { selected_mode = STATE_AUTO; auto_delay_ticks = 10; }
            else { selected_mode = STATE_MANUAL; auto_delay_ticks = 0; }
        }
        clear_pending_EXTI(MODE_BTN_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if      (ch == 'A' || ch == 'a') { selected_mode = STATE_AUTO; auto_delay_ticks = 10; }
        else if (ch == 'M' || ch == 'm') { selected_mode = STATE_MANUAL; auto_delay_ticks = 0; }
        else if (ch == 'K' || ch == 'k') { if (alarm_active) bt_alarm_muted = 1; }
        else if (!alarm_active && selected_mode == STATE_MANUAL) {
            if      (ch == 'F') set_Fan_Duty(1.0f);
            else if (ch == 'f') set_Fan_Duty(0.0f);
            else if (ch == 'L') set_Servo_Angle(45);
            else if (ch == 'R') set_Servo_Angle(135);
            else if (ch == 'C') set_Servo_Angle(90);
        }
    }
}
#endif



/*======================================================================
  [SNIPPET 16] [예상 2] 다단계 속도(OFF/LOW/MID/HIGH) + 안전 인터락(PAUSE -> 자동복귀)
  - 수정사항: 잘렸던 하단 USART6_IRQHandler 및 #endif 복구, 초음파 ISR 순서 및 타임아웃 추가
  ======================================================================*/
#if SNIPPET == 16

#define BTN_SPEED_PIN        PC_13           // B1 버튼 (속도 단계 순환)
#define PHOTO_IR_PIN         PA_4            // 안전 인터락 센서 (Active-LOW: 0이면 장애물 감지)
#define ULTRA_TRIG_PIN       PA_1
#define ULTRA_ECHO_PIN       PB_6            // TIM4 ICAP
#define FAN_PWM_PIN          PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN          PC_2
#define STATUS_LED_PIN       PA_5            // 온보드 LD2 (OFF:소등, RUN:점등, PAUSE:1Hz점멸)
#define BT_TX_PIN            PA_11
#define BT_RX_PIN            PA_12

#define MOTOR_DIR            1               // ▼ 수정: DC 모터 방향 (0 또는 1)
#define SAFE_DIST_CM         15.0f           // ▼ 수정: 초음파 안전 정지 거리 [cm]

typedef enum { SPD_OFF = 0, SPD_LOW = 1, SPD_MID = 2, SPD_HIGH = 3 } SpeedStage_t;

const float stage_duty_table[4]   = {0.0f, 0.45f, 0.75f, 1.00f};
const char *stage_name_table[4]   = {"OFF ", "LOW ", "MID ", "HIGH"};

volatile SpeedStage_t speed_stage = SPD_OFF;
volatile uint8_t  is_paused       = 0;
volatile uint8_t  bt_alarm_muted  = 0;
volatile uint8_t  tick_500ms      = 0;
volatile uint32_t last_btn_tick   = 0;

volatile uint32_t ic_t1 = 0, ic_t2 = 0, ic_ovf = 0;
volatile float    distance_cm     = 50.0f;
volatile uint8_t  ultra_rx_ok     = 0;
uint8_t           ultra_miss      = 0;
float             cur_fan_duty    = 0.0f;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float target_duty){
    if (target_duty < 0.0f) target_duty = 0.0f;
    if (target_duty > 1.0f) target_duty = 1.0f;
    cur_fan_duty = target_duty;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - target_duty));
}

void trigger_Ultrasonic(void){
    GPIO_write(ULTRA_TRIG_PIN, HIGH);
    delay_us(10);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    GPIO_init(STATUS_LED_PIN, OUTPUT);
    GPIO_otype(STATUS_LED_PIN, PUSH_PULL);
    GPIO_write(STATUS_LED_PIN, LOW);

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    set_Fan_Duty(0.0f);

    GPIO_init(PHOTO_IR_PIN, INPUT);
    GPIO_pupd(PHOTO_IR_PIN, PULL_UP);

    GPIO_init(ULTRA_TRIG_PIN, OUTPUT);
    GPIO_otype(ULTRA_TRIG_PIN, PUSH_PULL);
    GPIO_write(ULTRA_TRIG_PIN, LOW);
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(BTN_SPEED_PIN, INPUT);
    GPIO_pupd(BTN_SPEED_PIN, PULL_UP);
    EXTI_init(BTN_SPEED_PIN, FALL, 1);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    trigger_Ultrasonic();

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            if (!ultra_rx_ok){
                if (++ultra_miss >= 3) distance_cm = 50.0f;
            } else {
                ultra_miss = 0;
            }
            ultra_rx_ok = 0;

            uint8_t hazard = (GPIO_read(PHOTO_IR_PIN) == 0 || distance_cm < SAFE_DIST_CM) ? 1 : 0;

            if (hazard && !is_paused) {
                is_paused = 1;
                bt_alarm_muted = 0;
            } else if (!hazard && is_paused) {
                is_paused = 0;               // 장애물 해제 -> 직전 speed_stage로 자동 복귀!
                bt_alarm_muted = 0;
            }

            if (is_paused) {
                set_Fan_Duty(0.0f);
                GPIO_write(STATUS_LED_PIN, (GPIO_read(STATUS_LED_PIN) == 0) ? HIGH : LOW);
                if (!bt_alarm_muted) {
                    BT_send_str("[PAUSE ] OBSTACLE DETECTED! ('K' to mute)\r\n");
                }
            } else {
                set_Fan_Duty(stage_duty_table[speed_stage]);
                GPIO_write(STATUS_LED_PIN, (speed_stage == SPD_OFF) ? LOW : HIGH);
            }

            printf("[STATE=%s | STAGE=%s] Dist=%5.1fcm  Photo=%d  Duty=%3d%%\r\n",
                   is_paused ? "PAUSE" : "RUN  ",
                   stage_name_table[speed_stage],
                   distance_cm, (GPIO_read(PHOTO_IR_PIN) != 0) ? 1 : 0,
                   (int)(cur_fan_duty * 100.0f + 0.5f));

            trigger_Ultrasonic();
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)) { tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)) { ic_t1 = TIM4->CCR1; ic_ovf = 0; clear_CCIF(TIM4, 1); }
    if (is_UIF(TIM4)) { ic_ovf++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)) {
        ic_t2 = TIM4->CCR2;
        float d = ((float)((ic_t2 - ic_t1) + (ic_ovf * 65536U)) * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f){ distance_cm = d; ultra_rx_ok = 1; }
        clear_CCIF(TIM4, 2);
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(BTN_SPEED_PIN)) {
        if (!is_paused && (msTicks - last_btn_tick > 200)) {
            speed_stage = (SpeedStage_t)((speed_stage + 1) % 4);
            last_btn_tick = msTicks;
        }
        clear_pending_EXTI(BTN_SPEED_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }

void USART6_IRQHandler(void){
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if (ch == 'K' || ch == 'k') {
            if (is_paused) bt_alarm_muted = 1;
        } else if (!is_paused) {
            if      (ch == '0') speed_stage = SPD_OFF;
            else if (ch == '1') speed_stage = SPD_LOW;
            else if (ch == '2') speed_stage = SPD_MID;
            else if (ch == '3') speed_stage = SPD_HIGH;
            else if (ch == 'S' || ch == 's') speed_stage = (SpeedStage_t)((speed_stage + 1) % 4);
        }
    }
}
#endif



/*======================================================================
  [SNIPPET 17] [예상 3] Input Capture(TIM4) 펄스 주기/RPM 계측 + 목표 속도 P-제어
  - 포토인터럽터/홀센서 펄스(PB_6, TIM4_CH1 상승 에지 간격)로 회전수(RPM) 계측
  - 목표 RPM(target_rpm)과 현재 RPM의 오차를 비례(P) 제어로 DC 모터 듀티 보정
  ======================================================================*/
#if SNIPPET == 17

#define ENC_ICAP_PIN        PB_6            // TIM4_CH1 (상승 에지 주기 측정)
#define FAN_PWM_PIN         PA_0            // TIM2_CH1 (1 kHz)
#define FAN_DIR_PIN         PC_2
#define BTN_TARGET_PIN      PC_13           // B1 버튼: 목표 RPM 단계 변경

#define MOTOR_DIR           1               // ▼ 수정: DC 모터 방향 (0 또는 1)
#define PULSES_PER_REV      20.0f           // ▼ 수정: 엔코더/슬롯 1회전당 펄스 수
#define KP_GAIN             0.002f          // ▼ 수정: 비례 제어 이득

volatile uint8_t  tick_500ms    = 0;
volatile uint32_t ovf_cnt       = 0;
volatile uint32_t prev_cap      = 0;
volatile uint32_t period_ticks  = 0;
volatile uint8_t  pulse_updated = 0;
volatile uint32_t last_btn_ms   = 0;

const float target_rpm_table[4] = {0.0f, 120.0f, 240.0f, 360.0f};
volatile uint8_t rpm_idx        = 0;
float cur_duty                  = 0.0f;

void set_Motor_Duty(float d){
    if (d < 0.0f) d = 0.0f;
    if (d > 1.0f) d = 1.0f;
    cur_duty = d;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - d));
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    set_Motor_Duty(0.0f);

    // TIM4_CH1 상승 에지 연속 캡처 (10 us tick)
    ICAP_init(ENC_ICAP_PIN, IC_RISE);
    ICAP_tick(ENC_ICAP_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    GPIO_init(BTN_TARGET_PIN, INPUT);
    GPIO_pupd(BTN_TARGET_PIN, PULL_UP);
    EXTI_init(BTN_TARGET_PIN, FALL, 1);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    uint8_t stall_cnt = 0;

    while (1){
        if (tick_500ms){
            tick_500ms = 0;

            float measured_rpm = 0.0f;
            if (pulse_updated && period_ticks > 0){
                pulse_updated = 0;
                stall_cnt = 0;
                // 주기 T[s] = period_ticks * 10e-6 -> RPM = 60 / (T * PULSES_PER_REV)
                float period_sec = (float)period_ticks * 10.0e-6f;
                measured_rpm = 60.0f / (period_sec * PULSES_PER_REV);
            } else if (++stall_cnt >= 2){
                measured_rpm = 0.0f;        // 1초 이상 펄스 미입력 시 정지(0 RPM) 판정
            }

            float target = target_rpm_table[rpm_idx];
            if (target <= 0.0f){
                set_Motor_Duty(0.0f);
            } else {
                float error = target - measured_rpm;
                float next_duty = cur_duty + KP_GAIN * error;
                if (next_duty < 0.35f) next_duty = 0.35f; // 정지 마찰 하한 보장
                set_Motor_Duty(next_duty);
            }

            printf("[RPM-CTRL] Target=%5.1f RPM | Measured=%5.1f RPM | Duty=%3d%%\r\n",
                   target, measured_rpm, (int)(cur_duty * 100.0f + 0.5f));
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)){
        uint32_t now = TIM4->CCR1;
        period_ticks = (now - prev_cap) + (ovf_cnt * 65536U);
        prev_cap     = now;
        ovf_cnt      = 0;
        pulse_updated = 1;
        clear_CCIF(TIM4, 1);
    }
    if (is_UIF(TIM4)){
        ovf_cnt++;
        clear_UIF(TIM4);
    }
}

void EXTI15_10_IRQHandler(void){
    if (is_pending_EXTI(BTN_TARGET_PIN)){
        if (msTicks - last_btn_ms > 200){
            last_btn_ms = msTicks;
            rpm_idx = (rpm_idx + 1) % 4;
        }
        clear_pending_EXTI(BTN_TARGET_PIN);
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
#endif



/*======================================================================
  [SNIPPET 18] [예상 4] 하드웨어 PWM 초음파 트리거(TIM3) + JADC 2채널 + 듀얼 UART
  - CPU 개입 없이 TIM3_CH1(PA_6, 주기 50 ms, 펄스폭 10 us)이 초음파를 자동 트리거!
  - TIM4_CH1(PB_6) Echo 캡처 + TIM5 TRGO JADC 2채널(PA_0, PA_1) 동시 운용
  - 타이머 분배: TIM1(500ms 제어), TIM2(팬 PWM 1kHz), TIM3(초음파 트리거 50ms),
                 TIM4(초음파 Echo ICAP), TIM5(JADC 125ms TRGO) -> 충돌 0%!
  ======================================================================*/
#if SNIPPET == 18
#include "ecADC2.h"

#define ULTRA_TRIG_PWM_PIN   PA_6            // TIM3_CH1 (50 ms 주기, 10 us 펄스 하드웨어 트리거)
#define ULTRA_ECHO_PIN       PB_6            // TIM4_CH1/CH2 (10 us ICAP)
#define LIGHT_ADC_PIN        PA_0            // JADC1 JDR1
#define IR_ADC_PIN           PA_1            // JADC1 JDR2
#define FAN_PWM_PIN          PA_15           // TIM2_CH1 (1 kHz) - PA_0과 충돌 방지!
#define FAN_DIR_PIN          PC_2
#define BT_TX_PIN            PA_11           // USART6 TX
#define BT_RX_PIN            PA_12           // USART6 RX

#define MOTOR_DIR            1

volatile uint8_t  tick_500ms   = 0;
volatile uint32_t ovf_cnt = 0, t_rise = 0, t_fall = 0;
volatile float    distance_cm  = 50.0f;
volatile uint32_t light_raw    = 2000;
volatile uint32_t ir_raw       = 0;

void BT_send_str(const char *str){
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Fan_Duty(float d){
    if (d < 0.0f) d = 0.0f; if (d > 1.0f) d = 1.0f;
    PWM_duty(FAN_PWM_PIN, fabsf((float)MOTOR_DIR - d));
}

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    // 1. 하드웨어 PWM 초음파 트리거 (TIM3_CH1: 주기 50,000 us = 50 ms, 펄스폭 10 us)
    PWM_init_us(ULTRA_TRIG_PWM_PIN, 50000);
    PWM_pulsewidth_us(ULTRA_TRIG_PWM_PIN, 10);

    // 2. 초음파 Echo ICAP (TIM4_CH1/CH2)
    ICAP_init(ULTRA_ECHO_PIN, IC_RISE);
    ICAP_ICn_init(ULTRA_ECHO_PIN, IC_FALL, IC_2);
    ICAP_tick(ULTRA_ECHO_PIN, 10);
    NVIC_SetPriority(TIM4_IRQn, 0);

    // 3. JADC 2채널 (TIM5 TRGO 125 ms)
    PinName_t seq[2] = {LIGHT_ADC_PIN, IR_ADC_PIN};
    JADC_init(LIGHT_ADC_PIN);
    JADC_init(IR_ADC_PIN);
    JADC_sequence(seq, 2);
    JADC_trigger_init(TIM5, 125, ADC_RISE);
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    // 4. DC 팬 PWM (TIM2_CH1)
    GPIO_init(FAN_DIR_PIN, OUTPUT);
    GPIO_otype(FAN_DIR_PIN, PUSH_PULL);
    GPIO_write(FAN_DIR_PIN, MOTOR_DIR);
    PWM_init_us(FAN_PWM_PIN, 1000);
    set_Fan_Duty(0.0f);

    TIM_UI_init(TIM1, 500);
}

int main(void){
    setup();
    char bt_buf[64];

    while (1){
        if (tick_500ms){
            tick_500ms = 0;

            float duty = (distance_cm < 15.0f || ir_raw > 2200) ? 0.80f : 0.0f;
            set_Fan_Duty(duty);

            // USART2(PC)와 USART6(BT) 듀얼 동시 보고
            printf("[HW-TRIG] Dist=%5.1fcm | Light=%4lu | IR=%4lu | Fan=%2d%%\r\n",
                   distance_cm, (unsigned long)light_raw, (unsigned long)ir_raw, (int)(duty * 100));
            sprintf(bt_buf, "D=%.1f,L=%lu,IR=%lu\r\n",
                    distance_cm, (unsigned long)light_raw, (unsigned long)ir_raw);
            BT_send_str(bt_buf);
        }
    }
}

void TIM1_UP_TIM10_IRQHandler(void){
    if (is_UIF(TIM1)){ tick_500ms = 1; clear_UIF(TIM1); }
}

void TIM4_IRQHandler(void){
    if (is_CCIF(TIM4, 1)){ t_rise = TIM4->CCR1; ovf_cnt = 0; clear_CCIF(TIM4, 1); }
    if (is_UIF(TIM4)){ ovf_cnt++; clear_UIF(TIM4); }
    if (is_CCIF(TIM4, 2)){
        t_fall = TIM4->CCR2;
        float d = ((float)((t_fall - t_rise) + (ovf_cnt * 65536U)) * 10.0f) / 58.0f;
        if (d >= 2.0f && d <= 400.0f) distance_cm = d;
        clear_CCIF(TIM4, 2);
    }
}

void ADC_IRQHandler(void){
    if (is_ADC_JEOC()){
        light_raw = JADC_read(1);
        ir_raw    = JADC_read(2);
        clear_ADC_JEOC();
    }
}

void USART2_IRQHandler(void){ if (is_USART2_RXNE()) (void)USART2_read(); }
void USART6_IRQHandler(void){ if (is_USART_RXNE(USART6)) (void)USART_read(USART6); }
#endif



/*======================================================================
  [SNIPPET 19] [예상 5] 시험장 만능 빈칸 뼈대 (Master Exam Skeleton)
  - 어떤 문제가 출제되든 가장 빠르게 조립할 수 있는 표준 FSM + 인터럽트 템플릿
  ======================================================================*/
#if SNIPPET == 19
/*======================================================================
  [Master Exam Skeleton - JKIT Full Ver.]
  - 포함 모듈: TIM1(500ms FSM 루프) + JKIT FND + JKIT 4-LED + JKIT SW1/SW2
              + IR 센서 2개(JADC + TIM5) + DC 모터 + 서보 모터 + UART2/USART6
  ======================================================================*/
#include "stm32f411xe.h"
#include "ecSTM32F4v2.h"
#include "ecADC2.h"
#include <math.h>

// 1. 핀 매핑 (▼ 수정: 문제지 핀맵이 다르면 여기만 수정)
#define IR_LEFT_PIN         PA_0            // 왼쪽 IR 센서 (ADC1_IN0 -> JDR1)
#define IR_RIGHT_PIN        PA_1            // 오른쪽 IR 센서 (ADC1_IN1 -> JDR2)
#define PWM_MOTOR_PIN       PA_15           // DC 모터 PWM (TIM2_CH1, 1 kHz)
#define DIR_MOTOR_PIN       PC_2            // DC 모터 방향 (Digital Out)
#define PWM_SERVO_PIN       PA_6            // 서보 모터 PWM (TIM3_CH1, 50 Hz)
#define BT_TX_PIN           PC_6            // USART6 TX (JKIT FND 핀 PA_11 회피)
#define BT_RX_PIN           PC_7            // USART6 RX

// JKIT 보드 고정 핀 (ecSTM32F4v2.h에 이미 정의되어 있지 않다면 활성화)
#ifndef SW1_PIN
#define SW1_PIN             PD_2            // JKIT SW1 -> EXTI2_IRQHandler 사용
#endif
#ifndef SW2_PIN
#define SW2_PIN             PA_4            // JKIT SW2 -> EXTI4_IRQHandler 사용
#endif

// JKIT FND(7-Segment) 및 4-LED 배열
PinName_t pinFND[8]    = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};
PinName_t ledPins[4]   = {PB_12, PB_13, PB_14, PB_15};

// 2. 동작 임계값 및 상수 (▼ 수정: 센서 특성에 맞춰 조정)
#define IR_LINE_TH          2000            // 흑색 라인/감지 판별 임계값 (0~4095)
#define IR_ALARM_TH         3500            // 근접 위험(ALARM) 임계값 (0~4095)

typedef enum { STATE_MANUAL = 0, STATE_AUTO = 1, STATE_ALARM = 2 } SysState_t;

// 3. 전역 변수
volatile SysState_t selected_mode = STATE_MANUAL;
SysState_t          current_state = STATE_MANUAL;

volatile uint8_t  tick_500ms  = 0;          // TIM1 ISR이 500ms마다 1로 세팅
volatile uint32_t last_sw1_ms = 0;          // SW1 디바운싱 타임스탬프
volatile uint32_t last_sw2_ms = 0;          // SW2 디바운싱 타임스탬프

volatile uint32_t ir_left  = 0;             // JDR1 최신값 (PA_0)
volatile uint32_t ir_right = 0;             // JDR2 최신값 (PA_1)

volatile uint8_t  motor_dir   = 1;          // DC 모터 방향 (0 또는 1)
volatile float    manual_duty = 0.0f;       // MANUAL 모드 목표 듀티 (0.0 ~ 1.0)
volatile int      manual_deg  = 90;         // MANUAL 모드 서보 각도 (0 ~ 180)
volatile uint8_t  alarm_flag  = 0;          // 비상 정지 플래그

// 4. 헬퍼 함수
void BT_send_str(const char *str) {
    uint32_t len = 0;
    while (str[len] != '\0') len++;
    if (len > 0) USART_write(USART6, (uint8_t *)str, len);
}

void set_Motor(uint8_t dir, float duty) {
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    GPIO_write(DIR_MOTOR_PIN, dir);
    // 방향 핀(dir)과 PWM 핀의 전위차 보상 수식: |dir - duty|
    PWM_duty(PWM_MOTOR_PIN, fabsf((float)dir - duty));
}

void set_Servo(int deg) {
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    PWM_pulsewidth_us(PWM_SERVO_PIN, 500 + (uint32_t)((deg * 2000) / 180));
}

void set_LED_bar(uint8_t level) {
    // level (0~4) 개수만큼 PB_12 ~ PB_15 점등
    for (int i = 0; i < 4; i++) {
        GPIO_write(ledPins[i], (i < level) ? HIGH : LOW);
    }
}

// 5. 주변장치 초기화
void setup(void) {
    RCC_PLL_init();                         // 84 MHz 시스템 클럭
    SysTick_init();                         // 1 ms msTicks 활성화
    USART2_init();                          // PC 시리얼 모니터 (9600 bps)

    // 블루투스 USART6 초기화
    USART_init(USART6, BT_TX_PIN, BT_RX_PIN, BAUD_9600);
    NVIC_SetPriority(USART6_IRQn, 2);
    NVIC_EnableIRQ(USART6_IRQn);

    // JKIT FND 초기화 (0번 자릿수 고정 사용 시 깜빡임 없이 숫자 0~9, 10=dot, 11=blank 출력 가능)
    FND_init(pinFND);
    FND_select_init(selectFND);
    FND_select(0);
    FND_display(0);

    // JKIT 4-LED 초기화
    for (int i = 0; i < 4; i++) {
        GPIO_init(ledPins[i], OUTPUT);
        GPIO_otype(ledPins[i], PUSH_PULL);
        GPIO_write(ledPins[i], LOW);
    }

    // JKIT 스위치 SW1(PD_2), SW2(PA_4) 외부 인터럽트 초기화
    GPIO_init(SW1_PIN, INPUT);
    GPIO_pupd(SW1_PIN, PULL_UP);
    EXTI_init(SW1_PIN, FALL, 1);            // EXTI2_IRQHandler

    GPIO_init(SW2_PIN, INPUT);
    GPIO_pupd(SW2_PIN, PULL_UP);
    EXTI_init(SW2_PIN, FALL, 1);            // EXTI4_IRQHandler

    // DC 모터 & 서보 모터 PWM 초기화
    GPIO_init(DIR_MOTOR_PIN, OUTPUT);
    GPIO_otype(DIR_MOTOR_PIN, PUSH_PULL);
    PWM_init_us(PWM_MOTOR_PIN, 1000);       // 1 kHz (1000 us)
    set_Motor(motor_dir, 0.0f);

    PWM_init(PWM_SERVO_PIN, 20);            // 50 Hz (20 ms)
    set_Servo(90);

    // IR 센서 2개 JADC + TIM5(100 ms) 하드웨어 트리거 초기화
    PinName_t seq[2] = {IR_LEFT_PIN, IR_RIGHT_PIN};
    JADC_init(IR_LEFT_PIN);
    JADC_init(IR_RIGHT_PIN);
    JADC_sequence(seq, 2);
    JADC_trigger_init(TIM5, 100, ADC_RISE); // 100 ms마다 변환 -> JEOC 인터럽트 발생
    NVIC_SetPriority(ADC_IRQn, 2);
    NVIC_EnableIRQ(ADC_IRQn);

    // 500 ms 기준 루프 타이머 TIM1 초기화 (TIM1_UP_TIM10_IRQHandler 호출)
    TIM_UI_init(TIM1, 500);
}

// 6. 메인 루프 (500 ms 주기 FSM)
int main(void) {
    setup();
    uint8_t blink = 0;

    while (1) {
        if (tick_500ms) {
            tick_500ms = 0;

            // [1단계] 알람 조건 판별 (▼ 수정: 예시는 양쪽 IR 센서가 모두 근접 물체 감지 시 알람)
            alarm_flag = ((ir_left >= IR_ALARM_TH) && (ir_right >= IR_ALARM_TH)) ? 1 : 0;
            current_state = alarm_flag ? STATE_ALARM : selected_mode;

            // [2단계] 상태별 동작 및 JKIT FND / LED 출력
            switch (current_state) {
                case STATE_MANUAL:
                    set_Motor(motor_dir, manual_duty);
                    set_Servo(manual_deg);

                    // FND에 수동 속도 단계 표시 (0: 0%, 1: 40%, 2: 70%, 3: 100%)
                    uint8_t spd_lvl = (manual_duty < 0.1f) ? 0 :
                                      (manual_duty < 0.5f) ? 1 :
                                      (manual_duty < 0.8f) ? 2 : 3;
                    FND_select(0);
                    FND_display(spd_lvl);
                    set_LED_bar(spd_lvl);
                    break;

                case STATE_AUTO:
                    // ▼ 수정: IR 반사 센서 2개 기반 라인 트레이싱 / 회피 자동 제어 예시
                    if (ir_left > IR_LINE_TH && ir_right <= IR_LINE_TH) {
                        set_Motor(motor_dir, 0.5f);
                        set_Servo(60);              // 왼쪽 감지 -> 좌회전 조향
                        FND_display(1);             // FND에 방향/상태 숫자 표시
                        set_LED_bar(1);
                    } else if (ir_right > IR_LINE_TH && ir_left <= IR_LINE_TH) {
                        set_Motor(motor_dir, 0.5f);
                        set_Servo(120);             // 오른쪽 감지 -> 우회전 조향
                        FND_display(2);
                        set_LED_bar(3);
                    } else {
                        set_Motor(motor_dir, 0.8f); // 직진 주행
                        set_Servo(90);
                        FND_display(8);
                        set_LED_bar(4);
                    }
                    break;

                case STATE_ALARM:
                    set_Motor(motor_dir, 0.0f);     // 비상 정지
                    set_Servo(90);

                    // 500 ms마다 FND dot(10) 및 4-LED 전체 1 Hz 점멸
                    blink ^= 1;
                    FND_select(0);
                    FND_display(blink ? 10 : 11);   // 10: dot(.), 11: blank(소등)
                    set_LED_bar(blink ? 4 : 0);
                    BT_send_str("ALARM!\r\n");
                    break;
            }

            // [3단계] PC 터미널 디버깅 출력
            printf("[STATE=%d] IR_L=%4lu IR_R=%4lu | Duty=%.1f | Deg=%d\r\n",
                   current_state, (unsigned long)ir_left, (unsigned long)ir_right,
                   manual_duty, manual_deg);
        }
    }
}

//======================================================================
// 7. 인터럽트 서비스 루틴 (ISRs)
//======================================================================

// [TIM1 Update ISR] 500 ms마다 실행 (TIM1과 TIM10이 벡터를 공유하므로 is_UIF(TIM1) 확인 필수)
void TIM1_UP_TIM10_IRQHandler(void) {
    if (is_UIF(TIM1)) {
        tick_500ms = 1;
        clear_UIF(TIM1);
    }
}

// [JADC ISR] TIM5 트리거(100 ms)에 의해 2채널 변환 완료 시 호출
void ADC_IRQHandler(void) {
    if (is_ADC_JEOC()) {
        ir_left  = JADC_read(1);            // JDR1 읽기 (PA_0)
        ir_right = JADC_read(2);            // JDR2 읽기 (PA_1)
        clear_ADC_JEOC();                   // JADC는 반드시 수동으로 JEOC 플래그 클리어
    }
}

// [JKIT SW1 ISR - PD_2] 모드 전환 (MANUAL <-> AUTO)
void EXTI2_IRQHandler(void) {
    if (is_pending_EXTI(SW1_PIN)) {
        if ((msTicks - last_sw1_ms) > 200) {
            last_sw1_ms = msTicks;
            if (current_state != STATE_ALARM) {
                selected_mode = (selected_mode == STATE_MANUAL) ? STATE_AUTO : STATE_MANUAL;
            }
        }
        clear_pending_EXTI(SW1_PIN);
    }
}

// [JKIT SW2 ISR - PA_4] MANUAL 모드에서 모터 듀티 순환 (0% -> 40% -> 70% -> 100% -> 0%)
void EXTI4_IRQHandler(void) {
    if (is_pending_EXTI(SW2_PIN)) {
        if ((msTicks - last_sw2_ms) > 200) {
            last_sw2_ms = msTicks;
            if (current_state == STATE_MANUAL) {
                if (manual_duty < 0.1f)       manual_duty = 0.4f;
                else if (manual_duty < 0.5f)  manual_duty = 0.7f;
                else if (manual_duty < 0.8f)  manual_duty = 1.0f;
                else                          manual_duty = 0.0f;
            }
        }
        clear_pending_EXTI(SW2_PIN);
    }
}

// [UART2 RX ISR] PC 키보드 명령
void USART2_IRQHandler(void) {
    if (is_USART2_RXNE()) {
        uint8_t ch = USART2_read();
        if      (ch == 'A' || ch == 'a') selected_mode = STATE_AUTO;
        else if (ch == 'M' || ch == 'm') selected_mode = STATE_MANUAL;
        else if (ch == 'D' || ch == 'd') motor_dir ^= 1;
    }
}

// [USART6 RX ISR] 블루투스 명령
void USART6_IRQHandler(void) {
    if (is_USART_RXNE(USART6)) {
        uint8_t ch = USART_read(USART6);
        if      (ch == 'A' || ch == 'a') selected_mode = STATE_AUTO;
        else if (ch == 'M' || ch == 'm') selected_mode = STATE_MANUAL;
        else if (ch == 'D' || ch == 'd') motor_dir ^= 1;
    }
}
#endif