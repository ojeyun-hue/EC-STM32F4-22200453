#include "stm32f411xe.h"
#include "ecRCC2.h"
#include "ecGPIO2.h"
#include "ecSysTick2.h"
#include "ecUART2.h"
#include "ecADC2.h"
#include "ecI2C2.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

// 핀 설정
#define MOTOR_DIR1          PB_5
#define MOTOR_PULSE1        PB_6
#define MOTOR_DIR2          PA_8
#define MOTOR_PULSE2        PB_10

#define NEOPIXEL_PIN        PC_0
#define NEOPIXEL_PORT       GPIOC
#define NEOPIXEL_PIN_NUM    0
#define NEOPIXEL_NUM        119

#define EXIT_IR             PA_4    // A2
#define CDS                 PA_1    // A1
#define US_TRIG             PA_7    // D11 (Echo: PA_0 TIM2_CH1)
#define SOUND               PB_0    // A3

// 조절값
#define MIN_DELAY_US        200
#define START_DELAY_US      300
#define ACCEL_STEP_US       1
#define MAX_STEP_X          10800
#define MAX_STEP_Y          10800

// 2x4 그리드 (전체 범위 0 ~ MAX_STEP 사용, 원점 = 좌측 상단(0,0), +X = 아래, +Y = 오른쪽)
// [ 원점(0,0)    (빈칸)         1(0,7200)      2(0,10800)     ]  <- X = ROW_0 (0)
// [ 3(10800,0)   4(10800,3600)  5(10800,7200)  6(10800,10800) ]  <- X = ROW_1 (10800)
//     COL_0        COL_1          COL_2          COL_3
#define ROW_0               0                       // 0     (윗줄 끝)
#define ROW_1               MAX_STEP_X              // 10800 (아랫줄 끝)
#define COL_0               0                       // 0     (1열: 맨 왼쪽 끝)
#define COL_1               (MAX_STEP_Y / 3)        // 3600  (2열: 1/3 지점)
#define COL_2               (MAX_STEP_Y * 2 / 3)    // 7200  (3열: 2/3 지점)
#define COL_3               MAX_STEP_Y              // 10800 (4열: 맨 오른쪽 끝)

const int32_t ZONE_X[7] = { 0, ROW_0, ROW_0, ROW_1, ROW_1, ROW_1, ROW_1 };
const int32_t ZONE_Y[7] = { 0, COL_2, COL_3, COL_0, COL_1, COL_2, COL_3 };

#define EXIT_X              0       // 배출구 = 원점 (0, 0)
#define EXIT_Y              0
#define MAN_STEP            500
#define CHECK_MS            3000
#define EXIT_DIFF           100     // IR 변화량 확인 후 수정
#define MIN_CM              5       // 5cm 미만 노이즈 스파이크 무시
#define NEAR_CM             50      // 손님 감지 거리 (실측 후 조절)
#define NEAR_CNT            3       // 연속 3회 감지 시 손님으로 인정
#define SLEEP_MS            3000
#define ADC_MAX             4095    // 조도 최대값 확인 후 수정

typedef enum { ST_SLEEP, ST_READY, ST_MOVE, ST_JOY, ST_WAIT_UP, ST_WAIT_R, ST_CHECK, ST_CELE, ST_MANUAL } FSM_State;
const char *stName[] = {"SLEEP","READY","MOVE","JOY","WAIT_UP","WAIT_R","CHECK","CELEBRATE","MANUAL"};
typedef enum { GOAL_SLOT, GOAL_EXIT, GOAL_HOME } Goal;

FSM_State state = ST_SLEEP;
Goal goal = GOAL_HOME;

int32_t  pos_x = 0, pos_y = 0, target_x = 0, target_y = 0;
uint32_t move_delay_us = START_DELAY_US;

uint32_t credit = 0, pick = 0, plays = 0, wins = 0;
uint32_t check_start = 0, cele_start = 0, last_seen = 0, result_until = 0;
uint32_t exit_ir = 0, cds = 0, exit_base = 0, watching = 0, dropped = 0;
uint32_t t_adc = 0, t_trig = 0, t_led = 0;
uint8_t  sound_prev = 1;
char     result_txt[17] = "";
char     lcd_now[2][17] = {"", ""};

// 통신 / 센서 버퍼
#define QN 16
volatile char rxq[QN][8];
volatile uint32_t q_head = 0, q_tail = 0, last_comm_ms = 0;
char rxbuf[8];
uint32_t rxlen = 0;
volatile char joy_cmd = 'S', bt_cmd = 0;
volatile uint32_t echo_us = 0, rise_t = 0;
volatile uint8_t  echo_ready = 0, echo_armed = 0, waiting_fall = 0;
uint32_t last_dist = 0;
uint8_t  near_cnt = 0;

uint8_t neo_r = 0, neo_g = 0, neo_b = 0, neo_pending = 1;

void setup(void);
void DWT_init(void);
void dwt_delay_us(uint32_t us);
void neopixel_init(void);
void neopixel_send_byte(uint8_t byte);
void neopixel_show_all(uint8_t r, uint8_t g, uint8_t b);
void led(uint8_t r, uint8_t g, uint8_t b);
void led_normal(void);
uint32_t read_pin_adc(PinName_t pin);
void handle_msg(char *msg);
void send_mcu1(char c);
void bt_process(char c);
void move_one_step(void);
void joy_one_step(void);
void update_lcd(void);
void lcd_write_line(uint8_t row, const char *s);
void bt_init(void);
void bt_send(const char *s);
void echo_init(void);

int main(void) {
    setup();
    printf("\r\n[MCU2] ready (원점 = 지금 위치)\r\n");
    last_seen = msTicks - 1000U;    // 부팅 직후 ST_SLEEP 유지
    exit_ir = read_pin_adc(EXIT_IR);
    cds = read_pin_adc(CDS);
    led(0, 0, 0);

    uint8_t  echo_got = 0;
    uint32_t t_us = 0;

    while (1) {
        while (q_tail != q_head) {
            char m[8];
            strcpy(m, (char *)rxq[q_tail]);
            q_tail = (q_tail + 1) % QN;
            handle_msg(m);
        }
        if (bt_cmd) { char c = bt_cmd; bt_cmd = 0; bt_process(c); }

        if (msTicks - t_adc >= 50) {
            t_adc = msTicks;
            exit_ir = read_pin_adc(EXIT_IR);
            cds     = read_pin_adc(CDS);
        }
        if (msTicks - t_trig >= 100) {
            t_trig = msTicks;
            if (!echo_got) {
                last_dist = 0;
                near_cnt = 0;
            }
            echo_got = 0;
            if (!(GPIOA->IDR & 1U)) {   // 이전 Echo가 완전히 LOW일 때만 트리거
                waiting_fall = 0;
                echo_armed = 1;
                GPIO_write(US_TRIG, HIGH); dwt_delay_us(12); GPIO_write(US_TRIG, LOW);
            }
        }
        if (echo_ready) {
            echo_ready = 0;
            echo_got = 1;
            last_dist = echo_us / 58;
            if (last_dist >= MIN_CM && last_dist < NEAR_CM) {
                if (near_cnt < NEAR_CNT) near_cnt++;
                if (near_cnt >= NEAR_CNT) last_seen = msTicks;
            } else {
                near_cnt = 0;
            }
        }
        if (msTicks - t_us >= 500 && state != ST_MOVE && state != ST_JOY && state != ST_MANUAL) {
            t_us = msTicks;
            // printf("[US] dist=%lu cm (cnt=%u)\r\n", last_dist, near_cnt);
        }

        uint8_t s_now = GPIO_read(SOUND);
        if (sound_prev == 1 && s_now == 0) { last_seen = msTicks; printf("[SOUND] clap\r\n"); }
        sound_prev = s_now;

        if (watching) {
            int32_t d = (int32_t)exit_ir - (int32_t)exit_base;
            if (d > EXIT_DIFF || d < -EXIT_DIFF) dropped = 1;
        }

        switch (state) {
            case ST_SLEEP:
                if (msTicks - last_seen < 100) {
                    state = ST_READY;
                    led_normal();
                    printf("손님 감지 → READY\r\n");
                }
                break;

            case ST_READY:
                if (credit == 0 && msTicks - last_seen > SLEEP_MS) {
                    state = ST_SLEEP;
                    near_cnt = 0;
                    led(0, 0, 0);
                    printf("→ SLEEP\r\n");
                    break;
                }
                if (msTicks - t_led > 500 && (int32_t)(result_until - msTicks) <= 0) {
                    t_led = msTicks;
                    led_normal();
                }
                break;

            case ST_MOVE:
                if (pos_x == target_x && pos_y == target_y) {
                    move_delay_us = START_DELAY_US;
                    if (goal == GOAL_SLOT) {
                        send_mcu1('A');
                        state = ST_WAIT_UP;
                    } else if (goal == GOAL_EXIT) {
                        exit_base = exit_ir; watching = 1; dropped = 0;
                        send_mcu1('E');
                        state = ST_WAIT_R;
                    } else {
                        send_mcu1('D');
                        state = ST_READY;
                        last_seen = msTicks;
                        result_until = msTicks + 3000;
                    }
                } else {
                    move_one_step();
                }
                break;

            case ST_JOY:
                joy_one_step();
                break;

            case ST_CHECK:
                if (msTicks - check_start >= CHECK_MS) {
                    watching = 0;
                    if (dropped) {
                        wins++; strcpy(result_txt, "WIN!");
                        send_mcu1('S');
                        state = ST_CELE;
                        cele_start = msTicks;
                    } else {
                        strcpy(result_txt, "TRY AGAIN");
                        send_mcu1('F');
                        target_x = 0; target_y = 0; goal = GOAL_HOME;
                        state = ST_MOVE;
                        led(255, 60, 0);
                    }
                }
                break;

            case ST_CELE:
                if (msTicks - t_led > 250) {
                    t_led = msTicks;
                    if ((msTicks / 250) % 2) led(0, 255, 0); else led(255, 0, 180);
                }
                if (msTicks - cele_start > 1500) {
                    target_x = 0; target_y = 0; goal = GOAL_HOME;
                    state = ST_MOVE;
                    led(0, 255, 0);
                }
                break;

            case ST_MANUAL:
                if (pos_x != target_x || pos_y != target_y) move_one_step();
                else move_delay_us = START_DELAY_US;
                break;

            default:
                break;
        }

        if (neo_pending && (msTicks - last_comm_ms) > 50) {
            neo_pending = 0;
            neopixel_show_all(neo_r, neo_g, neo_b);
        }

        update_lcd();
    }
}

void handle_msg(char *msg) {
    printf("[RX1] %s (state %s)\r\n", msg, stName[state]);
    char c = msg[0];

    if (c == 'C') {
        credit = atoi(msg + 1);
        last_seen = msTicks;
        if (state == ST_SLEEP) { state = ST_READY; led_normal(); }
    }
    else if (c == 'G') {
        if (state == ST_MANUAL) { printf("MANUAL 중이라 무시\r\n"); return; }
        pick = atoi(msg + 1); plays++; result_txt[0] = 0; dropped = 0;
        move_delay_us = START_DELAY_US;
        if (pick == 0) {
            joy_cmd = 'S'; state = ST_JOY;
            led(0, 180, 80);
        } else if (pick <= 6) {
            target_x = ZONE_X[pick]; target_y = ZONE_Y[pick];
            goal = GOAL_SLOT; state = ST_MOVE;
            led(255, 160, 0);
        }
    }
    else if (c == 'J' && state == ST_JOY) {
        joy_cmd = msg[1];
        if (joy_cmd == 'S') move_delay_us = START_DELAY_US;
    }
    else if (c == 'U' && (state == ST_JOY || state == ST_WAIT_UP)) {
        target_x = EXIT_X; target_y = EXIT_Y;
        goal = GOAL_EXIT; state = ST_MOVE;
        move_delay_us = START_DELAY_US;
    }
    else if (c == 'R' && state == ST_WAIT_R) {
        state = ST_CHECK;
        check_start = msTicks;
    }
}

void send_mcu1(char c) {
    last_comm_ms = msTicks;
    USART1_write((uint8_t *)&c, 1);
    printf("[TX1] %c\r\n", c);
}

void bt_process(char c) {
    char buf[96];
    printf("[BT] %c\r\n", c);
    if (c == 'M') {
        if (state == ST_READY || state == ST_SLEEP) {
            state = ST_MANUAL; target_x = pos_x; target_y = pos_y;
            led(180, 0, 255);
            bt_send("MANUAL\r\n");
        } else bt_send("BUSY (game)\r\n");
    }
    else if (c == 'N') {
        if (state == ST_MANUAL) {
            state = ST_READY; last_seen = msTicks;
            led_normal();
            bt_send("NORMAL\r\n");
        }
    }
    else if (c == '?') {
        sprintf(buf, "mode=%s x=%ld y=%ld plays=%lu wins=%lu ir=%lu cds=%lu dist=%lu\r\n",
                stName[state], pos_x, pos_y, plays, wins, exit_ir, cds, last_dist);
        bt_send(buf);
    }
    else if (state == ST_MANUAL) {
        if (c == 'W' && target_y + MAN_STEP <= MAX_STEP_Y) target_y += MAN_STEP;
        if (c == 'S' && target_y >= MAN_STEP)              target_y -= MAN_STEP;
        if (c == 'D' && target_x + MAN_STEP <= MAX_STEP_X) target_x += MAN_STEP;
        if (c == 'A' && target_x >= MAN_STEP)              target_x -= MAN_STEP;
        if (c == 'H') { target_x = 0; target_y = 0; }
    }
    else bt_send("press M first\r\n");
}

void move_one_step(void) {
    int32_t dx = target_x - pos_x, dy = target_y - pos_y;
    int32_t rem_x = (dx >= 0) ? dx : -dx, rem_y = (dy >= 0) ? dy : -dy;
    int32_t rem_max = (rem_x > rem_y) ? rem_x : rem_y;
    int32_t decel_steps = (int32_t)(START_DELAY_US - move_delay_us) / ACCEL_STEP_US;

    if (rem_max <= decel_steps) { if (move_delay_us < START_DELAY_US) move_delay_us += ACCEL_STEP_US; }
    else                        { if (move_delay_us > MIN_DELAY_US)   move_delay_us -= ACCEL_STEP_US; }

    uint8_t need_x = (dx != 0), need_y = (dy != 0);
    if (need_x) GPIO_write(MOTOR_DIR1, (dx > 0) ? HIGH : LOW);
    if (need_y) GPIO_write(MOTOR_DIR2, (dy > 0) ? HIGH : LOW);

    uint32_t pulse_set = 0, pulse_clr = 0;
    if (need_x) { pulse_set |= (1U << 6);  pulse_clr |= (1U << (6 + 16)); }
    if (need_y) { pulse_set |= (1U << 10); pulse_clr |= (1U << (10 + 16)); }
    GPIOB->BSRR = pulse_set; dwt_delay_us(move_delay_us);
    GPIOB->BSRR = pulse_clr;
    if (need_x) pos_x += (dx > 0) ? 1 : -1;
    if (need_y) pos_y += (dy > 0) ? 1 : -1;
    dwt_delay_us(move_delay_us);
}

void joy_one_step(void) {
    int8_t dir_x = 0, dir_y = 0;
    if (joy_cmd == 'L') dir_x =  1;
    if (joy_cmd == 'R') dir_x = -1;
    if (joy_cmd == 'U') dir_y =  1;
    if (joy_cmd == 'D') dir_y = -1;
    if ((dir_x > 0 && pos_x >= MAX_STEP_X) || (dir_x < 0 && pos_x <= 0)) dir_x = 0;
    if ((dir_y > 0 && pos_y >= MAX_STEP_Y) || (dir_y < 0 && pos_y <= 0)) dir_y = 0;
    if (dir_x == 0 && dir_y == 0) { move_delay_us = START_DELAY_US; return; }

    if (move_delay_us > MIN_DELAY_US) move_delay_us -= ACCEL_STEP_US;
    if (dir_x != 0) GPIO_write(MOTOR_DIR1, (dir_x > 0) ? HIGH : LOW);
    if (dir_y != 0) GPIO_write(MOTOR_DIR2, (dir_y > 0) ? HIGH : LOW);

    uint32_t pulse_set = 0, pulse_clr = 0;
    if (dir_x != 0) { pulse_set |= (1U << 6);  pulse_clr |= (1U << (6 + 16)); }
    if (dir_y != 0) { pulse_set |= (1U << 10); pulse_clr |= (1U << (10 + 16)); }
    GPIOB->BSRR = pulse_set; dwt_delay_us(move_delay_us);
    GPIOB->BSRR = pulse_clr;
    pos_x += dir_x; pos_y += dir_y;
    dwt_delay_us(move_delay_us);
}

void lcd_write_line(uint8_t row, const char *s) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16.16s", s);
    LCD_setCursor(0, row);
    LCD_print(buf);
}

void update_lcd(void) {
    char l1[17] = "", l2[17] = "", nm[17];
    if (pick) sprintf(nm, "NO.%lu", pick); else strcpy(nm, "JOYSTICK");

    if (state == ST_MANUAL)         { strcpy(l1, "MANUAL MODE"); strcpy(l2, "BLUETOOTH"); }
    else if (state == ST_SLEEP)     { strcpy(l1, "COME PLAY!"); }
    else if (state == ST_READY) {
        if (result_txt[0] && (int32_t)(result_until - msTicks) > 0) { strcpy(l1, result_txt); sprintf(l2, "CREDIT %lu", credit); }
        else if (credit) { sprintf(l1, "CREDIT %lu", credit); strcpy(l2, "SELECT 1-6/JOY"); }
        else strcpy(l1, "INSERT COIN");
    }
    else if (state == ST_MOVE && goal == GOAL_SLOT) { strcpy(l1, nm); strcpy(l2, "MOVING..."); }
    else if (state == ST_MOVE && goal == GOAL_EXIT) { strcpy(l1, nm); strcpy(l2, "TO EXIT..."); }
    else if (state == ST_MOVE)      { strcpy(l1, result_txt); sprintf(l2, "CREDIT %lu", credit); }
    else if (state == ST_JOY)       { strcpy(l1, nm); strcpy(l2, joy_cmd == 'S' ? "PRESS TO GRAB" : "MOVING..."); }
    else if (state == ST_WAIT_UP)   { strcpy(l1, nm); strcpy(l2, "GRABBING..."); }
    else if (state == ST_WAIT_R || state == ST_CHECK) { strcpy(l1, nm); strcpy(l2, "CHECKING..."); }
    else if (state == ST_CELE)      { strcpy(l1, "WIN!"); strcpy(l2, "CONGRATS!"); }

    if (state == ST_JOY && joy_cmd != 'S') return;
    if (strcmp(l1, lcd_now[0])) { strcpy(lcd_now[0], l1); lcd_write_line(0, l1); }
    if (strcmp(l2, lcd_now[1])) { strcpy(lcd_now[1], l2); lcd_write_line(1, l2); }
}

void led(uint8_t r, uint8_t g, uint8_t b) {
    if (r == neo_r && g == neo_g && b == neo_b) return;
    neo_r = r; neo_g = g; neo_b = b; neo_pending = 1;
}

void led_normal(void) {
    uint32_t c = cds > ADC_MAX ? ADC_MAX : cds;
    uint32_t lvl = 4 - (c * 5 / (ADC_MAX + 1));
    uint8_t v = 60 + lvl * 45;
    led(0, v * 2 / 5, v);
}

void neopixel_init(void) {
    GPIO_init(NEOPIXEL_PIN, OUTPUT);
    GPIO_pupd(NEOPIXEL_PIN, NO_PUPD);
    NEOPIXEL_PORT->OSPEEDR |= (3U << (NEOPIXEL_PIN_NUM * 2));
    NEOPIXEL_PORT->BSRR = (1U << (NEOPIXEL_PIN_NUM + 16));
}

void neopixel_send_byte(uint8_t byte) {
    const uint32_t set_mask = (1U << NEOPIXEL_PIN_NUM);
    const uint32_t clr_mask = (1U << (NEOPIXEL_PIN_NUM + 16));
    for (int i = 7; i >= 0; i--) {
        if (byte & (1U << i)) {
            uint32_t start = DWT->CYCCNT;
            NEOPIXEL_PORT->BSRR = set_mask;
            while ((DWT->CYCCNT - start) < 58U);
            NEOPIXEL_PORT->BSRR = clr_mask;
            while ((DWT->CYCCNT - start) < 105U);
        } else {
            uint32_t start = DWT->CYCCNT;
            NEOPIXEL_PORT->BSRR = set_mask;
            while ((DWT->CYCCNT - start) < 18U);
            NEOPIXEL_PORT->BSRR = clr_mask;
            while ((DWT->CYCCNT - start) < 105U);
        }
    }
}

void neopixel_show_all(uint8_t r, uint8_t g, uint8_t b) {
    __disable_irq();
    for (uint16_t i = 0; i < NEOPIXEL_NUM; i++) {
        neopixel_send_byte(g);
        neopixel_send_byte(r);
        neopixel_send_byte(b);
    }
    __enable_irq();
    dwt_delay_us(300);
}

void setup(void) {
    RCC_PLL_init();
    SysTick_init();
    DWT_init();

    USART2_init();
    USART2_baud(BAUD_9600);

    USART1_init();
    USART1_baud(BAUD_9600);
    GPIO_pupd(PA_10, 1);
    USART1->CR1 |= USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);

    GPIO_init(MOTOR_DIR1, OUTPUT);  GPIO_init(MOTOR_PULSE1, OUTPUT);
    GPIO_init(MOTOR_DIR2, OUTPUT);  GPIO_init(MOTOR_PULSE2, OUTPUT);
    neopixel_init();

    GPIO_init(SOUND, INPUT);    GPIO_pupd(SOUND, 1);
    GPIO_init(US_TRIG, OUTPUT); GPIO_write(US_TRIG, LOW);
    echo_init();

    ADC_init(EXIT_IR);
    ADC_init(CDS);
    ADC1->CR2 &= ~ADC_CR2_ADON;
    ADC->CCR  &= ~ADC_CCR_ADCPRE;
    ADC->CCR  |=  ADC_CCR_ADCPRE_0;
    ADC1->CR2 |=  ADC_CR2_ADON;
    dwt_delay_us(10);

    bt_init();

    // ecI2C2 라이브러리 사용 (I2C1: PB_8 = SCL / D15, PB_9 = SDA / D14)
    I2C1_init();
    int i2c_res = I2C1_write(LCD_ADDR, LCD_BACKLIGHT);
    printf("[LCD] I2C1(0x%02X) %s\r\n", LCD_ADDR, (i2c_res == 0) ? "OK" : "FAIL");
    LCD_init();
}

void DWT_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void dwt_delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT, ticks = us * 84U;
    while ((DWT->CYCCNT - start) < ticks);
}

uint32_t read_pin_adc(PinName_t pin) {
    ADC_sequence(&pin, 1);
    dwt_delay_us(5);
    return ADC_read_poll();
}

void USART1_IRQHandler(void) {
    if (USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = USART_read(USART1);
        last_comm_ms = msTicks;
        if (c == '\r' || c == '\n') {
            if (rxlen > 0) {
                rxbuf[rxlen] = 0;
                uint32_t next = (q_head + 1) % QN;
                if (next != q_tail) { strcpy((char *)rxq[q_head], rxbuf); q_head = next; }
                rxlen = 0;
            }
        } else if (rxlen < 7) rxbuf[rxlen++] = c;
    }
}

void USART2_IRQHandler(void) {
    static char buf[8];
    static uint32_t n = 0;
    if (is_USART2_RXNE()) {
        char c = USART2_read();
        USART2_write((uint8_t *)&c, 1);
        if (c == '\r' || c == '\n') {
            if (n > 0) {
                buf[n] = 0;
                uint32_t next = (q_head + 1) % QN;
                if (next != q_tail) { strcpy((char *)rxq[q_head], buf); q_head = next; }
                n = 0;
            }
        } else if (n < 7) {
            if (c >= 'a' && c <= 'z') c -= 32;
            buf[n++] = c;
        }
    }
}

void echo_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    GPIOA->MODER  = (GPIOA->MODER & ~(3U << 0)) | (2U << 0);
    GPIOA->PUPDR  = (GPIOA->PUPDR & ~(3U << 0)) | (2U << 0);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFU << 0)) | (1U << 0);
    TIM2->PSC   = 84 - 1;
    TIM2->ARR   = 0xFFFFFFFF;
    TIM2->EGR   = TIM_EGR_UG;
    TIM2->SR    = 0;
    TIM2->CCMR1 = (TIM2->CCMR1 & ~0xFFU) | (1U << 0) | (3U << 4);
    TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP;
    TIM2->DIER |= TIM_DIER_CC1IE;
    TIM2->CR1  |= TIM_CR1_CEN;
    NVIC_SetPriority(TIM2_IRQn, 3);
    NVIC_EnableIRQ(TIM2_IRQn);
}

void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_CC1IF) {
        uint32_t sr = TIM2->SR;
        uint32_t c  = TIM2->CCR1;   // CC1IF 클리어
        if (sr & TIM_SR_CC1OF) {    // 인터럽트 지연(NeoPixel 등)으로 엣지가 겹쳤으면 폐기
            TIM2->SR = ~TIM_SR_CC1OF;
            echo_armed = 0;
            waiting_fall = 0;
            return;
        }
        if (!echo_armed) return;
        if (GPIOA->IDR & 1U) {
            rise_t = c;
            waiting_fall = 1;
        } else if (waiting_fall) {
            uint32_t w = c - rise_t;
            echo_us = (w >= 250 && w < 25000) ? w : 0;  // 약 4~430cm 범위만 유효
            waiting_fall = 0;
            echo_armed = 0;
            echo_ready = 1;
        }
    }
}

void bt_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
    GPIOC->MODER  = (GPIOC->MODER & ~(0xFU << 12)) | (0xAU << 12);
    GPIOC->PUPDR  = (GPIOC->PUPDR & ~(3U << 14)) | (1U << 14);
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~(0xFFU << 24)) | (0x88U << 24);
    USART6->BRR = 84000000 / 9600;
    USART6->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART6_IRQn);
}

void bt_send(const char *s) {
    while (*s) {
        while (!(USART6->SR & USART_SR_TXE));
        USART6->DR = *s++;
    }
}

void USART6_IRQHandler(void) {
    if (USART6->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = USART6->DR;
        if (c >= 'a' && c <= 'z') c -= 32;
        if (c != '\r' && c != '\n') bt_cmd = c;
    }
}