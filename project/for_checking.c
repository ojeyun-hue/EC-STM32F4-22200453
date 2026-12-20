/*----------------------------------------------------------------\
@ Description : MCU2 네오픽셀 PC_0(A5) 보정 타이밍 전체 테스트
/----------------------------------------------------------------*/

#include "ecSTM32F4v2.h"
#include "stdio.h"

#define NEOPIXEL_PIN      PC_0
#define NEOPIXEL_PORT     GPIOC
#define NEOPIXEL_PIN_NUM  0
#define NEOPIXEL_NUM      119
#define LED_BRIGHTNESS    20

uint8_t led_r[NEOPIXEL_NUM];
uint8_t led_g[NEOPIXEL_NUM];
uint8_t led_b[NEOPIXEL_NUM];

void neopixel_init(void){
    GPIO_init(NEOPIXEL_PIN, OUTPUT);
    GPIO_write(NEOPIXEL_PIN, LOW);

    // PC_0 출력 속도 Very High Speed(11) 설정
    NEOPIXEL_PORT->OSPEEDR &= ~(3U << (NEOPIXEL_PIN_NUM * 2));
    NEOPIXEL_PORT->OSPEEDR |=  (3U << (NEOPIXEL_PIN_NUM * 2));

    // DWT 사이클 카운터 활성화
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void neopixel_send_byte(uint8_t byte){
    const uint32_t set_mask = (1U << NEOPIXEL_PIN_NUM);
    const uint32_t clr_mask = (1U << (NEOPIXEL_PIN_NUM + 16));

    for(int i = 7; i >= 0; i--){
        if(byte & (1U << i)){
            NEOPIXEL_PORT->BSRR = set_mask;
            uint32_t start = DWT->CYCCNT;           // HIGH 직후 시점부터 측정
            while((DWT->CYCCNT - start) < 68U);     // 1 비트 HIGH (~800ns)
            NEOPIXEL_PORT->BSRR = clr_mask;
            while((DWT->CYCCNT - start) < 110U);    // 전체 주기 (~1.3us)
        }else{
            NEOPIXEL_PORT->BSRR = set_mask;
            uint32_t start = DWT->CYCCNT;           // HIGH 직후 시점부터 측정
            while((DWT->CYCCNT - start) < 32U);     // 0 비트 HIGH (~380ns)
            NEOPIXEL_PORT->BSRR = clr_mask;
            while((DWT->CYCCNT - start) < 110U);    // 전체 주기 (~1.3us)
        }
    }
}

void neopixel_show(void){
    __disable_irq();
    for(int i = 0; i < NEOPIXEL_NUM; i++){
        neopixel_send_byte(led_g[i]);   // WS2812B는 GRB 순서
        neopixel_send_byte(led_r[i]);
        neopixel_send_byte(led_b[i]);
    }
    __enable_irq();

    // 프레임 확정(Reset) 대기 (> 280us)
    uint32_t start = DWT->CYCCNT;
    while((DWT->CYCCNT - start) < 25000U);
}

void neopixel_fill(uint8_t r, uint8_t g, uint8_t b){
    for(int i = 0; i < NEOPIXEL_NUM; i++){
        led_r[i] = r;
        led_g[i] = g;
        led_b[i] = b;
    }
    neopixel_show();
}

int main(void){
    RCC_PLL_init();
    SysTick_init();
    USART2_init();

    neopixel_init();
    printf("NeoPixel PC_0(A5) Test Start\r\n");

    while(1){
        printf("[ALL] RED\r\n");
        neopixel_fill(LED_BRIGHTNESS, 0, 0);
        delay_ms(1000);

        printf("[ALL] GREEN\r\n");
        neopixel_fill(0, LED_BRIGHTNESS, 0);
        delay_ms(1000);

        printf("[ALL] BLUE\r\n");
        neopixel_fill(0, 0, LED_BRIGHTNESS);
        delay_ms(1000);

        printf("[ALL] WHITE\r\n");
        neopixel_fill(LED_BRIGHTNESS, LED_BRIGHTNESS, LED_BRIGHTNESS);
        delay_ms(1000);
    }
}