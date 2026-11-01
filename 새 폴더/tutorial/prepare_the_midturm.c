#include "ecSTM32F4v2.h"

PinName_t pinStepper[4] = {PB_10,PB_4,PB_5,PB_3};

volatile uint8_t dir = 0;
volatile uint8_t motor_run = 0;
volatile uint8_t motor_speed = 1;

void setup(void){
    RCC_PLL_init();
    SysTick_init();

    GPIO_init(BUTTON_PIN,INPUT);
    GPIO_pupd(BUTTON_PIN,PULL_UP);

    EXTI_init(BUTTON_PIN,FALL,10);

    USART2_init();

    stepper_init(FULL,pinStepper);
    stepper_speed(motor_speed);

}

int main(void){
    setup();

    while(1){
        if(motor_run){
            stepper_step(1,dir);
        }else{
            stepper_stop();
        }
    }

}

void USART2_IRQHandler(void){
    if(is_USART2_RXNE()){
        uint8_t rx_data = USART2_read();
        USART2_write(&rx_data,1);

        if(rx_data== '1'){
            motor_run = 1;
        }else if(rx_data == '0'){
            motor_run = 0;
        }
    }
}

void EXTI15_10_IRQHandler(void){
    if(is_pending_EXTI(BUTTON_PIN)){
        motor_speed++;
        

        clear_pending_EXTI(BUTTON_PIN);
    }
}

void SysTick_init(void){
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk;
    SysTick->LOAD |= (uint32_t)(EC_SYSCLK/1000UL)-1;
    SysTick->VAL = 0;
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
    NVIC_SetPriority(SysTick_IRQn, 15);
}

void EXTI_init(PinName_t pinName, uint32_t trig_type, uint32_t priority){
    //1. identified pinName
    GPIO_TypeDef *Port;
    unsigned int pin;
    ecPinmap(pinName, &Port, &pin);

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;  // Enable SYSCFG clock

    uint32_t EXTICR_port = 0;
    if      (Port == GPIOA) EXTICR_port = 0;
    else if (Port == GPIOB) EXTICR_port = 1;
    else if (Port == GPIOC) EXTICR_port = 2;
    else if (Port == GPIOD) EXTICR_port = 3;
    else                    EXTICR_port = 4;

    SYSCFG->EXTICR[pin/4] &= ~(0xF<<((pin%4)*4));
    SYSCFG->EXTICR[pin/4] |= (EXTICR_port<<((pin%4)*4));

    //2. trig_type
    if(trig_type == FALL) EXTI->FTSR |= (1UL<<pin);
    else if(trig_type == RISE) EXTI->RTSR |= (1UL<<pin);
    else if(trig_type == BOTH){
        EXTI->FTSR |= (1UL<<pin);
        EXTI->RTSR |= (1UL<<pin);
    }

    EXTI->IMR |= (1UL<<pin);

    //3. priority
    uint32_t EXTI_IRQn = 0;
    if(pin < 5)         EXTI_IRQn = EXTI0_IRQn+pin;
    else if(pin < 10)   EXTI_IRQn = EXTI9_5_IRQn;
    else                EXTI_IRQn = EXTI15_10_IRQn;

    NVIC_SetPriority(EXTI_IRQn = EXTI9_5_IRQn,priority);
    NVIC_EnableIRQ(EXTI_IRQn);
}

uint32_t is_pending_EXTI(PinName_t pinName) {
	GPIO_TypeDef *Port;
	unsigned int pin;
	ecPinmap(pinName,&Port,&pin);

	uint32_t EXTI_PRx =  (EXTI->PR>>pin) & 1;     // read PRx, EXTI pending bit.  Use  (REG>>k & 1) to read.
	return  EXTI_PRx; 	// Return only 0 or 1
} 




void USART_baud(USART_TypeDef* USARTx, uint32_t baud){
    USARTx->CR1 &= ~(USART_CR1_UE);
    USARTx->BRR = 0;

    float fck = EC_SYSCLK;
    if(USARTx == USART2) fck = fck/2.0f;

    float USARTDIV = fck/16.0f/baud;

    uint32_t mantissa = (uint32_t)(USARTDIV); 
    uint32_t fraction = round((USARTDIV-mantissa)*16);

    USARTx->BRR = (mantissa<<4 | fraction);

    USARTx->CR1 |= USART_CR1_UE;
}