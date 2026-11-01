/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Student ID       : 22200453
Created          : 22-10-2026 
Language/ver     : C in VS Code

Description      : EC Test 1 (2026) Programming Test
/----------------------------------------------------------------*/


#include "stm32f411xe.h"

//==================================================================
//  EC Library Include
//==================================================================
#include "ecSTM32F4v2.h"



//==================================================================
// User GPIO Pin definitions
//==================================================================




// FND segments
PinName_t pinFND[8]    = {PB_0, PB_1, PB_2, PB_3, PB_4, PB_5, PB_6, PB_7};
// FND digit select : FND_0 ~ FND_3
PinName_t selectFND[4] = {PA_10, PA_11, PC_4, PC_3};

//switch flag
volatile uint32_t speedIdx = 0;
// Stepper ( A, B, AN, BN )
PinName_t pinStepper[4]    = {PC_5,PC_6,PC_7,PC_8};

void nextState(void);
void stateOutput(void); 

// Global Variables
// use   volatile uint32_t   instead of uint32_t if used in Interrupt ISR
volatile uint32_t motor_mode   = 0;	
volatile uint32_t motor_dir    = 0;	
volatile uint32_t motor_speed  = 0;	

#define N_SPEED (sizeof(speedTable)/sizeof(speedTable[0]))
const uint32_t speedTable[] = {0, 2, 5, 10}; 


volatile uint32_t motor_run = 0;


volatile uint32_t lastPress = 0;

volatile uint32_t FND_val = 0;
volatile uint32_t paused = 0;
// YOUR CODE GOES HERE
// YOUR CODE GOES HERE




//==================================================================
//  Setup 
//==================================================================
void setup(void){
	RCC_PLL_init();					// System Clock = 84MHz
	SysTick_init();					// SysTick, 1 msec
	
	// USART2, 9600 baud
	USART2_init();
	USART2_baud(9600);		

	// GPIO Inputs
	
    // Button SW1
    GPIO_init(SW1_PIN, INPUT);
	// Button SW2
    GPIO_init(SW2_PIN, INPUT);
	// Button Photo
    GPIO_init(Photo, INPUT);

	
    //GPIO_pupd(LED0_PIN, PULL_DOWN); 

	GPIO_pupd(SW1_PIN, PULL_UP);  
    GPIO_pupd(SW2_PIN, PULL_UP);  
	GPIO_pupd(Photo, PULL_UP);  

    // Initialize EXTI PD_2, PA_4
	EXTI_init(SW1_PIN, FALL, 10);
	EXTI_init(SW2_PIN, FALL, 10);
	
	
	// GPIO Outputs	
    GPIO_init(LED0_PIN, OUTPUT);
	GPIO_write(LED0_PIN,HIGH);

	// Other Setup
	FND_init(pinFND);
    FND_select_init(selectFND); 

	stepper_init(FULL, pinStepper);                 // Stepper GPIO pin initialization
	stepper_speed(speedTable[speedIdx]);
    stepper_stop();                               // set stepper motor speed

}


//==================================================================
//  Main
//==================================================================
int main(void){
	setup();

	uint32_t t_2sec = msTicks;
	
	 

	while(1){

		// Check PAUSE/RESUME 
		// YOUR CODE GOES HERE
		// YOUR CODE GOES HERE
		while(GPIO_read(Photo) == HIGH){


			if(motor_dir == 'C' || motor_dir == 'c' ) {
				stepper_step(1, DIR_CW); 
				GPIO_write(LED0_PIN,HIGH);
				FND_select(0);         
           		FND_display(speedIdx);   
				
			}
			else if(motor_dir == 'B'||motor_dir == 'b') {
				stepper_step(1, DIR_CCW); 
				GPIO_write(LED0_PIN,HIGH);

				FND_select(1);        
           		FND_display(speedIdx);
				  
			}
			else 
			{
				FND_select(0);         
           		FND_display(0);

				stepper_stop();
			}
		}
		if(GPIO_read(Photo) == LOW){
			
			FND_select(0);         
        	FND_display(0);

			GPIO_write(LED0_PIN,HIGH);
			delay_ms(1000);
			GPIO_write(LED0_PIN,LOW);
			delay_ms(1000);
		}
		
		

			// if (motor_run) stepper_step(1, motor_dir);
			// else           stepper_stop();
		
		stepper_stop();
		// Related to controlling motor speed/dir etc
		// HINT:  use  stepper_speed(vel);	only when vel>0
		//stepper_step(1, motor_dir);	 // Keep step=1 or a low value to stop blocking other code

		// Print to the serial monitor every 2 sec
		// PAUSE, blink at 2 sec
		//     e.g.  printf("Mode=%lu Speed=%lu DIR=%lu\r\n", ... );
		// HINT:  msTicks in ecSysTick2.h  is increasing at a 1 msec rate accurately.
		// You can use msTicks  to count every 2000 msec 
		// YOUR CODE GOES HERE
		// YOUR CODE GOES HERE

			
	delay_ms(1);  // use this delay
	}
}


//==================================================================
//  EXTI Interrupt Service Routines
//==================================================================
void EXTI2_IRQHandler(void){
		if (is_pending_EXTI(SW1_PIN)){
			if (msTicks - lastPress > 200){
				if(speedIdx<3){
					speedIdx = (speedIdx + 1) % N_SPEED;
				}
				else{speedIdx = speedIdx;}
				stepper_speed(speedTable[speedIdx]); 
				printf("speed = %lu RPM\r\n", (unsigned long)speedTable[speedIdx]);
				lastPress = msTicks;
			}
        clear_pending_EXTI(SW1_PIN);
    	}
}

void EXTI4_IRQHandler(void){
    if (is_pending_EXTI(SW2_PIN)){
        if (msTicks - lastPress > 200){
			if(speedIdx>0){speedIdx = (speedIdx - 1) % N_SPEED;}
			else{speedIdx = speedIdx;}
            
            stepper_speed(speedTable[speedIdx]);    
            printf("speed = %lu RPM\r\n", (unsigned long)speedTable[speedIdx]);
            lastPress = msTicks;
        }
        clear_pending_EXTI(SW2_PIN);
    }
}


void EXTI0_IRQHandler(void) {  
    if (is_pending_EXTI(Photo)) {
        paused =! paused;
        clear_pending_EXTI(Photo); 
	}
}
//==================================================================
//  UART2 Interrupt Service Routines
//==================================================================

void USART2_IRQHandler(void){
    if (is_USART2_RXNE()){
        uint8_t c = USART2_read();  
        USART2_write(&c, 1);        
        motor_dir = c;
    }
}