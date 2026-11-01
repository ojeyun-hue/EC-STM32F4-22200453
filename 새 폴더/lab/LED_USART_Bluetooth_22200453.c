#include "ecSTM32F4v2.h"
// #include "ecUART2.h" // Included via ecSTM32F4v2.h

#define LED_PIN   PA_5
#define MAX_BUF   64
#define END_CHAR  13 // '\r' (Carriage Return)
#define TARGET_STEPS (STEP_PER_REV * 2)

static volatile uint32_t current_step = 0;

static volatile uint8_t PC_Data = 0;
static volatile uint8_t BT_Data = 0;
static volatile uint8_t motorMode = 0; // 0: STOP, 1: CW, 2: CCW
static volatile uint8_t LED_state = 0;
uint8_t PC_string[] = "Hi_BT\r\n";
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3};

// PC -> MCU (USART2) Buffer Variables
volatile uint8_t pc_buffer[MAX_BUF] = {0};
volatile uint32_t pc_idx = 0;
volatile uint32_t pc_len = 0;
volatile uint8_t pc_ready = 0;
volatile uint8_t pc_overflow = 0;

void setup(void){
    RCC_PLL_init();
    SysTick_init();
    
    // USART1: Bluetooth serial initialization
    USART1_init();
    USART1_baud(BAUD_9600);
    
    // USART2: PC serial initialization
    USART2_init();
    USART2_baud(BAUD_9600);

    // GPIO LED initialization
    GPIO_init(LED_PIN, OUTPUT);
    
    // Stepper Motor initialization & speed setup
    stepper_init(FULL, pinStepper);   
    stepper_speed(10); // Set speed to 10 RPM
}

int main(void){ 

	uint32_t rev=2;
    uint32_t steps=STEP_PER_REV*rev;

    setup();
    printf("MCU Initialized\r\n");  

    while(1){
        // Stepper motor non-blocking control loop
        if(motorMode == 1) { 
            // Clockwise (CW) rotation mode
            if(current_step < TARGET_STEPS) {
                stepper_step(1, DIR_CW);  // Execute 1 step in CW direction
                current_step++;
            } else {
                stepper_stop();
                motorMode = 0;            // Reset to STOP mode after completing 2 revolutions
                current_step = 0;         // Reset step counter
            }
        }       
        else if(motorMode == 2) { 
            // Counter-Clockwise (CCW) rotation mode
            if(current_step < TARGET_STEPS) {
                stepper_step(1, DIR_CCW); // Execute 1 step in CCW direction
                current_step++;
            } else {
                stepper_stop();
                motorMode = 0;            // Reset to STOP mode after completing 2 revolutions
                current_step = 0;         // Reset step counter
            }
        } 
        else { 
            // STOP mode or idle state
            stepper_stop(); 
            current_step = 0;             // Ensure step counter remains cleared
        }

        // LED State Update based on Bluetooth commands ('H' / 'L')
        if(LED_state == HIGH) { 
            GPIO_write(LED_PIN, HIGH); 
        }
        else if(LED_state == LOW) { 
            GPIO_write(LED_PIN, LOW); 
        }

        // Process incoming PC message flag (USART2)
        if(pc_ready) {
            pc_ready = 0;                 // Clear flag for next serial input
        }
    }
}

// Bluetooth Interrupt Service Routine (USART1)
void USART1_IRQHandler(void)
{
    if(is_USART1_RXNE())
    {
        BT_Data = USART1_read();
        
        // Print character received from Bluetooth (USART1) onto PC Terminal (USART2)
        printf("[BT Recv]: %c\r\n", BT_Data); 

        // Change motor direction/mode based on received command
        if(BT_Data == 'J' || BT_Data == 'j'){ 
            motorMode = 1; // CW
        }
        else if(BT_Data == 'K' || BT_Data == 'k'){ 
            motorMode = 2; // CCW
        }
        else if(BT_Data == 'P' || BT_Data == 'p' ){ 
            motorMode = 0; // Emergency STOP
        }
		else if(BT_Data == 'H' || BT_Data == 'h' ){ 
            LED_state = HIGH; // LED ON
        }
		else if(BT_Data == 'L' || BT_Data == 'l' ){ 
            LED_state = LOW; // LED OFF
        }
    }
}

// PC Terminal Interrupt Service Routine (USART2)
void USART2_IRQHandler(void)
{
    if (is_USART2_RXNE())
    {
        uint8_t PC_data = USART2_read();

        // Ignore new input until previous message is processed
        if (pc_ready) return;
      
        USART2_write(&PC_data, 1); // Echo back typed character

        // Check for Enter key (END_CHAR)
        if (PC_data == END_CHAR)
        {
            uint8_t LF = '\n';
            USART2_write(&LF, 1); // Send Line Feed for terminal formatting

            if (pc_idx > 0 && !pc_overflow)
            {
                pc_len = pc_idx;
                pc_ready = 1; // Mark message as ready
            }

            pc_idx = 0;
            pc_overflow = 0;
        }
        else
        {
            // Store received character into buffer
            if (!pc_overflow)
            {
                if (pc_idx < MAX_BUF)
                {
                    pc_buffer[pc_idx++] = PC_data;
                }
                else
                {
                    pc_overflow = 1; // Set overflow flag if buffer is full
                }
            }
        }
    }
}