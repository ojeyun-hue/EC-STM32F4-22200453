/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 18-10-2026
Modified         : 20-10-2026 
Language/ver     : C in VS Code

Description      :LAB_USART_LED - Bidirectional communication between two MCUs using USART1 and USART2.
                  Remote LED control using H/L commands.
/----------------------------------------------------------------*/
#include "ecSTM32F4v2.h"

#define LED_PIN   PA_5
#define MAX_BUF   64
#define END_CHAR  13 // '\r' (Carriage Return)

// PC -> MCU (USART2) Buffer Variables
volatile uint8_t pc_buffer[MAX_BUF] = {0};
volatile uint32_t pc_idx = 0;
volatile uint32_t pc_len = 0;
volatile uint8_t pc_ready = 0;
volatile uint8_t pc_overflow = 0;

// Other MCU -> MCU (USART1) Buffer Variables
volatile uint8_t mcu_buffer[MAX_BUF] = {0};
volatile uint32_t mcu_idx = 0;
volatile uint32_t mcu_len = 0;
volatile uint8_t mcu_ready = 0;
volatile uint8_t mcu_overflow = 0;

// System Setup & Hardware Initialization
void setup(void){
    MCU_init(); // Initialize System Clock & SysTick
      
    // Initialize Onboard LED (LD2)
    GPIO_init(LED_PIN, OUTPUT);
    GPIO_write(LED_PIN, LOW);

    // USART2 Configuration: PC Serial Monitor (9600 Baud)
    USART2_init();
    USART2_baud(BAUD_9600);

    // USART1 Configuration: Inter-MCU Communication (9600 Baud)
    USART1_init();
    USART1_baud(BAUD_9600);
}

int main(void){   

    uint8_t message[MAX_BUF];
    uint8_t end_char = END_CHAR;
    uint8_t newline[] = "\r\n";

    setup();
    printf("MCU Initialized\r\n");   
    
    while(1) {
        // Process string typed from PC Tera Term and forward to second MCU via USART1
        if(pc_ready) {
            uint32_t len = pc_len;

            for(uint32_t i = 0; i < len; i++) {
                message[i] = pc_buffer[i]; 
            } 

            pc_ready = 0; // Reset PC ready flag

            // Transmit string to second MCU over USART1
            USART1_write(message, len);
            USART1_write(&end_char, 1);
        }

        // Process message received from second MCU via USART1
        if(mcu_ready) {
            uint32_t len = mcu_len;

            for(uint32_t i = 0; i < len; i++) {
                message[i] = mcu_buffer[i];
            }
            
            mcu_ready = 0; // Reset MCU ready flag

            // Output received message onto local PC Tera Term (USART2)
            USART2_write((uint8_t*)"RX: ", 4);
            USART2_write(message, len);
            USART2_write(newline, 2);

            // Remote LED Control ('H'/'h' -> LED ON, 'L'/'l' -> LED OFF)
            if(len == 1 && (message[0] == 'H' || message[0] == 'h')) {
                GPIO_write(LED_PIN, HIGH);
                printf("LED ON\r\n");
            }
            else if(len == 1 && (message[0] == 'L' || message[0] == 'l')) {
                GPIO_write(LED_PIN, LOW);
                printf("LED OFF\r\n");
            }
        }
    }
}

/*================ USART2 RX Interrupt (PC Communication) ================*/
void USART2_IRQHandler(void)
{
    if (is_USART2_RXNE())
    {
        uint8_t PC_data = USART2_read();

        // Ignore new input until previous message is processed
        if (pc_ready) return;
      
        USART2_write(&PC_data, 1); // Echo typed character back to PC terminal

        // Check for Enter key (END_CHAR)
        if (PC_data == END_CHAR)
        {
            uint8_t LF = '\n';
            USART2_write(&LF, 1); // Send Line Feed for formatting

            if (pc_idx > 0 && !pc_overflow)
            {
                pc_len = pc_idx;
                pc_ready = 1; // Mark PC message ready
            }

            pc_idx = 0;
            pc_overflow = 0;
        }
        else
        {
            // Store received character into PC buffer
            if (!pc_overflow)
            {
                if (pc_idx < MAX_BUF)
                {
                    pc_buffer[pc_idx++] = PC_data;
                }
                else
                {
                    pc_overflow = 1; // Set overflow flag
                }
            }
        }
    }
}

/*================ USART1 RX Interrupt (Inter-MCU Communication) ================*/
void USART1_IRQHandler(void)
{
    if (is_USART1_RXNE())
    {
        uint8_t MCU_data = USART1_read();

        // Ignore new input until previous message is processed
        if (mcu_ready) return;

        // Check for Enter key (END_CHAR)
        if (MCU_data == END_CHAR)
        {
            if (mcu_idx > 0 && !mcu_overflow)
            {
                mcu_len = mcu_idx;
                mcu_ready = 1; // Mark MCU message ready
            }

            mcu_idx = 0;
            mcu_overflow = 0;
        }
        else
        {
            // Store received character into MCU buffer
            if (!mcu_overflow)
            {
                if (mcu_idx < MAX_BUF)
                {
                    mcu_buffer[mcu_idx++] = MCU_data;
                }
                else
                {
                    mcu_overflow = 1; // Set overflow flag
                }
            }
        }
    }
}