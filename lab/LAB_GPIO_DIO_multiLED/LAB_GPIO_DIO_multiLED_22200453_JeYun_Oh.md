# LAB: GPIO Digital InOut

* **Date:** 2026-09-19
* **Author:** JeYun Oh
* **Demo Video:** https://youtu.be/pWwt2py1Hpo
* **PDF version:** 


 
## Introduction

In this laboratory, custom GPIO Hardware Abstraction Layer (HAL) drivers (`ecGPIO2`) were developed on an STM32F411RE Nucleo board and a JKIT evaluation board. The objective was to understand digital input/output register-level configurations (MODER, OTYPER, PUPDR, OSPEEDR) and implement active-low Open-Drain LED driving, falling-edge detection, software debouncing, and modular counter logic for sequential LED control.


## Requirement

| Category | Component / Tool | Specification & Configuration |
| :--- | :--- | :--- |
| **Hardware** | MCU Board | NUCLEO-F411RE (STM32F411RE) |
| **Hardware** | Evaluation Board | JKIT-NUCLEO (SW2 Push-button, 4x LEDs) |
| **Hardware** | Sensor | Photodetector Sensor |
| **Software** | Environment | PlatformIO / VS Code, C/C++ Compiler |
| **Software** | Libraries | CMSIS, EC_HAL (`ecRCC2`, `ecGPIO2`) |



## Problem 0: STM-Arduino

Verified basic digital I/O syntax using the Arduino framework on PlatformIO. User button (PC13 jumpered to D3) controls the on-board LED (LD2, D13).
* **Input State:** `digitalRead(D3)` reads `HIGH` when unpressed (Pull-Up).
* **Logic:** Pressing the button pulls input `LOW`, turning `LD2` ON.



## Problem 1: Create EC_HAL Library

Created custom GPIO driver functions in `ecGPIO2.h` and `ecGPIO2.c` using bit-masking operations on STM32F411RE registers.

**GPIO_init**: to select which pins to use and enable peripheral clock (ecGPIO2.c)
```c
void GPIO_init(PinName_t pinName, uint32_t mode){     
    GPIO_TypeDef * Port;
    unsigned int pin;
    ecPinmap(pinName, &Port, &pin);
    
    // mode  : Input(0), Output(1), AlterFunc(2), Analog(3)   
    if (Port == GPIOA)
        RCC_GPIOA_enable();
    if (Port == GPIOB)
        RCC_GPIOB_enable();
    if (Port == GPIOC)
        RCC_GPIOC_enable();
    if (Port == GPIOD)
        RCC_GPIOD_enable();

    GPIO_mode(pinName, mode);
}
```

**GPIO_mode**: to configure the pin operating mode such as Input, Output, AF, or Analog (ecGPIO2.c)
```c
// GPIO Mode          : Input(00), Output(01), AlterFunc(10), Analog(11)
void GPIO_mode(PinName_t pinName, uint32_t mode){
   GPIO_TypeDef * Port;
   unsigned int pin;
   ecPinmap(pinName,&Port,&pin);

   Port->MODER &= ~(3UL<<(2*pin));     
   Port->MODER |= mode<<(2*pin);    
}
```

**GPIO_ospeed**: to set the output driver speed rate of the pin (ecGPIO2.c)
```c
// GPIO Speed          : Low speed (00), Medium speed (01), Fast speed (10), High speed (11)
void GPIO_ospeed(PinName_t pinName, uint32_t speed){
	GPIO_TypeDef * Port;
	unsigned int pin;
	ecPinmap(pinName,&Port,&pin);

	//[TO-DO] YOUR CODE GOES HERE
	Port->OSPEEDR &= ~(3UL<<(2*pin));
	Port->OSPEEDR |= speed<<(2*pin);
}
```


**GPIO_otype**: to select the output circuit configuration as Push-Pull or Open-Drain (ecGPIO2.c)
```c
// GPIO Output Type: Output push-pull (0, reset), Output open drain (1)
void GPIO_otype(PinName_t pinName, uint32_t type){
	GPIO_TypeDef * Port;
	unsigned int pin;
	ecPinmap(pinName,&Port,&pin);

	//[TO-DO] YOUR CODE GOES HERE
   	Port->OTYPER &= ~(1UL<<pin);
	Port->OTYPER |= type<<pin;
}
```

**GPIO_pupd**: to configure internal Pull-Up or Pull-Down resistors for the pin (ecGPIO2.c)
```c
// GPIO Push-Pull    : No pull-up, pull-down (00), Pull-up (01), Pull-down (10), Reserved (11)
void GPIO_pupd(PinName_t pinName, uint32_t pupd){
	GPIO_TypeDef * Port;
	unsigned int pin;
	ecPinmap(pinName,&Port,&pin);

	//[TO-DO] YOUR CODE GOES HERE
	Port->PUPDR &= ~(3UL<<(2*pin));
	Port->PUPDR |= pupd<<(2*pin);
}
```


**GPIO_write**: to set the digital output logic level of the pin (ecGPIO2.c)
```c
void GPIO_write(PinName_t pinName, uint32_t Output){
	GPIO_TypeDef *Port;
	unsigned int pin;
	ecPinmap(pinName, &Port, &pin);

   	//[TO-DO] YOUR CODE GOES HERE
	Port->ODR &= ~(1UL<<pin);
	Port->ODR |= Output<<pin;	
}
```

**GPIO_read**: to read the current digital input logic level of the pin (ecGPIO2.c)
```c
uint32_t GPIO_read(PinName_t pinName){
	GPIO_TypeDef * Port;
	unsigned int pin;
	ecPinmap(pinName,&Port,&pin);

   	//[TO-DO] YOUR CODE GOES HERE
	return (Port->IDR) & (1UL<<pin);
}
```


## Problem 2: Toggle a single LED with Digital Sensor(Photodetector)

Toggle the LED by covering the photodetector sensor.
* Dark (LED ON), Bright (LED OFF) and repeat
* Connect the Photodetector sensor to PA_0 pin on Nucleo Board.

## Configuration
Configure the MCU GPIO
| Function | Port - Pin | Configuration |
|---|---|---|
| Photodetector on JKIT | PA_0 | Digital IN, Pull-Up |
| LED0 | PB_12 | Digital OUT, Pull-UP,<br>Open-Drain, Medium Speed |

**Code**
```c
/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 09-19-2026 
Language/ver     : C++ in VS Code

Description      : LAB_GPIO_DIO_LED_Photosensor
/----------------------------------------------------------------*/

#include "ecRCC2.h"
#include "ecGPIO2.h"

#define LED_PIN PB_12
#define BUTTON_PIN PA_0

// Initialiization 
void setup(void) {
	RCC_HSI_init();
	// initialize the pushbutton pin as an input:
	GPIO_init(BUTTON_PIN, INPUT);  
	// initialize the LED pin as an output:
	GPIO_init(LED_PIN, OUTPUT);    
}
	
int main(void) { 
 	setup();
	int buttonState=0;
	
	while(1){
		// check if the pushbutton is pressed. Turn LED on/off accordingly:
		buttonState = GPIO_read(BUTTON_PIN);
		if(buttonState)	GPIO_write(LED_PIN, LOW);
		else 		GPIO_write(LED_PIN, HIGH);
		delay_ms_HSI(100);             					// delay 100 ms
	}
}
```

## Results
<table align="center" style="border: none; border-collapse: collapse; width: 100%;">
  <tr>
    <td align="center" style="border: none; padding: 10px; width: 50%;">
      <img src="./img/Problem2_Photodetector_HIGH.jpg" alt="Bright Condition" width="100%"><br>
      <br>
      <sub><b>Figure1.1. Bright Condition:</b> Photodetector HIGH &rarr; LED OFF</sub>
    </td>
    <td align="center" style="border: none; padding: 10px; width: 50%;">
      <img src="./img/Problem2_Photodetector_LOW.jpg" alt="Dark Condition" width="100%"><br>
      <br>
      <sub><b>Figure1.2. Dark Condition:</b> Photodetector LOW &rarr; LED ON</sub>
    </td>
  </tr>
</table>



## Problem 3: Toggle multiple LEDs with a button

**Problem**
Use the four LEDs (LED0 to LED3) on the JKIT evaluation board.

Each time Button B1 is pressed, turn on one LED at a time in a sequential loop

* e.g.) LED0 -> LED1 -> LED2 -> LED3 -> LED0



## Configuration
Configure the MCU GPIO
| Function | Port - Pin | Digital IN, Pull-Up |
|---|---|---|
| SW2 on JKIT | PA_4 | Digital IN, Pull-Up |
| LED_0~LED_3 | PB_12, PB_13, PB_14, PB_15 | Digital OUT, Pull-UP,<br> Open-Drain, Medium Speed |



**Code**
```c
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
    GPIO_pupd(BUTTON_PIN, PULL_UP);

    // 2. LED pins setup (Output, Open-Drain, Pull-Up, Medium Speed)
    for(int i = 0; i < 4; i++){
        GPIO_init(LED[i], OUTPUT);          
        GPIO_otype(LED[i], OPEN_DRAIN);      
        GPIO_pupd(LED[i], PULL_UP);          
        GPIO_ospeed(LED[i], MEDIUM_SPEED);   
    }

    // 3. Initial state: Initial power-on state (Only LED0 ON)
    for(int i = 0; i < 4; i++){
        GPIO_write(LED[i], (i != 0) ? LOW : HIGH);
    }
}
    
int main(void) {
    setup();

    int counter = 0;            // Currently active LED index (0 to 3)
    int buttonState = HIGH;     // Current button state
    int lastButtonState = HIGH; // Previous button state

    while(1){
        // 1. Read button state (PA_4 bit normalization)
        buttonState = (GPIO_read(BUTTON_PIN) != 0) ? HIGH : LOW;

        // 2. Detect Falling Edge (moment button is pressed)
        if (buttonState == LOW && lastButtonState == HIGH) {

            delay_ms_HSI(30); // Software debouncing delay

            // 3. Increment counter and cycle through 0 -> 1 -> 2 -> 3 -> 0
            counter = (counter + 1) % 4;

            // 4. Update all 4 LED states
            for(int i = 0; i < 4; i++){
                if (i == counter) {
                    GPIO_write(LED[i], HIGH);  // Selected LED ON
                } else {
                    GPIO_write(LED[i], LOW);   // Remaining LEDs OFF
                }
            }
        }

        // 5. Update last button state for next loop iteration
        lastButtonState = buttonState;

        delay_ms_HSI(10);
    }
}
```

## Results
<table align="center" style="border: none; border-collapse: collapse; width: 100%;">
  <tr>
    <td align="center" style="border: none; padding: 5px; width: 25%;">
      <img src="./img/Problem3_LED1.jpg" alt="LED0 ON" width="100%"><br>
      <br>
      <sub><b>Figure 2.1. State 1:</b> Counter = 0 &rarr; LED0 ON</sub>
    </td>
    <td align="center" style="border: none; padding: 5px; width: 25%;">
      <img src="./img/Problem3_LED2.jpg" alt="LED1 ON" width="100%"><br>
      <br>
      <sub><b>Figure 2.2. State 2:</b> Counter = 1 &rarr; LED1 ON</sub>
    </td>
    <td align="center" style="border: none; padding: 5px; width: 25%;">
      <img src="./img/Problem3_LED3.jpg" alt="LED2 ON" width="100%"><br>
      <br>
      <sub><b>Figure 2.3. State 3:</b> Counter = 2 &rarr; LED2 ON</sub>
    </td>
    <td align="center" style="border: none; padding: 5px; width: 25%;">
      <img src="./img/Problem3_LED4.jpg" alt="LED3 ON" width="100%"><br>
      <br>
      <sub><b>Figure 2.4. State 4:</b> Counter = 3 &rarr; LED3 ON</sub>
    </td>
  </tr>
</table>

---

## Discussion
1. Find out a typical solution for software debouncing and hardware debouncing.<br>
Solutions for Software and Hardware DebouncingSoftware Debouncing: After detecting an initial edge transition (e.g., falling edge), the program executes an intentional delay (e.g., delay_ms_HSI(30)) to suspend execution until mechanical contact chatter settles. Alternatively, timer interrupts can periodically sample inputs to verify signal stability without blocking the CPU.Hardware Debouncing: An analog RC low-pass filter (composed of a resistor $R$ and capacitor $C$) is placed along the signal line. The capacitor absorbs rapid high-frequency noise voltage spikes during switch contact bouncing, smoothing the transition into a stable signal.

2. What method of debouncing did this NUCLEO board use for the push-button(B1)?
The NUCLEO-F411RE user button (B1, connected to PC13) employs Hardware Debouncing. Its schematic integrates a low-pass RC filter circuit comprising a $1.5\text{ k}\Omega$ resistor ($R_{11}$) and a $100\text{ nF}$ capacitor ($C_{13}$) connected in parallel to suppress voltage chattering physically.
Note on LAB Implementation: Unlike B1, the external SW2 button (PA_4) on the JKIT evaluation board lacks a hardware debouncing circuit. Consequently, software debouncing (delay_ms_HSI(30)) was explicitly implemented in the C code to ensure reliable state transitions.



## Reference
1. STMicroelectronics, STM32F411RE Reference Manual (RM0383), Rev 4, 2025.

2. STMicroelectronics, STM32 Nucleo-64 Boards User Manual (UM1724), Rev 17, 2025.

3. Class Materials: Embedded Controller, Prof. Young-Keun Kim, Handong Global University, 2026.