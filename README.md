# Embedded Controller - STM32F411RE HAL API Library

Hardware Abstraction Layer (HAL) Custom API Documentation for **STM32F411RE (Nucleo-64)**.

- **Author:** JeYun Oh (오제윤)
- **Course:** Embedded Controller
- **Target MCU:** STM32F411RE (Nucleo-64)
- **Environment / IDE:** PlatformIO / VS Code / Keil uVision 5
- **Language:** C / C++

---

## 📋 Table of Contents
1. [Master Header & Board Initialization (`ecSTM32F4v2`)](#1-master-header--board-initialization-ecstm32f4v2)
2. [Pin Mapping & Bitwise Macros (`ecPinNames`)](#2-pin-mapping--bitwise-macros-ecpinnames)
3. [Reset & Clock Control (`ecRCC2`)](#3-reset--clock-control-ecrcc2)
4. [GPIO Digital I/O & FND (`ecGPIO2`)](#4-gpio-digital-io--fnd-ecgpio2)
5. [SysTick Delay Library (`ecSysTick2`)](#5-systick-delay-library-ecsystick2)
6. [External Interrupt (`ecEXTI2`)](#6-external-interrupt-ecexti2)
7. [Stepper Motor Control (`ecStepper2`)](#7-stepper-motor-control-ecstepper2)

---

## 1. Master Header & Board Initialization (`ecSTM32F4v2`)

Header File: `#include "ecSTM32F4v2.h"`

Includes all core HAL headers, math libraries, and provides a default board setup function `MCU_init()` for evaluation kit testing.

### Key Macros & Variables
```c
#define LED0_PIN   PB_12    // EVAL board JKIT LED0
#define SW1_PIN    PD_2     // EVAL board JKIT SW1
#define SW2_PIN    PA_4     // EVAL board JKIT SW2

extern PinName_t pinFND[8];    // PB_0 ~ PB_7
extern PinName_t selectFND[4]; // PA_10, PA_11, PC_4, PC_3
```

### `MCU_init()`
Initializes System Clock (PLL 84MHz), SysTick timer (1ms), GPIOs, FND display pins, and External Interrupts (`PD_2`, `PA_4`).

```c
void MCU_init(void);
```

#### Example Usage
```c
#include "ecSTM32F4v2.h"

int main(void) {
    MCU_init(); // Initializes PLL 84MHz, SysTick, GPIO, EXTI, FND
    while (1) {
        // Main Execution Loop
    }
}
```

---

## 2. Pin Mapping & Bitwise Macros (`ecPinNames`)

Header File: `#include "ecPinNames.h"`

Provides unified `PinName_t` enumeration (including Arduino connector aliases) and internal port/pin mapping logic.

### Bitwise Macros
```c
BIT_SET(REG, BIT)            // Set specific bit to 1
BIT_CLEAR(REG, BIT)          // Clear specific bit to 0
BIT_READ(REG, BIT)           // Read specific bit value (0 or 1)
BITS_SET(REG, BIT, NUM)      // Set multiple bits with value
BITS_CLEAR(REG, BIT, NUM)    // Clear multiple bits
```

### Pin Identifiers (`PinName_t`)
```c
// Port A Pins: PA_0 ~ PA_15
// Port B Pins: PB_0 ~ PB_15
// Port C Pins: PC_0 ~ PC_15
// Port D Pins: PD_2
// Arduino Aliases: A0 ~ A5, D0 ~ D15
```

### `ecPinmap()`
Converts a `PinName_t` enum into its corresponding `GPIO_TypeDef*` port address and integer pin number.

```c
void ecPinmap(PinName_t pinName, GPIO_TypeDef **GPIOx, unsigned int *pin);
```
- **Parameters:**
  - `pinName`: Target pin identifier (e.g., `PA_5`, `PC_13`, `D13`).
  - `GPIOx`: Pointer to `GPIO_TypeDef*` where port address will be stored.
  - `pin`: Pointer to `unsigned int` where pin index (0–15) will be stored.

---

## 3. Reset & Clock Control (`ecRCC2`)

Header File: `#include "ecRCC2.h"`

Configures System Clock (SYSCLK) sources and enables peripheral clock gating for GPIO ports.

### `RCC_HSI_init()`
Initializes HSI (High-Speed Internal) oscillator as the main system clock source (**16 MHz**).

```c
void RCC_HSI_init(void);
```

### `RCC_PLL_init()`
Configures Phase-Locked Loop (PLL) using HSI source to boost System Clock to **84 MHz**. Sets Flash memory latency to 2 wait states and APB prescalers accordingly.

```c
void RCC_PLL_init(void);
```

### `RCC_GPIOx_enable()`
Enables AHB1 peripheral clock for specified GPIO port (`GPIOA` ~ `GPIOD`).

```c
void RCC_GPIOA_enable(void);
void RCC_GPIOB_enable(void);
void RCC_GPIOC_enable(void);
void RCC_GPIOD_enable(void);
```

### `delay_ms_HSI()`
Software delay loop optimized specifically for HSI 16 MHz SYSCLK.

```c
void delay_ms_HSI(uint32_t ms);
```

---

## 4. GPIO Digital I/O & FND (`ecGPIO2`)

Header File: `#include "ecGPIO2.h"`

Comprehensive GPIO configuration and digital read/write operations with integrated 7-Segment (FND) driver support.

### Mode Constants
```c
// Mode
INPUT (0x00), OUTPUT (0x01), AF (0x02), ANALOG (0x03)

// Output Speed
LOW_SPEED (0x00), MEDIUM_SPEED (0x01), FAST_SPEED (0x10)

// Pull-Up / Pull-Down
NO_PUPD (0x00), PULL_UP (0x01), PULL_DOWN (0x02)

// Output Type
PUSH_PULL (0x00), OPEN_DRAIN (0x01)
```

### Core Functions

#### `GPIO_init()`
Initializes GPIO pin clock, mode, and default register parameters.

```c
void GPIO_init(PinName_t pinName, uint32_t mode);
```

#### `GPIO_write()` / `GPIO_read()`
Sets output logic state or reads input pin state.

```c
void GPIO_write(PinName_t pinName, uint32_t Output); // HIGH (1) or LOW (0)
uint32_t GPIO_read(PinName_t pinName);               // Returns 0 or non-zero
```

#### Register Configurations
```c
void GPIO_mode(PinName_t pinName, uint32_t mode);
void GPIO_ospeed(PinName_t pinName, uint32_t speed);
void GPIO_otype(PinName_t pinName, uint32_t type);
void GPIO_pupd(PinName_t pinName, uint32_t pupd);
```

---

### 7-Segment Display (FND) Driver

#### `FND_init()` & `FND_select_init()`
Configures 8 segment output pins (a, b, c, d, e, f, g, dp) and 4 digit selection control pins.

```c
void FND_init(PinName_t *pinFND);
void FND_select_init(PinName_t *selectFND);
```

#### `FND_display()` & `FND_select()`
Displays a numerical digit (0–9) and selects target active display digit (FND0–FND3).

```c
void FND_display(uint8_t num);
void FND_select(uint8_t digit);
```

---

## 5. SysTick Delay Library (`ecSysTick2`)

Header File: `#include "ecSysTick2.h"`

Provides non-blocking millisecond and microsecond tick counters and blocking timing delay routines driven by the hardware SysTick timer.

### Global Variables
```c
extern volatile uint32_t msTicks; // Increments every 1 ms
extern volatile uint32_t usTicks; // Increments by 1000 every 1 ms
```

### Core Functions

#### `SysTick_init()`
Configures SysTick peripheral interrupt generation every 1 ms based on active System Clock (`EC_SYSCLK`). Sets NVIC priority to 15.

```c
void SysTick_init(void);
```

#### `delay_ms()` / `delay_us()`
Blocking delays using safe unsigned arithmetic subtraction across timer wrap-around.

```c
void delay_ms(uint32_t msec); // Millisecond delay
void delay_us(uint32_t usec); // Microsecond delay
```

#### Counter Utilities
```c
void SysTick_reset(void);     // Resets SysTick counter value to 0
uint32_t SysTick_val(void);    // Returns current SysTick counter value
```

---

## 6. External Interrupt (`ecEXTI2`)

Header File: `#include "ecEXTI2.h"`

Handles External Interrupt (EXTI) configuration, trigger edge selection, and NVIC interrupt request enabling.

### Trigger Constants
```c
FALL (0)  // Falling-edge trigger
RISE (1)  // Rising-edge trigger
BOTH (2)  // Both rising and falling edge triggers
```

### Core Functions

#### `EXTI_init()`
Maps GPIO pin to EXTI line via SYSCFG, sets trigger edge, and enables line interrupt in NVIC with priority.

```c
void EXTI_init(PinName_t pinName, uint32_t trig_type, uint32_t priority);
```

#### `EXTI_enable()` / `EXTI_disable()`
Masks or unmasks the interrupt request line for the specified pin.

```c
void EXTI_enable(PinName_t pinName);
void EXTI_disable(PinName_t pinName);
```

#### Pending Flag Management
```c
uint32_t is_pending_EXTI(PinName_t pinName);  // Returns 1 if flag is pending
void clear_pending_EXTI(PinName_t pinName);   // Clears flag by writing '1'
```

#### Example Usage & ISR
```c
// Setup PC13 as falling-edge EXTI interrupt with priority 0
EXTI_init(PC_13, FALL, 0);

// Interrupt Service Routine
void EXTI15_10_IRQHandler(void) {
    if (is_pending_EXTI(PC_13)) {
        // User Callback
        GPIO_write(PA_5, !GPIO_read(PA_5)); // Toggle LED
        clear_pending_EXTI(PC_13);          // Clear pending flag
    }
}
```

---

## 7. Stepper Motor Control (`ecStepper2`)

Header File: `#include "ecStepper2.h"`

Provides Moore Finite State Machine (FSM) driving algorithms for unipolar stepper motors (e.g., **28BYJ-48**) in Full-Stepping and Half-Stepping excitation modes.

### Mode & Direction Constants
```c
HALF (0)     // 8-State Half-Stepping Mode
FULL (1)     // 4-State Full-Stepping Mode
DIR_CW (0)   // Clockwise rotation
DIR_CCW (1)  // Counter-Clockwise rotation

#define STEP_PER_REV (64 * 32) // 2048 steps per revolution
```

### Core Functions

#### `stepper_init()`
Initializes FSM mode table selection and configures 4 phase control GPIO output pins.

```c
void stepper_init(uint32_t mode, PinName_t *pinStepper);
```

#### `stepper_speed()`
Calculates step delay interval ($\mu\text{s}$) corresponding to target velocity (RPM).

```c
void stepper_speed(uint32_t speedRPM);
```

#### `stepper_step()`
Executes specified number of motor steps in target direction using the active FSM pattern and `delay_us()`.

```c
void stepper_step(uint32_t steps, uint32_t direction);
```

#### `stepper_stop()`
Immediately stops motor execution and writes `LOW` logic (`0`) to all 4 excitation phase pins.

```c
void stepper_stop(void);
```

#### Example Application (`main.c`)
```c
PinName_t pinStepper[4] = {PB_10, PB_4, PB_5, PB_3}; // Phase A, B, A', B'

void setup(void) {
    RCC_PLL_init();                  // 84 MHz System Clock
    SysTick_init();                  // SysTick Timing Library
    stepper_init(HALF, pinStepper);  // Half-stepping Mode
    stepper_speed(6);                // 6 RPM Speed
}

int main(void) {
    setup();
    while (1) {
        stepper_step(2048, DIR_CW);  // Rotate 1 Revolution CW
        delay_ms(2000);
        stepper_step(2048, DIR_CCW); // Rotate 1 Revolution CCW
        delay_ms(2000);
    }
}
```