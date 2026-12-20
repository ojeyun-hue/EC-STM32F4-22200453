/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 14-10-2026
Language/ver     : C++ in VS Code

Description      : Stepper Library.h 
/----------------------------------------------------------------*/

#include "stm32f411xe.h"
#include "ecPinNames.h"
#include "ecRCC2.h"
#include "ecGPIO2.h"
#include "ecSysTick2.h"
     
#ifndef __EC_STEPPER2_H
#define __EC_STEPPER2_H

#ifdef __cplusplus
 extern "C" {
#endif /* __cplusplus */

#define HALF 0
#define FULL 1   
#define DIR_CW 0
#define DIR_CCW 1   

#define STEP_PER_REV  (64*32)   

typedef enum {
  S0, S1, S2, S3, S4, S5, S6, S7
} StateNum;

typedef struct {  
  uint32_t next[2];
  uint8_t out[4];
} StateStepper_t;




void stepper_init(uint32_t mode, PinName_t *pinStepper);
void stepper_speed (uint32_t speedRPM);
void stepper_step(uint32_t steps, uint32_t direction);
void stepper_out(uint32_t state);
void stepper_stop(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif // __EC_STEPPER2_H