/*----------------------------------------------------------------\
@ Embedded Controller by Young-Keun Kim - Handong Global University
Author           : JeYun Oh
Created          : 05-03-2021
Modified         : 14-10-2026
Language/ver     : C++ in VS Code

Description      : Stepper Library.c
/----------------------------------------------------------------*/

#include "stm32f4xx.h"
#include "ecStepper2.h"

static PinName_t stepperPins[4];
static volatile uint32_t _steps;
static volatile uint32_t _step_delay = 100;
static const StateStepper_t *fsm; 
static volatile uint32_t state = 0;
static volatile uint8_t paused = 0;

static const StateStepper_t fsm_Full[4] = { 
    {{S1,S3},{HIGH,HIGH,LOW,LOW}},  
    {{S2,S0},{LOW,HIGH,HIGH,LOW}},  
    {{S3,S1},{LOW,LOW,HIGH,HIGH}},  
    {{S0,S2},{HIGH,LOW,LOW,HIGH}}
};

static const StateStepper_t fsm_Half[8] = {  
    {{S1, S7}, {1, 0, 0, 0}}, // S0: Phase A ON
    {{S2, S0}, {1, 1, 0, 0}}, // S1: Phase A & B ON
    {{S3, S1}, {0, 1, 0, 0}}, // S2: Phase B ON
    {{S4, S2}, {0, 1, 1, 0}}, // S3: Phase B & A' ON
    {{S5, S3}, {0, 0, 1, 0}}, // S4: Phase A' ON
    {{S6, S4}, {0, 0, 1, 1}}, // S5: Phase A' & B' ON
    {{S7, S5}, {0, 0, 0, 1}}, // S6: Phase B' ON
    {{S0, S6}, {1, 0, 0, 1}}  // S7: Phase B' & A ON
};

void stepper_init(uint32_t mode, PinName_t *pinStepper){
    if (mode == HALF) 
        fsm = fsm_Half;
    else
        fsm = fsm_Full;

    for (int i=0; i<4; i++){
        stepperPins[i] = pinStepper[i];
        GPIO_init(stepperPins[i], OUTPUT);
        GPIO_ospeed(stepperPins[i],FAST_SPEED);
    }
}

void stepper_speed (uint32_t speedRPM){      
        //_step_delay = 60*1000/(STEP_PER_REV*speedRPM);            //in [msec] 
        _step_delay = 60 * 1000 * 1000 / (STEP_PER_REV * speedRPM); // in [usec] 
}

void stepper_step(uint32_t steps, uint32_t direction){
    if (fsm == 0) return;
    _steps = steps;

    for (uint32_t i = 0; i < _steps; i++){
        while(paused){
            stepper_stop();
        }
        
        state = fsm[state].next[direction];
        stepper_out(state);
        //delay_ms(_step_delay);    // [msec] delay
        delay_us(_step_delay);      // [usec] delay
    }
}

void stepper_out(uint32_t state){
    for(uint32_t i=0;i<4;i++){
        GPIO_write(stepperPins[i],fsm[state].out[i]);
    }
}

void stepper_stop(void) {
    _steps = 0;    
    for(uint32_t i=0;i<4;i++){
        GPIO_write(stepperPins[i],LOW);
    }   
}