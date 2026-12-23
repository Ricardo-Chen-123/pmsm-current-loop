#ifndef PID_H
#define PID_H

#include "stm32f4xx.h"                  // Device header


#define PID_OUT_MAX   10000.0f
#define PID_OUT_STEP  1000.0f           


typedef struct {

    float p;
    float i;
    float d;         


    float target;
    float feedback;
    float lastTarget;


    float error;
    float lastError;
    float lastLastError;   


    float output_P;
    float output_I;
	  float output_D;
    float output;
    float lastOutput;

} PID_TYPE;



void PID_INIT(PID_TYPE *pid, float p, float i, float d);   
float PID_Increment_CALCULATE(PID_TYPE *pid, float target, float feedback);

#endif
