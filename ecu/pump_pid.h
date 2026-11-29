#ifndef PUMP_PID_H
#define PUMP_PID_H

#define PID_DT_S        0.02048f  
#define PID_KP          2.4f       
#define PID_KI          3.0f       
#define PID_KD          0.10f     
#define PID_D_ALPHA     0.3f      
#define PID_MAX_CHANGE  200.0f     

typedef struct
{
  float kp, ki, kd;        
  float dt;               
  float out_min, out_max;  
  float integral;          
  float prev_rpm;          
  float d_filt;            
  float d_alpha;          
  unsigned char active;    
} TPumpPID;

static TPumpPID PumpPID = {PID_KP, PID_KI, PID_KD, PID_DT_S, 0, 0, 0, 0, 0, PID_D_ALPHA, 0};

#ifndef PC_SIMULATION
#pragma CODE_SEG NON_BANKED
#endif


static void PumpPID_Reset(float rpm_now, float out_now, float rpm_set)
{
  PumpPID.prev_rpm = rpm_now;
  PumpPID.d_filt   = 0;
  PumpPID.integral = out_now - PumpPID.kp * (rpm_set - rpm_now);
}

static float PumpPID_Update(float rpm_set, float rpm_meas)
{
  float e = rpm_set - rpm_meas;          
  float P, D, u, i_new;

  P = PumpPID.kp * e;                                              
  D = -PumpPID.kd * (rpm_meas - PumpPID.prev_rpm) / PumpPID.dt;    
  PumpPID.d_filt += PumpPID.d_alpha * (D - PumpPID.d_filt);        
  PumpPID.prev_rpm = rpm_meas;
  i_new = PumpPID.integral + PumpPID.ki * e * PumpPID.dt;          

  u = P + i_new + PumpPID.d_filt;

  //clamp + anti-windup: freeze the integral if it would push further into a limit 
  if (u > PumpPID.out_max)      { u = PumpPID.out_max; if (e < 0) PumpPID.integral = i_new; }
  else if (u < PumpPID.out_min) { u = PumpPID.out_min; if (e > 0) PumpPID.integral = i_new; }
  else                          { PumpPID.integral = i_new; }

  return u;
}

/* Everything the timer does each tick while in speed control.
   Returns the CHANGE to apply to the pump this tick, in counts. */
static float PumpPID_Tick(float rpm_set, float rpm_meas, float pump_now,
                          float pump_min, float pump_max)
{
  float hi, lo, u;

  if (!PumpPID.active)
  {
    PumpPID_Reset(rpm_meas, pump_now, rpm_set);
    PumpPID.active = 1;
  }
  /* tell anti-windup this tick's REAL limits: slew limit AND pump range */
  hi = pump_now + PID_MAX_CHANGE;
  lo = pump_now - PID_MAX_CHANGE;
  PumpPID.out_max = (hi < pump_max) ? hi : pump_max;
  PumpPID.out_min = (lo > pump_min) ? lo : pump_min;

  u = PumpPID_Update(rpm_set, rpm_meas);
  return u - pump_now;
}

/* Call when leaving speed control, so the next entry starts bumpless. */
static void PumpPID_Stop(void)
{
  PumpPID.active = 0;
}

#ifndef PC_SIMULATION
#pragma CODE_SEG DEFAULT
#endif

#endif