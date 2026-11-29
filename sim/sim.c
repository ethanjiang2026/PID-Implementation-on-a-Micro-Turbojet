#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define PC_SIMULATION
#include "../ecu/pump_pid.h"

//Simulation parameters
#define SIM_LENGTH_S      40.0   
#define STEP_TIME_S        1.0   
#define RPM_START      30000.0  
#define RPM_TARGET     40000.0  
#define DISTURB_TIME_S    25.0 
#define DISTURB_RPM     2000.0 
#define NOISE_RPM         60.0  

//Engine Model Parameters
#define TAU_S              0.8   //spool lag: how slowly RPM follows fuel 
#define PUMP_MIN       19200.0   //800 us                                    
#define PUMP_MAX       45600.0   //1900 us                                   
#define TICK_S         0.02048   //ECU timer period                          
#define DT_S             0.001   //simulation step: 1 ms                     

static double engine_gain = 1.0;

// Where RPM would settle for a given fuel level (steady state).
static double steady_rpm(double pump, double t)
{
  double rpm = 30000.0 + (pump - 26000.0) * 0.97 * engine_gain;
  if (t >= DISTURB_TIME_S) rpm -= DISTURB_RPM;
  return rpm;
}

// Engine model: RPM moves toward its steady value with lag TAU.
static double engine_step(double rpm, double pump, double t)
{
  double target_rpm = steady_rpm(pump, t);
  return rpm + (target_rpm - rpm) * DT_S / TAU_S;
}

static double sensor(double rpm)
{
  return rpm + ((rand() % 2001) - 1000) / 1000.0 * NOISE_RPM;
}

//Replica of the ORIGINAL controller (ControlModelCalStep + ISR)
static int old_wait_ticks = 0;
static int old_pending_step = 0;

static void old_controller_main_loop(double target, double rpm_meas, double pump)
{
  int error, gain, step, cap, c;
  if (old_wait_ticks) return;                       
  error = (int)(target - rpm_meas) / 100;           
  c = (int)(rpm_meas / 100);                        
  if (c < 150) c = 150;
  if (c > 460) c = 460;
  gain = c * 5 / 300;                             
  step = gain * error;
  cap = (int)pump / 8;                            
  if (abs(step) > cap) step = (step < 0) ? -cap : cap;
  old_wait_ticks = abs(step) / 16 + 15;             
  old_pending_step = step;
}

static double old_controller_isr(double pump)
{
  pump += old_pending_step;
  old_pending_step = 0;
  if (pump > PUMP_MAX) pump = PUMP_MAX;
  if (pump < PUMP_MIN) pump = PUMP_MIN;
  if (old_wait_ticks) old_wait_ticks--;
  return pump;
}

int main(int argc, char **argv)
{
  double t, target, next_tick = 0.0, next_print = 0.0;
  double pump_old = 26000.0, pump_pid = 26000.0;
  double rpm_old, rpm_pid;

  if (argc > 1) engine_gain = atof(argv[1]);
  PumpPID_Stop();                      
  srand(1);
  rpm_old = rpm_pid = steady_rpm(26000.0, 0.0);

  printf("t,target,rpm_old,pump_old,rpm_pid,pump_pid\n");
  for (t = 0.0; t < SIM_LENGTH_S; t += DT_S)
  {
    double meas_old = sensor(rpm_old), meas_pid = sensor(rpm_pid);
    target = (t >= STEP_TIME_S) ? RPM_TARGET : RPM_START;

    old_controller_main_loop(target, meas_old, pump_old);  

    if (t >= next_tick)                                     
    {
      next_tick += TICK_S;
      pump_old = old_controller_isr(pump_old);
      pump_pid += PumpPID_Tick((float)target, (float)meas_pid, (float)pump_pid,
                               (float)PUMP_MIN, (float)PUMP_MAX);   
    }

    rpm_old = engine_step(rpm_old, pump_old, t);
    rpm_pid = engine_step(rpm_pid, pump_pid, t);

    if (t >= next_print)
    {
      next_print += 0.02;
      printf("%.3f,%.0f,%.0f,%.0f,%.0f,%.0f\n", t, target, rpm_old, pump_old, rpm_pid, pump_pid);
    }
  }
  return 0;
}
