#include <Arduino.h>
#include "robot.h"
#include "sec_timer.h"
#include "state_machines.h"
#include "motor_bench.h"
#include "actions.h"
#include "htransf_2d.h"
#include <WiFi.h>

enum action_state_t {
  as_set_theta = 110,
  as_goto_xy,
  as_follow_line,
  as_follow_circle,
  as_follow_track,
  as_gollow_track_digital,
  as_follow_track_left,
  as_follow_track_right
};


motor_bench_t motor_bench;

class LED_fsm_t: public state_machine_t
{
  virtual void next_state_rules(void) 
  {
    // Rules for the state evolution
     if(state == 0 && tis > 0.1 * rate) {
      set_next_state(1);

    } else if (state == 1 && tis > 0.2 * rate) {
      set_next_state(2);

    } else if(state == 2 && tis > 0.2 * rate) {
      set_next_state(3);

    } else if(state == 3 && tis > 0.5 * rate) {
      set_next_state(0);
    }
  };


  virtual void state_actions_rules(void)
  {
    // Actions in each state
    if (state == 0) {        // LED on
      robot.led = 1;

    } else if (state == 1) { // LED off
      robot.led = 0;

    } else if (state == 2) { // LED on 
      robot.led = 1;
    
    } else if (state == 3) { // LED off
      robot.led = 0;
    }      
  };  
  public:
  float rate = 1;
};

LED_fsm_t LED_fsm;


static float seconds(void)
{
  return 1e-3 * millis();
}

class main_fsm_t: public state_machine_t
{
  virtual void next_state_rules(void) 
  {
    // Rules for the state evolution
    if(state == mb_heat_motor && tis > motor_bench.warm_up_time) {
      robot.u1_req = 0;
      set_next_state(mb_goto_voltage);      

    } else if(state == mb_goto_voltage && tis > motor_bench.settle_time) {  
      motor_bench.acc_i = 0;
      motor_bench.acc_w = 0;
      motor_bench.n = 0;         
      set_next_state(mb_acc_measure);

    } else if(state == mb_acc_measure && motor_bench.n > motor_bench.total_measures) {  
      int i;
      char scratch[256];
       
      snprintf(scratch, 256, "%.6g %.6g %.6g", robot.u1, motor_bench.acc_i / motor_bench.n, motor_bench.acc_w / motor_bench.n); 
      robot.pchannels->send_string(scratch, true);

      robot.u1_req += motor_bench.voltage_step;
      if (robot.u1_req <= motor_bench.max_voltage) {
        motor_bench.acc_i = 0;
        motor_bench.acc_w = 0;
        motor_bench.n = 0;  
        set_next_state(mb_goto_voltage);

      } else {
        robot.u1_req = 0;
        set_next_state(200);
      }
    }

  };


  virtual void state_actions_rules(void)
  {
 // Actions in each state
    if (state == 0) {   // Robot Stoped           
      robot.control_mode = cm_kinematics; 
      robot.solenoid_PWM = 0;
      robot.setRobotVW(0, 0);

    } else if (state == 100) {  // Another way to stop the robot
      robot.control_mode = cm_kinematics;
      robot.v_req = 0;
      robot.w_req = 0;

    } else if (state == 101) {  // Use v_req and w_req that can be set from remote commands but stop after _timeout_ seconds
      robot.control_mode = cm_kinematics;
      if (robot.timeout != 0 && robot.vw_timer.past(robot.timeout)) {
        robot.v_req = 0;
        robot.w_req = 0;
      }
      robot.setRobotVW(robot.v_req, robot.w_req);

    } else if (state == 102) {  // Option for remote PID control (The remote commands set w1ref and w2ref)
      robot.control_mode = cm_pid;
    
    } else if (state == 103) {  // Option for simple line follower
      robot.control_mode = cm_kinematics;
      
      if (robot.IRLine.seing_line) {
        float w = 0;
        for (int i = 0; i < 5; i++) {
          w += robot.IRLine.IR_values[i] * robot.IR_W_gain[i];
        }
        robot.w_req = w;

      } else if (robot.IRLine.last_black_timer.time() < robot.no_line_interval) {
        // Keep previous v and w
        
      } else {
        // Stop if more than 'no_line_interval' seconds without seing a line
        robot.v_req = 0;
        robot.w_req = 0;      
      }

      robot.setRobotVW(robot.v_req, robot.w_req);

    } else if (state == as_set_theta) {  // action set_theta
      robot.control_mode = cm_kinematics;
      action.set_theta();
    
    } else if (state == as_goto_xy) {  // action goto_xy
      robot.control_mode = cm_kinematics;
      action.goto_xy(0, 0);

    } else if (state == as_follow_line) {  // action follow_line
      robot.control_mode = cm_kinematics;
      action.follow_line();

    } else if (state == as_follow_circle) {  // action follow_circle
      robot.control_mode = cm_kinematics;
      action.follow_circle();

    } else if (state == as_follow_track) {  // action follow_track
      robot.control_mode = cm_kinematics;
      LED_fsm.state = 4; // No blinking

      action.follow_track();
      //track_localization(robot, w_list);

    } else if (state == 200) {  // Direct stop (works even if the PID is unstable)
      robot.control_mode = cm_voltage;
      robot.u1 = 0;
      robot.u2 = 0;

    } else if (state == 201) {  // Option for remote tests (The remote commands set u_req and u2_req)
      robot.control_mode = cm_voltage;
      robot.u1 = robot.u1_req;
      robot.u2 = robot.u2_req;

    } else if (state == 203) {
      robot.send_command("err", "state 203");
      robot.send_command("msg", "state 203");

    } else if (state == mb_heat_motor) {
      robot.control_mode = cm_voltage;
      robot.u1_req = motor_bench.warm_up_voltage;
      robot.u2_req = 0;  

    } else if (state == mb_goto_voltage) {
      robot.control_mode = cm_voltage;

    } else if (state == mb_acc_measure) {
      robot.send_command("mbn", motor_bench.n);
      robot.control_mode = cm_voltage;
      motor_bench.acc_i += robot.i_sense;
      motor_bench.acc_w += robot.w1e;
      motor_bench.n += 1;        
    
    }    
  };  
};

main_fsm_t main_fsm;


void init_control(robot_t& robot)
{
  robot.pfsm = &main_fsm;
  main_fsm.force_state(200);
  state_machines.register_state_machine(&main_fsm);
  state_machines.register_state_machine(&LED_fsm);
  
  fill_track_segment_list();
}

void control(robot_t& robot)
{
  // Precalc some helper variables
  action.prepare();

  // Speed up the blink rate if we have WiFi connected
  if(WiFi.connected()) {
    LED_fsm.rate = 0.6;
  }

  robot.control_mode = cm_kinematics;
  state_machines.step();
}