#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/float64.h>
#include <std_msgs/msg/int32.h>

// Motor 1 (Hardware)
#define ENCODER_A1 26
#define ENCODER_B1 25
#define E1_PIN 32
#define M1_PIN 33

//Motor 2 (Hardware)
#define ENCODER_A2 4
#define ENCODER_B2 27
#define E2_PIN 19
#define M2_PIN 18

#define LED_PIN 2

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

float D = 28.4; 
float R = 3.5; 

//Subscription----------------------
rcl_subscription_t subscriber;
std_msgs__msg__Float64 target_msg; 

//Motor 1
rcl_subscription_t subscriber_1;
std_msgs__msg__Float64 target_msg_1;

//Motor 2
rcl_subscription_t subscriber_2;
std_msgs__msg__Float64 target_msg_2;

//Publisher-------------------------
//Motor 1
rcl_publisher_t pos_publisher_1;
std_msgs__msg__Float64 pos_msg_1;
rcl_publisher_t vel_publisher_1;
std_msgs__msg__Float64 vel_msg_1;
rcl_publisher_t pwm_publisher_1;
std_msgs__msg__Int32 pwm_msg_1;

//Motor 2
rcl_publisher_t pos_publisher_2;
std_msgs__msg__Float64 pos_msg_2;
rcl_publisher_t vel_publisher_2;
std_msgs__msg__Float64 vel_msg_2;
rcl_publisher_t pwm_publisher_2;
std_msgs__msg__Int32 pwm_msg_2;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// PWM Configuration
const int pwm_channel_1 = 0;
const int pwm_channel_2 = 1;
const int frequency = 1000;
const int resolution = 10;

//Encoder Counter
volatile int counter_1;
volatile int last_count_1 = 0;
volatile int counter_2;
volatile int last_count_2 = 0;

volatile unsigned long last_time = 0;

const float pulsesPerRevolution = 1496.0;
const float radiansPerPulse = 2 * PI / pulsesPerRevolution;


typedef struct{
  // Outer Loop 
  float Kp_pos;
  float target_pos;     
  // Inner Loop 
  float Kp_vel;
  float Ki_vel;
  float max_vel;
  // Inner State Variables
  float prev_error_1;   
  float current_output;   
  float filter_out;       
  // Static & Cinematic Friction Gains
  float K_static;       
  float K_kinetic_pos;  
  float K_kinetic_neg;  
  //PWM
  volatile int32_t cmd_PWM;
  
  bool is_parked;         
} Control_Params;


Control_Params motor1_pid={
  0.15,   // Kp_pos 
  0.0,    //target_pos
  0.6,    //Kp_vel
  11.0,   // Ki_vel 
  1.2,    //max_vel
  0.0,    //prev_error_1
  0.0,    //current_output
  0.0,    //filter_out
  390.0,  //K_static
  185.0,  // K_kinetic_pos 
  130.0,  //  K_kinetic_neg  
  0, false
};
Control_Params motor2_pid={
  0.12,   // Kp_pos
  0.0,    //target_pos
  0.9,    // Kp_vel 
  13.0,   // Ki_vel
  1.2,    //max_vel
  0.0,    //prev_error_1
  0.0,    //current_output
  0.0,    //filter_out
  370.0,  //K_static
  282.0,  // K_kinetic_pos  
  105.0,   // K_kinetic_neg 
  0, false
};





void calculate_cascade_pid(Control_Params* motor_pid, float current_pos, float current_vel, float dt)
{

  
  float ALPHA = 0.15;
  motor_pid->filter_out = (ALPHA * current_vel) + (1.0 - ALPHA) * motor_pid->filter_out;
  
  float error_pos = motor_pid->target_pos - current_pos;


  if (abs(error_pos) < 0.35 && abs(motor_pid->filter_out) < 0.1) {
      motor_pid->is_parked = true;
  } 
  else if (abs(error_pos) > 0.6) {
      motor_pid->is_parked = false;
  }

  
  if (motor_pid->is_parked) {
     error_pos = 0.0;
  }

 
  float target_vel = motor_pid->Kp_pos * error_pos;

  if (target_vel > motor_pid->max_vel) target_vel = motor_pid->max_vel;
  if (target_vel < -motor_pid->max_vel) target_vel = -motor_pid->max_vel;

  
  if(abs(error_pos) < 0.05)
  {
    target_vel = 0.0;
  }

  if (abs(target_vel) < 0.05) {
      motor_pid->current_output = 0.0;
      motor_pid->prev_error_1 = 0.0;
      motor_pid->cmd_PWM = 0;
      return;
  }

  
  if (abs(current_vel) < 0.05) {
      if (target_vel < -0.05 && motor_pid->current_output > 0.0) motor_pid->current_output = 0.0;
      if (target_vel >  0.05 && motor_pid->current_output < 0.0) motor_pid->current_output = 0.0;
  }

 
  float ff_output = 0.0;
  if (abs(target_vel) > 0.05) {
      float current_speed = abs(current_vel); 
      
      float current_kinetic;
      if (target_vel > 0.0) current_kinetic = motor_pid->K_kinetic_pos;
      else current_kinetic = motor_pid->K_kinetic_neg;
      
      float active_K_static = motor_pid->K_static;

      if (abs(error_pos) < 0.5) { 
          active_K_static = current_kinetic; 
      }
      
      float friction_pwm = current_kinetic + (active_K_static - current_kinetic) * exp(-120.0 * current_speed);
      
      if (target_vel > 0.0) ff_output = friction_pwm;
      else ff_output = -friction_pwm;
  }

  
  float error_vel = target_vel - motor_pid->filter_out;
  float term_P = motor_pid->Kp_vel * (error_vel - motor_pid->prev_error_1);
  float term_I = motor_pid->Ki_vel * error_vel * dt;

  motor_pid->current_output += (term_P + term_I);

  if (motor_pid->current_output > 300.0)  motor_pid->current_output = 300.0;
  if (motor_pid->current_output < -300.0) motor_pid->current_output = -300.0;

  float final_output = ff_output + motor_pid->current_output;

  if (final_output > 1023.0)  final_output = 1023.0;
  if (final_output < -1023.0) final_output = -1023.0;

  motor_pid->cmd_PWM = (int)final_output;
  motor_pid->prev_error_1 = error_vel;
}

// Encoders Interruption Routines
IRAM_ATTR void ISRENCODER_A1() {
  if (digitalRead(ENCODER_A1) == digitalRead(ENCODER_B1)) counter_1++; else counter_1--;
}

IRAM_ATTR void ISRENCODER_B1() {
  if (digitalRead(ENCODER_A1) == digitalRead(ENCODER_B1)) counter_1--; else counter_1++;
}

IRAM_ATTR void ISRENCODER_A2() {
  if (digitalRead(ENCODER_A2) == digitalRead(ENCODER_B2)) counter_2++; else counter_2--;
}

IRAM_ATTR void ISRENCODER_B2() {
  if (digitalRead(ENCODER_A2) == digitalRead(ENCODER_B2)) counter_2--; else counter_2++;
}

void error_loop() {
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

void timer_callback(rcl_timer_t* timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);
  if (timer != NULL) {

    unsigned long current_time = millis();
    float elapsed_time = (current_time - last_time) / 1000.0;

    if(elapsed_time <= 0.0) return;

    float current_pos_1 = counter_1 * radiansPerPulse; 
    pos_msg_1.data = current_pos_1;
    RCSOFTCHECK(rcl_publish(&pos_publisher_1, &pos_msg_1, NULL));

    long delta_pos_ppr_1 = counter_1 - last_count_1;
    float current_vel_1 = (delta_pos_ppr_1 * radiansPerPulse) / elapsed_time;
    vel_msg_1.data = current_vel_1;
    RCSOFTCHECK(rcl_publish(&vel_publisher_1, &vel_msg_1, NULL));

    float current_pos_2 = counter_2 * radiansPerPulse; 
    pos_msg_2.data = current_pos_2;
    RCSOFTCHECK(rcl_publish(&pos_publisher_2, &pos_msg_2, NULL));

    long delta_pos_ppr_2 = counter_2 - last_count_2;
    float current_vel_2 = (delta_pos_ppr_2 * radiansPerPulse) / elapsed_time;
    vel_msg_2.data = current_vel_2;
    RCSOFTCHECK(rcl_publish(&vel_publisher_2, &vel_msg_2, NULL));

    calculate_cascade_pid(&motor1_pid, current_pos_1, current_vel_1, elapsed_time);
    calculate_cascade_pid(&motor2_pid, current_pos_2, current_vel_2, elapsed_time);
 
    if (motor1_pid.cmd_PWM >= 0) digitalWrite(M1_PIN, HIGH); else digitalWrite(M1_PIN, LOW);
    ledcWrite(pwm_channel_1, abs(motor1_pid.cmd_PWM));
    pwm_msg_1.data = motor1_pid.cmd_PWM;
    RCSOFTCHECK(rcl_publish(&pwm_publisher_1, &pwm_msg_1, NULL));

    if (motor2_pid.cmd_PWM >= 0) digitalWrite(M2_PIN, HIGH); else digitalWrite(M2_PIN, LOW);
    ledcWrite(pwm_channel_2, abs(motor2_pid.cmd_PWM));
    pwm_msg_2.data = motor2_pid.cmd_PWM;
    RCSOFTCHECK(rcl_publish(&pwm_publisher_2, &pwm_msg_2, NULL));
    
    last_count_1 = counter_1;
    last_count_2 = counter_2;
    last_time = current_time;
  }
}

void subscription_callback(const void * msgin) {  
  const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));  

  float phi = msg->data;
  float phi_rad = (PI/180.0)*phi;
   //motor1_pid.target_pos = -msg->data; 
   //motor2_pid.target_pos = msg->data; 

  motor1_pid.target_pos = -(D/R)*sin(phi_rad); 
  motor2_pid.target_pos =  (D/R)*sin(phi_rad);
}

void subscription_callback_1(const void * msgin) {  
  const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));  
  motor1_pid.target_pos = -msg->data; 
}

void subscription_callback_2(const void * msgin) {  
  const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));  
  motor2_pid.target_pos = msg->data; 
}

void setup()
{
  Serial.begin(115200);
  set_microros_serial_transports(Serial);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  pinMode(M1_PIN, OUTPUT);
  digitalWrite(M1_PIN, LOW); 
  ledcSetup(pwm_channel_1, frequency, resolution);
  ledcAttachPin(E1_PIN, pwm_channel_1);
  pinMode(ENCODER_A1, INPUT);
  pinMode(ENCODER_B1, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A1), ISRENCODER_A1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B1), ISRENCODER_B1, CHANGE);

  pinMode(M2_PIN, OUTPUT);
  digitalWrite(M2_PIN, LOW); 
  ledcSetup(pwm_channel_2, frequency, resolution);
  ledcAttachPin(E2_PIN, pwm_channel_2);
  pinMode(ENCODER_A2, INPUT);
  pinMode(ENCODER_B2, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A2), ISRENCODER_A2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B2), ISRENCODER_B2, CHANGE);

  counter_1 = 0;
  counter_2 = 0;

  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "dc_motor_node", "", &support));

  RCCHECK(rclc_subscription_init_default(&subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "target_pos"));
  RCCHECK(rclc_subscription_init_default(&subscriber_1, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "target_pos_1"));
  RCCHECK(rclc_subscription_init_default(&subscriber_2, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "target_pos_2"));

  RCCHECK(rclc_publisher_init_default(&pos_publisher_1, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "current_pos_1"));
  RCCHECK(rclc_publisher_init_default(&vel_publisher_1, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "current_vel_1"));
  RCCHECK(rclc_publisher_init_default(&pwm_publisher_1, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "current_pwm_1"));
  
  RCCHECK(rclc_publisher_init_default(&pos_publisher_2, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "current_pos_2"));
  RCCHECK(rclc_publisher_init_default(&vel_publisher_2, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "current_vel_2"));
  RCCHECK(rclc_publisher_init_default(&pwm_publisher_2, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "current_pwm_2"));

  const unsigned int timer_timeout = 50;
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(timer_timeout), timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 4, &allocator)); 
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &target_msg, &subscription_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_1, &target_msg_1, &subscription_callback_1, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_2, &target_msg_2, &subscription_callback_2, ON_NEW_DATA));

  pos_msg_1.data = 0;
  pos_msg_2.data = 0;
  last_time = millis();
}

void loop()
{
  delay(10); 
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}