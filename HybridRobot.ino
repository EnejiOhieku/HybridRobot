#include <Ps3Controller.h>
#include <ESP32Servo.h>
#include "Stepper_28BYJ_48.h"
#include "Simple_MPU6050.h"
#include "ArduPID.h"



#define MPU6050_DEFAULT_ADDRESS     0x68
#define OFFSETS  4294966356,   1820,   1210,   18,   4294967280,   156
#define spamtimer(t) for (static uint32_t SpamTimer; (uint32_t)(millis() - SpamTimer) >= (t); SpamTimer = millis()) 



//// MOTOR PARAMS
#define LEFT_IN1 25
#define LEFT_IN2 26
#define RIGHT_IN1 13
#define RIGHT_IN2 27


////  ROBOT ARM PARAMS
#define ARM_L1 80   // mm
#define ARM_L2 80   // mm
#define ARM_L3 45   // mm
#define ARM_MOTOR1 15
#define ARM_MOTOR2 2
#define ARM_MOTOR3 4
#define CLAW_PIN 16

#define PROXIMITY_SENSOR 32

double ROT_KP = 50, ROT_KI = 0.03, ROT_KD = 0, THROT_KP = 200, THROT_KI = 0, THROT_KD = 0;


//// MATH TRIG VALUES
#define PI 3.1415926535897932384626433832795
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105



int throttle, rotation;
double target_angle_pid = 0, target_angle = 0;
double actual_angle = 0, actual_angle_pid = 0;


int arm_alpha = 30, arm_beta = 100, arm_gamma = 90;
int arm_x = 0, arm_y = 0, arm_z = 0;
bool claw_opened = false;

Servo servo_alpha;
Servo servo_beta;
Servo servo_gamma;
Servo servo_claw;

int step_count = 0, step_dir = 1, step_delay = 5;

unsigned long pad_pooling_timer, target_update_timer = 0;

Stepper_28BYJ_48 stepper(19, 18, 5, 17);
Simple_MPU6050 mpu;

byte mode = 0;

bool straight_throttle = false, target_rotation = false;
int straight_throttle_dir = 1, target_rotation_dir = 1;
double straight_throttle_output = 0, target_rotation_output = 0;
ArduPID straight_throttle_pid; //(&actual_angle_pid, &straight_throttle_output, &target_angle_pid, THROT_KP, THROT_KI, THROT_KD);
ArduPID target_rotation_pid; //(&actual_angle_pid, &target_rotation_output, &target_angle_pid, ROT_KP, ROT_KI, ROT_KD);




///////////////////////////////
///// MOTOR CONTROL FUNCTIONS
///////////////////////////////

void initMotors() {
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  
  // ledcAttachPin(LEFT_IN1, 19);
  // ledcAttachPin(LEFT_IN2, 18);
  // ledcAttachPin(RIGHT_IN1, 17);
  // ledcAttachPin(RIGHT_IN2, 16);
  // ledcSetup(19, 50, 10);
  // ledcSetup(18, 50, 10);
  // ledcSetup(17, 50, 10);
  // ledcSetup(16, 50, 10);
   
  
  ledcAttach(LEFT_IN1, 50, 10);
  ledcAttach(LEFT_IN2, 50, 10);
  ledcAttach(RIGHT_IN1, 50, 10);
  ledcAttach(RIGHT_IN2, 50, 10);
  

  ledcWrite(LEFT_IN1, 0);
  ledcWrite(LEFT_IN2, 0);
  ledcWrite(RIGHT_IN1, 0);
  ledcWrite(RIGHT_IN2, 0);
}

void setMotorSpeed(int left, int right) {
  if (left >= 0) {
    ledcWrite(LEFT_IN1, abs(left));
    ledcWrite(LEFT_IN2, 0);
  } else {
    ledcWrite(LEFT_IN1, 0);
    ledcWrite(LEFT_IN2, abs(left));
  }

  if (right >= 0) {
    ledcWrite(RIGHT_IN1, abs(right));
    ledcWrite(RIGHT_IN2, 0);
  } else {
    ledcWrite(RIGHT_IN1, 0);
    ledcWrite(RIGHT_IN2, abs(right));
  }
}

void move(int throttle, int rotation) {
  int left_speed, right_speed;

  if (abs(throttle) > 20) {
      if (rotation > 0) {
      left_speed = throttle;
      right_speed = throttle * (1 - rotation/1023);
    } else if (rotation < 0) {
      left_speed = throttle * (1 + rotation/1023);
      right_speed = throttle;
    }
  } 
   else {
    left_speed = rotation;
    right_speed = -rotation;
  }

  left_speed = int(constrain(left_speed, -1023, 1023));
  right_speed = int(constrain(right_speed, -1023, 1023));

  setMotorSpeed(left_speed, right_speed);
}

/////////////////////////////////


///////////////////////////////
//// ARM CONTROL FUNCTION
///////////////////////////////
void initArm() {
	ESP32PWM::allocateTimer(0);
	ESP32PWM::allocateTimer(1);
	ESP32PWM::allocateTimer(2);
	ESP32PWM::allocateTimer(3);
  
	servo_alpha.setPeriodHertz(50);    
	servo_alpha.attach(ARM_MOTOR1, 500, 2500); 
	servo_beta.setPeriodHertz(50);    
	servo_beta.attach(ARM_MOTOR2, 500, 2500); 
	servo_gamma.setPeriodHertz(50);    
	servo_gamma.attach(ARM_MOTOR3, 500, 2500); 
	servo_claw.setPeriodHertz(50);    
	servo_claw.attach(CLAW_PIN, 500, 2500);
}

void armIK(int x, int y, int z, int& alpha, int& beta, int& gamma) {
  // inverse kinematic equations for 3dof robotic arm
  double r = pow(x*x + y*y + z*z, 0.5);
  double base = atan2(y, x);
  double elbow = -acos((x*x + y*y + z*z - pow(ARM_L1*ARM_L2, 2))/(2*ARM_L1*ARM_L2));
  double shoulder = asin(z/r) + atan2((ARM_L2*sin(elbow)), (ARM_L1 + ARM_L2*cos(elbow)));

  alpha = int(shoulder * RAD_TO_DEG) % 360;
  beta = int(elbow * RAD_TO_DEG) % 360;
  gamma = int(base * RAD_TO_DEG) % 360;
}

/////////////////////////////////



/////////////////////////////////
/////// IMU FUNCTIONS 
////////////////////////////////

void initIMU() {
  mpu.begin();
  mpu.Set_DMP_Output_Rate_Hz(100); 
  mpu.SetAddress(MPU6050_DEFAULT_ADDRESS);
  mpu.load_DMP_Image(OFFSETS);  
  mpu.on_FIFO(updateIMU);
}

void updateIMU(int16_t *gyro, int16_t *accel, int32_t *quat) { 
  Quaternion q;
  VectorFloat gravity;
  float ypr[3] = { 0, 0, 0 };
  float xyz[3] = { 0, 0, 0 }; 
  mpu.GetQuaternion(&q, quat);
  mpu.GetGravity(&gravity, &q);
  mpu.GetYawPitchRoll(ypr, &q, &gravity);
  double angle = (ypr[0] < 0) ? 2*PI + ypr[0] : ypr[0];
  actual_angle = int(angle * RAD_TO_DEG);
}

//////////////////////////////////


double getClearPath() {
  const int n = 100;
  int step_counter = 0;
  unsigned unit_step = 3;
  unsigned max_step = unit_step * n / 2;
  uint32_t distances[100] = {0};
  int search_paths[2] = {5, 2};


  stepper.step(max_step);
  for (int i = 0; i < 100; ++i) {
    distances[i] = getProximity();
    if (distances[i] > 400) {
      distances[1] = 30;
    }
    stepper.step(-unit_step);
  }
  stepper.step(max_step);

  int paths_points = n;
  int found_direction = 0;

  for (const uint n_paths : search_paths) { // do reduction and searching operations 2 times
    int max_point = 0;
    int new_clear_path = 0;
    paths_points /= n_paths; // number of points for prospective paths in a search


    for (int i = 0; i < n_paths; i++) { // each paths in the search space 
      int total_dist = 0; // total sum of distances in each of the paths

      for (int j = 0; j < paths_points; j++) { // sum up all distances in a region
        int distance = distances[found_direction + (i*paths_points)+j];
        if (distance < 500) {
          total_dist += distance;
        }
      }

      if (total_dist > max_point) { // update maximum if new maximum is found
        max_point = total_dist;
        new_clear_path = i * paths_points;
      }
    }

    found_direction += new_clear_path; 
  }

  found_direction = map(found_direction + paths_points / 2 - n / 2, - n / 2, n/2, -106, 106);
  return found_direction;
}


double getProximity() {
  pinMode(33, OUTPUT);
  digitalWrite(33, LOW);
  delayMicroseconds(2);
  digitalWrite(33, HIGH);
  delayMicroseconds(5);
  digitalWrite(33, LOW);

  pinMode(32, INPUT);

  return pulseIn(32, HIGH) / 58;
}

void onPs3DataReceive() {
  throttle = map(Ps3.data.analog.stick.ly, 127, -128, -1023, 1023);
  rotation = map(Ps3.data.analog.stick.lx, -128, 127, 1023, -1023);


  if( Ps3.event.button_down.cross ) {
    claw_opened = !claw_opened;
  }

  if (Ps3.event.button_down.down || Ps3.event.button_down.up) {
    straight_throttle = true;
    target_rotation = false;
    target_angle = actual_angle;
    straight_throttle_pid.reset();
    setMotorSpeed(0, 0);
    straight_throttle_dir = (Ps3.event.button_down.up) ? 1 : -1;
  } 

  if (Ps3.event.button_up.up || Ps3.event.button_up.down) {
    straight_throttle = false;
    target_rotation = false;
  }


  if (Ps3.event.button_down.left || Ps3.event.button_down.right) {
    straight_throttle = false;
    target_rotation = true;
    target_angle = actual_angle;
    target_rotation_pid.reset();
    setMotorSpeed(0, 0);
    target_rotation_dir = (Ps3.event.button_down.right) ? 1 : -1;
  } 

  if (Ps3.event.button_up.left || Ps3.event.button_up.right) {
    straight_throttle = false;
    target_rotation = true;
    target_rotation_dir = 0;
  }


  if (Ps3.event.button_up.select) {
    mode = (mode + 1) % 2;
    Serial.println((mode) ? "Auto":"Manual");
  }
}

void onPs3Connect() {
}

void ensureContinuity() {
  double error = target_angle - actual_angle;
  
  actual_angle_pid = actual_angle;
  target_angle_pid = target_angle;

  if (error < -180) {
    target_angle_pid += 360;
  } if (error > 180) {
    actual_angle_pid += 360;
  }
}

void manualMode() {
  if (millis() - pad_pooling_timer > 80) {  
    int dir = 1;
    if (Ps3.data.button.l1)
      dir = -1;

    if( Ps3.data.button.square )
      arm_beta += dir;
    if( Ps3.data.button.triangle )
      arm_gamma += dir;
    if(Ps3.data.button.circle)
      arm_alpha += dir;
    
    arm_alpha = constrain(arm_alpha, 0, 180);
    arm_beta = constrain(arm_beta, 0, 180);
    arm_gamma = constrain(arm_gamma, 0, 180);

    pad_pooling_timer = millis();
  } 

  servo_alpha.write(arm_alpha);
  servo_beta.write(arm_beta);
  servo_gamma.write(arm_gamma);
  // Serial.println(arm_alpha);
  servo_claw.write((claw_opened) ? 165 : 145);
  

  if (straight_throttle) {
    ensureContinuity();

    straight_throttle_pid.compute();
    bool right = straight_throttle_output>0;
    int leftSpeed = straight_throttle_dir * (1023 + ((right) ? 0: -1)*abs(straight_throttle_output));
    int rightSpeed = straight_throttle_dir * (1023 + ((right) ? -1: 0)*abs(straight_throttle_output));
    Serial.print("straight: ");
    Serial.print(straight_throttle_output);
    Serial.print(",left: ");
    Serial.print(leftSpeed);
    Serial.print(",right: ");
    Serial.println(rightSpeed);
    if (straight_throttle_dir != -1) {
      setMotorSpeed(leftSpeed, rightSpeed);
    } else {
      setMotorSpeed(rightSpeed, leftSpeed);
    }

  } else if (target_rotation) {
    
    if (millis() - target_update_timer > 30) {
      target_angle += target_rotation_dir;
      target_angle = int(target_angle + 360) % 360;
      target_update_timer = millis();
    }

    ensureContinuity();
    target_rotation_pid.compute();
    Serial.println(target_angle_pid - actual_angle_pid); 
    setMotorSpeed(target_rotation_output, -target_rotation_output);
  } else {
    move(throttle, rotation);
  }
}

void autonomousMode() {
  int proximity = getProximity();
  Serial.print("proximity: ");
  Serial.println(proximity);
  if (proximity < 30) {
    Serial.println("Obstacle");
    setMotorSpeed(0, 0);
    double clear_heading = getClearPath();
    target_angle = actual_angle + clear_heading;
    
    Serial.print("Clear heading");
    
    Serial.println(clear_heading);
    target_rotation_pid.reset();

    unsigned long stable_timer = millis();
    while (true) {
      mpu.dmp_read_fifo(false);
      if (abs(target_angle_pid - actual_angle_pid) < 5) {
        stable_timer = millis();
      }

      if (millis() - stable_timer > 5000) {
        Serial.println("stable");
        setMotorSpeed(0, 0);
        break;
      }
      
      if (Ps3.data.button.select) {
        mode = (mode + 1) % 2;
        Serial.println((mode) ? "Auto":"Manual");
        setMotorSpeed(0, 0);
        break;
      }

      ensureContinuity();
      target_rotation_pid.compute();
      move(0, target_rotation_output);

    }
  } else {
    setMotorSpeed(1023, 1023);
  }
}

void resetPID() {

}

void setup() {
  Serial.begin(9600);
  Serial.println("Initializing robot");

  initMotors();
  initArm();
  initIMU();
  

  Ps3.attach(onPs3DataReceive);
  Ps3.attachOnConnect(onPs3Connect);
  Ps3.begin();

  
  target_rotation_pid.begin(&actual_angle_pid, &target_rotation_output, &target_angle_pid, ROT_KP, ROT_KI, ROT_KD);
  straight_throttle_pid.begin(&actual_angle_pid, &straight_throttle_output, &target_angle_pid, THROT_KI, THROT_KI, THROT_KD);
  target_rotation_pid.reverse();
  straight_throttle_pid.reverse();
  target_rotation_pid.setOutputLimits(-1023, 1023);
  straight_throttle_pid.setOutputLimits(-1023, 1023);
  target_rotation_pid.setWindUpLimits(-800, 800);
  
  target_rotation_pid.start();
  straight_throttle_pid.start();

  
  straight_throttle_pid.begin(&actual_angle_pid, &straight_throttle_output, &target_angle_pid, 200, 0, 0);
  straight_throttle_pid.reverse();
  target_rotation_pid.begin(&actual_angle_pid, &target_rotation_output, &target_angle_pid, 60, 0.03, 0);
  target_rotation_pid.reverse();

  pad_pooling_timer = millis();
  
}

void loop() {
  // Serial.println(getClearPath());

  // setMotorSpeed(900, 900);

  if (Serial.available()) {
    String p = Serial.readStringUntil(' ');
    String i = Serial.readStringUntil(' ');
    String d = Serial.readStringUntil('\n');
    Serial.println("PID Update");
    straight_throttle_pid.begin(&actual_angle_pid, &straight_throttle_output, &target_angle_pid, p.toDouble(), i.toDouble(), d.toDouble());
    straight_throttle_pid.reverse();
  }

  mpu.dmp_read_fifo(false);
  

  Serial.println(actual_angle);
  switch (mode) {
    case 0: {
      manualMode();
      break;
    }
    case 1: {
      autonomousMode();
      break;
    }
  }
  // getClearPath();

}
