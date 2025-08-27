#include <math.h>
int left_channel_A = 2;
int left_channel_B = 5;

int right_channel_A = 3;
int right_channel_B = 4;

volatile long right_count = 0;
volatile long left_count = 0;

// Odometry Variables
const long enc_cpr = 48;
long prev_left_count = 0;
long prev_right_count = 0;
long del_left_count = 0;
long del_right_count = 0;
float wheel_diameter = 6.7; // cm
float wheel_separation = 18.5; // cm
float x = 0;
float y = 0;
float theta = 0;

unsigned long current_time = 0;
unsigned long prev_time = 0;
unsigned long samplerate = 100;

int right_EN = 10;
int left_EN = 9;
int left_dir1 =6;
int right_dir1 = 11;
int left_dir2 = 7;
int right_dir2 = 12;

float xd = 100;
float yd = 100;
float theta_d = 0;
float distance_tolerance = 10;
float Kp =10;
int robot_speed = 150;

void setup() {
  pinMode(left_channel_A,INPUT_PULLUP);
  pinMode(left_channel_B,INPUT_PULLUP);
  pinMode(right_channel_A,INPUT_PULLUP);
  pinMode(right_channel_B,INPUT_PULLUP);
  Serial.begin(115200);
  pinMode(right_EN,OUTPUT);
  pinMode(left_EN,OUTPUT);
  pinMode(right_dir1,OUTPUT);
  pinMode(right_dir2,OUTPUT);
  pinMode(left_dir1,OUTPUT);
  pinMode(left_dir2,OUTPUT);
  attachInterrupt(digitalPinToInterrupt(left_channel_A),left_ISR,RISING);
  attachInterrupt(digitalPinToInterrupt(right_channel_A),right_ISR,RISING);
  delay(5000);
}

void loop() {
  // Serial.print("Left Count: ");
  // Serial.print(left_count);
  // Serial.print(" ");
  // Serial.print("Right Count: ");
  // Serial.println(right_count);
  current_time = millis();
  if((current_time - prev_time)>= samplerate){
    Odometry();
    goToGoal();
    prev_time = current_time;
  }
  
}

void left_ISR(){
  int x = digitalRead(left_channel_B);
  if (x == HIGH){
    left_count ++;
  }
  else{
    left_count --;
  }
}

void right_ISR(){
  int x = digitalRead(right_channel_B);
  if (x == HIGH){
    right_count --;
  }
  else{
    right_count ++;
  }
}


void Odometry(){
  noInterrupts();
  long l = left_count;
  long r = right_count;
  interrupts();
  del_left_count = l - prev_left_count;
  del_right_count = r - prev_right_count;

  

  float dl = (PI * wheel_diameter * del_left_count)/float (enc_cpr);
  float dr = (PI * wheel_diameter * del_right_count)/float (enc_cpr);

  float D = (dl + dr)/2.0;
  float del_theta = (dr - dl)/wheel separation;
  x = x + D*cos(theta);
  y = y + D*sin(theta);
  theta = theta + del_theta;
  Serial.print(x);
  Serial.print(",");
  Serial.print(y);
  Serial.print(",");
  Serial.println(theta);
 
  prev_left_count = l;
  prev_right_count = r;
}

void sendSpeed(int lspeed,int rspeed,int dir) {
  if(dir == 1){
    digitalWrite(left_dir1,HIGH);
    digitalWrite(left_dir2,LOW);
    digitalWrite(right_dir1,LOW);
    digitalWrite(right_dir2,HIGH);
    analogWrite(left_EN,lspeed);
    analogWrite(right_EN,rspeed);
  }
  else if(dir == -1){
    digitalWrite(left_dir1,LOW);
    digitalWrite(left_dir2,HIGH);
    digitalWrite(right_dir1,HIGH);
    digitalWrite(right_dir2,LOW);
    analogWrite(left_EN,lspeed);
    analogWrite(right_EN,rspeed);
  }
  else{
    analogWrite(left_EN,0);
    analogWrite(right_EN,0);
  }
}

void goToGoal() {
  float del_x = xd - x;
  float del_y = yd - y;
  theta_d = atan2(del_y,del_x);
  float dis = sqrt(del_x*del_x + del_y*del_y);

  if(dis <= distance_tolerance){
    sendSpeed(0,0,0);
  }

  float theta_error = theta_d - theta;

  //Normalize theta
  while(theta_error > PI) theta_error -= 2*PI;
  while(theta_error < -PI) theta_error += 2*PI;

  float ang_vel = theta_error * Kp;
  int left_vel = robot_speed - (ang_vel * wheel_separation)/2.0;
  int right_vel = robot_speed + (ang_vel * wheel_separation)/2.0;

  left_vel = constrain(left_vel,0,150);
  right_vel = constrain(right_vel,0,150);
  sendSpeed(left_vel,right_vel,1);
}