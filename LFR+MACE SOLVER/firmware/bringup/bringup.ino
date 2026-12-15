// Nano ATmega328P hardware commissioning only; NOT maze-solving firmware.
// 'l' and 'r' jog one wheel. Following requires calibration, 'f' and a button press.
#include <Arduino.h>
const uint8_t sensors[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const uint8_t PWMA=5,PWMB=6,AIN1=7,AIN2=8,BIN1=9,BIN2=10,STBY=4,BUTTON=2,LED=12;
const bool SENSOR_ORDER_REVERSED=true; // A7 is on the left, matching the maze sketch.
const int LEFT_SIGN=1,RIGHT_SIGN=1; // Change after raised-wheel direction tests.
int whiteRef[8],blackRef[8],value[8];
bool haveWhite=false,haveBlack=false,armed=false,running=false;
float lastError=0;
uint32_t lastTick=0,lostSince=0,jogEnd=0,buttonChanged=0;
bool buttonRaw=HIGH,buttonStable=HIGH;
const int BASE=65,MAX_PWM=110; // Conservative initial bench values, not tuned.
const int JOG_PWM=95; // Loaded N20s may not start below ~70-90 PWM; raise if a wheel only hums.
constexpr int minimumContrast=55; // Matches Meshmerize Settings.h.
void stopBot(){analogWrite(PWMA,0);analogWrite(PWMB,0);digitalWrite(STBY,LOW);running=false;armed=false;jogEnd=0;}
void channel(int speed,uint8_t pwm,uint8_t in1,uint8_t in2){
 speed=constrain(speed,-MAX_PWM,MAX_PWM);
 digitalWrite(in1,speed>0);digitalWrite(in2,speed<0);analogWrite(pwm,abs(speed));
}
void drive(int left,int right){digitalWrite(STBY,HIGH);channel(left*LEFT_SIGN,PWMA,AIN1,AIN2);channel(right*RIGHT_SIGN,PWMB,BIN1,BIN2);}
bool calibrated(){
 if(!haveWhite||!haveBlack)return false;
 for(uint8_t i=0;i<8;i++)if(abs(whiteRef[i]-blackRef[i])<minimumContrast)return false;
 return true;
}
void capture(int *target){
 stopBot();
 for(uint8_t i=0;i<8;i++){long sum=0;for(uint8_t n=0;n<32;n++)sum+=analogRead(sensors[i]);target[i]=sum/32;}
}
void readArray(){
 for(uint8_t i=0;i<8;i++){
  uint8_t physical=SENSOR_ORDER_REVERSED?7-i:i;
  int span=whiteRef[physical]-blackRef[physical];
  // Arduino's constrain macro can evaluate its first argument several times.
  const int raw=analogRead(sensors[physical]);
  const long scaled=span ? long(raw-blackRef[physical])*1000/span : 0;
  value[i]=constrain(scaled,0L,1000L);
 }
}
void setup(){
 const uint8_t outputs[]={PWMA,PWMB,AIN1,AIN2,BIN1,BIN2,STBY,LED};
 for(uint8_t p:outputs)pinMode(p,OUTPUT);
 pinMode(BUTTON,INPUT_PULLUP);stopBot();Serial.begin(115200);
 Serial.println(F("BRINGUP ONLY: w white, b black, p values, l/r jog, f arm, x stop"));
}
void loop(){
 uint32_t now=millis();
 if(Serial.available()){
  char cmd=Serial.read();
  if(cmd=='x')stopBot();
  else if(cmd=='w'){capture(whiteRef);haveWhite=true;Serial.println(F("White captured"));}
  else if(cmd=='b'){capture(blackRef);haveBlack=true;Serial.println(F("Black captured"));}
  else if(cmd=='p'){
   if(calibrated()){readArray();for(int v:value){Serial.print(v);Serial.print(' ');}Serial.println();}
   else {for(uint8_t p:sensors){Serial.print(analogRead(p));Serial.print(' ');}Serial.println(F(" raw; calibration needed"));}
  }
  else if(cmd=='l'||cmd=='r'){
   stopBot();drive(cmd=='l'?JOG_PWM:0,cmd=='r'?JOG_PWM:0);jogEnd=now+250;
  }
  else if(cmd=='f'){
   stopBot();armed=calibrated();Serial.println(armed?F("Armed: press button"):F("Rejected: capture contrasting white and black on all sensors"));
  }
 }
 if(jogEnd&&(int32_t)(now-jogEnd)>=0)stopBot();
 bool raw=digitalRead(BUTTON);
 if(raw!=buttonRaw){buttonRaw=raw;buttonChanged=now;}
 if(now-buttonChanged>=30&&raw!=buttonStable){
  buttonStable=raw;
  if(raw==LOW){
   if(running||jogEnd)stopBot();
   else if(armed){
    readArray();
    if((value[3]<=550 && value[4]<=550) || value[0]>550 || value[1]>550 ||
       value[6]>550 || value[7]>550){
     stopBot();Serial.println(F("Start blocked: centre white tape on A3/A4"));return;
    }
    running=true;armed=false;lastError=0;lostSince=0;lastTick=now;
   }
  }
 }
 if(!running||now-lastTick<5)return;
 float dt=(now-lastTick)/1000.0f;lastTick=now;readArray();
 long sum=0,weighted=0;uint8_t active=0;
 for(uint8_t i=0;i<8;i++){sum+=value[i];weighted+=(long)value[i]*(i*1000-3500);if(value[i]>550)active++;}
 if(active>=6){stopBot();Serial.println(F("Broad white: stopped; junction/finish handling not implemented"));return;}
 if(sum<500){
  if(!lostSince)lostSince=now;
  if(now-lostSince>=150){stopBot();Serial.println(F("Line lost"));}
  else drive(0,0);
  return;
 }
 lostSince=0;
 float error=(float)weighted/sum/3500.0f;
 float correction=45.0f*error+0.6f*(error-lastError)/dt;lastError=error;
 // Positive error means line is to robot's right: left wheel speeds up.
 const int trim=constrain((int)correction,-(MAX_PWM-BASE),MAX_PWM-BASE);
 drive(BASE+trim,BASE-trim);
}
