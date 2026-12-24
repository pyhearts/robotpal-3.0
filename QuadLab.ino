// QuadLab | Mega 2560 + PCA9685 | TD-7120MG | 115200 baud
// Secure the body. Power servos separately, with a common ground.
// PWM OFF is not a power disconnect. Keep a physical cutoff within reach.
#include <Wire.h>
#include <avr/sleep.h>
const uint8_t PCA = 0x40;
bool healthy = false;
bool sleeping = false;
bool regWrite(uint8_t r, uint8_t v) {
  Wire.beginTransmission(PCA);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
void off() {
  // Clear every channel before stopping the oscillator. V+ remains live.
  if (!regWrite(0xFD, 0x10) || !regWrite(0x00, 0x30)) {
    healthy = false;
    return;
  }
  sleeping = true;
}
void initBoard() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(5000, true);
  healthy = regWrite(0xFD,0x10) && regWrite(0x00,0x30) &&
            regWrite(0xFE,121) && regWrite(0x01,0x04) && regWrite(0x00,0x20);
  delay(1);
  off();
}
bool pulse(uint8_t ch, int angle) {
  if(!healthy || ch>15 || angle<0 || angle>180) return false;
  if(sleeping) {
    if(!regWrite(0x00,0x20)) {
      healthy=false;
      off();
      return false;
    }
    delay(1); // oscillator startup, 500 us maximum
    sleeping=false;
  }
  const long us = 500 + (2000L * angle + 90) / 180;
  const int ticks = (us * 4096L + 10000) / 20000;
  Wire.beginTransmission(PCA);
  Wire.write(0x06+4*ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(ticks & 255);
  Wire.write(ticks >> 8);
  if(Wire.endTransmission()!=0) {
    healthy=false;
    off();
    Serial.println(F("ERR I2C"));
    return false;
  }
  return true;
}
// USB bridge. P (pose) and G (gait) carry 16 absolute angles, -1 = unused.
// A channel mask is fixed when armed. No automatic restart.
char buf[104];
uint8_t used=0;
bool overflowed=false, armed=false, testing=false;
unsigned long lastFrame=0,lastTick=0,lastChange=0;
const unsigned long IDLE_MS=35000UL;
int target[16], current[16];
uint16_t mask=0;
// T ch angle: neutral, one excursion, neutral, off.
// SWEEP ch amplitude: one positive and one negative excursion.
// The board finishes each test locally. STOP remains available at every tick.
int testChannel=0, testAngle=90, testGoal=90, testAlternate=90;
unsigned long phaseStart=0;
uint8_t phase=0;
void haltPWM() {
  armed=testing=false;
  off();
  Serial.println(healthy ? F("OFF") : F("ERR I2C"));
}
bool integerToken(int &out) {
  char *t=strtok(NULL," ");
  if(!t || strlen(t)>4) return false;
  char *end;
  long n=strtol(t,&end,10);
  if(*end || end==t || n<-1 || n>9999) return false;
  out=n;
  return true;
}
void runTest() {
  const unsigned long now=millis();
  if(now-lastFrame>=3600 || (testGoal==90 && phase==0 && now-lastFrame>=900)) {
    haltPWM();
    return;
  }
  if(now-lastTick<20) return;
  lastTick=now;
  if(phase==0) {
    if(testGoal==90 || now-phaseStart<160) return;
    phase=1;
  }
  if(phase==2) {
    if(now-phaseStart<500) return;
    testGoal=testAlternate;
    testAlternate=90;
    phase=1;
  }
  if(phase==3) {
    if(now-phaseStart>=180) haltPWM();
    return;
  }
  testAngle+=(testAngle<testGoal ? 1 : -1);
  if(!pulse(testChannel,testAngle)) { haltPWM(); return; }
  if(testAngle==testGoal) {
    phaseStart=now;
    phase=testAngle==90 ? 3 : 2;
    if(phase==3) Serial.println(F("CENTER"));
    else Serial.println(testAngle>90 ? F("HIGH") : F("LOW"));
  }
}
void command() {
  if(!strcmp(buf,"STOP")) { haltPWM(); return; }
  if(!strcmp(buf,"Q?")) { Serial.println(healthy ? F("QUADLAB4") : F("ERR I2C")); return; }
  if(!healthy) { haltPWM(); return; }
  char *cmd=strtok(buf," ");
  int a,b;
  if(!cmd) return;
  const bool both=!strcmp(cmd,"SWEEP");
  if(testing) { haltPWM(); return; }
  if((!strcmp(cmd,"T") || both) && !armed && integerToken(a) && integerToken(b) &&
     !strtok(NULL," ") && a>=0 && a<16) {
    int delta=both ? b : b-90;
    int span=delta<0 ? -delta : delta;
    if((both && delta<=0) || !(span==0 || span==3 || span==5 || span==10 || span==20)) {
      haltPWM(); return;
    }
    off();
    if(!healthy || !pulse(a,90)) { haltPWM(); return; }
    testChannel=a;
    testAngle=90;
    testGoal=90+delta;
    testAlternate=both ? 90-delta : 90;
    phase=0;
    testing=true;
    phaseStart=lastTick=lastFrame=millis();
    Serial.println(F("TEST"));
    return;
  }
  if(!strcmp(cmd,"ARM") && !armed) {
    off();
    mask=0;
    for(int i=0;i<8;i++) {
      if(!integerToken(a)||a<0||a>15||(mask&(1U<<a))) { haltPWM(); return; }
      mask|=1U<<a;
      current[a]=target[a]=90;
    }
    if(strtok(NULL," ") || !healthy) { haltPWM(); return; }
    testing=false;
    armed=true;
    lastChange=lastFrame=millis();
    Serial.println(F("ARMED"));
    return;
  }
  const bool gaitPacket=!strcmp(cmd,"G");
  if((gaitPacket || !strcmp(cmd,"P")) && armed) {
    const int span=gaitPacket ? 40 : 30;
    bool changed=false;
    for(int i=0;i<16;i++) {
      if(!integerToken(a)||((mask&(1U<<i)) ? (a<90-span||a>90+span) : a!=-1)) { haltPWM(); return; }
      if((mask&(1U<<i)) && target[i]!=a) changed=true;
      target[i]=a;
    }
    if(strtok(NULL," ")) { haltPWM(); return; }
    lastFrame=millis();
    if(changed) lastChange=lastFrame;
    Serial.println(F("OK"));
    return;
  }
  haltPWM();
}
void setup() {
  initBoard();
  set_sleep_mode(SLEEP_MODE_IDLE); // retain the UART and timer interrupts
}
void loop() {
  if(testing) runTest();
  if(armed && (millis()-lastFrame>=400 || millis()-lastChange>=IDLE_MS)) haltPWM();
  if(!healthy && millis()-lastTick>=100) { lastTick=millis(); off(); }
  if(armed && millis()-lastTick>=20) {
    lastTick=millis();
    for(int i=0;i<16;i++) if(mask&(1U<<i)) {
      current[i]+=constrain(target[i]-current[i],-2,2);
      if(!pulse(i,current[i])) { haltPWM(); break; }
    }
  }
  if(Serial.available()) {
    char c=Serial.read();
    if(c=='\n') {
      buf[used]=0;
      if(!overflowed) command(); else haltPWM();
      used=0;
      overflowed=false;
    } else if(c!='\r') {
      if(used<sizeof(buf)-1 && c>=32 && c<127) buf[used++]=c;
      else overflowed=true;
    }
  } else if(!armed && !testing && healthy && sleeping) {
    sleep_mode();
  }
}
