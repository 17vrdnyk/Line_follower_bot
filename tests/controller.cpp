// Exercise the same controller, command parser and sketch used on the Uno.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <iomanip>
#include "../LineFollower/Controller.h"
#include "../LineFollower/Tuning.h"

// Minimal host doubles for Arduino GPIO, UART and clock.
enum { LOW, HIGH, INPUT, OUTPUT, A1=15, A2, A3, A4 };
#define F(x) x
uint32_t simulatedTime;
int pins[20], pwmValue[20];
uint32_t millis() { return simulatedTime; }
void pinMode(int, int) {}
void digitalWrite(int p, int v) { pins[p]=v; }
int digitalRead(int p) { return pins[p]; }
void analogWrite(int p,int v) { assert(v>=0 && v<=255); pwmValue[p]=v; }
struct Port {
  std::string in;
  std::ostringstream out;
  int space=63;
  void begin(int baud) { assert(baud==9600); }
  int available() { return in.size(); }
  int availableForWrite() { return space; }
  char read() { char c=in.front(); in.erase(0,1); return c; }
  void print(uint8_t n) { out << int(n); }
  void print(float n, int precision) { out << std::fixed << std::setprecision(precision) << n; }
  template<class T> void print(T x) { out << x; }
  template<class T> void println(T x) { print(x); out << "\r\n"; }
} Serial;
#include "../LineFollower/LineFollower.ino"

using namespace lfr;
const Settings standard = {35.96f,0.21f,9.074f,80};

void patterns(uint8_t width) {
  for (int m=0; m<(1<<width); ++m) {
    int reversed=0;
    for (int k=0;k<width;k++) reversed=(reversed<<1) | ((m>>k)&1);
    Controller a,b;
    Output x=a.step(10,m,width,standard), y=b.step(10,reversed,width,standard);
    assert(std::abs(x.error)<=10 && x.error==-y.error);
    assert(std::abs(x.left)<=255 && std::abs(x.right)<=255);
    assert(x.left==y.right && x.right==y.left);
    if (x.error>0) assert(x.left>x.right);
    if (x.error<0) assert(x.left<x.right);
    if (x.mode==TRACK && !x.error) assert(x.left==80 && x.right==80);
  }
}

void tracking() {
  Controller c;
  assert(c.step(0,0,8,standard).mode==WAIT);
  assert(c.step(10,255,8,standard).left==0);
  assert(c.step(20,24,8,standard).mode==TRACK);
  assert(c.step(25,16,8,standard).error==-1);
  assert(c.step(30,0,8,standard).mode==GAP);
  assert(c.step(149,0,8,standard).mode==GAP);
  Output left=c.step(150,0,8,standard);
  assert(left.mode==SEARCH && left.left<0 && left.right>0);
  assert(c.step(160,7,8,standard).mode==TRACK);
  assert(c.step(165,0,8,standard).mode==GAP);
  assert(c.step(285,0,8,standard).left>0);
  assert(c.step(934,0,8,standard).mode==SEARCH);
  Output lost=c.step(935,0,8,standard);
  assert(lost.mode==LOST && !lost.left && !lost.right);
  c.resetPid();
  assert(c.step(950,24,8,standard).mode==LOST);
  Controller d;
  d.step(1,4,5,standard);
  assert(d.step(2,0,5,standard).mode==GAP);
  assert(d.step(122,0,5,standard).mode==LOST);  // no known side
  Controller marker;
  marker.step(0,24,8,standard);
  assert(marker.step(5,255,8,standard).left==80);
  assert(marker.step(999,0xe0,8,standard).mode==TRACK);
  assert(marker.step(1000,255,8,standard).mode==CROSS);
  assert(marker.step(1999,255,8,standard).mode==CROSS);
  assert(marker.step(2000,255,8,standard).mode==FINISH);
  assert(marker.step(2005,24,8,standard).left==0);
  Controller wrap;
  const uint32_t t=UINT32_MAX-50;
  wrap.step(t-5,31,5,standard);
  wrap.step(t,8,5,standard);
  assert(wrap.step(t+5,0,5,standard).mode==GAP);
  assert(wrap.step(t+125,0,5,standard).mode==SEARCH);
}

void pid() {
  Controller c;
  Settings integralOnly={0,1,0,80};
  for (int i=1;i<=120;i++)
    assert(c.step(5*i,8,8,integralOnly).left==80+std::min(i,40));
  c.resetPid();
  assert(c.step(605,8,8,integralOnly).left==81);
  Settings sat={100,10,0,200};
  c.resetPid();
  for (int i=0;i<500;i++) assert(c.step(610+i*5,7,8,sat).left==255);
  Output center=c.step(3110,24,8,sat);
  assert(center.left==200 && center.right==200);
  Settings off={100,100,100,0};
  Output idle=c.step(3120,7,8,off);
  assert(!idle.left && !idle.right && idle.mode==IDLE);
  assert(c.step(3130,0,8,sat).mode==WAIT);
  Settings derivativeOnly={0,0,10,80};
  assert(c.step(3140,4,8,derivativeOnly).left==80);
  assert(c.step(3145,24,8,derivativeOnly).left<80);
}

void commands() {
  Settings s=standard;
  for (auto invalid : {"","P","P2,I0","P2,D1,I0,S8","P-1,I1,D1,S1",
       "P1.0001,I1,D1,S1","P101,I0,D1,S5","P1,I0,D1,S256","P1,I0,D1,S2.5",
       "P1,I0,Dnan,S10","P1,I0,D1,S2x","P1,I0,D,S2"}) {
    assert(!parse(invalid,s));
    assert(s.kp==standard.kp && s.base==80);
  }
  Receiver rx;
  uint32_t now=0;
  auto feed=[&](std::string line) {
    bool result=false;
    for (char ch:line) if (rx.feed(ch,++now,s)) result=true;
    return result;
  };
  assert(!feed("P1,I2,"));
  assert(feed("D3.125,S255\r\n") && s.kd==3.125f && s.base==255);
  assert(!feed("P3,I3,D3,"));
  now+=500;
  assert(!feed("S7\n") && s.base==255);
  assert(!feed(std::string(60,'X')+"P1,I1,D1,S1\n"));
  assert(feed("P0,I0,D0,S0\n") && s.base==0);
}

void hardwareLoop() {
  setup();
  auto tick=[](int mask) {
    for (int i=0;i<SENSOR_COUNT;i++)
      pins[sensors[i]]=(mask>>(SENSOR_COUNT-i-1))&1;
    simulatedTime+=5;
    loop();
  };
  tick(0);
  assert(!pwmValue[leftPWM] && !pwmValue[rightPWM]);
  Serial.in="P10,I0,";
  const int center=SENSOR_COUNT==8 ? 24 : 4;
  for (int i=0;i<9;i++) tick(center);
  assert(pwmValue[leftPWM]==startingSpeed && pwmValue[rightPWM]==startingSpeed);
  assert(pins[rightForward] && pins[leftForward] && !pins[leftReverse] && !pins[rightReverse]);
  assert(Serial.out.str().find(",TRACK\r\n")!=std::string::npos);
  Serial.in="D0,S50\n";
  tick(center);
  assert(Serial.out.str().find("CFG,10.000,0.000,0.000,50\r\n")!=std::string::npos);
  Serial.space=0;
  auto blockedSize=Serial.out.str().size();
  for (int i=0;i<20;i++) tick(1);
  assert(Serial.out.str().size()==blockedSize && pwmValue[leftPWM]>pwmValue[rightPWM]);
  Serial.in="P100,I0,D0,S50\n";
  tick(1); tick(1);
  assert(pins[rightReverse] && !pins[rightForward] && pwmValue[rightPWM]>0);
  Serial.space=63;
  for (int i=0;i<220;i++) tick((1<<SENSOR_COUNT)-1);
  assert(!pwmValue[leftPWM] && !pwmValue[rightPWM]);
  assert(Serial.out.str().find(",FINISH\r\n")!=std::string::npos);
}

int main() {
  patterns(SENSOR_COUNT);
  tracking();
  pid();
  commands();
  hardwareLoop();
  std::cout << SENSOR_COUNT << " sensors: " << (1<<SENSOR_COUNT)
            << " patterns, recovery, PID, UART and motor checks passed\n";
}
