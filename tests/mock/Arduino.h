#pragma once
#include <cstdint>
#include <cmath>
using std::isnan;
enum {LOW,HIGH,INPUT,OUTPUT,INPUT_PULLUP,RISING,CHANGE,A0=54,A1,A2,A3,A4,A5,A6,A7};
extern uint32_t ms;
extern void (*irq[128])();
extern int digital[128], adc[128];
inline uint32_t millis(){return ms;}
extern uint32_t usExtra;   // sub-millisecond part of the clock (arena sim echoes)
inline uint32_t micros(){return ms*1000+usExtra;}
inline void analogReadResolution(int){}
inline int analogRead(int pin){return adc[pin];}
inline int digitalRead(int pin){return digital[pin];}
inline void digitalWrite(int pin,int v){digital[pin]=v;}
extern int pwm[128];
inline void analogWrite(int pin,int value){pwm[pin]=value;}
inline void pinMode(int,int){}
inline int digitalPinToInterrupt(int pin){return pin;}
inline void attachInterrupt(int pin,void (*fn)(),int){irq[pin]=fn;}
inline void noInterrupts(){} inline void interrupts(){}
inline void delayMicroseconds(int){}
inline void watchdogEnable(int){} inline void watchdogReset(){}
struct Reset {int RSTC_SR;};
extern Reset* RSTC;
enum {RSTC_SR_RSTTYP_Msk=7,RSTC_SR_RSTTYP_Pos=0};
#ifdef MOCK_SERIAL_STDOUT
#include <cstdio>
// Arena simulation: Serial goes to stdout, formatted like the Arduino core.
struct Port {void begin(int){} int available(){return 0;} int read(){return -1;}
  void print(const char* s){fputs(s,stdout);} void print(char c){putchar(c);}
  void print(float v,int d=2){printf("%.*f",d,(double)v);} void print(double v,int d=2){printf("%.*f",d,v);}
  template<class T> void print(T v){printf("%ld",(long)v);}
  template<class... T> void println(T... v){print(v...); putchar('\n');}
  void println(){putchar('\n');}};
#else
struct Port {void begin(int){} int available(){return 0;} int read(){return -1;}
template<class... T> void print(T...){} template<class... T> void println(T...){}};
#endif
extern Port Serial;
