// Checks GPIO10/11/12: floating, internal pull-up, internal pull-down readings, repeated.
#include <Arduino.h>
const int P[]={10,11,12};
void setup(){Serial.begin(115200);delay(1500);Serial.println("\n=== PIN TEST ===");}
void loop(){
  for(int p:P){
    pinMode(p,INPUT); delay(3); int f=digitalRead(p);
    pinMode(p,INPUT_PULLUP); delay(3); int u=digitalRead(p);
    pinMode(p,INPUT_PULLDOWN); delay(3); int d=digitalRead(p);
    pinMode(p,INPUT);
    const char*v = (u&&d)?"pulled HIGH externally (pull-up / module connected)":(!u&&!d)?"held LOW externally (shorted to GND or strong pull-down!)":(u&&!d)?"floating (nothing connected)":"??";
    Serial.printf("GPIO%-2d float=%d pullup=%d pulldown=%d -> %s\n",p,f,u,d,v);
  }
  Serial.println("---"); delay(2000);
}
