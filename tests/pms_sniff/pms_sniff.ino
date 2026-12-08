// Listens for PMS5003 bytes on GPIO1 and on GPIO2 (in case TXD/RXD are swapped); prints pin levels.
#include <Arduino.h>
void lv(int p){pinMode(p,INPUT_PULLUP);delay(3);int u=digitalRead(p);pinMode(p,INPUT_PULLDOWN);delay(3);int d=digitalRead(p);pinMode(p,INPUT);
  Serial.printf("  GPIO%d pullup=%d pulldown=%d -> %s\n",p,u,d,(u&&d)?"driven HIGH (UART idle = sensor TX connected)":(!u&&!d)?"held LOW (R2 still fitted / shorted to GND?)":"floating (nothing connected)");}
void listen(int rx){
  Serial2.begin(9600,SERIAL_8N1,rx,-1); delay(50); while(Serial2.available())Serial2.read();
  uint32_t t=millis(); int n=0,hdr=0; uint8_t prev=0; char first[100]=""; int fl=0;
  while(millis()-t<4000){while(Serial2.available()){uint8_t b=Serial2.read();n++;if(prev==0x42&&b==0x4D)hdr++;prev=b;if(fl<90)fl+=snprintf(first+fl,sizeof first-fl,"%02X ",b);}}
  Serial2.end();
  Serial.printf("  RX on GPIO%d: %d bytes in 4 s, %d frame headers (42 4D). first: %s\n",rx,n,hdr,first);
}
void setup(){Serial.begin(115200);delay(1500);Serial.println("\n=== PMS SNIFF ===");}
void loop(){lv(1);lv(2);listen(1);listen(2);Serial.println("---");}
