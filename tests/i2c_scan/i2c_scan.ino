// Gateway I2C scanner: idle pin levels + scan on 8/9, 10/11, and 10/11 swapped.
#include <Arduino.h>
#include <Wire.h>
void levels(int a,int b){
  pinMode(a,INPUT); pinMode(b,INPUT); delay(5);
  int fa=digitalRead(a), fb=digitalRead(b);
  pinMode(a,INPUT_PULLDOWN); pinMode(b,INPUT_PULLDOWN); delay(5);
  int da=digitalRead(a), db=digitalRead(b);
  pinMode(a,INPUT); pinMode(b,INPUT);
  Serial.printf("  idle GPIO%d=%d GPIO%d=%d (with weak pulldown: %d %d -> %s)\n",a,fa,b,fb,da,db,
                (da&&db)?"external pull-ups present":"pull-up missing on one/both lines");
}
void scan(int sda,int scl){
  Serial.printf("bus SDA=GPIO%d SCL=GPIO%d\n",sda,scl);
  levels(sda,scl);
  Wire1.begin(sda,scl,100000);
  int n=0;
  for(uint8_t a=1;a<127;a++){Wire1.beginTransmission(a); if(Wire1.endTransmission()==0){Serial.printf("  found 0x%02X%s\n",a,a==0x23?" (BH1750 ADDR=GND)":a==0x5C?" (BH1750 ADDR=HIGH)":(a==0x76||a==0x77)?" (BME280)":"");n++;}}
  if(!n) Serial.println("  nothing found");
  Wire1.end();
}
void setup(){
  Serial.begin(115200); delay(1500);
  Serial.println("\n=== GATEWAY I2C SCAN ===");
  scan(8,9); scan(10,11); scan(11,10);
  Serial.println("=== DONE ===");
}
void loop(){delay(1000);}
