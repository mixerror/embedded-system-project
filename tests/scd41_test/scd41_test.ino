// SCD41 diagnostic: reinit, self test, single-shot measurements with raw words. No EEPROM writes.
#include <Arduino.h>
#include <Wire.h>
#define A 0x62
uint8_t crc8(const uint8_t *d, size_t n){uint8_t c=0xFF;for(size_t i=0;i<n;i++){c^=d[i];for(int b=0;b<8;b++)c=(c&0x80)?(uint8_t)((c<<1)^0x31):(uint8_t)(c<<1);}return c;}
bool cmd(uint16_t c){Wire.beginTransmission(A);Wire.write(c>>8);Wire.write(c&0xFF);return Wire.endTransmission()==0;}
bool rd(uint16_t c,uint16_t*w,int n,int ms){if(!cmd(c))return false;delay(ms);int len=n*3;if((int)Wire.requestFrom((int)A,len)!=len)return false;
  for(int i=0;i<n;i++){uint8_t b[3];for(int j=0;j<3;j++)b[j]=Wire.read();if(crc8(b,2)!=b[2]){Serial.printf("  CRC error word %d\n",i);return false;}w[i]=(b[0]<<8)|b[1];}return true;}
void setup(){
  Serial.begin(115200); delay(1500);
  Serial.println("\n=== SCD41 TEST ===");
  Wire.begin(8,9,100000);
  cmd(0x3F86); delay(500);
  Serial.printf("reinit: %s\n", cmd(0x3646)?"ok":"no ACK"); delay(50);
  uint16_t w[3];
  if(rd(0x3682,w,3,1)) Serial.printf("serial %04X%04X%04X\n",w[0],w[1],w[2]); else Serial.println("serial: no reply");
  if(rd(0x3639,w,1,10000)) Serial.printf("self test 0x%04X %s\n",w[0],w[0]?"FAIL":"PASS"); else Serial.println("self test: no reply");
  for(int i=1;i<=6;i++){
    if(!cmd(0x219D)){Serial.println("single shot: no ACK");continue;}
    delay(5100);
    if(rd(0xEC05,w,3,1)) Serial.printf("shot %d: raw %04X %04X %04X -> CO2 %u ppm, %.1f C, %.1f %%\n",i,w[0],w[1],w[2],w[0],-45+175.0f*w[1]/65535,100.0f*w[2]/65535);
    else Serial.printf("shot %d: read failed\n",i);
  }
  Serial.println("=== DONE ===");
}
void loop(){delay(1000);}
