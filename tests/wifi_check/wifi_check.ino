#include <WiFi.h>
#include "secrets.h"
const char* st(int s){switch(s){case WL_IDLE_STATUS:return"IDLE";case WL_NO_SSID_AVAIL:return"NO_SSID_AVAIL (network not found)";case WL_CONNECTED:return"CONNECTED";case WL_CONNECT_FAILED:return"CONNECT_FAILED (wrong password?)";case WL_DISCONNECTED:return"DISCONNECTED";default:return"?";}}
void setup(){
  Serial.begin(115200); delay(1500);
  Serial.println("\n=== WIFI CHECK ===");
  WiFi.mode(WIFI_STA); WiFi.disconnect(); delay(100);
  int n=WiFi.scanNetworks(); Serial.printf("scan: %d networks (2.4 GHz only)\n",n);
  bool seen=false;
  for(int i=0;i<n;i++){bool me=WiFi.SSID(i)==WIFI_SSID; seen|=me;
    Serial.printf("  %s%-24s ch %2d  %4d dBm  auth %d\n",me?">>":"  ",WiFi.SSID(i).c_str(),WiFi.channel(i),WiFi.RSSI(i),WiFi.encryptionType(i));}
  Serial.printf("target \"%s\" %s\n",WIFI_SSID,seen?"FOUND":"NOT FOUND");
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info){ if(e==ARDUINO_EVENT_WIFI_STA_DISCONNECTED) Serial.printf("  disconnect reason %d\n",info.wifi_sta_disconnected.reason); });
  WiFi.begin(WIFI_SSID,WIFI_PASS);
  for(int i=0;i<20 && WiFi.status()!=WL_CONNECTED;i++) delay(500);
  Serial.printf("status: %s\n",st(WiFi.status()));
  if(WiFi.status()==WL_CONNECTED) Serial.printf("IP %s  RSSI %d\n",WiFi.localIP().toString().c_str(),WiFi.RSSI());
  Serial.println("=== DONE ===");
}
void loop(){delay(1000);}
