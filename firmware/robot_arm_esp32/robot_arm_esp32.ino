/*
  OmArm Zero - Wireless BENCH controller
  ESP32 original / D0WD-V3, PCA9685 0x40, 50 Hz
  Wi-Fi WebSocket port 81, Bluetooth Classic SPP, USB serial 115200.
  Keep the arm unloaded and supported. No calibrated position control yet.
  USB ARM enables timed remote tests; OFF disarms. No motion on boot.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <BluetoothSerial.h>
#include <ArduinoJson.h>
#include <esp_arduino_version.h>

const char* WIFI_SSID = "";       // Set both for existing 2.4 GHz Wi-Fi
const char* WIFI_PASSWORD = "";
const char* AP_SSID = "OmArmZero";
const char* AP_PASSWORD = "OmArmBench26"; // Change before use
const char* BT_NAME = "OmArmZero";

Adafruit_PWMServoDriver pwm(0x40);
WebSocketsServer ws(81);
BluetoothSerial SerialBT;
const uint8_t CH[] = {0,1,3,7,8,15};
const char* NAMES[] = {"MG996R","MG995","MG996R","SG90","SG90","SG90"};
constexpr uint8_t N = 6;
constexpr uint32_t HOLD_MS = 600;
constexpr uint32_t ARM_MS = 300000;
int values[N] = {90,90,90,90,90,90};
bool ready=false, armed=false, stopped=false, btReady=false, btWas=false, wifiReady=false;
uint32_t armedAt=0, pulseAt=0;
int active=-1;
enum Source { USB, WIFI, BT };
struct Line { char data[384]; size_t len=0; bool overflow=false; };
Line usbLine, btLine;
int testIndex=-1, testStep=0;
bool testAll=false;
const uint16_t testPulses[] = {1500,1400,1500,1600,1500};

int indexOf(int channel) {
  for (int i=0;i<N;i++) if (CH[i]==channel) return i;
  return -1;
}
void outputsOff() {
  if (ready) for (uint8_t ch=0;ch<16;ch++) pwm.setPWM(ch,0,4096);
  active=-1;
}
void disarm(bool latch=false) {
  outputsOff(); armed=false; testIndex=-1; testAll=false;
  if (latch) stopped=true;
}
void sendJson(JsonDocument& doc, Source src, uint8_t client=0, bool broadcast=false) {
  String out; serializeJson(doc,out);
  if (broadcast || src==USB) Serial.println(out);
  if (wifiReady && (broadcast || src==WIFI)) {
    if (broadcast) ws.broadcastTXT(out); else ws.sendTXT(client,out);
  }
  if (btReady && SerialBT.hasClient() && (broadcast || src==BT)) SerialBT.println(out);
}
void state(Source src=USB,uint8_t client=0,bool broadcast=false) {
  JsonDocument doc;
  doc["type"]="state"; doc["armed"]=armed; doc["stopped"]=stopped;
  doc["ready"]=ready; doc["mode"]="bench";
  JsonArray a=doc["angles"].to<JsonArray>();
  for (int i=0;i<N;i++) a.add(values[i]);
  sendJson(doc,src,client,broadcast);
}
void error(const char* msg,Source src,uint8_t client=0) {
  JsonDocument doc; doc["type"]="error";doc["message"]=msg;
  sendJson(doc,src,client);
}
bool canMove(Source src,uint8_t client=0) {
  if (!ready) {error("PCA9685 not ready.",src,client);return false;}
  if (!armed || stopped) {error("Disarmed. Type ARM in USB Serial Monitor after checking wiring.",src,client);return false;}
  return true;
}
bool pulse(int i,int us) {
  outputsOff();
  // setPWM returns nonzero on I2C failure. 50 Hz => 20,000 us period.
  uint16_t ticks=(uint32_t(us)*4096UL+10000UL)/20000UL;
  if (pwm.setPWM(CH[i],0,ticks)!=0) {
    disarm(true); Serial.println("I2C write failed: disarmed."); return false;
  }
  active=i; pulseAt=millis(); return true;
}
void startTest(int i,bool all) {
  testIndex=i; testStep=0; testAll=all;
  Serial.printf("Testing CH%u (%s)\n",CH[i],NAMES[i]);
  if (!pulse(i,testPulses[0])) return;
}
void tickMotion() {
  if (armed && millis()-armedAt>=ARM_MS) {disarm();state(USB,0,true);return;}
  if (active<0 || millis()-pulseAt<HOLD_MS) return;
  outputsOff();
  if (testIndex<0) return;
  if (++testStep<5) {pulse(testIndex,testPulses[testStep]);return;}
  Serial.printf("CH%u test complete. Output OFF.\n",CH[testIndex]);
  if (testAll && testIndex+1<N) startTest(testIndex+1,true);
  else {testIndex=-1;testAll=false;}
}

void handleJson(const char* data,size_t len,Source src,uint8_t client=0) {
  if (len==0 || len>383) {error("Command length invalid.",src,client);return;}
  JsonDocument doc;
  if (deserializeJson(doc,data,len)) {error("Invalid JSON.",src,client);return;}
  const char* type=doc["type"]|"";
  if (!strcmp(type,"getState")) {state(src,client);return;}
  if (!strcmp(type,"estop") || !strcmp(type,"stopSequence")) {
    disarm(!strcmp(type,"estop")); state(USB,0,true);
    JsonDocument ack;ack["type"]="estop";sendJson(ack,src,client,true);return;
  }
  if (!strcmp(type,"setAll")) {
    error("Bench mode: physical poses and automation disabled until servo calibration.",src,client);return;
  }
  if (strcmp(type,"setJoint")) {error("Unknown command.",src,client);return;}
  if (!canMove(src,client)) return;
  if (!doc["joint"].is<int>() || !doc["channel"].is<int>() || !doc["angle"].is<int>()) {
    error("Integer joint, channel and value required.",src,client);return;
  }
  int i=doc["joint"].as<int>()-1, a=doc["angle"].as<int>(), ch=doc["channel"].as<int>();
  if (i<0 || i>=N || ch!=CH[i] || a<0 || a>180) {
    error("Invalid joint, channel mapping or test value.",src,client);return;
  }
  if (testIndex>=0) {error("USB test running; wait or type OFF.",src,client);return;}
  // Slider is a nominal test value: 0..180 -> 1400..1600 us.
  // A continuous servo will rotate briefly, not reach an angle.
  int us=1400+(a*200+90)/180;
  if (!pulse(i,us)) {error("PWM write failed.",src,client);state(USB,0,true);return;}
  values[i]=a;
  Serial.printf("Wireless CH%d test value %d (%d us)\n",ch,a,us);
  JsonDocument ack;ack["type"]="joint";ack["joint"]=i+1;ack["angle"]=a;ack["pulseUs"]=us;
  sendJson(ack,src,client,true);
}
void wsEvent(uint8_t client,WStype_t type,uint8_t* payload,size_t length) {
  if (type==WStype_CONNECTED) state(WIFI,client);
  else if (type==WStype_TEXT) handleJson((const char*)payload,length,WIFI,client);
  else if (type==WStype_DISCONNECTED && armed) {disarm();state(USB,0,true);}
}
void usbCommand(char* text) {
  String s(text); s.trim();
  if (s.startsWith("{")) {handleJson(s.c_str(),s.length(),USB);return;}
  s.toUpperCase();
  if (s=="ARM") {
    if (!ready) {Serial.println("PCA9685 not ready.");return;}
    disarm(); stopped=false; armed=true; armedAt=millis();
    Serial.println("ARMED for 5 minutes. Unloaded bench tests only.");state(USB,0,true);return;
  }
  if (s=="OFF" || s=="DISARM") {disarm();state(USB,0,true);return;}
  if (s=="STATUS") {state();return;}
  if (s=="HELP") {Serial.println("ARM | OFF | STATUS | TEST 0/1/3/7/8/15 | TEST ALL | PULSE 7 1500");return;}
  int ch,us;char extra;
  if (s=="TEST ALL") {if(canMove(USB)) startTest(0,true);return;}
  if (sscanf(s.c_str(),"TEST %d %c",&ch,&extra)==1 && indexOf(ch)>=0) {
    if(canMove(USB)) startTest(indexOf(ch),false);return;
  }
  if (sscanf(s.c_str(),"PULSE %d %d %c",&ch,&us,&extra)==2 && indexOf(ch)>=0 && us>=1400 && us<=1600) {
    if(canMove(USB)) {testIndex=-1;testAll=false;pulse(indexOf(ch),us);}return;
  }
  Serial.println("Unknown command. Type HELP.");
}
void readLines(Stream& stream,Line& line,Source src) {
  int budget=384;
  while (stream.available() && budget-- > 0) {
    char c=(char)stream.read();
    if (c=='\r') continue;
    if (c=='\n') {
      if (line.overflow) error("Serial line too long.",src);
      else if (line.len) {
        line.data[line.len]=0;
        if(src==USB) usbCommand(line.data);else handleJson(line.data,line.len,src);
      }
      line.len=0;line.overflow=false;
    } else if (!line.overflow) {
      if (line.len<sizeof(line.data)-1) line.data[line.len++]=c;
      else line.overflow=true;
    }
  }
}
void setup() {
  Serial.begin(115200);
  Wire.begin(21,22,100000);
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission()==0 && pwm.begin()) {
    ready=true;outputsOff();pwm.setPWMFreq(50);delay(20);outputsOff();
    Serial.println("PCA9685 detected at 0x40. Outputs OFF.");
  } else Serial.println("PCA9685 not available; movement blocked.");
  if (strlen(WIFI_SSID)>0) {
    WiFi.mode(WIFI_STA);WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
    uint32_t start=millis();
    while(WiFi.status()!=WL_CONNECTED && millis()-start<12000) delay(100);
    if(WiFi.status()==WL_CONNECTED) {
      wifiReady=true; WiFi.setAutoReconnect(true);
      Serial.print("Wi-Fi LAN IP: ");Serial.println(WiFi.localIP());
    }
  }
  if (!wifiReady) {
    WiFi.disconnect();WiFi.mode(WIFI_AP);
    wifiReady=WiFi.softAP(AP_SSID,AP_PASSWORD);
    if(wifiReady) {Serial.print("Wi-Fi hotspot: ");Serial.println(AP_SSID);Serial.print("IP: ");Serial.println(WiFi.softAPIP());}
  }
  if(wifiReady) {ws.begin();ws.onEvent(wsEvent);Serial.println("WebSocket port: 81");}
  else Serial.println("Wi-Fi failed; use Bluetooth or USB.");
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  SerialBT.begin(BT_NAME);
  btReady=static_cast<bool>(SerialBT);
#else
  btReady=SerialBT.begin(BT_NAME);
#endif
  Serial.println(btReady?"Bluetooth Classic SPP: OmArmZero":"Bluetooth initialization failed.");
  Serial.println("DISARMED. Type HELP. Type ARM only when safe to test.");
}
void loop() {
  tickMotion();
  if(wifiReady) ws.loop();
  if(btReady) {
    bool now=SerialBT.hasClient();
    if(!now && btWas) {btLine=Line();disarm();state(USB,0,true);}
    btWas=now;
    if(now) readLines(SerialBT,btLine,BT);
  }
  readLines(Serial,usbLine,USB);
  delay(1);
}
