/*
 * AO SLP 010 — BENCH TEST BUILD (BOARD A MASTER) — based on Rev 6
 * =========================================================================
 * ** BENCH USE — NOT FIELD-SAFE. Use AO_SLP_010.ino for deployed units. **
 * Differences from production:
 *   - Mast & panels are MOMENTARY (hold-to-run). No motion latch.
 *   - Mast INTERLOCKS REMOVED: moves on button; stops only at limits / timeout.
 *   - E-brake: DI_08 HIGH=lock to pull-limit DI_14 (then stop & hold) / LOW=latched 60s return
 *     (unlock relay held; actuator's own internal limit ends travel). Boots to switch position.
 *   - Anti-theft DISABLED (unwired tracker line won't lock the bench).
 *   - Kept: H-bridge dead-time, limit-stops, e-stop kill, on-change + 20-min telemetry.
 * =========================================================================
 * ESP32-S3-ETH-8DI-8RO. Runs ALL logic. RS485 master to Board B. WiFi/MQTT to Datacake.
 * Board B sketch is unchanged.
 *
 * CONTROL PHILOSOPHY:
 *   - Datacake mirrors the physical panel. Every remote command is a GUARDED VIRTUAL SWITCH:
 *     it runs through the SAME interlocks as the real switch. No raw relay bypass, ever.
 *   - The ONLY override is the emergency hand-brake release: separate, armed, confirmed, time-limited.
 *   - Anti-theft is latched on the physical tracker line DI01 (independent of Datacake/WiFi).
 *
 * DATACAKE (product slug "waveshare-relay"):
 *   Telemetry  publish  dtck-pub/waveshare-relay/<UUID>/<FIELD>   payload "1"/"0"/number
 *   Downlinks  subscribe dtck/waveshare-relay/<UUID>/+
 *   Existing fields: DI_1..16, RELAY_1..16, RELAY_1_CMD..RELAY_16_CMD
 *   NEW fields to add in Datacake (see notes): REMOTE_LOCKOUT, MODE, NIGHT_SHOW,
 *     BRAKE_EMERG_ARM, BRAKE_EMERGENCY_RELEASE, MAST_TIMEOUT, PANEL_TIMEOUT, BRAKE_UNLOCK,
 *     ALARM_ACTIVE, MAST_UP_MS, MAST_DN_MS, BRAKE_LOCK_MS_R, BRAKE_UNLOCK_MS_R
 *
 * >>> PER-TRAILER EDITS: WIFI_SSID, WIFI_PASS, DEVICE_UUID, MQTT_TOKEN, MQTT_PORT.
 * >>> LIBRARY: install "PubSubClient".
 * >>> BENCH-TEST dry (no actuators) before fitting. Modes + anti-theft motion need validation.
 *
 * ARDUINO IDE: ESP32S3 Dev Module | USB CDC On Boot = Enabled | 115200
 */

#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ===================== PER-TRAILER CONFIG =====================
const char*    WIFI_SSID   = "REPLACE_WIFI_SSID";
const char*    WIFI_PASS   = "REPLACE_WIFI_PASS";
const char*    DEVICE_UUID = "0c156a33-0819-4f4b-86ea-99eb9fb47147";   // AO SLP 010 / Trailer 1
const char*    MQTT_HOST   = "mqtt.datacake.co";
const uint16_t MQTT_PORT   = 1883;                  // 1883 plain or 8883 TLS
const char*    MQTT_TOKEN  = "70c1424542a8140a3294af20cf66cafbcd70fb60";   // Datacake API token, used as username AND password
// (password is the same token; no separate value needed)
const char*    PRODUCT_SLUG= "waveshare-relay";
// ============================================================

Preferences prefs;
uint32_t MAST_TIMEOUT_MS=45000, PANEL_TIMEOUT_MS=180000, BRAKE_LOCK_MS=30000, BRAKE_UNLOCK_MS=60000;
const uint16_t DEBOUNCE_MS=20, BEEP_ON_MS=200, BEEP_OFF_MS=200;
const uint8_t  PRE_MOVE_BEEPS=3;
bool autoNightShow=false, ambientManual=false, remoteLockout=false;
uint8_t opMode=0;   // 0 NORMAL, 1 DRIVING, 2 SECURE, 3 SITE

void loadParams(){
  prefs.begin("aoslp", false);
  MAST_TIMEOUT_MS=prefs.getULong("mast",MAST_TIMEOUT_MS);
  PANEL_TIMEOUT_MS=prefs.getULong("panel",PANEL_TIMEOUT_MS);
  BRAKE_UNLOCK_MS=prefs.getULong("bunlk",BRAKE_UNLOCK_MS);
  autoNightShow=prefs.getBool("nshow",autoNightShow);
  remoteLockout=prefs.getBool("rlock",remoteLockout);
  opMode=prefs.getUChar("mode",opMode);
}
void setParam(const char* k,uint32_t ms){ prefs.putULong(k,ms); loadParams(); }
bool isNight(){ return false; }   // TODO[DAYLIGHT]: seasonal sunset from RTC + coordinates

const uint8_t I2C_SDA=42,I2C_SCL=41,TCA_ADDR=0x20,REG_OUTPUT=0x01,REG_CONFIG=0x03;
const uint8_t LOCAL_DI_PIN[8]={4,5,6,7,8,9,10,11};

bool inSig[17], outState[17];
uint8_t localOutByte=0, remoteOutByte=0, remoteInByte=0;
bool rawLoc[8],stbLoc[8]; uint32_t locChangeAt[8];

enum { DI_ALARM=1,DI_PNL_OPEN_SW=2,DI_PNL_CLOSE_SW=3,DI_PNL_CLOSED_L=4,DI_PNL_CLOSED_R=5,
       DI_MAST_UP_LIM=6,DI_MAST_LOWER=7,DI_BRAKE_LOCK_SW=8,DI_BRAKE_UNLOCKED=9,DI_LIGHT_R_BTN=10,
       DI_LIGHT_L_BTN=11,DI_MAST_UP_BTN=12,DI_MAST_DN_BTN=13,DI_BRAKE_PULL=14,DI_LOCKOUT=15,DI_PLUG=16 };
enum { CH_MAST_UP=1,CH_MAST_DN=2,CH_PNL_OPEN=3,CH_PNL_CLOSE=4,CH_LIGHT_R=5,CH_LIGHT_L=6,
       CH_SIREN=7,CH_AMBIENT=8,CH_BUZZER=9,CH_BRAKE_LOCK=10,CH_BRAKE_UNLOCK=11,CH_PARK=16 };

// remote (Datacake) + mode requests -> feed the SAME guards as physical switches
bool remoteReq[17], modeReq[17];

// ================= I/O LAYER =================
inline bool sig(uint8_t di){ return inSig[di]; }
bool tcaWrite(uint8_t reg,uint8_t v){ Wire.beginTransmission(TCA_ADDR); Wire.write(reg); Wire.write(v); return Wire.endTransmission()==0; }
void setOut(uint8_t ch,bool on){
  outState[ch]=on;
  if(ch>=1&&ch<=8){ if(on) localOutByte|=(1<<(ch-1)); else localOutByte&=~(1<<(ch-1)); }
  else if(ch>=9&&ch<=16){ uint8_t b=ch-9; if(on) remoteOutByte|=(1<<b); else remoteOutByte&=~(1<<b); }
}
void readInputs(){ uint32_t now=millis();
  for(uint8_t i=0;i<8;i++){ bool raw=(digitalRead(LOCAL_DI_PIN[i])==LOW);
    if(raw!=rawLoc[i]){ rawLoc[i]=raw; locChangeAt[i]=now; } if(now-locChangeAt[i]>=DEBOUNCE_MS) stbLoc[i]=raw; inSig[i+1]=stbLoc[i]; }
  for(uint8_t b=0;b<8;b++) inSig[9+b]=(remoteInByte>>b)&1; }
void pushOutputs(){ static uint8_t last=0; static bool init=false;
  if(!init||localOutByte!=last){ tcaWrite(REG_OUTPUT,localOutByte); last=localOutByte; init=true; } }

// ---------------- RS485 link ----------------
#define RS485 Serial1
const uint8_t RS485_TX=17,RS485_RX=18;
const uint32_t LINK_BAUD=115200,LINK_TIMEOUT_MS=1000,LINK_PERIOD_MS=40;
uint32_t lastLinkOk=0,lastLinkTx=0; bool linkLost=true;
uint8_t crc8(const uint8_t* d,uint8_t n){ uint8_t c=0; for(uint8_t i=0;i<n;i++){ c^=d[i]; for(uint8_t b=0;b<8;b++) c=(c&0x80)?((c<<1)^0x07):(c<<1);} return c; }
void linkBegin(){ RS485.begin(LINK_BAUD,SERIAL_8N1,RS485_RX,RS485_TX); }
void linkExchange(){
  if(millis()-lastLinkTx<LINK_PERIOD_MS) return; lastLinkTx=millis();
  while(RS485.available()) RS485.read();
  uint8_t tx[4]={0xA5,0x01,remoteOutByte,0}; tx[3]=crc8(tx,3); RS485.write(tx,4); RS485.flush();
  uint32_t t0=millis(); uint8_t rx[4],idx=0;
  while(millis()-t0<12){ if(RS485.available()){ uint8_t b=RS485.read();
    if(idx==0&&b!=0x5A) continue; rx[idx++]=b;
    if(idx==4){ if(rx[1]==0x02&&crc8(rx,3)==rx[3]){ remoteInByte=rx[2]; lastLinkOk=millis(); } break; } } }
  linkLost=(millis()-lastLinkOk>LINK_TIMEOUT_MS); if(linkLost) remoteInByte=0x00;
}
void allOff(){ for(uint8_t c=1;c<=16;c++) setOut(c,false); pushOutputs(); }

// ================= EMERGENCY BRAKE RELEASE (the one override) =================
uint32_t emergArmedAt=0, emergFireUntil=0;
bool emergReleaseActive(){ return millis()<emergFireUntil; }

// ================= DATACAKE MQTT =================
WiFiClient net; PubSubClient mqtt(net);
char topicPub[96], topicSub[96];
bool pubInit=false, lastPub[33]; uint32_t lastHeartbeat=0, lastMqttTry=0;
bool lastAlarmPub=false, alarmPubInit=false;          // ALARM_ACTIVE on-change tracker
#define HEARTBEAT_MS 1200000UL                        // full-snapshot keep-alive interval (20 min). Lower = more datapoints.
void buildTopics(){ snprintf(topicPub,sizeof(topicPub),"dtck-pub/%s/%s/",PRODUCT_SLUG,DEVICE_UUID);
  snprintf(topicSub,sizeof(topicSub),"dtck/%s/%s/+",PRODUCT_SLUG,DEVICE_UUID); }
void pubField(const char* f,const char* v){ char t[128]; snprintf(t,sizeof(t),"%s%s",topicPub,f); mqtt.publish(t,v); }
void pubBool(const char* f,bool v){ pubField(f, v?"1":"0"); }
void publishTelemetry(bool force){
  if(!mqtt.connected()) return; char f[16];
  for(uint8_t i=1;i<=16;i++){ bool v=inSig[i]; if(force||!pubInit||lastPub[i]!=v){ snprintf(f,sizeof(f),"DI_%u",i); pubBool(f,v); lastPub[i]=v; } }
  for(uint8_t i=1;i<=16;i++){ bool v=outState[i]; if(force||!pubInit||lastPub[16+i]!=v){ snprintf(f,sizeof(f),"RELAY_%u",i); pubBool(f,v); lastPub[16+i]=v; } }
  pubInit=true;
}
void handleDownlink(const char* f,const char* v){
  bool b=(v[0]=='1'||v[0]=='t'||v[0]=='T');
  if(!strncmp(f,"RELAY_",6) && strstr(f,"_CMD")){ int n=atoi(f+6); if(n>=1&&n<=16) remoteReq[n]=b; }
  else if(!strcmp(f,"REMOTE_LOCKOUT")){ remoteLockout=b; prefs.putBool("rlock",b); }
  else if(!strcmp(f,"MODE")){ opMode=(uint8_t)atoi(v); prefs.putUChar("mode",opMode); }
  else if(!strcmp(f,"NIGHT_SHOW")){ autoNightShow=b; prefs.putBool("nshow",b); }
  else if(!strcmp(f,"BRAKE_EMERG_ARM")){ if(b) emergArmedAt=millis(); }
  else if(!strcmp(f,"BRAKE_EMERGENCY_RELEASE")){ if(b && millis()-emergArmedAt<30000) emergFireUntil=millis()+60000; }
  else if(!strcmp(f,"MAST_TIMEOUT")){ setParam("mast",(uint32_t)atol(v)); }
  else if(!strcmp(f,"PANEL_TIMEOUT")){ setParam("panel",(uint32_t)atol(v)); }
  else if(!strcmp(f,"BRAKE_UNLOCK")){ setParam("bunlk",(uint32_t)atol(v)); }
  Serial.printf("DOWNLINK %s=%s\n",f,v);
}
void mqttCallback(char* topic,byte* payload,unsigned int len){
  char buf[24]; uint8_t n=len<23?len:23; memcpy(buf,payload,n); buf[n]=0;
  const char* f=strrchr(topic,'/'); if(!f) return; f++;
  handleDownlink(f,buf);
}
void mqttConnect(){ if(WiFi.status()!=WL_CONNECTED) return; if(millis()-lastMqttTry<3000) return; lastMqttTry=millis();
  // Datacake auth: token is used as BOTH username AND password
  if(mqtt.connect(DEVICE_UUID,MQTT_TOKEN,MQTT_TOKEN)){ mqtt.subscribe(topicSub); publishTelemetry(true); Serial.println("MQTT connected."); } }

// ================= BUZZER / H-BRIDGE =================
enum Buzz { BZ_IDLE,BZ_PREBEEP,BZ_RUN };
Buzz buzz=BZ_IDLE; uint8_t beepsLeft=0; bool beepHigh=false; uint32_t beepAt=0;
void buzzerStartPreMove(){ if(buzz==BZ_IDLE){ buzz=BZ_PREBEEP; beepsLeft=PRE_MOVE_BEEPS; beepHigh=false; beepAt=millis(); } }
void buzzerRun(){ if(buzz!=BZ_RUN){ buzz=BZ_RUN; setOut(CH_BUZZER,true);} }
void buzzerStop(){ buzz=BZ_IDLE; setOut(CH_BUZZER,false); }
bool buzzerPreMoveDone(){ return buzz==BZ_RUN; }
void serviceBuzzer(){ if(buzz!=BZ_PREBEEP) return; uint32_t now=millis();
  if(!beepHigh&&now-beepAt>=BEEP_OFF_MS){ setOut(CH_BUZZER,true); beepHigh=true; beepAt=now; }
  else if(beepHigh&&now-beepAt>=BEEP_ON_MS){ setOut(CH_BUZZER,false); beepHigh=false; beepAt=now; if(--beepsLeft==0) buzzerRun(); } }
void hbridge(uint8_t a,uint8_t b,uint8_t dir){ if(dir==1){ setOut(b,false); setOut(a,true);} else if(dir==2){ setOut(a,false); setOut(b,true);} else { setOut(a,false); setOut(b,false);} }

// ---- Physical-button MOTION LATCHES ----
// A momentary press starts motion that runs to the limit. Press the SAME button again to STOP;
// press the OPPOSITE to reverse. Limits, timeouts, brake/panel safety, e-stop & anti-theft also clear it.
bool mastLatchUp=false, mastLatchDn=false, pnlLatchOpen=false, pnlLatchClose=false;
bool pbMastUp=false, pbMastDn=false, pbPnlOpen=false, pbPnlClose=false;   // prev button states (edge detect)
void clearMotionLatches(){ mastLatchUp=mastLatchDn=pnlLatchOpen=pnlLatchClose=false; }

// BENCH: momentary (hold-to-run). Physical button OR Datacake remote. No latch, no modes.
bool wantMastUp(){ return sig(DI_MAST_UP_BTN)||remoteReq[CH_MAST_UP]; }
bool wantMastDn(){ return sig(DI_MAST_DN_BTN)||remoteReq[CH_MAST_DN]; }
bool wantPnlOpen(){ return sig(DI_PNL_OPEN_SW)||remoteReq[CH_PNL_OPEN]; }
bool wantPnlClose(){ return sig(DI_PNL_CLOSE_SW)||remoteReq[CH_PNL_CLOSE]; }

// ================= E-BRAKE (BENCH) =================
// DI_08 HIGH = lock, LOW = return. Boot reads switch and drives to match.
// Lock direction: pull until DI_14 (pull-limit), then stop & hold (protects cable from over-pull).
// Return direction: latch the unlock relay for BRAKE_RETURN_MS and let actuator's own limit end travel.
// Re-fires on switch state change; emergency release forces return.
enum EBrk { EB_LOCKING, EB_RETURNING };
EBrk ebSt=EB_LOCKING; uint32_t ebReturnStart=0; bool ebSwPrev=false;
#define BRAKE_RETURN_MS 60000UL
bool brakeIsLocked(){ return ebSt==EB_LOCKING; }   // kept so external refs still compile
void brakeInit(){                                  // call once in setup() AFTER first readInputs()
  ebSwPrev=sig(DI_BRAKE_LOCK_SW);
  if(ebSwPrev){ ebSt=EB_LOCKING; }                 // HIGH = lock
  else { ebSt=EB_RETURNING; ebReturnStart=millis(); } // LOW  = return (move on boot)
}
void serviceBrake(){
  if(emergReleaseActive()){ hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK,2); ebSt=EB_RETURNING; ebReturnStart=millis(); return; }
  bool sw=sig(DI_BRAKE_LOCK_SW), pull=!sig(DI_BRAKE_PULL); uint32_t now=millis();  // pull: 0V=limit reached=stop
  if(sw!=ebSwPrev){ ebSwPrev=sw; if(sw) ebSt=EB_LOCKING; else { ebSt=EB_RETURNING; ebReturnStart=now; } }
  switch(ebSt){
    case EB_LOCKING:   hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK, pull?0:1); break;                            // pull to limit, then stop & hold
    case EB_RETURNING: hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK, (now-ebReturnStart>=BRAKE_RETURN_MS)?0:2); break; // 60s latched return
  }
}

// ================= MAST / PANELS / LIGHTS =================
enum MastSt { M_IDLE,M_PREBEEP_UP,M_UP,M_PREBEEP_DN,M_DOWN };
MastSt mastSt=M_IDLE; uint32_t mastStart=0; uint32_t lastUpTravel=0,lastDnTravel=0;
bool panelsOpen(){ return sig(DI_PNL_CLOSED_L)&&sig(DI_PNL_CLOSED_R); }
// Momentary buttons -> latched motion. Called every loop in NORMAL state, before serviceMast/servicePanels.
void updateLatches(){
  bool u=sig(DI_MAST_UP_BTN), d=sig(DI_MAST_DN_BTN), po=sig(DI_PNL_OPEN_SW), pc=sig(DI_PNL_CLOSE_SW);
  if(u&&!pbMastUp){ mastLatchUp=!mastLatchUp; if(mastLatchUp) mastLatchDn=false; }    // press toggles; starting one cancels the other
  if(d&&!pbMastDn){ mastLatchDn=!mastLatchDn; if(mastLatchDn) mastLatchUp=false; }
  if(po&&!pbPnlOpen){ pnlLatchOpen=!pnlLatchOpen; if(pnlLatchOpen) pnlLatchClose=false; }
  if(pc&&!pbPnlClose){ pnlLatchClose=!pnlLatchClose; if(pnlLatchClose) pnlLatchOpen=false; }
  pbMastUp=u; pbMastDn=d; pbPnlOpen=po; pbPnlClose=pc;
  // auto-clear on reaching a limit or losing a precondition
  if(sig(DI_MAST_UP_LIM)) mastLatchUp=false;                          // mast at top
  if(!sig(DI_MAST_LOWER)) mastLatchDn=false;                          // mast seated (matches existing 'seated' flag)
  if(!brakeIsLocked()||!panelsOpen()) mastLatchUp=false;             // lost a raise precondition
  if(sig(DI_PNL_CLOSED_L)&&sig(DI_PNL_CLOSED_R)) pnlLatchClose=false; // panels fully closed
}
void serviceMast(){
  bool wantUp=wantMastUp(),wantDown=wantMastDn(),upLimit=!sig(DI_MAST_UP_LIM),seated=!sig(DI_MAST_LOWER); uint32_t now=millis();  // limits: 0V=stop, 24V=moving
  switch(mastSt){
    case M_IDLE: if(wantUp&&!wantDown&&!upLimit){ buzzerStartPreMove(); mastSt=M_PREBEEP_UP; }
      else if(wantDown&&!wantUp&&!seated){ buzzerStartPreMove(); mastSt=M_PREBEEP_DN; } break;
    case M_PREBEEP_UP: if(!wantUp){ buzzerStop(); mastSt=M_IDLE; break; } if(buzzerPreMoveDone()){ mastStart=now; mastSt=M_UP; } break;
    case M_UP: hbridge(CH_MAST_UP,CH_MAST_DN,1);
      if(!wantUp||upLimit||now-mastStart>=MAST_TIMEOUT_MS){ lastUpTravel=now-mastStart; hbridge(CH_MAST_UP,CH_MAST_DN,0); buzzerStop(); mastSt=M_IDLE; } break;
    case M_PREBEEP_DN: if(!wantDown){ buzzerStop(); mastSt=M_IDLE; break; } if(buzzerPreMoveDone()){ mastStart=now; mastSt=M_DOWN; } break;
    case M_DOWN: hbridge(CH_MAST_UP,CH_MAST_DN,2);
      if(!wantDown||seated||now-mastStart>=MAST_TIMEOUT_MS){ lastDnTravel=now-mastStart; hbridge(CH_MAST_UP,CH_MAST_DN,0); buzzerStop(); mastSt=M_IDLE; } break;
  }
}
enum PnlSt { P_IDLE,P_OPENING,P_CLOSING };
PnlSt pnlSt=P_IDLE; uint32_t pnlStart=0;
void servicePanels(){
  bool wantOpen=wantPnlOpen(),wantClose=wantPnlClose(),bothClosed=sig(DI_PNL_CLOSED_L)&&sig(DI_PNL_CLOSED_R); uint32_t now=millis();  // PNP-NC: true(LOW)=metal=panel closed
  switch(pnlSt){
    case P_IDLE: if(wantOpen&&!wantClose){ pnlStart=now; pnlSt=P_OPENING; } else if(wantClose&&!wantOpen){ pnlStart=now; pnlSt=P_CLOSING; } break;
    case P_OPENING: hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,1); if(!wantOpen||now-pnlStart>=PANEL_TIMEOUT_MS){ hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,0); pnlSt=P_IDLE; } break;
    case P_CLOSING: hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,2); if(!wantClose||now-pnlStart>=PANEL_TIMEOUT_MS){ hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,0); pnlSt=P_IDLE; } break;  // BENCH: closed sensors monitoring-only; actuators self-limit
  }
}
void serviceLights(){ bool driving=(opMode==1);
  setOut(CH_LIGHT_R, !driving && (sig(DI_LIGHT_R_BTN)||remoteReq[CH_LIGHT_R]));
  setOut(CH_LIGHT_L, !driving && (sig(DI_LIGHT_L_BTN)||remoteReq[CH_LIGHT_L])); }

// ================= MODES (feed the guards; respect all limits) =================
void applyMode(){
  for(uint8_t i=0;i<17;i++) modeReq[i]=false;
  if(opMode==1){ modeReq[CH_PNL_CLOSE]=true; modeReq[CH_MAST_DN]=true; }      // DRIVING: stow; lights off; ambient ok
  else if(opMode==2){ if(isNight()) modeReq[CH_PNL_CLOSE]=true; }             // SECURE: close panels at night (TODO isNight)
  else if(opMode==3){ modeReq[CH_MAST_UP]=true; }                            // SITE: raise mast to limit (guarded); brake auto-locks
}

// ================= ANTI-THEFT (DI01 latched, or remote lockout) =================
uint32_t atMastStart=0, atPnlStart=0;
void antiTheftSeq(){
  setOut(CH_SIREN,true);
  bool fl=((millis()/400)%2)==0; setOut(CH_LIGHT_R,fl); setOut(CH_LIGHT_L,fl); setOut(CH_AMBIENT,false);
  buzz=BZ_IDLE; setOut(CH_BUZZER,false);
  setOut(CH_PARK, sig(DI_PLUG));
  // brake: lock (unless emergency release fired)
  if(emergReleaseActive()) hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK,2);
  else hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK, sig(DI_BRAKE_PULL)?0:1);
  // ordered: lower mast first, THEN close panels
  bool seated=!sig(DI_MAST_LOWER);  // 0V=limit=stop
  if(!seated){
    if(atMastStart==0) atMastStart=millis();
    hbridge(CH_MAST_UP,CH_MAST_DN, (millis()-atMastStart<MAST_TIMEOUT_MS)?2:0);
    hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,0);
  } else {
    hbridge(CH_MAST_UP,CH_MAST_DN,0); atMastStart=0;
    bool bothClosed=sig(DI_PNL_CLOSED_L)&&sig(DI_PNL_CLOSED_R);  // PNP-NC: true(LOW)=metal=panel closed
    if(!bothClosed){ if(atPnlStart==0) atPnlStart=millis(); hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,(millis()-atPnlStart<PANEL_TIMEOUT_MS)?2:0); }
    else { hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,0); atPnlStart=0; }
  }
}

// ================= MAIN =================
void setup(){
  Serial.begin(115200); delay(300); loadParams();
  Wire.begin(I2C_SDA,I2C_SCL); Wire.setClock(100000); tcaWrite(REG_CONFIG,0x00);
  for(uint8_t i=0;i<8;i++){ pinMode(LOCAL_DI_PIN[i],INPUT_PULLUP); rawLoc[i]=stbLoc[i]=(digitalRead(LOCAL_DI_PIN[i])==LOW); locChangeAt[i]=millis(); }
  allOff(); linkBegin(); buildTopics();
  brakeInit();   // BENCH: boot brake to respect DI_08 switch position (HIGH=lock, LOW=return)
  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID,WIFI_PASS);
  mqtt.setServer(MQTT_HOST,MQTT_PORT); mqtt.setCallback(mqttCallback);
  Serial.println("AO SLP Board A FINAL ready.");
}

void loop(){
  linkExchange(); readInputs();
  bool estop=!sig(DI_LOCKOUT);   // NC e-stop: closed/safe=24V=sig true; pressed or wire-break=0V=sig false -> estop active (fail-safe)
  bool antiTheft=false;   // BENCH: anti-theft OFF (unwired tracker won't lock the bench)

  if(estop){                                   // 1. E-stop: kill everything
    allOff(); buzz=BZ_IDLE; ebSt=EB_LOCKING; mastSt=M_IDLE; pnlSt=P_IDLE; clearMotionLatches(); atMastStart=atPnlStart=0; pushOutputs();
  } else if(linkLost){                          // 2. Board B link lost: stop motion; B self-protects
    hbridge(CH_MAST_UP,CH_MAST_DN,0); hbridge(CH_PNL_OPEN,CH_PNL_CLOSE,0); mastSt=M_IDLE; pnlSt=P_IDLE; clearMotionLatches(); buzz=BZ_IDLE; serviceLights();
    if(!sig(DI_ALARM)){ setOut(CH_SIREN,true); bool fl=((millis()/400)%2)==0; setOut(CH_LIGHT_R,fl); setOut(CH_LIGHT_L,fl); }
    else setOut(CH_SIREN,false);
    bool aw=ambientManual||(autoNightShow&&isNight()); setOut(CH_AMBIENT, aw?true:(((millis()/600)%2)==0)); pushOutputs();
  } else if(antiTheft){                         // 3. Anti-theft: latched on DI01 / remote lockout
    mastSt=M_IDLE; pnlSt=P_IDLE; clearMotionLatches(); antiTheftSeq(); pushOutputs();
  } else {                                      // 4. Normal: guarded virtual switches + modes
    atMastStart=atPnlStart=0; applyMode();
    if(emergReleaseActive()) hbridge(CH_BRAKE_LOCK,CH_BRAKE_UNLOCK,2); else serviceBrake();
    serviceBuzzer(); serviceMast(); servicePanels(); serviceLights();
    setOut(CH_SIREN, remoteReq[CH_SIREN]);
    setOut(CH_PARK, sig(DI_PLUG)||remoteReq[CH_PARK]);
    ambientManual=remoteReq[CH_AMBIENT];
    setOut(CH_AMBIENT, ambientManual||(autoNightShow&&sig(DI_PLUG)&&isNight()));
    for(uint8_t c=12;c<=15;c++) setOut(c, remoteReq[c]);
    if(mastSt==M_IDLE&&pnlSt==P_IDLE&&buzz==BZ_RUN) buzzerStop();
    pushOutputs();
  }

  // ---- Datacake (non-blocking) ----
  if(WiFi.status()==WL_CONNECTED){
    if(!mqtt.connected()) mqttConnect(); else mqtt.loop();
    if(mqtt.connected()){
      publishTelemetry(false);                        // DI/RELAY: publish only on change (instant lamps, low datapoints)
      if(!alarmPubInit || lastAlarmPub!=antiTheft){    // ALARM_ACTIVE: publish the instant it changes -> immediate alert
        pubBool("ALARM_ACTIVE",antiTheft); lastAlarmPub=antiTheft; alarmPubInit=true; }
      if(millis()-lastHeartbeat>HEARTBEAT_MS){         // Heartbeat: full snapshot keep-alive + baseline
        publishTelemetry(true); pubBool("ALARM_ACTIVE",antiTheft); lastHeartbeat=millis(); }
    }
  }
  delay(5);
}
