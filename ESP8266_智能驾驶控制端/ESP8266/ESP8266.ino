#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WiFiUdp.h>
#include "controller_intent_protocol.h"

// ESP8266 Arduino 示例：AP 网页监管端 + ESP32-S3 UART 控制协议
// UART0: GPIO1(TX) / GPIO3(RX)，3.3 V TTL，460800 8N1，共地。
// 说明：本示例只生成协议控制帧，不直接驱动电机/舵机。

ESP8266WebServer server(80);
WiFiUDP controllerUdp;
const char* AP_SSID = "ESP8266-SMART-DRIVE";
const char* AP_PASS = "12345678";
const char* CAMERA_AP_SSID = "ESP32-CAM-VIDEO";
const char* CAMERA_AP_PASS = "12345678";
const char* FW_VERSION = "ESP8266-CTRL-CAM-20260729-STR05";
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GATEWAY(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);
const IPAddress CAMERA_STA_IP(192, 168, 8, 250);
const IPAddress CAMERA_GATEWAY(192, 168, 8, 1);
const IPAddress CAMERA_SUBNET(255, 255, 255, 0);
const uint8_t AP_CHANNEL = 6;
const uint32_t CAMERA_WIFI_START_DELAY_MS = 5000;
const uint32_t CAMERA_WIFI_RETRY_MS = 30000;

const uint8_t SOF1 = 0xA5, SOF2 = 0x5A, VER = 0x01;
const uint8_t ESP8266_ADDR = 0x01, ESP32_ADDR = 0x02;
const uint32_t CONTROL_ACK_TIMEOUT_MS = 700;
const uint32_t CONTROL_ACK_ESTOP_MS = 2000;
const uint32_t ORIGIN_SET_RESPONSE_TIMEOUT_MS = 15000;
const uint32_t STEERING_RANGE_RESPONSE_TIMEOUT_MS = 2000;
const uint32_t CONTROLLER_TIMEOUT_MS = 400;
const uint16_t CONTROLLER_UDP_PORT = 4210;
const uint16_t CONTROLLER_REPLY_PORT = 4211;
enum Msg : uint8_t { HELLO=0x01, HELLO_ACK=0x02, TAKEOVER_REQ=0x03,
  TAKEOVER_RSP=0x04, ASSIST_REQ=0x05, ASSIST_RSP=0x06, CONTROL=0x07,
  CONTROL_ACK=0x08, VEHICLE_STATUS_MSG=0x09, RELEASE=0x0A, RELEASE_ACK=0x0B,
  HEARTBEAT=0x0C, HEARTBEAT_ACK=0x0D, ESTOP=0x0E, ERROR_MSG=0x0F,
  DRIVER_CONFIRM=0x10, DRIVER_OVERRIDE=0x11, CONTROL_READY=0x12,
  CONTROL_CANCEL=0x13, MANUAL_REQ=0x14, MANUAL_ACK=0x15,
  ORIGIN_SET_REQ=0x16, ORIGIN_SET_RSP=0x17,
  STEERING_RANGE_REQ=0x18, STEERING_RANGE_RSP=0x19 };

enum Gear : uint8_t { N_GEAR=0x00, R_GEAR=0x01, D_GEAR=0x02 };
enum Mode : uint8_t { MANUAL=0x01, ASSIST=0x02, AUTO_MODE=0x03 };
enum ControlState : uint8_t { CTRL_MONITOR=0, CTRL_WAIT_WEB, CTRL_WAIT_LOCAL,
  CTRL_WAIT_READY, CTRL_STARTING, CTRL_ACTIVE, CTRL_RELEASED, CTRL_ESTOP, CTRL_RECOVERING };
ControlState controlState = CTRL_MONITOR;
CtrlSource selectedSource = CTRL_SOURCE_FIXED_DEMO;

bool controllerOnline = false;
bool controllerUdpReady = false;
bool controllerEndpointKnown = false;
IPAddress controllerRemoteIp;
uint16_t controllerRemotePort = CONTROLLER_REPLY_PORT;
bool controllerRequestLatched = false;
bool controllerRxPending = false;
uint8_t controllerRxLength = 0;
uint8_t controllerRxData[sizeof(ctrl_intent_frame_t)] = {0};
uint16_t controllerStatusSeq = 1;
uint16_t lastIntentSeq = 0;
uint16_t lastIntentSession = 0;
uint16_t lastAcceptedIntentSeq = 0;
bool haveIntentSequence = false;
uint8_t controllerReason = CTRL_REASON_NONE;
uint32_t controllerLastAt = 0;
uint32_t controllerRxCount = 0;
uint32_t controllerRejectCount = 0;
uint32_t controllerTimeoutCount = 0;

uint16_t txSeq = 1, sessionSeq = 0;
uint16_t takeoverReqSeq = 0;
uint16_t lastAckSeq = 0, lastStatusSeq = 0;
uint32_t lastHelloAt = 0, lastHeartbeatAt = 0, lastRxAt = 0;
uint32_t lastAckAt = 0, lastAckRetryAt = 0;
bool linkOnline = false, driverConfirmed = false, controlEnabled = false;
bool demoRunning = false, releaseReceived = false, estop = false;
bool assistPending = false, takeoverPending = false, driverOverride = false;
bool assistAwaitingControl = false, recoveryPending = false;
bool manualRequestPending = false;
bool originSetPending = false;
bool steeringRangePending = false;
bool vehicleLinkKnown = false, vehicleOnline = false;
bool wheelAngleKnown = false;
uint8_t targetSpeed = 0, actualSpeed = 0;
uint8_t throttleDepth = 0, brakeDepth = 0;
int8_t targetAngle = 0, actualAngle = 0;
int16_t actualWheelX10 = 0, targetWheelX10 = 0;
uint8_t targetGear = N_GEAR, actualGear = N_GEAR;
uint8_t lastAckResult = 0xFF; uint16_t faultCode = 0;
uint16_t lastReleaseReason = 0;
uint16_t assistReqSeq = 0, lastControlTxSeq = 0, ackTimeouts = 0, sendErrors = 0;
uint8_t controlRetryCount = 0;
uint16_t recoveryStatusSeq = 0;
uint16_t originSetReqSeq = 0;
uint16_t steeringRangeReqSeq = 0;
uint16_t steeringRangeDegrees = 1440;
uint16_t requestedSteeringRangeDegrees = 1440;
uint8_t steeringRangeResult = 0xFF;
uint32_t demoStartedAt = 0;
uint8_t demoStep = 0xFF;
uint32_t rxFrameCount = 0, crcErrorCount = 0, controlTxCount = 0, readyRxCount = 0;
uint32_t lastControlScheduleAt = 0, maxControlGapMs = 0, ackFaultStartedAt = 0;
uint32_t lastManualRequestAt = 0;
uint32_t originSetRequestedAt = 0;
uint32_t steeringRangeRequestedAt = 0;
uint32_t lastCameraWifiRetryAt = 0;
bool cameraWifiStarted = false;
uint8_t lastRxType = 0;
String lastEvent = "等待链路建立";
String lastManualCause = "尚未发生人驾切换";

const char* steeringRangeMode() { return steeringRangeDegrees==720?"demo":"normal"; }
const char* steeringRangeName() { return steeringRangeDegrees==720?"演示 720°":"正常 1440°"; }

uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) { crc ^= (uint16_t)(*p++) << 8; for (uint8_t i=0;i<8;i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1; }
  return crc;
}
void put16(uint8_t* p, uint16_t v) { p[0]=v & 0xFF; p[1]=v >> 8; }
uint16_t get16(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

bool controllerSeqNewer(uint16_t candidate, uint16_t reference) {
  return (int16_t)(candidate-reference)>0;
}

void sendFrame(uint8_t type, const uint8_t* payload, uint16_t len) {
  if (len > 64) return;
  uint8_t b[76]; b[0]=SOF1; b[1]=SOF2; b[2]=VER; b[3]=type; b[4]=ESP8266_ADDR; b[5]=ESP32_ADDR;
  put16(b+6, txSeq++); put16(b+8, len); memcpy(b+10, payload, len); put16(b+10+len, crc16(b+2, 8+len));
  if(Serial.write(b,12+len)!=(size_t)(12+len))sendErrors++;
}
void sendHello() { uint8_t p[6]={VER,1,0,0,0,0}; put16(p+2, txSeq); put16(p+4, 0x0003); sendFrame(HELLO,p,6); lastHelloAt=millis(); }
void sendTakeover() {
  if(!linkOnline){lastEvent="ESP32-S3 当前离线";return;}
  if(selectedSource==CTRL_SOURCE_EXTERNAL && !controllerOnline){lastEvent="外部控制器离线，不能发起接管";return;}
  if(originSetPending){lastEvent="请先完成机械零点设置";return;}
  /* Start from the current vehicle state to avoid a step input at handover. */
  targetSpeed=actualSpeed; targetGear=actualGear; targetAngle=actualAngle;
  uint8_t p[8]={0x01,ASSIST,actualSpeed,(uint8_t)actualAngle,0x00,driverConfirmed?1:0,0,0};
  put16(p+6,30000);
  takeoverReqSeq = txSeq;
  takeoverPending=true; controlState=driverConfirmed?CTRL_WAIT_LOCAL:CTRL_WAIT_WEB;
  sendFrame(TAKEOVER_REQ,p,8);
  lastEvent=driverConfirmed?"已发送接管请求，等待方向盘 GPIO37":"外部控制器请求接管，请先在网页确认";
}
void sendDriverConfirm(bool yes) {
  if(!takeoverPending){ lastEvent="当前没有待确认的接管请求"; return; }
  uint8_t p[7]={TAKEOVER_REQ,0,0,yes?1:0,0x04,0,0};
  put16(p+1,takeoverReqSeq); put16(p+5,500);
  sendFrame(DRIVER_CONFIRM,p,7); driverConfirmed=yes;
  if(yes)controlState=CTRL_WAIT_LOCAL;
  else{takeoverPending=false;controlState=CTRL_MONITOR;}
  lastEvent=yes?"网页确认完成，请按方向盘 GPIO37":"驾驶员已拒绝";
}
void sendAssistResponse(bool accept) {
  if(!assistPending){lastEvent="当前没有辅助驾驶请求";return;}
  if(accept&&!driverConfirmed){lastEvent="接受辅助驾驶前必须先确认";return;}
  uint8_t p[10]={accept?1:0,accept?ASSIST:0,targetSpeed,targetGear,(int8_t)targetAngle,0x88,0x13,driverConfirmed?1:0,0,0};
  sendFrame(ASSIST_RSP,p,10); assistPending=false; assistAwaitingControl=accept;
  controlState=accept?CTRL_WAIT_LOCAL:CTRL_MONITOR;
  lastEvent=accept?"远端确认完成，请按方向盘 GPIO37":"已拒绝辅助驾驶请求";
}
void sendControl() {
  if (!controlEnabled || estop || releaseReceived) return;
  uint32_t now=millis();
  if(lastControlScheduleAt!=0){uint32_t gap=now-lastControlScheduleAt;if(gap>maxControlGapMs)maxControlGapMs=gap;}
  lastControlScheduleAt=now;
  uint8_t p[20]={0}; p[0]=1; p[1]=ASSIST; p[2]=targetGear; p[3]=0x01|0x40|0x80;
  /* The external controller uses the opposite steering coordinate. Adapt
     only the final CONTROL field; fixed demo targets keep their sign. */
  p[4]=targetSpeed; p[5]=(selectedSource==CTRL_SOURCE_EXTERNAL)?(int8_t)-targetAngle:(int8_t)targetAngle; put16(p+6,4500); p[8]=50; p[9]=0x00;
  put16(p+10,500); put16(p+12,500); put16(p+14,80); put16(p+16,sessionSeq); put16(p+18,(uint16_t)millis());
  lastControlTxSeq=txSeq; sendFrame(CONTROL,p,20);
  controlTxCount++;
}
void sendHeartbeat() {
  uint8_t runState=estop?0x04:(controlEnabled?0x02:0x01);
  uint8_t owner=controlEnabled?0x01:0x02;
  uint8_t p[8]={runState,owner,0,0,0,0,(uint8_t)faultCode,(uint8_t)(faultCode>>8)};
  put16(p+2,lastControlTxSeq); put16(p+4,lastStatusSeq); sendFrame(HEARTBEAT,p,8); lastHeartbeatAt=millis();
}
void sendEStop() {
  // ESTOP payload extension: action=1 means stop, confirmed=1.
  uint8_t p[2]={1,1}; sendFrame(ESTOP,p,2);
  controlEnabled=false; estop=true; recoveryPending=false; originSetPending=false;
  controlState=CTRL_ESTOP;
  assistAwaitingControl=false; demoRunning=false; demoStartedAt=0; demoStep=0xFF;
  controllerRequestLatched=false;
  lastEvent="已发送急停";
}
void sendEStopRecovery() {
  if(!estop){ lastEvent="当前不在急停状态"; return; }
  // action=0 requests recovery; ESP32-S3 still requires local GPIO37 confirmation.
  uint8_t p[2]={0,1};
  recoveryStatusSeq=lastStatusSeq; recoveryPending=true;
  controlState=CTRL_RECOVERING;
  sendFrame(ESTOP,p,2);
  lastEvent="恢复请求已发送，请按方向盘 GPIO37 确认";
}
void sendManualRequest(uint8_t reason, const char* cause) {
  if(originSetPending){lastEvent="机械零点设置期间不能切换控制模式";return;}
  lastManualCause=cause;
  uint8_t p[1]={reason};
  controlEnabled=false; demoRunning=false; manualRequestPending=true;
  targetSpeed=0;targetGear=N_GEAR;targetAngle=actualAngle;
  controlState=CTRL_RELEASED; lastManualRequestAt=millis();
  sendFrame(MANUAL_REQ,p,1);
  lastEvent=lastManualCause+"，已请求ESP32-S3切换人驾";
}
void sendOriginSetRequest() {
  if(!linkOnline){lastEvent="ESP32-S3 当前离线";return;}
  if(originSetPending){lastEvent="机械零点设置请求正在等待确认";return;}
  if(estop || controlEnabled || controlState!=CTRL_MONITOR){
    lastEvent="仅人驾空闲状态可设置机械零点";
    return;
  }
  uint8_t p[1]={0xA5};
  originSetReqSeq=txSeq;
  originSetPending=true;
  originSetRequestedAt=millis();
  sendFrame(ORIGIN_SET_REQ,p,1);
  lastEvent="请求已发送，请按 ESP32-S3 GPIO37 确认";
}

void sendSteeringRangeRequest(uint16_t totalDegrees) {
  if(!linkOnline){lastEvent="ESP32-S3 当前离线";return;}
  if(steeringRangePending){lastEvent="转向范围配置正在等待方向盘端应答";return;}
  if(originSetPending){lastEvent="机械零点设置期间不能切换转向范围";return;}
  if(controlState!=CTRL_MONITOR){lastEvent="仅人驾空闲状态可以切换转向范围";return;}
  if(actualSpeed!=0 || actualGear!=N_GEAR){lastEvent="切换转向范围前请停车并挂 N 挡";return;}
  if(!wheelAngleKnown){lastEvent="方向盘角度未知，不能切换转向范围";return;}
  if(abs((int)actualWheelX10)>100){lastEvent="请先将方向盘回中到 ±10° 内";return;}
  if(totalDegrees!=1440 && totalDegrees!=720){lastEvent="不支持的转向范围";return;}
  if(totalDegrees==steeringRangeDegrees){lastEvent=String("当前已经是")+steeringRangeName();return;}

  uint8_t p[4]={totalDegrees==720?1U:0U,0,0,0xA5};
  put16(p+1,totalDegrees);
  steeringRangeReqSeq=txSeq;
  requestedSteeringRangeDegrees=totalDegrees;
  steeringRangeResult=0xFF;
  steeringRangePending=true;
  steeringRangeRequestedAt=millis();
  sendFrame(STEERING_RANGE_REQ,p,sizeof(p));
  lastEvent=String("已请求方向盘端切换为")+(totalDegrees==720?"演示 720°":"正常 1440°");
}
void sendError(uint16_t code) { uint8_t p[3]={1,(uint8_t)code,(uint8_t)(code>>8)}; sendFrame(ERROR_MSG,p,3); }

uint8_t controllerRemoteState() {
  if(selectedSource!=CTRL_SOURCE_EXTERNAL)return CTRL_REMOTE_NOT_SELECTED;
  if(estop || controlState==CTRL_ESTOP || controlState==CTRL_RECOVERING)return CTRL_REMOTE_ESTOP;
  switch(controlState){
    case CTRL_WAIT_WEB:return CTRL_REMOTE_WAIT_WEB;
    case CTRL_WAIT_LOCAL:return CTRL_REMOTE_WAIT_LOCAL;
    case CTRL_WAIT_READY:return CTRL_REMOTE_WAIT_READY;
    case CTRL_STARTING:return CTRL_REMOTE_STARTING;
    case CTRL_ACTIVE:return CTRL_REMOTE_ACTIVE;
    case CTRL_RELEASED:return CTRL_REMOTE_RELEASED;
    case CTRL_MONITOR:
    default:return CTRL_REMOTE_IDLE;
  }
}

void sendControllerStatus() {
  if(!controllerUdpReady || !controllerEndpointKnown)return;
  ctrl_status_frame_t status={0};
  status.magic=CTRL_LINK_MAGIC;status.version=CTRL_LINK_VERSION;status.type=CTRL_LINK_TYPE_STATUS;
  status.sequence=controllerStatusSeq++;status.echo_intent_sequence=lastAcceptedIntentSeq;
  status.echo_session=lastIntentSession;status.state=controllerRemoteState();status.source=selectedSource;
  status.flags=CTRL_STATUS_BOUND|(linkOnline?CTRL_STATUS_WHEEL_ONLINE:0)|
    (controlEnabled?CTRL_STATUS_ENABLED:0)|(estop?CTRL_STATUS_ESTOP:0);
  status.reason=controllerReason;status.actual_speed=actualSpeed;status.actual_gear=actualGear;status.actual_angle=actualAngle;
  status.crc=ctrl_link_crc16((const uint8_t*)&status,offsetof(ctrl_status_frame_t,crc));
  if(controllerUdp.beginPacket(controllerRemoteIp,controllerRemotePort)){
    controllerUdp.write((const uint8_t*)&status,sizeof(status));
    controllerUdp.endPacket();
  }
}

uint8_t approachU8(uint8_t current, uint8_t desired, uint8_t step) {
  if(current<desired)return (uint8_t)(current+min((uint8_t)(desired-current),step));
  if(current>desired)return (uint8_t)(current-min((uint8_t)(current-desired),step));
  return current;
}

void applyExternalTarget(const ctrl_intent_frame_t& intent) {
  /* 直接传递已校验的电位器目标。ESP32-S3 方向盘端仍执行 CONTROL 中的
     500 ms 转角斜坡、45 deg/s 限速和闭环力矩限制，避免两端重复限速后
     小角度输入长期落在执行死区内。 */
  targetAngle=intent.angle;
  if(targetGear!=intent.gear){
    if(targetSpeed>0)targetSpeed=approachU8(targetSpeed,0,3);
    else{targetGear=intent.gear;targetSpeed=0;}
  }else{
    targetSpeed=approachU8(targetSpeed,intent.speed,3);
  }
}

void processControllerIntent() {
  if(!controllerRxPending)return;
  ctrl_intent_frame_t intent;
  memcpy(&intent,controllerRxData,sizeof(intent));
  controllerRxPending=false;
  if(controllerRxLength!=sizeof(intent) || !ctrl_link_intent_valid(&intent)){
    controllerRejectCount++;return;
  }
  if((intent.flags&CTRL_INTENT_VALID)==0 || intent.gear>D_GEAR || intent.speed>200 || intent.angle<-45 || intent.angle>45 ||
     (intent.gear==N_GEAR && intent.speed!=0)){
    controllerRejectCount++;controllerReason=CTRL_REASON_BAD_RANGE;sendControllerStatus();return;
  }
  bool newSession=!haveIntentSequence || intent.session!=lastIntentSession;
  if(!newSession && !controllerSeqNewer(intent.sequence,lastIntentSeq)){
    controllerRejectCount++;controllerReason=CTRL_REASON_STALE_SEQ;sendControllerStatus();return;
  }
  haveIntentSequence=true;lastIntentSession=intent.session;lastIntentSeq=intent.sequence;
  lastAcceptedIntentSeq=intent.sequence;controllerLastAt=millis();controllerOnline=true;controllerRxCount++;
  controllerReason=CTRL_REASON_NONE;

  if(intent.flags&CTRL_INTENT_ESTOP){
    controllerRequestLatched=false;
    if(!estop)sendEStop();
    sendControllerStatus();return;
  }
  if(selectedSource!=CTRL_SOURCE_EXTERNAL){
    controllerReason=CTRL_REASON_NOT_SELECTED;sendControllerStatus();return;
  }
  if(intent.flags&CTRL_INTENT_RELEASE){
    controllerRequestLatched=false;controllerReason=CTRL_REASON_USER_RELEASE;
    if(controlEnabled || takeoverPending || assistAwaitingControl || controlState==CTRL_WAIT_WEB || controlState==CTRL_WAIT_LOCAL || controlState==CTRL_WAIT_READY || controlState==CTRL_STARTING)
      sendManualRequest(4,"外部控制器主动请求释放");
    sendControllerStatus();return;
  }
  if(intent.flags&CTRL_INTENT_REQUEST)controllerRequestLatched=true;
  if(controllerRequestLatched && controlState==CTRL_MONITOR && !estop){
    driverConfirmed=false;
    sendTakeover();
  }
  /* REQUEST 只负责从人驾发起接管。控制权已经生效后，每个合法外部意图都应
     更新目标；否则从上位器发起接管时，单独转动电位器不会产生 REQUEST，
     转向会被错误屏蔽，而踏板因为会置位 REQUEST 看起来仍然正常。 */
  if(controlEnabled && controlState==CTRL_ACTIVE && !estop){
    applyExternalTarget(intent);
  }
  sendControllerStatus();
}

void pollControllerUdp() {
  if(!controllerUdpReady)return;
  for(uint8_t handled=0;handled<4;handled++){
    int packetSize=controllerUdp.parsePacket();
    if(packetSize<=0)return;
    IPAddress remote=controllerUdp.remoteIP();
    uint16_t remotePort=controllerUdp.remotePort();
    bool apSubnet=remote[0]==192&&remote[1]==168&&remote[2]==4&&remote[3]>1&&remote[3]<255;
    if(!apSubnet || packetSize!=(int)sizeof(ctrl_intent_frame_t)){
      while(controllerUdp.available())controllerUdp.read();
      controllerRejectCount++;
      continue;
    }
    int received=controllerUdp.read(controllerRxData,sizeof(controllerRxData));
    controllerRxLength=received>0?(uint8_t)received:0;
    ctrl_intent_frame_t candidate;
    memcpy(&candidate,controllerRxData,sizeof(candidate));
    bool endpointAllowed=!controllerOnline || !controllerEndpointKnown ||
      (remote==controllerRemoteIp && remotePort==controllerRemotePort);
    controllerRxPending=received==(int)sizeof(ctrl_intent_frame_t) && endpointAllowed &&
      ctrl_link_intent_valid(&candidate);
    if(!controllerRxPending){controllerRejectCount++;continue;}
    controllerRemoteIp=remote;controllerRemotePort=remotePort;controllerEndpointKnown=true;
    processControllerIntent();
  }
}

void serviceControllerTimeout() {
  if(!controllerOnline || controllerLastAt==0 || millis()-controllerLastAt<=CONTROLLER_TIMEOUT_MS)return;
  controllerOnline=false;controllerTimeoutCount++;controllerReason=CTRL_REASON_INPUT_TIMEOUT;
  if(selectedSource==CTRL_SOURCE_EXTERNAL &&
     (controlEnabled || takeoverPending || assistAwaitingControl || controlState==CTRL_WAIT_WEB || controlState==CTRL_WAIT_LOCAL || controlState==CTRL_WAIT_READY || controlState==CTRL_STARTING)){
    controllerRequestLatched=false;
    sendManualRequest(4,"外部控制器超过400ms未发送合法意图");
    lastEvent="外部控制器超过400ms无有效意图，已安全请求人驾";
  }
}

bool seqNewer(uint16_t candidate,uint16_t reference){return (int16_t)(candidate-reference)>0;}

void handleFrame(uint8_t type, uint16_t frameSeq, const uint8_t* p, uint16_t len) {
  lastRxAt=millis(); lastRxType=type; rxFrameCount++;
  if (type==HELLO_ACK && len>=7){linkOnline=true;lastEvent="链路已自动建立";}
  else if (type==TAKEOVER_RSP && len>=9) {
    uint8_t result=p[0];
    if(result==1){
      takeoverPending=false; controlEnabled=false; assistAwaitingControl=true; releaseReceived=false;
      controlState=CTRL_WAIT_READY;
      driverOverride=false; estop=false; recoveryPending=false;
      lastEvent="ESP32-S3 已确认，等待 CONTROL_READY";
    }else if(result==3){
      takeoverPending=false; controlEnabled=false; assistAwaitingControl=true;
      controlState=CTRL_WAIT_READY;
      lastEvent="ESP32-S3 已在控制状态，等待会话同步";
    }else if(result==5){
      takeoverPending=true;
      controlState=CTRL_WAIT_LOCAL;
      lastEvent=driverConfirmed?"网页确认已提交，请按方向盘 GPIO37":"等待网页确认和方向盘 GPIO37 确认";
    }else if(result==2){
      takeoverPending=true;
      controlState=CTRL_WAIT_READY;
      lastEvent="ESP32-S3 正在等待安全条件";
    }else{
      takeoverPending=false;
      controlState=CTRL_MONITOR;
      lastEvent="接管未获允许，请查看 ESP32-S3 状态";
    }
  } else if (type==CONTROL_ACK && len>=20) {
    lastAckSeq=get16(p); lastAckResult=p[2]; actualSpeed=p[4]; actualGear=p[5]; actualAngle=(int8_t)p[6]; faultCode=get16(p+11);
    sessionSeq=get16(p+18); controlRetryCount=0; ackFaultStartedAt=0; lastAckAt=millis(); lastAckRetryAt=lastAckAt;
    if(lastAckResult==1){controlState=CTRL_ACTIVE;lastEvent="CONTROL 已收到并完整执行";}
    else if(lastAckResult==2){controlState=CTRL_ACTIVE;lastEvent="CONTROL 已部分执行";}
    else lastEvent="CONTROL 被拒绝，结果码="+String(lastAckResult);
  } else if (type==VEHICLE_STATUS_MSG && len>=20) {
    actualSpeed=p[2]; actualGear=p[3]; actualAngle=(int8_t)p[4]; faultCode=get16(p+13);
    if(len>=23){
      vehicleLinkKnown=true; vehicleOnline=(p[20]&0x01)!=0;
      throttleDepth=p[21]>100?100:p[21]; brakeDepth=p[22]>100?100:p[22];
    }else{vehicleLinkKnown=false;vehicleOnline=false;throttleDepth=0;brakeDepth=0;}
    if(len>=27){
      wheelAngleKnown=true; actualWheelX10=(int16_t)get16(p+23); targetWheelX10=(int16_t)get16(p+25);
    }else{wheelAngleKnown=false;actualWheelX10=0;targetWheelX10=0;}
    if(len>=30){
      uint16_t reportedRange=get16(p+28);
      if((p[27]==0&&reportedRange==1440)||(p[27]==1&&reportedRange==720))steeringRangeDegrees=reportedRange;
    }
    uint16_t statusSeq=get16(p+18);
    if(recoveryPending && p[0]==0x01 && p[1]==0x02 && seqNewer(statusSeq,recoveryStatusSeq)){
      estop=false; recoveryPending=false; controlEnabled=false; driverConfirmed=false;
      controlState=CTRL_MONITOR;
      releaseReceived=false; lastEvent="急停已解除，当前为人驾模式";
    }else if(releaseReceived && p[0]==0x01 && p[1]==0x02){
      releaseReceived=false; driverConfirmed=false;
      controlState=CTRL_MONITOR;
      lastEvent="方向盘已恢复人驾模式";
    }else if(driverOverride && p[0]==0x01 && p[1]==0x02){
      /* 只同步方向盘端给出的最终控制权，不在 8266 上执行或计时任何过渡算法。 */
      driverOverride=false; driverConfirmed=false;
      controlState=CTRL_MONITOR;
      lastEvent="驾驶员已接管，当前为人驾模式";
    }
    lastStatusSeq=statusSeq;
  } else if (type==ASSIST_REQ && len>=11) {
    assistPending=true; assistAwaitingControl=false; assistReqSeq=frameSeq; driverConfirmed=false;
    controlState=CTRL_WAIT_WEB;
    targetSpeed=p[7]; targetAngle=(int8_t)p[8]; targetGear=p[5];
    lastEvent="ESP32-S3 请求辅助驾驶，请网页确认后按 GPIO37";
  }
  else if (type==STEERING_RANGE_RSP && len>=6) {
    uint16_t requestSeq=get16(p);
    uint16_t activeRange=get16(p+4);
    if(!steeringRangePending || requestSeq!=steeringRangeReqSeq)return;
    steeringRangePending=false;
    steeringRangeResult=p[2];
    if((p[3]==0&&activeRange==1440)||(p[3]==1&&activeRange==720))steeringRangeDegrees=activeRange;
    switch(steeringRangeResult){
      case 0:lastEvent=String("转向范围已切换为")+steeringRangeName();break;
      case 1:lastEvent="方向盘端拒绝：当前不是人驾模式";break;
      case 2:lastEvent="方向盘端拒绝：车辆未停车或未挂 N 挡";break;
      case 3:lastEvent="方向盘端拒绝：方向盘未回中到 ±10° 内";break;
      case 5:lastEvent="方向盘端正忙，请完成机械零点流程后重试";break;
      default:lastEvent="方向盘端拒绝了无效的转向范围请求";break;
    }
  }
  else if (type==CONTROL_READY && len>=3) {
    readyRxCount++;
    sessionSeq=get16(p);
    if(p[2]==ASSIST && selectedSource==CTRL_SOURCE_EXTERNAL && !controllerOnline){
      sendManualRequest(4,"接管完成前外部控制器已经离线");
      lastEvent="CONTROL_READY 到达时外部控制器已离线，已取消接管";
    }else if(p[2]==ASSIST){
      takeoverPending=false; assistPending=false; assistAwaitingControl=false;
      manualRequestPending=false;
      controlEnabled=true; releaseReceived=false; driverOverride=false;
      controlState=CTRL_STARTING;
      controlRetryCount=0; ackFaultStartedAt=0; lastAckAt=millis(); lastAckRetryAt=lastAckAt;
      lastEvent="CONTROL_READY 已收到，发送第一帧 CONTROL";
      sendControl();
    }
  }
  else if (type==CONTROL_CANCEL && len>=2) {
    uint16_t reason=get16(p);
    takeoverPending=false; assistPending=false; assistAwaitingControl=false;
    controlEnabled=false; controlState=CTRL_MONITOR;
    lastEvent="确认流程已取消，原因码="+String(reason);
  }
  else if (type==MANUAL_ACK && len>=1) {
    manualRequestPending=false; controlEnabled=false;
    if(p[0]==1){releaseReceived=false;controlState=CTRL_MONITOR;lastEvent="ESP32-S3已切换到人驾；原因："+lastManualCause;}
    else lastEvent="ESP32-S3拒绝切换人驾，当前可能处于急停";
  }
  else if (type==ORIGIN_SET_RSP && len>=3) {
    uint16_t requestSeq=get16(p);
    uint8_t result=p[2];
    if(requestSeq!=originSetReqSeq)return;
    if(result==0x01){
      originSetPending=true;
      originSetRequestedAt=millis();
      lastEvent="S3 已受理，请在 10 秒内按 GPIO37 确认";
    }else{
      originSetPending=false;
      if(result==0x00)lastEvent="机械零点已保存，运行坐标已同步归零";
      else if(result==0x02)lastEvent="设置失败：S3 当前不是人驾模式";
      else if(result==0x03)lastEvent="设置失败：请挂 N 挡并将速度降为 0";
      else if(result==0x04)lastEvent="设置取消：GPIO37 确认超时";
      else if(result==0x05)lastEvent="设置失败：电机没有回应";
      else if(result==0x06)lastEvent="设置失败：电机拒绝命令";
      else if(result==0x07)lastEvent="设置失败：S3 电机串口发送失败";
      else if(result==0x08)lastEvent="设置失败：运行坐标未能归零";
      else if(result==0x09)lastEvent="设置失败：已有零点请求正在处理";
      else if(result==0x0A)lastEvent="设置失败：协议参数错误";
      else lastEvent="设置失败：未知结果码="+String(result);
    }
  }
  else if (type==DRIVER_OVERRIDE && len>=10) {
    controlEnabled=false; controlState=CTRL_RELEASED; demoRunning=false;
    demoStartedAt=0; demoStep=0xFF; driverOverride=true;controllerRequestLatched=false;
    lastManualCause="方向盘端检测到驾驶员接管";
    lastEvent="驾驶员接管: flags="+String(p[1])+", angle="+String((int8_t)p[2])+", pedalDelta="+String(p[3])+"%";
  }
  else if (type==ERROR_MSG && len>=3) { faultCode=get16(p+1); lastEvent="收到协议或执行错误"; }
  else if (type==HEARTBEAT) {
    uint8_t runState=estop?0x04:(controlEnabled?0x02:0x01);
    uint8_t owner=controlEnabled?0x01:0x02;
    uint8_t a[8]={runState,owner,0,0,0,0,(uint8_t)faultCode,(uint8_t)(faultCode>>8)};
    put16(a+2,lastControlTxSeq); put16(a+4,lastStatusSeq); sendFrame(HEARTBEAT_ACK,a,8);
  }
  else if (type==RELEASE) {
    controlEnabled=false; controlState=CTRL_RELEASED; releaseReceived=true; demoRunning=false; demoStartedAt=0; demoStep=0xFF;controllerRequestLatched=false;
    lastReleaseReason=(len>=3)?get16(p+1):0xFFFF;
    lastManualCause="方向盘端主动释放，原因码="+String(lastReleaseReason);
    lastEvent="ESP32-S3 主动释放，原因码="+String(lastReleaseReason);
    uint8_t a[1]={1}; sendFrame(RELEASE_ACK,a,1);
  }
  else if (type==ESTOP) { controlEnabled=false; controlState=CTRL_ESTOP; estop=true; recoveryPending=false; demoRunning=false; demoStartedAt=0; demoStep=0xFF; controllerRequestLatched=false;lastEvent="收到急停"; }
}
void pollUart() {
  static uint8_t buf[80]; static uint8_t n=0; static uint16_t want=0;
  while (Serial.available()) { uint8_t c=Serial.read(); if(n==0 && c!=SOF1) continue; if(n==1 && c!=SOF2){n=(c==SOF1)?1:0;if(n==1)buf[0]=c;continue;} buf[n++]=c;
    if(n==10){ want=get16(buf+8); if(want>64){n=0;continue;} }
    if(n>=12 && n==12+want){
      uint16_t got=get16(buf+10+want);
      if(got==crc16(buf+2,8+want) && buf[4]==ESP32_ADDR && buf[5]==ESP8266_ADDR) handleFrame(buf[3],get16(buf+6),buf+10,want);
      else crcErrorCount++;
      n=0; want=0;
    }
    if(n>=79){n=0;want=0;}
  }
}

const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>ESP8266 智能驾驶控制台</title>
<style>
:root{color-scheme:dark;--bg:#07111e;--panel:#101d2d;--line:#24364d;--blue:#46b8ff;--green:#35d59a;--red:#ff667c;--muted:#91a4ba}*{box-sizing:border-box}body{margin:0;background:radial-gradient(circle at 50% 0,#16324b 0,var(--bg) 44%);color:#edf6ff;font-family:Arial,"Microsoft YaHei",sans-serif}main{max-width:980px;margin:auto;padding:18px}.top{display:flex;justify-content:space-between;align-items:center;gap:12px}.top h2{margin:8px 0}.tag{padding:6px 10px;border:1px solid #36516e;border-radius:20px;color:#b9cee2;font-size:12px}.card{background:linear-gradient(145deg,#132337,#0d1827);border:1px solid var(--line);border-radius:18px;padding:17px;margin:12px 0;box-shadow:0 12px 30px #0004}.dash{display:grid;grid-template-columns:minmax(270px,.85fr) minmax(310px,1.15fr);gap:12px}.card h3{margin:0 0 14px}.camera-card{padding:12px}.camera-head{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:3px 5px 10px}.camera-head h3{margin:0}.camera-head span{color:var(--muted);font-size:13px}.camera-frame{position:relative;aspect-ratio:4/3;overflow:hidden;border-radius:13px;background:#050b12;border:1px solid #27405a}.camera-frame img{display:block;width:100%;height:100%;object-fit:contain;background:#050b12}.camera-badge{position:absolute;left:10px;top:10px;padding:5px 9px;border-radius:12px;background:#091523d9;color:#ffcb66;font-size:12px}.camera-badge.online{color:var(--green)}.camera-actions{display:flex;justify-content:space-between;align-items:center;gap:8px;padding-top:8px}.camera-actions .small{margin:0}.gauge{--speed:0%;position:relative;width:240px;height:240px;margin:0 auto;border-radius:50%;background:conic-gradient(from 135deg,var(--green) 0,var(--speed),#243549 var(--speed) 75%,transparent 75%);filter:drop-shadow(0 10px 18px #0005)}.gauge:before{content:"";position:absolute;inset:20px;border-radius:50%;background:#0c1826;border:1px solid #294158}.gauge:after{content:"0　　　　　　　　　150";position:absolute;left:25px;right:25px;bottom:48px;color:#748ca5;font-size:12px;white-space:pre}.gauge-core{position:absolute;z-index:2;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center}.gauge-core strong{font-size:60px;line-height:.9}.gauge-core span{color:var(--muted);margin-top:9px}.needle{position:absolute;z-index:3;width:78px;height:3px;left:42px;top:119px;background:var(--red);border-radius:4px;transform-origin:78px 50%;transform:rotate(-135deg);transition:transform .12s}.target{text-align:center;color:var(--muted);margin-top:2px}.target b{color:#fff;margin-left:8px}.wheel-card{text-align:center}.wheel-stage{position:relative;width:250px;height:250px;margin:2px auto 12px}.steering-wheel{position:absolute;inset:17px;border:16px solid #536b82;border-radius:50%;box-shadow:inset 0 0 0 2px #7891a8,0 10px 22px #0006;transition:transform .11s linear}.wheel-spoke{position:absolute;left:50%;top:50%;width:82px;height:11px;margin-top:-5px;background:#536b82;border-radius:6px;transform-origin:0 50%}.wheel-spoke.s1{transform:rotate(-90deg)}.wheel-spoke.s2{transform:rotate(30deg)}.wheel-spoke.s3{transform:rotate(150deg)}.wheel-pointer{position:absolute;z-index:4;left:calc(50% - 2px);bottom:50%;width:4px;height:99px;border-radius:5px;transform-origin:50% 100%;transition:transform .11s linear,opacity .12s}.wheel-pointer.actual{background:var(--green);box-shadow:0 0 11px var(--green)}.wheel-pointer.ideal{width:3px;left:calc(50% - 1px);background:var(--red);box-shadow:0 0 11px var(--red);opacity:0}.wheel-hub{position:absolute;z-index:5;left:50%;top:50%;width:31px;height:31px;margin:-15px;border-radius:50%;background:#d7e6f2;border:7px solid #344c63}.wheel-values{display:flex;justify-content:center;gap:28px;flex-wrap:wrap}.wheel-value{display:flex;align-items:center;gap:8px;color:var(--muted)}.wheel-value i{width:10px;height:10px;border-radius:50%}.wheel-value.actual i{background:var(--green)}.wheel-value.ideal i{background:var(--red)}.wheel-value b{color:#fff}.connections{display:grid;grid-template-columns:1fr 1fr;gap:10px}.connection{padding:13px;border-radius:13px;background:#0a1624;border:1px solid #233b53}.connection span{display:block;color:var(--muted);font-size:13px}.connection b{display:flex;align-items:center;gap:8px;margin-top:7px;font-size:19px}.dot{width:10px;height:10px;border-radius:50%;background:#66788a;box-shadow:0 0 10px #66788a}.connection.online .dot{background:var(--green);box-shadow:0 0 12px var(--green)}.connection.offline .dot{background:var(--red);box-shadow:0 0 12px var(--red)}.connection.unknown .dot{background:#ffcb66}.pedals{margin-top:16px}.pedal{margin:13px 0}.pedal-head{display:flex;justify-content:space-between;margin-bottom:7px}.pedal-head span{color:var(--muted)}.track{height:15px;background:#07111d;border:1px solid #223950;border-radius:10px;overflow:hidden}.fill{display:block;height:100%;width:0;border-radius:10px;transition:width .12s}.throttle{background:linear-gradient(90deg,#159c70,#50e6a9)}.brake{background:linear-gradient(90deg,#e54b62,#ff8a78)}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:10px}.metric{background:#0a1624;border:1px solid #1c3045;border-radius:12px;padding:12px;color:var(--muted)}.metric b{display:block;color:#dff3ff;font-size:22px;margin-top:6px}.metric .accent{color:var(--blue)}button{border:0;border-radius:10px;padding:11px 15px;margin:4px;background:#2489e8;color:#fff;font-size:14px;cursor:pointer}button.secondary{background:#354b65}button.danger{background:#cb3e54}button.demo{background:#7a55c7}.row{display:flex;flex-wrap:wrap;gap:3px}.small{font-size:13px;line-height:1.7;color:var(--muted)}.event{border-left:3px solid var(--blue)}select,input[type=text]{background:#07111d;color:#edf6ff;border:1px solid #36516e;border-radius:9px;padding:10px;margin:4px;min-width:210px}@media(max-width:700px){main{padding:11px}.dash{grid-template-columns:1fr}.top h2{font-size:20px}.camera-actions{align-items:flex-start;flex-direction:column}.gauge{width:220px;height:220px}.gauge:before{inset:18px}.gauge-core strong{font-size:54px}.needle{left:39px;top:109px;width:71px;transform-origin:71px 50%}.gauge:after{bottom:43px}.wheel-stage{width:230px;height:230px}.wheel-pointer{height:90px}.connections{grid-template-columns:1fr 1fr}}
</style></head><body><main>
<div class="top"><h2>智能驾驶控制台</h2><span class="tag">ESP8266 本地控制页</span></div>
<section id="cameraCard" class="card camera-card"><div class="camera-head"><h3>ESP32-CAM 实时画面</h3><span>浏览器直连摄像头</span></div><div class="camera-frame"><img id="cameraStream" alt="ESP32-CAM 视频画面" onload="cameraLoaded()" onerror="cameraFailed()"><span id="cameraBadge" class="camera-badge">正在连接摄像头</span></div><div class="camera-actions"><p class="small">独立打开控制页时显示视频；嵌入 ESP32-CAM 页面后会自动隐藏本框，避免重复拉取视频流。</p><div><button class="secondary" onclick="cameraStart()">重连画面</button><button class="secondary" onclick="cameraStop()">关闭画面</button></div></div></section>
<div class="dash">
  <section class="card"><h3>车辆速度</h3><div id="gauge" class="gauge"><i id="needle" class="needle"></i><div class="gauge-core"><strong id="as">0</strong><span>km/h</span></div></div><div class="target">目标速度 <b><span id="ts">0</span> km/h</b></div></section>
  <section class="card"><h3>设备连接</h3><div class="connections"><div id="wheelState" class="connection unknown"><span>方向盘控制端</span><b><i class="dot"></i><em id="wheelLink">检测中</em></b></div><div id="carState" class="connection unknown"><span>阿克曼小车</span><b><i class="dot"></i><em id="carLink">未知</em></b></div></div><div class="pedals"><h3>踏板深度</h3><div class="pedal"><div class="pedal-head"><span>油门</span><b><span id="throttle">0</span>%</b></div><div class="track"><i id="throttleBar" class="fill throttle"></i></div></div><div class="pedal"><div class="pedal-head"><span>刹车</span><b><span id="brake">0</span>%</b></div><div class="track"><i id="brakeBar" class="fill brake"></i></div></div></div></section>
</div>
<section class="card wheel-card"><h3>模拟方向盘</h3><div class="wheel-stage"><div id="steeringWheel" class="steering-wheel"><i class="wheel-spoke s1"></i><i class="wheel-spoke s2"></i><i class="wheel-spoke s3"></i></div><i id="idealWheelPointer" class="wheel-pointer ideal"></i><i id="actualWheelPointer" class="wheel-pointer actual"></i><i class="wheel-hub"></i></div><div class="wheel-values"><span class="wheel-value actual"><i></i>当前角度 <b id="wheelActualText">--</b></span><span class="wheel-value ideal"><i></i>理想角度 <b id="wheelTargetText">模拟运行时显示</b></span></div><p class="small">绿色方向盘与指针同步硬件角度；红色指针仅表示模拟智能驾驶的理想位置，不参与控制。</p></section>
<div class="card"><div class="grid"><div class="metric">当前模式<b id="mode" class="accent">人驾</b></div><div class="metric">实际挡位<b id="ag">N</b></div><div class="metric">实际 / 目标角度<b><span id="aa">0</span>° / <span id="ta">0</span>°</b></div><div class="metric">执行结果<b id="ack">255</b></div></div></div>
<div class="card"><h3>方向盘控制范围</h3><div class="grid"><div class="metric">当前配置<b id="steeringRangeName">正常 1440°</b></div><div class="metric">方向盘端应答<b id="rangeSetResult">255</b></div></div><div class="row"><button onclick="setRange(1440)">正常 1440°</button><button onclick="setRange(720)" class="demo">演示 720°</button></div><p class="small">仅允许在人驾、停车、N 挡且方向盘回中到 ±10° 内切换；配置通过 0x18/0x19 新帧由方向盘端确认。</p></div>
<div class="card"><h3>安全操作</h3><label><input id="confirm" type="checkbox"> 我确认在安全台架或仿真环境中操作</label><div class="row"><button onclick="connectLink()" class="secondary">重新连接</button><button onclick="take()">请求接管</button><button onclick="confirmYes()" class="secondary">驾驶员确认</button><button onclick="assist(true)" class="secondary">接受辅助驾驶</button><button onclick="assist(false)" class="secondary">拒绝辅助驾驶</button><button onclick="release()" class="secondary">停止控制</button><button onclick="recover()" class="secondary">恢复人驾</button><button onclick="setOrigin()" class="danger">设置机械零点</button><button onclick="estop()" class="danger">急停</button></div><p class="small">设置机械零点前：方向盘放到机械中心、小车停止、挂 N 挡；网页发起后还必须在 ESP32-S3 上按 GPIO37 确认。</p></div>
<div class="card"><h3>智能驾驶意图来源</h3><div class="row"><select id="sourceSelect" onchange="setSource(this.value)"><option value="fixed">固定示例程序</option><option value="external">外部电位器控制器</option></select></div><div class="grid"><div class="metric">当前来源<b id="sourceName">固定示例</b></div><div class="metric">外部控制器<b id="controllerLink">等待连接</b></div><div class="metric">UDP 接收端<b id="udpEndpoint" style="font-size:16px">192.168.4.1:4210</b></div><div class="metric">控制热点<b id="controlSsid" style="font-size:16px">ESP8266-SMART-DRIVE</b></div></div><p class="small">电位器控制器连接本机热点后，以 50 Hz UDP 意图帧发送到 192.168.4.1:4210。ESP8266 负责来源选择、双端确认、安全检查和原 100 Hz UART CONTROL 下发；控制器不能直接连接方向盘或小车。</p></div>
<div class="card"><h3>固定示例程序</h3><p class="small">选择“固定示例程序”后：D 挡 60 km/h → 缓慢转至 -45° → 缓慢转至 +45° → 回中 → R 挡 30 km/h → N 挡停车。原示例完整保留。</p><button class="demo" onclick="demo()">开始固定示例</button><button class="secondary" onclick="stopDemo()">停止示例</button></div>
<div class="card event"><b>当前事件：</b><span id="event">等待</span><p class="small">控制帧 100 Hz　·　外部意图 50 Hz UDP　·　UART 460800 8N1　·　AP ESP8266-SMART-DRIVE　·　固件 <span id="fw">读取中</span></p></div>
<details id="diagPanel" class="card"><summary>通信诊断（展开后每秒刷新）</summary><div class="grid" style="margin-top:14px"><div class="metric">故障码<b id="fault">0</b></div><div class="metric">释放原因<b id="releaseReason">0</b></div><div class="metric">最后帧类型<b id="lastType">0</b></div><div class="metric">接收帧数<b id="rxFrames">0</b></div><div class="metric">CRC 错误<b id="crcErrors">0</b></div><div class="metric">READY 次数<b id="readyCount">0</b></div><div class="metric">CONTROL 发送<b id="controlCount">0</b></div><div class="metric">CONTROL 最大间隔<b><span id="maxGap">0</span> ms</b></div><div class="metric">ACK 超时次数<b id="ackTimeouts">0</b></div><div class="metric">UART 发送错误<b id="sendErrors">0</b></div><div class="metric">当前重试次数<b id="retry">0</b></div><div class="metric">外部意图接收<b id="controllerRx">0</b></div><div class="metric">外部意图拒绝<b id="controllerReject">0</b></div><div class="metric">外部超时<b id="controllerTimeout">0</b></div></div></details>
<script>
const nodes={},shown={},styles={};const el=id=>nodes[id]||(nodes[id]=document.getElementById(id));function textValue(id,v){v=String(v);if(shown[id]!==v){el(id).textContent=v;shown[id]=v}}function styleValue(id,p,v){let k=id+p;if(styles[k]!==v){if(p[0]=='-')el(id).style.setProperty(p,v);else el(id).style[p]=v;styles[k]=v}}async function api(u){let r=await fetch(u,{cache:'no-store'});return r.json()}function ok(){return el('confirm').checked}async function connectLink(){await api('/connect')}async function take(){if(!ok())return alert('请先勾选驾驶员确认');await api('/takeover')}async function confirmYes(){if(!ok())return alert('请先勾选安全确认');await api('/confirm')}async function assist(a){if(a&&!ok())return alert('接受辅助驾驶前请先完成驾驶员确认');await api(a?'/assist_accept?confirm=1':'/assist_reject')}async function release(){await api('/release')}async function recover(){if(!ok())return alert('恢复人驾前请先完成安全确认');await api('/recover?confirm=1')}async function setOrigin(){if(!ok())return alert('请先勾选安全确认');if(!confirm('确认方向盘已放在机械零点、小车停止并挂 N 挡，且准备在 S3 上按 GPIO37？'))return;await api('/origin_set')}async function setRange(v){if(!ok())return alert('请先勾选安全确认');await api('/steering_range?degrees='+v+'&confirm=1')}async function estop(){await api('/estop')}async function setSource(v){await api('/source?value='+encodeURIComponent(v))}async function demo(){if(!ok())return alert('请先勾选安全确认');await api('/demo')}async function stopDemo(){await api('/demo_stop')}
const CAMERA_HOST=location.hostname.startsWith('192.168.8.')?'192.168.8.1':'192.168.4.250',CAMERA_STREAM='http://'+CAMERA_HOST+':81/stream';let cameraWanted=true,cameraRetryTimer=0;function cameraStatus(t,on){textValue('cameraBadge',t);el('cameraBadge').className='camera-badge'+(on?' online':'')}function cameraStart(){cameraWanted=true;clearTimeout(cameraRetryTimer);cameraStatus('正在连接 '+CAMERA_HOST,false);el('cameraStream').src=CAMERA_STREAM+'?t='+Date.now()}function cameraStop(){cameraWanted=false;clearTimeout(cameraRetryTimer);el('cameraStream').removeAttribute('src');cameraStatus('画面已关闭',false)}function cameraLoaded(){if(cameraWanted)cameraStatus('视频已连接',true)}function cameraFailed(){if(!cameraWanted)return;cameraStatus('摄像头离线，3 秒后重试',false);clearTimeout(cameraRetryTimer);cameraRetryTimer=setTimeout(cameraStart,3000)}
let refreshing=false,diagRefreshing=false;function linkState(id,textId,on,known,label){let cls='connection '+(!known?'unknown':on?'online':'offline');if(el(id).className!==cls)el(id).className=cls;textValue(textId,label)}function angleText(v){return(Number(v)/10).toFixed(1)+'°'}async function refresh(){if(refreshing||document.hidden)return;refreshing=true;try{let x=await api('/state');['mode','as','ts','ag','aa','ta','event','fw','ack','throttle','brake','sourceName','controllerLink','udpEndpoint','controlSsid','steeringRangeName','rangeSetResult'].forEach(k=>textValue(k,x[k]));if(el('sourceSelect').value!==x.source)el('sourceSelect').value=x.source;linkState('wheelState','wheelLink',x.wheelOnline,true,x.wheelLink);linkState('carState','carLink',x.carOnline,x.carKnown,x.carLink);let speed=Math.min(Number(x.as)||0,150),actual=Number(x.wheelActual)/10,target=Number(x.wheelTarget)/10;styleValue('gauge','--speed',(speed/2)+'%');styleValue('needle','transform','rotate('+(-135+speed*1.8)+'deg)');styleValue('throttleBar','width',x.throttle+'%');styleValue('brakeBar','width',x.brake+'%');styleValue('steeringWheel','transform','rotate('+(-actual)+'deg)');styleValue('actualWheelPointer','transform','rotate('+(-actual)+'deg)');styleValue('actualWheelPointer','opacity',x.wheelAngleKnown?'1':'.2');styleValue('idealWheelPointer','transform','rotate('+(-target)+'deg)');styleValue('idealWheelPointer','opacity',x.showIdeal?'1':'0');textValue('wheelActualText',x.wheelAngleKnown?angleText(x.wheelActual):'--');textValue('wheelTargetText',x.showIdeal?angleText(x.wheelTarget):'模拟运行时显示')}catch(e){linkState('wheelState','wheelLink',false,true,'网页通信中断');linkState('carState','carLink',false,false,'未知')}finally{refreshing=false}}async function refreshDiag(){if(diagRefreshing||!el('diagPanel').open||document.hidden)return;diagRefreshing=true;try{let x=await api('/diag');['fault','releaseReason','lastType','rxFrames','crcErrors','readyCount','controlCount','maxGap','ackTimeouts','sendErrors','retry','controllerRx','controllerReject','controllerTimeout'].forEach(k=>textValue(k,x[k]))}catch(e){}finally{diagRefreshing=false}}el('diagPanel').addEventListener('toggle',refreshDiag);document.addEventListener('visibilitychange',()=>{if(!document.hidden){refresh();refreshDiag()}});setInterval(refresh,50);setInterval(refreshDiag,1000);refresh()
if(window.self===window.top)cameraStart();else{cameraWanted=false;el('cameraCard').style.display='none'}
</script></main></body></html>)HTML";

const char* gearName(uint8_t g){return g==D_GEAR?"D":g==R_GEAR?"R":"N";}
const char* modeName(){
  if(originSetPending)return "等待机械零点确认";
  switch(controlState){
    case CTRL_WAIT_WEB:return "等待网页确认";
    case CTRL_WAIT_LOCAL:return "等待GPIO37";
    case CTRL_WAIT_READY:return "等待控制就绪";
    case CTRL_STARTING:return "等待首帧执行";
    case CTRL_ACTIVE:return "智能驾驶";
    case CTRL_RELEASED:return "等待人驾接管";
    case CTRL_ESTOP:return "急停";
    case CTRL_RECOVERING:return "急停待恢复";
    case CTRL_MONITOR:
    default:return "人驾";
  }
}
void sendStateJson(){
  static char json[1792];
  bool carKnown=linkOnline&&vehicleLinkKnown;
  bool carOnline=carKnown&&vehicleOnline;
  unsigned long controllerAgeMs=controllerLastAt?(unsigned long)(millis()-controllerLastAt):0UL;
  bool showIdeal=(demoRunning||selectedSource==CTRL_SOURCE_EXTERNAL)&&controlEnabled&&!estop&&wheelAngleKnown;
  const char* source=selectedSource==CTRL_SOURCE_EXTERNAL?"external":"fixed";
  const char* sourceName=selectedSource==CTRL_SOURCE_EXTERNAL?"外部控制器":"固定示例";
  const char* controllerLink=!controllerUdpReady?"UDP未启动":(controllerOnline?"已连接":"等待连接");
  snprintf(json,sizeof(json),
    "{\"wheelOnline\":%s,\"wheelLink\":\"%s\","
    "\"carKnown\":%s,\"carOnline\":%s,\"carLink\":\"%s\",\"fw\":\"%s\",\"mode\":\"%s\","
    "\"source\":\"%s\",\"sourceName\":\"%s\",\"controllerLink\":\"%s\","
    "\"controllerOnline\":%s,\"controllerAgeMs\":%lu,\"controllerRx\":%lu,"
    "\"takeoverPending\":%s,\"assistPending\":%s,\"manualCause\":\"%s\","
    "\"steeringRange\":%u,\"steeringRangeMode\":\"%s\",\"steeringRangeName\":\"%s\","
    "\"rangeSetPending\":%s,\"rangeSetResult\":%u,"
    "\"udpEndpoint\":\"192.168.4.1:4210\",\"controlSsid\":\"ESP8266-SMART-DRIVE\","
    "\"as\":%u,\"ts\":%u,\"ag\":\"%s\",\"aa\":%d,\"ta\":%d,"
    "\"throttle\":%u,\"brake\":%u,"
    "\"wheelAngleKnown\":%s,\"wheelActual\":%d,\"wheelTarget\":%d,\"showIdeal\":%s,"
    "\"event\":\"%s\",\"ack\":%u}",
    linkOnline?"true":"false",linkOnline?"已连接":"未连接",
    carKnown?"true":"false",carOnline?"true":"false",
    carKnown?(carOnline?"已连接":"未连接"):"未知",FW_VERSION,modeName(),
    source,sourceName,controllerLink,controllerOnline?"true":"false",
    controllerAgeMs,(unsigned long)controllerRxCount,
    takeoverPending?"true":"false",assistPending?"true":"false",lastManualCause.c_str(),
    steeringRangeDegrees,steeringRangeMode(),steeringRangeName(),
    steeringRangePending?"true":"false",steeringRangeResult,
    actualSpeed,targetSpeed,gearName(actualGear),(int)actualAngle,(int)targetAngle,
    throttleDepth,brakeDepth,
    wheelAngleKnown?"true":"false",(int)actualWheelX10,(int)targetWheelX10,showIdeal?"true":"false",
    lastEvent.c_str(),lastAckResult);
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json; charset=utf-8",json);
}
void sendDiagJson(){
  static char json[512];
  snprintf(json,sizeof(json),
    "{\"fault\":%u,\"releaseReason\":%u,\"lastType\":%u,"
    "\"rxFrames\":%lu,\"crcErrors\":%lu,\"readyCount\":%lu,"
    "\"controlCount\":%lu,\"maxGap\":%lu,\"ackTimeouts\":%u,"
    "\"sendErrors\":%u,\"retry\":%u,\"controllerRx\":%lu,"
    "\"controllerReject\":%lu,\"controllerTimeout\":%lu}",
    faultCode,lastReleaseReason,lastRxType,
    (unsigned long)rxFrameCount,(unsigned long)crcErrorCount,(unsigned long)readyRxCount,
    (unsigned long)controlTxCount,(unsigned long)maxControlGapMs,ackTimeouts,
    sendErrors,controlRetryCount,(unsigned long)controllerRxCount,
    (unsigned long)controllerRejectCount,(unsigned long)controllerTimeoutCount);
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json; charset=utf-8",json);
}

void selectControlSource(CtrlSource next) {
  if(next==selectedSource){lastEvent=next==CTRL_SOURCE_EXTERNAL?"已选择外部控制器":"已选择固定示例";return;}
  if(originSetPending){lastEvent="机械零点设置期间不能切换意图来源";return;}
  bool sessionBusy=controlEnabled || takeoverPending || assistAwaitingControl ||
    controlState==CTRL_WAIT_WEB || controlState==CTRL_WAIT_LOCAL || controlState==CTRL_WAIT_READY || controlState==CTRL_STARTING;
  if(sessionBusy){
    controllerReason=CTRL_REASON_SOURCE_CHANGE;
    sendManualRequest(5,"切换智能驾驶意图来源");
  }
  demoRunning=false;demoStartedAt=0;demoStep=0xFF;controllerRequestLatched=false;
  targetSpeed=0;targetGear=N_GEAR;targetAngle=actualAngle;
  selectedSource=next;
  lastEvent=next==CTRL_SOURCE_EXTERNAL?"已选择外部控制器，等待有效意图":"已选择固定示例程序";
}

void setup(){
  Serial.begin(460800); 
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(false);
  WiFi.config(CAMERA_STA_IP,CAMERA_GATEWAY,CAMERA_SUBNET);
  WiFi.softAPConfig(AP_IP,AP_GATEWAY,AP_SUBNET);
  bool apStarted=WiFi.softAP(AP_SSID,AP_PASS,AP_CHANNEL,false,8);
  if(!apStarted){
    delay(100);
    apStarted=WiFi.softAP("ESP8266-SAFE",AP_PASS,AP_CHANNEL,false,8);
  }
  server.on("/",[](){server.sendHeader("Cache-Control","no-cache");server.send_P(200,"text/html; charset=utf-8",PAGE);});
  server.on("/state",sendStateJson);
  server.on("/diag",sendDiagJson);
  server.on("/connect",[](){linkOnline=false;vehicleLinkKnown=false;vehicleOnline=false;wheelAngleKnown=false;throttleDepth=0;brakeDepth=0;actualWheelX10=0;targetWheelX10=0;controlEnabled=false;originSetPending=false;controllerRequestLatched=false;controlState=CTRL_MONITOR;sendHello();lastEvent="已手动发起连接";server.send(200,"application/json","{\"ok\":true}");});
  server.on("/takeover",[](){
    if(estop)lastEvent="请先解除急停";
    else if(selectedSource==CTRL_SOURCE_EXTERNAL&&!controllerOnline)lastEvent="外部控制器离线，不能发起接管";
    else{driverConfirmed=true;sendTakeover();}
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/confirm",[](){sendDriverConfirm(true); server.send(200,"application/json","{\"ok\":true}");});
  server.on("/assist_accept",[](){if(server.hasArg("confirm")) driverConfirmed=true; sendAssistResponse(true); server.send(200,"application/json","{\"ok\":true}");});
  server.on("/assist_reject",[](){sendAssistResponse(false); server.send(200,"application/json","{\"ok\":true}");});
  server.on("/release",[](){controllerRequestLatched=false;targetSpeed=0;targetGear=N_GEAR;targetAngle=actualAngle;sendManualRequest(1,"软件端点击停止控制");server.send(200,"application/json","{\"ok\":true}");});
  server.on("/estop",[](){sendEStop();server.send(200,"application/json","{\"ok\":true}");});
  server.on("/recover",[](){
    if(server.hasArg("confirm")&&server.arg("confirm")=="1")sendEStopRecovery();
    else lastEvent="恢复请求缺少安全确认";
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/origin_set",[](){sendOriginSetRequest();server.send(200,"application/json","{\"ok\":true}");});
  server.on("/steering_range",[](){
    if(!server.hasArg("confirm")||server.arg("confirm")!="1"){
      lastEvent="转向范围切换缺少安全确认";
      server.send(400,"application/json","{\"ok\":false,\"error\":\"confirmation required\"}");return;
    }
    if(!server.hasArg("degrees")){
      server.send(400,"application/json","{\"ok\":false,\"error\":\"missing degrees\"}");return;
    }
    uint16_t degrees=(uint16_t)server.arg("degrees").toInt();
    if(degrees!=1440&&degrees!=720){
      server.send(400,"application/json","{\"ok\":false,\"error\":\"bad degrees\"}");return;
    }
    sendSteeringRangeRequest(degrees);
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/source",[](){
    if(!server.hasArg("value")){server.send(400,"application/json","{\"ok\":false,\"error\":\"missing value\"}");return;}
    String value=server.arg("value");
    if(value=="external")selectControlSource(CTRL_SOURCE_EXTERNAL);
    else if(value=="fixed")selectControlSource(CTRL_SOURCE_FIXED_DEMO);
    else{server.send(400,"application/json","{\"ok\":false,\"error\":\"bad source\"}");return;}
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/demo",[](){
    demoRunning=selectedSource==CTRL_SOURCE_FIXED_DEMO&&controlEnabled&&controlState==CTRL_ACTIVE&&!estop;
    demoStartedAt=demoRunning?millis():0; demoStep=0xFF;
    lastEvent=demoRunning?"固定模拟序列开始":(selectedSource!=CTRL_SOURCE_FIXED_DEMO?"请先选择固定示例程序":"请先完成接管确认");
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/demo_stop",[](){demoStartedAt=0;demoStep=0xFF;targetSpeed=0;targetGear=N_GEAR;targetAngle=actualAngle;sendManualRequest(2,"停止固定示例程序");server.send(200,"application/json","{\"ok\":true}");});
  server.begin();
  controllerUdpReady=controllerUdp.begin(CONTROLLER_UDP_PORT)==1;
  if(!apStarted)lastEvent="热点启动失败，请检查供电和板型配置";
  else if(!controllerUdpReady)lastEvent="网页已启动，但 UDP 4210 监听失败";
  sendHello();
}

void demoTick(){
  if(!demoRunning)return;
  if(demoStartedAt==0)demoStartedAt=millis();
  uint32_t t=millis()-demoStartedAt;
  uint8_t s=t<5000?0:t<8000?1:t<14000?2:t<17000?3:t<20000?4:t<23000?5:6;
  if(s!=demoStep){
    demoStep=s;
    if(s==6){
      demoRunning=false;
      demoStartedAt=0;
      demoStep=0xFF;
      lastEvent="模拟序列完成";
    }
  }
  if(!demoRunning)return;
  if(s==0){
    targetGear=D_GEAR; targetSpeed=60; targetAngle=0;
  }else if(s==1){
    targetGear=D_GEAR; targetSpeed=60;
    targetAngle=-(int8_t)(((t-5000U)*45U)/3000U);
  }else if(s==2){
    targetGear=D_GEAR; targetSpeed=60;
    targetAngle=(int8_t)(-45+((int32_t)(t-8000U)*90)/6000);
  }else if(s==3){
    targetGear=D_GEAR; targetSpeed=30;
    targetAngle=(int8_t)(45-((int32_t)(t-14000U)*45)/3000);
  }else if(s==4){
    targetGear=R_GEAR; targetSpeed=30; targetAngle=0;
  }else{
    targetGear=N_GEAR; targetSpeed=0; targetAngle=0;
  }
}

void serviceRealtimeControl(){
  uint32_t now=millis();
  if(manualRequestPending&&now-lastManualRequestAt>=200U){
    uint8_t p[1]={1};lastManualRequestAt=now;sendFrame(MANUAL_REQ,p,1);
  }
  if(controlEnabled&&now-lastControlScheduleAt>=10U)sendControl();

  if(!controlEnabled||lastAckAt==0){ackFaultStartedAt=0;return;}
  uint32_t ackAge=now-lastAckAt;
  if(ackAge<=CONTROL_ACK_TIMEOUT_MS){ackFaultStartedAt=0;return;}

  if(ackFaultStartedAt==0)ackFaultStartedAt=now;
  if(now-lastAckRetryAt>=500U){
    lastAckRetryAt=now; controlRetryCount++; ackTimeouts++;
    lastEvent="执行ACK延迟，CONTROL仍保持100Hz";
  }
  if(now-ackFaultStartedAt>=CONTROL_ACK_ESTOP_MS){
    sendEStop();
    lastEvent="执行ACK持续丢失，已主动急停";
  }
}

void loop(){
  pollUart();
  pollControllerUdp();
  serviceControllerTimeout();
  serviceRealtimeControl();
  uint32_t now=millis();
  if(!cameraWifiStarted&&now>=CAMERA_WIFI_START_DELAY_MS){
    cameraWifiStarted=true;lastCameraWifiRetryAt=now;
    // 两块板的 AP 都固定在信道 6。显式指定信道可避免 STA 全信道扫描
    // 暂停本机 SoftAP，保证手机、电脑和外部控制器始终能访问 192.168.4.1。
    WiFi.begin(CAMERA_AP_SSID,CAMERA_AP_PASS,AP_CHANNEL);
  }else if(cameraWifiStarted&&WiFi.status()!=WL_CONNECTED&&now-lastCameraWifiRetryAt>=CAMERA_WIFI_RETRY_MS){
    lastCameraWifiRetryAt=now;
    WiFi.begin(CAMERA_AP_SSID,CAMERA_AP_PASS,AP_CHANNEL);
  }
  if(originSetPending&&now-originSetRequestedAt>ORIGIN_SET_RESPONSE_TIMEOUT_MS){
    originSetPending=false;
    lastEvent="机械零点设置响应超时，请确认链路状态";
  }
  if(steeringRangePending&&now-steeringRangeRequestedAt>STEERING_RANGE_RESPONSE_TIMEOUT_MS){
    steeringRangePending=false;
    steeringRangeResult=0xFE;
    lastEvent="转向范围配置应答超时，保持原范围";
  }
  if(linkOnline&&lastRxAt&&now-lastRxAt>1500){
    linkOnline=false;vehicleLinkKnown=false;vehicleOnline=false;wheelAngleKnown=false;throttleDepth=0;brakeDepth=0;actualWheelX10=0;targetWheelX10=0;controlEnabled=false;originSetPending=false;steeringRangePending=false;controlState=CTRL_MONITOR;
    lastEvent="链路中断，正在自动重新连接";
  }
  if(!linkOnline&&now-lastHelloAt>1000)sendHello();
  if(now-lastHeartbeatAt>=500)sendHeartbeat();
  demoTick();
  server.handleClient();
  pollUart();
  pollControllerUdp();
  serviceControllerTimeout();
  serviceRealtimeControl();
  yield();
}
