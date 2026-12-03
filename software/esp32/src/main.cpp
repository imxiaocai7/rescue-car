#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

#include <esp_heap_caps.h>

namespace {

constexpr uint32_t kCameraBaud = 921600;
constexpr int kCameraRxPin = 16;  // OpenMV P4 TX -> ESP32-S3 GPIO16 RX
constexpr int kCameraTxPin = 15;  // OpenMV P5 RX <- ESP32-S3 GPIO15 TX
constexpr uint16_t kTcpPort = 5000;
constexpr uint32_t kMotionBaud = 115200;
constexpr int kMotionRxPin = 18;  // STM32 TX -> ESP32-S3 GPIO18 RX (verify board pinout)
constexpr int kMotionTxPin = 17;  // STM32 RX <- ESP32-S3 GPIO17 TX (verify board pinout)
constexpr uint32_t kMotionDeadmanMs = 350;
constexpr size_t kHeaderSize = 26;
constexpr size_t kMaxJpegSize = 120000;
constexpr uint16_t kMaxImageSide = 2048;
constexpr uint32_t kUartInterByteTimeoutMs = 1500;
constexpr uint32_t kTcpWriteTimeoutMs = 3000;
constexpr uint32_t kTcpAckTimeoutMs = 15000;

constexpr char kApSsid[] = "RescueBot-S3";
constexpr char kApPassword[] = "rescue123";
constexpr uint8_t kApChannel = 6;

constexpr uint8_t kMagic[4] = {'R', 'S', 'V', '1'};
constexpr uint8_t kAckMagic[4] = {'A', 'C', 'K', '1'};
constexpr uint8_t kVersion = 1;
constexpr uint8_t kJpegKind = 1;

WiFiServer server(kTcpPort);
WebServer controlServer(80);
HardwareSerial cameraUart(1);
HardwareSerial motionUart(2);
uint8_t *jpegBuffer = nullptr;
char motionLine[256] = {0};
size_t motionLineLength = 0;
char latestTelemetry[256] = "waiting for STM32 telemetry";
char latestMotionAck[32] = "等待控制命令";
char latestMotionCommand[32] = "-";
uint32_t latestTelemetryAt = 0;
bool hasTelemetry = false;
uint32_t unackedCommandSince = 0;
uint32_t lastDriveCommandAt = 0;
uint32_t lastStartupStopAt = 0;
bool motionWasActive = false;
bool controlSessionStarted = false;

const char kControlPage[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta charset="utf-8"><title>RescueBot 遥控</title>
<style>
*{box-sizing:border-box}button{user-select:none;-webkit-user-select:none}body{margin:0;background:#f3f5f7;color:#17202a;font:16px system-ui,"Microsoft YaHei",sans-serif;display:grid;place-items:center;min-height:100vh}
main{width:min(92vw,400px);padding:22px;background:white;border:1px solid #e2e6ea;border-radius:16px}h1{font-size:21px;margin:0 0 8px}.sub{color:#667085;font-size:13px;margin-bottom:18px}
.mode-switch{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:16px 0 10px}.mode-switch button,.pad button,.stop{border:1px solid #cfd6dd;border-radius:12px;background:#f8fafb;color:#17202a;touch-action:none;user-select:none;-webkit-user-select:none}.mode-switch button{height:42px;font-size:15px}.mode-switch button.active{background:#e8f1ff;border-color:#4688d6;color:#175cd3;font-weight:600}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin:10px 0 16px}#keypad[hidden]{display:none}.pad button{height:66px;font-size:16px;font-weight:600}.pad button:active{background:#dcecff;border-color:#4688d6}.pad button[data-dir="stop"]{font-size:14px;color:#b42318}.stop{width:100%;height:52px;background:#fff1f0;border-color:#f3b6b2;color:#b42318;font-size:17px;font-weight:600}
#joystickWrap{display:grid;justify-items:center;gap:8px;margin:14px 0 18px}#joystickWrap[hidden]{display:none}#joystick{width:min(58vw,220px);height:min(58vw,220px);min-width:180px;min-height:180px;position:relative;border:2px solid #cfd6dd;border-radius:50%;background:radial-gradient(circle,#fff 0 34%,#f4f7fa 35% 100%);touch-action:none;user-select:none;-webkit-user-select:none}#joystick:before,#joystick:after{content:"";position:absolute;background:#e1e6eb}#joystick:before{width:1px;height:100%;left:50%;top:0}#joystick:after{height:1px;width:100%;left:0;top:50%}#joystickKnob{position:absolute;width:58px;height:58px;left:50%;top:50%;margin:-29px 0 0 -29px;border:2px solid #4688d6;border-radius:50%;background:#dcecff;box-shadow:0 2px 8px #0002;z-index:1;pointer-events:none}#joyReadout{font-size:13px;color:#667085;min-height:20px}
label{display:flex;justify-content:space-between;margin-top:14px;font-size:14px}input{width:100%;margin:10px 0}pre{white-space:pre-wrap;background:#f7f8fa;padding:12px;border-radius:10px;font:13px ui-monospace,monospace;min-height:56px}.status{font-size:13px;color:#667085}

.panel{margin-top:16px;padding:12px;border:1px solid #e2e6ea;border-radius:10px}
.panel h2{font-size:16px;margin:0 0 10px}.panel p,#net{margin:8px 0}
.stats{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin:0}
.stats div{background:#f5f7fa;border-radius:8px;padding:8px;min-width:0}
.stats dt{font-size:12px;color:#526174}.stats dd{margin:4px 0 0;font-size:14px;font-variant-numeric:tabular-nums;overflow-wrap:anywhere}
.field{position:relative;aspect-ratio:1;margin:12px 14px 18px;border:1px solid #8795a5;background-color:#f5f8fb;background-image:linear-gradient(to right,#ccd6e2 1px,transparent 1px),linear-gradient(to top,#ccd6e2 1px,transparent 1px);background-size:33.333% 33.333%}
.axis{position:absolute;font-size:11px;color:#526174;background:#f5f8fb;padding:0 3px;pointer-events:none}
.axis-y{top:0;left:0}.axis-x{right:0;bottom:0}.origin{left:0;bottom:0}
#vehicle{position:absolute;width:24px;height:28px;clip-path:polygon(50% 0,100% 100%,50% 78%,0 100%);background:#175cd3;pointer-events:none}
details{margin-top:14px;font-size:13px;color:#526174}pre{overflow-wrap:anywhere}
</style><main><h1>RescueBot 遥控</h1><div class="sub">按住方向键行驶，松开即停车</div>
<label>速度 <span id="speedText">800‰</span></label><input id="speed" type="range" min="700" max="1000" step="50" value="800">
<label for="clawAngle">夹爪张角 <span id="clawAngleText">180°</span></label>
<input id="clawAngle" type="range" min="0" max="180" step="1" value="180">
<button type="button" id="clawApply">设置张角</button> <span class="status" id="clawStatus" role="status"></span>
<div class="mode-switch" role="group" aria-label="控制方式"><button type="button" id="keyMode" class="active">方向键</button><button type="button" id="stickMode">摇杆</button></div>
<div class="pad" id="keypad"><span></span><button type="button" data-dir="forward">前进</button><span></span><button type="button" data-dir="left">左转</button><button type="button" data-dir="stop">停止</button><button type="button" data-dir="right">右转</button><span></span><button type="button" data-dir="back">后退</button><span></span></div>
<div id="joystickWrap" hidden><div id="joystick" role="application" aria-label="按住并拖动摇杆控制方向"><div id="joystickKnob"></div></div><div id="joyReadout">拖动摇杆控制，松开停车</div></div>
<button class="stop" id="stop">紧急停车</button>
<div class="status" id="net" role="status">连接中</div>
<section class="panel" aria-labelledby="mapTitle">
<h2 id="mapTitle">场地定位 · 3 m × 3 m</h2>
<div class="field" role="img" aria-label="场地地图，左下为原点，X 向右，Y 向上">
<span class="axis origin">(0, 0)</span><span class="axis axis-y">Y · 3 m</span><span class="axis axis-x">X · 3 m</span>
<div id="vehicle" hidden></div></div>
<p class="status" id="poseStatus">等待定位数据…</p>
<dl class="stats" id="poseStats"></dl></section>
<section class="panel"><h2>底盘与电机</h2><dl class="stats" id="driveStats"></dl></section>
<section class="panel"><h2>激光测距</h2><dl class="stats" id="rangeStats"></dl></section>
<section class="panel"><h2>BMI088 姿态</h2><dl class="stats" id="attitudeStats"></dl>
<details><summary>芯片状态和原始读数</summary><dl class="stats" id="imuStats"></dl></details></section>
<details><summary>原始串口帧</summary><pre id="telemetry">等待数据…</pre></details></main>
<script>
const speed=document.querySelector('#speed'),speedText=document.querySelector('#speedText'),net=document.querySelector('#net');let direction='stop',timer=null,activePointerId=null,controlMode='keys',joyX=0,joyY=0;
speed.oninput=()=>speedText.textContent=speed.value+'‰';
const clawAngle=document.querySelector('#clawAngle');
const clawAngleText=document.querySelector('#clawAngleText');
const clawApply=document.querySelector('#clawApply');
const clawStatus=document.querySelector('#clawStatus');
clawAngle.oninput=()=>{clawAngleText.textContent=clawAngle.value+'°';};
clawApply.onclick=async()=>{
  const angle=clawAngle.value;
  clawApply.disabled=true;
  clawStatus.textContent='发送中…';
  try{
    const response=await fetch('/api/claw',{
      method:'POST',
      headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:'angle='+angle
    });
    clawStatus.textContent=response.ok ? '已发送 '+angle+'°' : '发送失败';
  }catch(e){
    clawStatus.textContent='连接中断';
  }finally{
    clawApply.disabled=false;
  }
};
const chassisAxes={forward:[1000,0],back:[-1000,0],left:[0,1000],right:[0,-1000],stop:[0,0]};
let sending=false,sendPending=false;
function desiredChassis(){
  const duty=Number(speed.value);
  if(controlMode==='keys'){
    const [throttle,steering]=chassisAxes[direction];
    return [Math.round(throttle*duty/1000),Math.round(steering*duty/1000)];
  }
  const throttle=Math.max(-1,Math.min(1,joyY));
  const steering=Math.max(-1,Math.min(1,-joyX));
  const peak=Math.max(1,Math.abs(throttle),Math.abs(steering));
  return [Math.round(throttle/peak*duty),Math.round(steering/peak*duty)];
}
async function send(){
  sendPending=true;
  if(sending)return;
  sending=true;
  try{
    while(sendPending){
      sendPending=false;
      const [throttle,steering]=desiredChassis();
      try{
        const response=await fetch('/api/drive',{
          method:'POST',
          headers:{'Content-Type':'application/x-www-form-urlencoded'},
          body:`throttle=${throttle}&steering=${steering}`
        });
        if(!response.ok)net.textContent='发送失败';
      }catch(e){net.textContent='ESP32 连接中断'}
    }
  }finally{sending=false}
}
const keypad=document.querySelector('#keypad'),joystickWrap=document.querySelector('#joystickWrap'),joystick=document.querySelector('#joystick'),joystickKnob=document.querySelector('#joystickKnob'),joyReadout=document.querySelector('#joyReadout');
function renderJoystick(){
  const bounds=joystick.getBoundingClientRect(),radius=(bounds.width-64)/2;
  joystickKnob.style.transform=`translate(${joyX*radius}px,${-joyY*radius}px)`;
}
function updateJoystick(event){
  const bounds=joystick.getBoundingClientRect(),radius=(bounds.width-64)/2;
  let dx=event.clientX-(bounds.left+bounds.width/2),dy=event.clientY-(bounds.top+bounds.height/2);
  const distance=Math.hypot(dx,dy);
  if(distance>radius){dx=dx/distance*radius;dy=dy/distance*radius}
  joyX=dx/radius;joyY=-dy/radius;
  renderJoystick();
  joyReadout.textContent=joyY>0.15?'前进':joyY< -0.15?'后退':joyX>0.15?'右转':joyX< -0.15?'左转':'停止';
}
function release(e){if(e&&activePointerId!==null&&e.pointerId!==activePointerId)return;direction='stop';joyX=0;joyY=0;activePointerId=null;if(timer){clearInterval(timer);timer=null}renderJoystick();joyReadout.textContent='拖动摇杆控制，松开停车';send()}
document.querySelectorAll('#keypad [data-dir]').forEach(button=>{
  button.onpointerdown=event=>{
    event.preventDefault();
    if(button.dataset.dir==='stop'){release();return}
    if(activePointerId!==null)return;
    activePointerId=event.pointerId;
    try{button.setPointerCapture(event.pointerId)}
    catch(_){release(event);return}
    direction=button.dataset.dir;
    send();
    timer=setInterval(send,100);
  };
  button.onpointerup=event=>{if(activePointerId===event.pointerId)release(event)};
  button.onpointercancel=button.onpointerup;
  button.onlostpointercapture=button.onpointerup;
});
joystick.onpointerdown=event=>{event.preventDefault();if(activePointerId!==null)return;activePointerId=event.pointerId;try{joystick.setPointerCapture(event.pointerId)}catch(_){release(event);return}updateJoystick(event);send();timer=setInterval(send,100)};
joystick.onpointermove=event=>{if(activePointerId===event.pointerId)updateJoystick(event)};
joystick.onpointerup=event=>{if(activePointerId===event.pointerId)release(event)};
joystick.onpointercancel=joystick.onpointerup;
joystick.onlostpointercapture=joystick.onpointerup;
function selectMode(mode){release();controlMode=mode;keypad.hidden=mode!=='keys';joystickWrap.hidden=mode!=='stick';document.querySelector('#keyMode').classList.toggle('active',mode==='keys');document.querySelector('#stickMode').classList.toggle('active',mode==='stick')}
document.querySelector('#keyMode').onclick=()=>selectMode('keys');document.querySelector('#stickMode').onclick=()=>selectMode('stick');
document.querySelector('#stop').onpointerdown=e=>{e.preventDefault();release()};window.addEventListener('blur',()=>release());document.addEventListener('visibilitychange',()=>{if(document.hidden)release()});
function makeStats(id, labels){
  const list=document.getElementById(id);
  const values=labels.map(label=>{
    const row=document.createElement('div'), title=document.createElement('dt'), value=document.createElement('dd');
    title.textContent=label;
    value.textContent='—';
    row.append(title,value);
    list.append(row);
    return value;
  });
  return data=>values.forEach((value,index)=>{value.textContent=data[index]??'—';});
}
const showPose=makeStats('poseStats',['X 坐标','Y 坐标','相对起始航向']);
const showDrive=makeStats('driveStats',['左轮转速','右轮转速','左轮 PWM 指令','右轮 PWM 指令','左编码器累计','右编码器累计','F407 运行时间']);
const showRange=makeStats('rangeStats',['前向距离','右侧距离','前向置信度','右侧置信度']);
const showAttitude=makeStats('attitudeStats',['滚转角','俯仰角','航向角']);
const showImu=makeStats('imuStats',['加速度计状态','陀螺仪状态','加速度计原始值 X / Y / Z','陀螺仪原始值 X / Y / Z','加速度计 I²C 错误','陀螺仪 I²C 错误']);
const vehicle=document.getElementById('vehicle'), poseStatus=document.getElementById('poseStatus');
const rawFrame=document.getElementById('telemetry');
function integer(value){
  return typeof value==='string'&&/^-?\d+$/.test(value)?Number(value):null;
}
function format(value,scale,digits,unit){
  return Number.isFinite(value)?(value/scale).toFixed(digits)+' '+unit:'—';
}
function renderTelemetry(frame,online){
  rawFrame.textContent=frame.startsWith('T,')?frame:'等待数据…';
  const parts=online&&frame.startsWith('T,')?frame.split(','):[];
  const fields=new Map(parts.slice(8).map(part=>{
    const index=part.indexOf('=');
    return [part.slice(0,index),part.slice(index+1)];
  }));
  const group=key=>(fields.get(key)||'').split('/').map(integer);
  const distance=key=>{
    const value=integer(fields.get(key)?.replace(/mm$/,''));
    return value!==null&&value>=0?format(value,1,0,'mm'):'—';
  };
  const confidence=key=>{
    const value=integer(fields.get(key));
    return value!==null&&value>=0?String(value):'—';
  };
  const angle=value=>format(value,100,2,'°');
  const [tick,leftRpm,rightRpm,leftCount,rightCount,leftPwm,rightPwm]=parts.slice(1,8).map(integer);
  showDrive([format(leftRpm,100,2,'rpm'),format(rightRpm,100,2,'rpm'),
    format(leftPwm,1,0,'‰'),format(rightPwm,1,0,'‰'),format(leftCount,1,0,'计数'),
    format(rightCount,1,0,'计数'),format(tick,1000,1,'s')]);
  showRange([distance('TOF'),distance('TOF2'),confidence('CONF'),confidence('CONF2')]);
  const [attValid,roll,pitch,imuYaw]=group('ATT');
  showAttitude(attValid===1?[angle(roll),angle(pitch),angle(imuYaw)]:[]);
  const [accOk,gyroOk]=group('BMI'),[accErrors,gyroErrors]=group('BE');
  const chip=value=>value===1?'在线':value===0?'未识别':'—';
  const vector=key=>{
    const values=group(key);
    return values.length===3&&values.every(Number.isFinite)?values.join(' / '):'—';
  };
  showImu([chip(accOk),chip(gyroOk),vector('ACC'),vector('GYR'),
    format(accErrors,1,0,'次'),format(gyroErrors,1,0,'次')]);
  const [valid,x,y,yaw]=group('LOC');
  const located=valid===1&&[x,y,yaw].every(Number.isFinite);
  const inField=located&&x>=0&&x<=3000&&y>=0&&y<=3000;
  vehicle.hidden=!inField;
  if(located){
    if(inField){
      vehicle.style.left=(x/30)+'%';
      vehicle.style.top=(100-y/30)+'%';
      vehicle.style.transform='translate(-50%,-50%) rotate('+(-yaw/100)+'deg)';
    }
    poseStatus.textContent=inField?'定位有效 · 箭头指向车头，航向 0° 朝 +Y':'估算位置超出地图范围';
    showPose([format(x,1000,3,'m'),format(y,1000,3,'m'),angle(yaw)]);
  }else{
    poseStatus.textContent=online?(fields.has('LOC')?'等待有效定位':'当前遥测未包含定位数据'):'等待 F407 遥测…';
    showPose([]);
  }
}
async function poll(){
  try{
    const response=await fetch('/api/status',{cache:'no-store',signal:pollAbortSignal()});
    if(!response.ok) throw new Error('status');
    const status=await response.json();
    renderTelemetry(status.telemetry,status.uart);
    net.textContent='Wi-Fi 已连接 · F407 '+(status.uart?'遥测在线':'等待遥测')+' · '+status.ack+
      (status.command==='-'?'':'（'+status.command+'）');
  }catch(e){
    renderTelemetry('',false);
    net.textContent='ESP32 状态读取失败';
  }finally{
    setTimeout(poll,300);
  }
}
function pollAbortSignal(){
  return typeof AbortSignal!=='undefined'&&typeof AbortSignal.timeout==='function'?AbortSignal.timeout(1800):undefined;
}
poll();
</script></html>
)HTML";

struct FrameHeader {
  uint8_t bytes[kHeaderSize];
  uint32_t sequence;
  uint32_t cameraTicksMs;
  uint16_t width;
  uint16_t height;
  uint32_t jpegSize;
  uint32_t jpegCrc32;
};

uint16_t readLe16(const uint8_t *p) {
  return static_cast<uint16_t>(p[0]) |
         (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t readLe32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

bool parseHeader(const uint8_t *bytes, FrameHeader &header) {
  if (memcmp(bytes, kMagic, sizeof(kMagic)) != 0 ||
      bytes[4] != kVersion || bytes[5] != kJpegKind) {
    return false;
  }

  header.sequence = readLe32(bytes + 6);
  header.cameraTicksMs = readLe32(bytes + 10);
  header.width = readLe16(bytes + 14);
  header.height = readLe16(bytes + 16);
  header.jpegSize = readLe32(bytes + 18);
  header.jpegCrc32 = readLe32(bytes + 22);
  memcpy(header.bytes, bytes, kHeaderSize);

  return header.width > 0 && header.width <= kMaxImageSide &&
         header.height > 0 && header.height <= kMaxImageSide &&
         header.jpegSize >= 2 && header.jpegSize <= kMaxJpegSize;
}

bool readUartExact(uint8_t *destination, size_t length) {
  size_t received = 0;
  uint32_t lastByteAt = millis();

  while (received < length) {
    int available = cameraUart.available();
    if (available > 0) {
      size_t request = min(static_cast<size_t>(available), length - received);
      int count = cameraUart.read(destination + received, request);
      if (count > 0) {
        received += static_cast<size_t>(count);
        lastByteAt = millis();
      }
    } else {
      if (millis() - lastByteAt >= kUartInterByteTimeoutMs) {
        return false;
      }
      delay(1);
    }
  }
  return true;
}

bool readNextHeader(FrameHeader &header) {
  uint8_t candidate[kHeaderSize];
  if (!readUartExact(candidate, sizeof(candidate))) {
    return false;
  }
  if (parseHeader(candidate, header)) {
    return true;
  }

  // Recover from startup noise or a partial UART frame by sliding over bytes.
  uint32_t lastByteAt = millis();
  while (millis() - lastByteAt < kUartInterByteTimeoutMs) {
    if (cameraUart.available() <= 0) {
      delay(1);
      continue;
    }
    int next = cameraUart.read();
    if (next < 0) {
      continue;
    }
    memmove(candidate, candidate + 1, sizeof(candidate) - 1);
    candidate[sizeof(candidate) - 1] = static_cast<uint8_t>(next);
    lastByteAt = millis();
    if (parseHeader(candidate, header)) {
      return true;
    }
  }
  return false;
}

uint32_t crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

bool receiveFrame(FrameHeader &header) {
  if (!readNextHeader(header)) {
    Serial.println("Camera UART: header timeout or invalid frame");
    return false;
  }
  if (!readUartExact(jpegBuffer, header.jpegSize)) {
    Serial.println("Camera UART: JPEG body timeout");
    return false;
  }

  if (jpegBuffer[0] != 0xFF || jpegBuffer[1] != 0xD8 ||
      jpegBuffer[header.jpegSize - 2] != 0xFF ||
      jpegBuffer[header.jpegSize - 1] != 0xD9) {
    Serial.println("Camera UART: JPEG markers invalid");
    return false;
  }
  if (crc32(jpegBuffer, header.jpegSize) != header.jpegCrc32) {
    Serial.println("Camera UART: CRC32 mismatch");
    return false;
  }
  return true;
}

bool writeTcpExact(WiFiClient &client, const uint8_t *data, size_t length) {
  size_t sent = 0;
  uint32_t lastProgressAt = millis();
  while (sent < length) {
    if (!client.connected()) {
      return false;
    }
    size_t chunk = min(static_cast<size_t>(1024), length - sent);
    size_t count = client.write(data + sent, chunk);
    if (count > 0) {
      sent += count;
      lastProgressAt = millis();
    } else {
      if (millis() - lastProgressAt >= kTcpWriteTimeoutMs) {
        return false;
      }
      delay(1);
    }
  }
  return true;
}

bool forwardFrame(WiFiClient &client, const FrameHeader &header) {
  if (!writeTcpExact(client, header.bytes, sizeof(header.bytes))) {
    return false;
  }
  return writeTcpExact(client, jpegBuffer, header.jpegSize);
}

bool waitForFrameAck(WiFiClient &client, uint32_t expectedSequence) {
  uint8_t ack[8];
  size_t received = 0;
  const uint32_t startedAt = millis();
  while (received < sizeof(ack)) {
    if (!client.connected() || millis() - startedAt >= kTcpAckTimeoutMs) {
      return false;
    }
    int available = client.available();
    if (available > 0) {
      size_t request = min(static_cast<size_t>(available), sizeof(ack) - received);
      int count = client.read(ack + received, request);
      if (count > 0) {
        received += static_cast<size_t>(count);
      }
    } else {
      delay(1);
    }
  }
  return memcmp(ack, kAckMagic, sizeof(kAckMagic)) == 0 &&
         readLe32(ack + 4) == expectedSequence;
}

void printNetworkInfo() {
  Serial.print("Wi-Fi AP: ");
  Serial.println(kApSsid);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.printf("TCP image server: %s:%u\n", WiFi.softAPIP().toString().c_str(),
                kTcpPort);
  Serial.printf("Phone control page: http://%s/\n", WiFi.softAPIP().toString().c_str());
}

// USB diagnostics are accepted only while no image TCP session is active.
// They exercise the camera UART only; they never address the motion UART.
void cameraWiringTest() {
  cameraUart.end();
  cameraUart.begin(115200, SERIAL_8N1, kCameraRxPin, kCameraTxPin);
  while (cameraUart.available()) {
    cameraUart.read();
  }
  const char request[] = "RESCUE_PING\n";
  const char expected[] = "RESCUE_PONG\n";
  uint8_t reply[sizeof(expected) - 1];
  cameraUart.write(reinterpret_cast<const uint8_t *>(request), sizeof(request) - 1);
  const bool ok = readUartExact(reply, sizeof(reply)) &&
                  memcmp(reply, expected, sizeof(reply)) == 0;
  Serial.println(ok ? "UART_TEST_OK" : "UART_TEST_FAILED");
  cameraUart.end();
  cameraUart.begin(kCameraBaud, SERIAL_8N1, kCameraRxPin, kCameraTxPin);
}

bool writeUsbExact(const uint8_t *data, size_t length) {
  size_t sent = 0;
  uint32_t lastProgressAt = millis();
  while (sent < length) {
    if (!Serial || millis() - lastProgressAt >= kTcpWriteTimeoutMs) {
      return false;
    }
    const int available = Serial.availableForWrite();
    if (available <= 0) {
      delay(1);
      continue;
    }
    const size_t count = Serial.write(data + sent,
        min(length - sent, static_cast<size_t>(available)));
    if (count) {
      sent += count;
      lastProgressAt = millis();
    }
  }
  return true;
}

void handleUsbDiagnostic() {
  if (!Serial.available()) {
    return;
  }
  const int command = Serial.read();
  if (command == '?') {
    printNetworkInfo();
    Serial.printf("Flash=%u PSRAM=%u CameraRX=%d CameraTX=%d Baud=%lu\n",
        ESP.getFlashChipSize(), ESP.getPsramSize(), kCameraRxPin, kCameraTxPin,
        static_cast<unsigned long>(kCameraBaud));
    Serial.println("USB diagnostic: T=115200 wiring ping, J=one validated RSV1 frame");
  } else if (command == 'T') {
    cameraWiringTest();
  } else if (command == 'J') {
    const uint8_t request = 'R';
    FrameHeader header{};
    if (cameraUart.write(&request, 1) == 1 && receiveFrame(header)) {
      if (writeUsbExact(header.bytes, sizeof(header.bytes))) {
        writeUsbExact(jpegBuffer, header.jpegSize);
      }
    } else {
      Serial.println("USB_FRAME_FAILED");
    }
  }
}

void handleDrive() {
  if (!controlServer.hasArg("throttle") || !controlServer.hasArg("steering")) {
    controlServer.send(400, "text/plain", "missing chassis command");
    return;
  }
  long throttle = controlServer.arg("throttle").toInt();
  long steering = controlServer.arg("steering").toInt();
  if (throttle < -1000 || throttle > 1000 || steering < -1000 || steering > 1000) {
    controlServer.send(400, "text/plain", "wheel command out of range");
    return;
  }
  char command[32];
  int length = snprintf(command, sizeof(command), "C,%ld,%ld\r\n", throttle, steering);
  if (length <= 0 || motionUart.write(reinterpret_cast<uint8_t *>(command), length) != static_cast<size_t>(length)) {
    controlServer.send(503, "text/plain", "STM32 UART write failed");
    return;
  }
  if (unackedCommandSince == 0U) {
    unackedCommandSince = millis();
  }
  snprintf(latestMotionCommand, sizeof(latestMotionCommand), "C %ld/%ld", throttle, steering);
  strlcpy(latestMotionAck, "等待F407应答", sizeof(latestMotionAck));
  lastDriveCommandAt = millis();
  controlSessionStarted = true;
  motionWasActive = throttle != 0 || steering != 0;
  controlServer.send(200, "text/plain", "OK");
}

void handleClaw() {
  const String angleArg = controlServer.arg("angle");
  if (angleArg.length() == 0U || angleArg.length() > 3U) {
    controlServer.send(400, "text/plain", "invalid claw angle");
    return;
  }
  for (size_t i = 0; i < angleArg.length(); ++i) {
    if (angleArg[i] < '0' || angleArg[i] > '9') {
      controlServer.send(400, "text/plain", "invalid claw angle");
      return;
    }
  }
  const long angle = angleArg.toInt();
  if (angle > 180L) {
    controlServer.send(400, "text/plain", "claw angle out of range");
    return;
  }
  char command[32];
  const int length = snprintf(command, sizeof(command), "S,2,%ld\r\nS,3,%ld\r\n",
                              180L - angle, angle);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(command) ||
      motionUart.write(reinterpret_cast<const uint8_t *>(command),
                       static_cast<size_t>(length)) != static_cast<size_t>(length)) {
    controlServer.send(503, "text/plain", "STM32 UART write failed");
    return;
  }
  controlServer.send(200, "text/plain", "OK");
}

void handleStatus() {
  char json[512];
  const char *ack = latestMotionAck;
  if (unackedCommandSince != 0U && millis() - unackedCommandSince >= 700U) {
    ack = "F407未应答";
  }
  snprintf(json, sizeof(json), "{\"telemetry\":\"%s\",\"uart\":%s,\"ack\":\"%s\",\"command\":\"%s\"}",
           latestTelemetry, hasTelemetry && millis() - latestTelemetryAt <= 1000U ? "true" : "false",
           ack, latestMotionCommand);
  controlServer.send(200, "application/json", json);
}

void serviceMotionUart() {
  while (motionUart.available() > 0) {
    int value = motionUart.read();
    if (value < 0) break;
    if (value == '\r' || value == '\n') {
      if (motionLineLength > 0) {
        motionLine[motionLineLength] = '\0';
        if (motionLine[0] == 'T' && motionLine[1] == ',') {
          strlcpy(latestTelemetry, motionLine, sizeof(latestTelemetry));
          latestTelemetryAt = millis();
          hasTelemetry = true;
        } else if (strcmp(motionLine, "A,OK") == 0) {
          unackedCommandSince = 0U;
          strlcpy(latestMotionAck, "F407已确认", sizeof(latestMotionAck));
        } else if (motionLine[0] == 'E' && motionLine[1] == ',') {
          unackedCommandSince = 0U;
          strlcpy(latestMotionAck, motionLine, sizeof(latestMotionAck));
        }
        motionLineLength = 0;
      }
    } else if (motionLineLength < sizeof(motionLine) - 1) {
      motionLine[motionLineLength++] = static_cast<char>(value);
    } else {
      motionLineLength = 0;
    }
  }
}

void cameraTask(void *parameter) {
  (void)parameter;
  for (;;) {
    WiFiClient client = server.available();
    if (!client) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    client.setNoDelay(true);
    Serial.printf("Camera client connected: %s\n", client.remoteIP().toString().c_str());
    while (client.connected()) {
      const uint8_t request = 'R';
      if (cameraUart.write(&request, 1) != 1) break;
      FrameHeader header{};
      if (!receiveFrame(header)) continue;
      if (!forwardFrame(client, header) || !waitForFrameAck(client, header.sequence)) break;
      Serial.printf("Forwarded frame #%lu (%ux%u, %lu bytes)\n",
                    static_cast<unsigned long>(header.sequence), header.width, header.height,
                    static_cast<unsigned long>(header.jpegSize));
    }
    client.stop();
    Serial.println("Camera client disconnected");
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("RescueBot ESP32-S3 camera gateway starting");

  cameraUart.setRxBufferSize(8192);
  cameraUart.begin(kCameraBaud, SERIAL_8N1, kCameraRxPin, kCameraTxPin);
  motionUart.setRxBufferSize(2048);
  motionUart.begin(kMotionBaud, SERIAL_8N1, kMotionRxPin, kMotionTxPin);
  motionUart.print("M,0,0\r\n");  // Cancel timed startup motion and hold stopped.

  if (!psramFound()) {
    Serial.println("ERROR: PSRAM not detected; refusing to relay incomplete frames");
    while (true) {
      delay(1000);
    }
  }
  jpegBuffer = static_cast<uint8_t *>(ps_malloc(kMaxJpegSize));
  if (jpegBuffer == nullptr) {
    Serial.println("ERROR: cannot allocate JPEG frame buffer in PSRAM");
    while (true) {
      delay(1000);
    }
  }

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  if (!WiFi.softAP(kApSsid, kApPassword, kApChannel, false, 1)) {
    Serial.println("ERROR: failed to start Wi-Fi access point");
    while (true) {
      delay(1000);
    }
  }

  server.begin();
  server.setNoDelay(true);
  controlServer.on("/", HTTP_GET, []() {
    controlServer.send_P(200, "text/html; charset=utf-8", kControlPage);
  });
  controlServer.on("/api/drive", HTTP_POST, handleDrive);
  controlServer.on("/api/claw", HTTP_POST, handleClaw);
  controlServer.on("/api/status", HTTP_GET, handleStatus);
  controlServer.begin();
  printNetworkInfo();
  Serial.printf("Camera UART: %lu baud, RX GPIO%d, TX GPIO%d\n",
                static_cast<unsigned long>(kCameraBaud), kCameraRxPin,
                kCameraTxPin);
  Serial.printf("PSRAM frame buffer: %u bytes\n",
                static_cast<unsigned>(kMaxJpegSize));
  const BaseType_t taskCreated = xTaskCreatePinnedToCore(
      cameraTask,
      "camera-server",
      4096,
      nullptr,
      1,
      nullptr,
      0);
  if (taskCreated != pdPASS) {
    Serial.println("ERROR: could not create camera server task");
  }
}

void loop() {
  controlServer.handleClient();
  serviceMotionUart();
  if (!controlSessionStarted && millis() - lastStartupStopAt >= 250U) {
    motionUart.print("M,0,0\r\n");
    lastStartupStopAt = millis();
  }
  if (motionWasActive && millis() - lastDriveCommandAt >= kMotionDeadmanMs) {
    motionUart.print("M,0,0\r\n");
    motionWasActive = false;
    Serial.println("Motion deadman: stopped motors");
  }
  handleUsbDiagnostic();
  delay(1);
}
