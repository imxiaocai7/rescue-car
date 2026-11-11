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
char motionLine[128] = {0};
size_t motionLineLength = 0;
char latestTelemetry[128] = "waiting for STM32 telemetry";
uint32_t lastDriveCommandAt = 0;
uint32_t lastStartupStopAt = 0;
bool motionWasActive = false;
bool controlSessionStarted = false;

const char kControlPage[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta charset="utf-8"><title>RescueBot 遥控</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f5f7;color:#17202a;font:16px system-ui,"Microsoft YaHei",sans-serif;display:grid;place-items:center;min-height:100vh}
main{width:min(92vw,400px);padding:22px;background:white;border:1px solid #e2e6ea;border-radius:16px}h1{font-size:21px;margin:0 0 8px}.sub{color:#667085;font-size:13px;margin-bottom:18px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin:16px 0}.pad button,.stop{height:66px;border:1px solid #cfd6dd;border-radius:12px;background:#f8fafb;color:#17202a;font-size:24px;touch-action:none}.pad button:active{background:#dcecff;border-color:#4688d6}.stop{width:100%;height:52px;background:#fff1f0;border-color:#f3b6b2;color:#b42318;font-size:17px;font-weight:600}
label{display:flex;justify-content:space-between;margin-top:14px;font-size:14px}input{width:100%;margin:10px 0}pre{white-space:pre-wrap;background:#f7f8fa;padding:12px;border-radius:10px;font:13px ui-monospace,monospace;min-height:56px}.status{font-size:13px;color:#667085}
</style><main><h1>RescueBot 遥控</h1><div class="sub">按住方向键行驶，松开即停车</div>
<label>速度 <span id="speedText">800‰</span></label><input id="speed" type="range" min="700" max="1000" step="50" value="800">
<div class="pad"><span></span><button data-dir="forward">↑</button><span></span><button data-dir="left">←</button><button data-dir="stop">■</button><button data-dir="right">→</button><span></span><button data-dir="back">↓</button><span></span></div>
<button class="stop" id="stop">紧急停车</button><label>STM32 遥测</label><pre id="telemetry">等待连接…</pre><div class="status" id="net">连接中</div></main>
<script>
const speed=document.querySelector('#speed'),speedText=document.querySelector('#speedText'),telemetry=document.querySelector('#telemetry'),net=document.querySelector('#net');let direction='stop',timer;
speed.oninput=()=>speedText.textContent=speed.value+'‰';
async function send(){let d=Number(speed.value),l=0,r=0;if(direction==='forward')l=r=d;if(direction==='back')l=r=-d;if(direction==='left'){l=-d;r=d}if(direction==='right'){l=d;r=-d}try{let x=await fetch('/api/drive',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`left=${l}&right=${r}`});net.textContent=x.ok?'控制链路正常':'发送失败'}catch(e){net.textContent='ESP32 连接中断'}}
function release(){direction='stop';if(timer){clearInterval(timer);timer=null}send()}
document.querySelectorAll('[data-dir]').forEach(b=>{b.onpointerdown=e=>{e.preventDefault();direction=b.dataset.dir;if(direction==='stop'){release();return}send();timer=setInterval(send,100)};b.onpointerup=release;b.onpointercancel=release;b.onpointerleave=e=>{if(e.buttons)release()}});
document.querySelector('#stop').onclick=release;window.addEventListener('blur',release);document.addEventListener('visibilitychange',()=>{if(document.hidden)release()});
async function poll(){try{let r=await fetch('/api/status',{cache:'no-store'});let x=await r.json();telemetry.textContent=x.telemetry;net.textContent=`Wi-Fi 已连接 · STM32 UART ${x.uart?'在线':'等待数据'}`}catch(e){net.textContent='ESP32 连接中断'}}setInterval(poll,300);poll();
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
  if (!controlServer.hasArg("left") || !controlServer.hasArg("right")) {
    controlServer.send(400, "text/plain", "missing wheel command");
    return;
  }
  long left = controlServer.arg("left").toInt();
  long right = controlServer.arg("right").toInt();
  if (left < -1000 || left > 1000 || right < -1000 || right > 1000) {
    controlServer.send(400, "text/plain", "wheel command out of range");
    return;
  }
  char command[32];
  int length = snprintf(command, sizeof(command), "M,%ld,%ld\r\n", left, right);
  if (length <= 0 || motionUart.write(reinterpret_cast<uint8_t *>(command), length) != static_cast<size_t>(length)) {
    controlServer.send(503, "text/plain", "STM32 UART write failed");
    return;
  }
  lastDriveCommandAt = millis();
  controlSessionStarted = true;
  motionWasActive = left != 0 || right != 0;
  controlServer.send(200, "text/plain", "OK");
}

void handleStatus() {
  char json[200];
  snprintf(json, sizeof(json), "{\"telemetry\":\"%s\",\"uart\":%s}",
           latestTelemetry, strstr(latestTelemetry, "waiting") ? "false" : "true");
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
