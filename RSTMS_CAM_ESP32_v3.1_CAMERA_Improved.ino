/***************************************************************************
 * MBC REMOTE SATELLITE TRANSMISSION SITE MANAGEMENT SYSTEM (RSTMS)
 * ESP32-CAM Firmware
 *
 ***************************************************************************/

#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// =============================================================================
// CAMERA PINS – AI Thinker
// =============================================================================

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// =============================================================================
// CONFIG
// =============================================================================

#define DEBUG_BAUD           115200

// Evidence photos – keep small for reliable SIM800L upload later
// Quality: higher number = more compression = smaller file (range ~10–63)
#define EVIDENCE_FRAMESIZE   FRAMESIZE_QVGA   // 320×240
#define EVIDENCE_QUALITY     15               // was 12 – smaller files, less TX energy
#define CAMERA_XCLK_HZ       10000000         // 10 MHz – enough for QVGA, lower power

// ESP-NOW
#define ESPNOW_MAGIC         0xA5
#define ESPNOW_DATA_MAX      200
// Channel 6 is often less congested than 1 on busy 2.4 GHz sites.
// MUST be identical on MCU and CAM.
#define ESPNOW_CHANNEL       6
#define ESPNOW_SEND_RETRIES  5
#define ESPNOW_SEND_DELAY_US 300
#define ACK_TIMEOUT_MS       80
#define ACK_MAX_RETRIES      8

// Special seq values for control ACKs
#define ACK_SEQ_HEADER       0xFFFE
#define ACK_SEQ_END          0xFFFD

// ***** SET THIS TO THE MAC ADDRESS OF THE MAIN MCU (ESP32-WROOM) *****
// After first boot of the MCU, copy the MAC printed on its Serial monitor.
uint8_t MCU_MAC[6] = {0xB0, 0xCB, 0xD8, 0xCE, 0x44, 0x10};  // <-- CHANGE ME

// =============================================================================
// ESP-NOW PACKET FORMAT (must match MCU side exactly)
// =============================================================================

enum {
  PKT_HEADER = 1,   // image transfer header
  PKT_DATA   = 2,   // image data chunk
  PKT_END    = 3,   // image transfer end
  PKT_CMD    = 10,  // MCU → CAM command string
  PKT_RSP    = 11,  // CAM → MCU response string
  PKT_ACK    = 12,  // MCU → CAM acknowledgement (seq = accepted)
  PKT_NACK   = 13   // MCU → CAM negative ack (seq = missing / expected)
};

typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  type;
  uint16_t seq;
  uint16_t total_chunks;
  uint32_t total_size;
  uint16_t data_len;
  uint8_t  data[ESPNOW_DATA_MAX];
} EspNowPacket;

// =============================================================================
// STATE
// =============================================================================

bool cameraReady = false;
bool sdReady     = false;
bool espnowReady = false;
unsigned long pictureCounter = 0;

// Command received from MCU (filled in recv callback, processed in loop)
volatile bool pendingCmd = false;
char cmdBuffer[ESPNOW_DATA_MAX + 1];

// ACK/NACK from MCU (for stop-and-wait image TX)
volatile bool     ackReceived  = false;
volatile uint16_t ackSeq       = 0;
volatile bool     nackReceived = false;
volatile uint16_t nackSeq      = 0;

// =============================================================================
// PROTOTYPES
// =============================================================================

void initializeCamera();
void initializeSD();
void initializeEspNow();
void onDataRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* data, int len);
String generateFileName();
String captureAndSave();
void processCommand(const String& cmd);
bool sendResponse(const char* msg);
bool sendFileEspNow(const String& path);
void listImages();
bool deleteImage(const String& filename);
bool espnowSendPacket(EspNowPacket& pkt, size_t len);
bool waitForAck(uint16_t expectedSeq, uint32_t timeoutMs = ACK_TIMEOUT_MS);
bool sendPacketUntilAck(EspNowPacket& pkt, size_t len, uint16_t expectedAckSeq);

// =============================================================================
// SETUP
// =============================================================================

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);   // disable brown-out

  // Serial is DEBUG ONLY – never used for MCU communication
  Serial.begin(DEBUG_BAUD);
  delay(1500);

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("  MBC RSTMS - ESP32-CAM v3.1"));
  Serial.println(F("  Link: ESP-NOW only | CAPTURE=no-stream"));
  Serial.println(F("  ACK retransmit | ch6 | low-power cam"));
  Serial.println(F("========================================"));

  initializeEspNow();
  initializeCamera();
  initializeSD();

  // Allow WiFi modem sleep when idle (saves power; ESP-NOW still works)
  WiFi.setSleep(true);

  if (cameraReady && sdReady && espnowReady) {
    Serial.println(F("[OK] READY – waiting for MCU commands over ESP-NOW"));
  } else {
    Serial.println(F("[ERR] INIT_FAILED"));
  }
}

// =============================================================================
// LOOP
// =============================================================================

void loop() {
  if (pendingCmd) {
    pendingCmd = false;
    String cmd = String(cmdBuffer);
    cmd.trim();
    if (cmd.length() > 0) {
      Serial.print(F("[CMD] "));
      Serial.println(cmd);
      processCommand(cmd);
    }
  }
  delay(1);
}

// =============================================================================
// ESP-NOW
// =============================================================================

void initializeEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print(F("CAM MAC: "));
  Serial.println(WiFi.macAddress());
  Serial.printf("Peer MCU MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                MCU_MAC[0], MCU_MAC[1], MCU_MAC[2],
                MCU_MAC[3], MCU_MAC[4], MCU_MAC[5]);
  Serial.printf("ESP-NOW channel: %d\n", ESPNOW_CHANNEL);

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("ESP-NOW init failed"));
    espnowReady = false;
    return;
  }

  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, MCU_MAC, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println(F("Failed to add MCU peer"));
    espnowReady = false;
    return;
  }

  espnowReady = true;
  Serial.println(F("ESP-NOW ready"));
}

// Recv callback – keep short
void onDataRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* data, int len) {
  if (len < (int)(sizeof(EspNowPacket) - ESPNOW_DATA_MAX)) return;
  const EspNowPacket* pkt = (const EspNowPacket*)data;
  if (pkt->magic != ESPNOW_MAGIC) return;

  if (pkt->type == PKT_CMD && pkt->data_len > 0 && pkt->data_len <= ESPNOW_DATA_MAX) {
    if (pendingCmd) return;   // drop if previous not yet processed
    memcpy((void*)cmdBuffer, pkt->data, pkt->data_len);
    cmdBuffer[pkt->data_len] = '\0';
    pendingCmd = true;
    return;
  }

  if (pkt->type == PKT_ACK) {
    ackSeq = pkt->seq;
    ackReceived = true;
    return;
  }

  if (pkt->type == PKT_NACK) {
    nackSeq = pkt->seq;
    nackReceived = true;
    return;
  }
}

bool espnowSendPacket(EspNowPacket& pkt, size_t len) {
  for (int attempt = 0; attempt < ESPNOW_SEND_RETRIES; attempt++) {
    if (esp_now_send(MCU_MAC, (uint8_t*)&pkt, len) == ESP_OK) {
      delayMicroseconds(ESPNOW_SEND_DELAY_US);
      return true;
    }
    delay(2);
  }
  return false;
}

bool waitForAck(uint16_t expectedSeq, uint32_t timeoutMs) {
  ackReceived  = false;
  nackReceived = false;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (ackReceived && ackSeq == expectedSeq) {
      ackReceived = false;
      return true;
    }
    if (nackReceived) {
      // Caller may handle NACK; for stop-and-wait we treat as failure for this attempt
      nackReceived = false;
      return false;
    }
    delay(1);
  }
  return false;
}

// Send packet and retry until matching ACK or give up
bool sendPacketUntilAck(EspNowPacket& pkt, size_t len, uint16_t expectedAckSeq) {
  for (int attempt = 0; attempt < ACK_MAX_RETRIES; attempt++) {
    if (!espnowSendPacket(pkt, len)) {
      delay(5);
      continue;
    }
    if (waitForAck(expectedAckSeq, ACK_TIMEOUT_MS)) {
      return true;
    }
    // timeout or NACK → retransmit
  }
  return false;
}

bool sendResponse(const char* msg) {
  EspNowPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ESPNOW_MAGIC;
  pkt.type  = PKT_RSP;
  size_t n  = strlen(msg);
  if (n > ESPNOW_DATA_MAX) n = ESPNOW_DATA_MAX;
  pkt.data_len = n;
  memcpy(pkt.data, msg, n);
  size_t packetLen = sizeof(EspNowPacket) - ESPNOW_DATA_MAX + n;
  bool ok = espnowSendPacket(pkt, packetLen);
  Serial.printf("[RSP] %s %s\n", msg, ok ? "OK" : "FAIL");
  return ok;
}

// =============================================================================
// CAMERA INIT (lower power: 10 MHz XCLK, higher JPEG compression)
// =============================================================================

void initializeCamera() {
  // Capture memory statistics before allocating camera frame buffers.
  const uint32_t freeHeapBefore = ESP.getFreeHeap();
  const bool hasPSRAM = psramFound();
  const uint32_t freePSRAMBefore = hasPSRAM ? ESP.getFreePsram() : 0;

  Serial.printf("Free heap before camera: %u bytes | PSRAM: %s",
                (unsigned)freeHeapBefore, hasPSRAM ? "yes" : "no");
  if (hasPSRAM) {
    Serial.printf(" (%u bytes free)", (unsigned)freePSRAMBefore);
  }
  Serial.println();

  // Zero-initialize all camera driver fields before assigning the pins/settings.
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = CAMERA_XCLK_HZ;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = EVIDENCE_FRAMESIZE;
  config.jpeg_quality = EVIDENCE_QUALITY;

  // Prefer PSRAM for image buffers; fall back to one internal-RAM buffer.
  if (hasPSRAM) {
    config.fb_count    = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
    Serial.println(F("PSRAM found - 2 frame buffers in PSRAM, grab-when-empty"));
  } else {
    config.fb_count    = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
    Serial.println(F("PSRAM not found - using 1 frame buffer in DRAM"));
  }

  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", (unsigned)err);
    cameraReady = false;
    return;
  }

  cameraReady = true;
  Serial.printf("Camera ready (QVGA q=%d xclk=%uHz fb=%d)\n",
                EVIDENCE_QUALITY, (unsigned)CAMERA_XCLK_HZ, config.fb_count);
  Serial.printf("Free heap after camera: %u bytes",
                (unsigned)ESP.getFreeHeap());
  if (hasPSRAM) {
    Serial.printf(" | free PSRAM: %u bytes", (unsigned)ESP.getFreePsram());
  }
  Serial.println();
}

// =============================================================================
// SD INIT
// =============================================================================

void initializeSD() {
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println(F("SD_MMC mount failed"));
    sdReady = false;
    return;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println(F("No SD card"));
    sdReady = false;
    return;
  }

  if (!SD_MMC.exists("/pending"))  SD_MMC.mkdir("/pending");
  if (!SD_MMC.exists("/uploaded")) SD_MMC.mkdir("/uploaded");

  sdReady = true;
  Serial.println(F("SD card ready"));
}

// =============================================================================
// CAPTURE
// =============================================================================

String generateFileName() {
  pictureCounter++;
  return "offair_" + String(millis()) + "_" + String(pictureCounter) + ".jpg";
}

String captureAndSave() {
  if (!cameraReady || !sdReady) return "";

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println(F("CAPTURE FAILED – no frame"));
    return "";
  }

  String filename = generateFileName();
  String path     = "/pending/" + filename;

  File file = SD_MMC.open(path.c_str(), FILE_WRITE);
  if (!file) {
    esp_camera_fb_return(fb);
    Serial.println(F("CAPTURE FAILED – cannot open file"));
    return "";
  }

  size_t written = file.write(fb->buf, fb->len);
  file.close();
  size_t fbLen = fb->len;
  esp_camera_fb_return(fb);

  if (written != fbLen) {
    SD_MMC.remove(path.c_str());
    Serial.println(F("CAPTURE FAILED – write incomplete"));
    return "";
  }

  Serial.printf("Saved %s (%u bytes)\n", filename.c_str(), (unsigned)fbLen);
  return filename;
}

// =============================================================================
// IMAGE STREAM OVER ESP-NOW (stop-and-wait ACK + retransmit)
// =============================================================================

bool sendFileEspNow(const String& path) {
  if (!espnowReady) {
    sendResponse("ERROR");
    return false;
  }

  File file = SD_MMC.open(path.c_str(), FILE_READ);
  if (!file) {
    sendResponse("ERROR");
    return false;
  }

  uint32_t fileSize = file.size();
  if (fileSize == 0) {
    file.close();
    sendResponse("ERROR");
    return false;
  }

  uint16_t totalChunks = (fileSize + ESPNOW_DATA_MAX - 1) / ESPNOW_DATA_MAX;

  // Text SIZE for MCU (same semantics as before)
  char sizeMsg[32];
  snprintf(sizeMsg, sizeof(sizeMsg), "SIZE:%lu", (unsigned long)fileSize);
  sendResponse(sizeMsg);

  EspNowPacket pkt;

  // --- HEADER (wait ACK_SEQ_HEADER) ---
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic        = ESPNOW_MAGIC;
  pkt.type         = PKT_HEADER;
  pkt.seq          = 0;
  pkt.total_chunks = totalChunks;
  pkt.total_size   = fileSize;
  if (!sendPacketUntilAck(pkt, sizeof(EspNowPacket) - ESPNOW_DATA_MAX, ACK_SEQ_HEADER)) {
    file.close();
    sendResponse("ERROR");
    Serial.println(F("HEADER not ACKed"));
    return false;
  }

  // --- DATA chunks (ACK with matching seq) ---
  // Keep a small cache of the last packet so NACK can retransmit without re-read complexity.
  // We use stop-and-wait: each seq must be ACKed before advancing.
  uint8_t lastData[ESPNOW_DATA_MAX];
  uint16_t lastDataLen = 0;
  uint16_t lastSeq = 0;

  uint16_t seq = 0;
  uint32_t sent = 0;
  while (sent < fileSize) {
    size_t toRead = min((size_t)ESPNOW_DATA_MAX, (size_t)(fileSize - sent));
    size_t got = file.read(pkt.data, toRead);
    if (got == 0) break;

    memcpy(lastData, pkt.data, got);
    lastDataLen = got;
    lastSeq = seq;

    pkt.magic        = ESPNOW_MAGIC;
    pkt.type         = PKT_DATA;
    pkt.seq          = seq;
    pkt.total_chunks = totalChunks;
    pkt.total_size   = fileSize;
    pkt.data_len     = got;

    size_t packetLen = sizeof(EspNowPacket) - ESPNOW_DATA_MAX + got;
    bool acked = false;
    for (int attempt = 0; attempt < ACK_MAX_RETRIES; attempt++) {
      // On retry after NACK for this seq, restore payload
      if (attempt > 0) {
        memcpy(pkt.data, lastData, lastDataLen);
        pkt.data_len = lastDataLen;
        pkt.seq = lastSeq;
        packetLen = sizeof(EspNowPacket) - ESPNOW_DATA_MAX + lastDataLen;
      }
      if (!espnowSendPacket(pkt, packetLen)) {
        delay(5);
        continue;
      }
      ackReceived  = false;
      nackReceived = false;
      unsigned long t0 = millis();
      while (millis() - t0 < ACK_TIMEOUT_MS) {
        if (ackReceived && ackSeq == seq) {
          acked = true;
          break;
        }
        if (nackReceived && nackSeq == seq) {
          // explicit request to resend this seq
          nackReceived = false;
          break;
        }
        delay(1);
      }
      if (acked) break;
    }

    if (!acked) {
      file.close();
      sendResponse("ERROR");
      Serial.printf("DATA seq %u not ACKed\n", seq);
      return false;
    }

    sent += got;
    seq++;
  }
  file.close();

  // --- END ---
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic        = ESPNOW_MAGIC;
  pkt.type         = PKT_END;
  pkt.seq          = seq;
  pkt.total_chunks = totalChunks;
  pkt.total_size   = fileSize;
  if (!sendPacketUntilAck(pkt, sizeof(EspNowPacket) - ESPNOW_DATA_MAX, ACK_SEQ_END)) {
    sendResponse("ERROR");
    Serial.println(F("END not ACKed"));
    return false;
  }

  sendResponse("END");
  Serial.printf("Image sent OK: %u bytes in %u chunks (ACK mode)\n",
                (unsigned)fileSize, (unsigned)totalChunks);
  return true;
}

// =============================================================================
// COMMAND PROCESSOR
// =============================================================================

void processCommand(const String& cmd) {
  if (cmd == "STATUS") {
    sendResponse((cameraReady && sdReady && espnowReady) ? "READY" : "NOT_READY");
    return;
  }

  // CAPTURE: save only – do NOT stream (optimisation 1)
  // MCU will request the file later with SEND: when GSM is good
  if (cmd == "CAPTURE") {
    String filename = captureAndSave();
    if (filename.length() > 0) {
      char msg[64];
      snprintf(msg, sizeof(msg), "SAVED:%s", filename.c_str());
      sendResponse(msg);
      Serial.println(F("CAPTURE done – stream deferred until SEND"));
    } else {
      sendResponse("ERROR");
    }
    return;
  }

  if (cmd.startsWith("SEND:")) {
    String filename = cmd.substring(5);
    filename.trim();
    String path = "/pending/" + filename;
    if (SD_MMC.exists(path.c_str())) {
      sendFileEspNow(path);
    } else {
      path = "/uploaded/" + filename;
      if (SD_MMC.exists(path.c_str())) {
        sendFileEspNow(path);
      } else {
        sendResponse("NOTFOUND");
      }
    }
    return;
  }

  if (cmd == "LIST") {
    listImages();
    return;
  }

  if (cmd.startsWith("DELETE:")) {
    String filename = cmd.substring(7);
    filename.trim();
    sendResponse(deleteImage(filename) ? "DELETED" : "NOTFOUND");
    return;
  }

  sendResponse("UNKNOWN");
}

// =============================================================================
// FILE HELPERS
// =============================================================================

void listImages() {
  File root = SD_MMC.open("/pending");
  if (!root) {
    sendResponse("END");
    return;
  }
  File file = root.openNextFile();
  while (file) {
    if (!file.isDirectory()) {
      sendResponse(file.name());
    }
    file = root.openNextFile();
  }
  sendResponse("END");
}

bool deleteImage(const String& filename) {
  String path = "/pending/" + filename;
  if (SD_MMC.exists(path.c_str())) return SD_MMC.remove(path.c_str());
  path = "/uploaded/" + filename;
  if (SD_MMC.exists(path.c_str())) return SD_MMC.remove(path.c_str());
  return false;
}
