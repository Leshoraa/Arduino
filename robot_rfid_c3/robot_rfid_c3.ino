#include <Arduino.h>
#include <MFRC522.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// ============================================================
// robot_rfid_c3: Node RFID RC522 -> kirim perintah via ESP-NOW
// ke ESP32-S3 ALL-IN-ONE (robot_rc_s3: RC + TCRT5000 + Lengan 4-DOF).
// Hanya 2 board total!
// Board : ESP32-C3 (USB native /dev/ttyACM0, CDCOnBoot=cdc)
// WAJIB : VCC RC522 ke 3.3V (JANGAN 5V!)
// ============================================================

constexpr uint8_t PIN_RST  = 10;
constexpr uint8_t PIN_MISO = 5;
constexpr uint8_t PIN_MOSI = 6;
constexpr uint8_t PIN_SCK  = 4;
constexpr uint8_t PIN_SS   = 7;  // NSS / SDA

// --- Konfigurasi ESP-NOW ---
constexpr uint8_t WIFI_CHANNEL = 1;
// Default broadcast untuk uji awal. Untuk unicast, isi MAC asli robot_rc_s3.
uint8_t RC_MAC_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// --- Mapping UID kartu RFID ke nomor loker ---
// Ganti dengan UID kartu asli milikmu (tercetak di Serial saat tap kartu).
const uint8_t UID_LEN_LOKER_1 = 4;
const uint8_t UID_LOKER_1[] = {0xDE, 0xAD, 0xBE, 0x01};  // <-- PLACEHOLDER

const uint8_t UID_LEN_LOKER_2 = 4;
const uint8_t UID_LOKER_2[] = {0xDE, 0xAD, 0xBE, 0x02};  // <-- PLACEHOLDER

// Protokol paket bersama (harus identik dengan robot_rc_s3)
constexpr uint16_t PKT_MAGIC   = 0x5242;  // "RB"
constexpr uint8_t  PKT_VERSION = 3;

enum MsgType : uint8_t {
  MSG_CMD_GO_LOCKER = 1,  // RFID (C3) -> RC+Lengan (S3)
  MSG_CMD_ESTOP     = 2,  // RFID (C3) -> RC+Lengan (S3)
  MSG_EVT_STATUS    = 3   // RC+Lengan (S3) -> RFID (C3)
};

enum RobotStatus : uint8_t {
  ST_IDLE            = 0,
  ST_PICKING_BASE    = 1,
  ST_GOING_TO_LOCKER = 2,
  ST_DROPPING_LOCKER = 3,
  ST_RETURNING_BASE  = 4,
  ST_DONE_AT_BASE    = 5,
  ST_ESTOPPED        = 6,
  ST_ERROR           = 7
};

struct __attribute__((packed)) RobotPacket {
  uint16_t magic;
  uint8_t  version;
  uint8_t  msgType;
  uint8_t  lockerId;
  uint8_t  status;
  uint16_t seq;
};

MFRC522 rfid(PIN_SS, PIN_RST);
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool hasRxPacket = false;
RobotPacket rxPacketCopy = {};
uint8_t rxSrcMacCopy[6] = {};

volatile bool hasTxResult = false;
volatile esp_now_send_status_t lastTxStatus = ESP_NOW_SEND_FAIL;

bool robotBusy = false;
uint16_t txSeq = 0;
unsigned long lastScanMs = 0;
unsigned long lastBusySentMs = 0;
constexpr unsigned long SCAN_INTERVAL_MS = 60;
constexpr unsigned long BUSY_TIMEOUT_MS = 60000;

void printMac(const uint8_t* mac) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool isBroadcastMac(const uint8_t* mac) {
  for (uint8_t i = 0; i < 6; i++) {
    if (mac[i] != 0xFF) return false;
  }
  return true;
}

const char* statusName(uint8_t st) {
  switch (st) {
    case ST_IDLE:            return "IDLE";
    case ST_PICKING_BASE:    return "AMBIL_DI_BASE";
    case ST_GOING_TO_LOCKER: return "MENUJU_LOKER";
    case ST_DROPPING_LOCKER: return "TARUH_DI_LOKER";
    case ST_RETURNING_BASE:  return "MUNDUR_KE_BASE";
    case ST_DONE_AT_BASE:    return "SELESAI_DI_BASE";
    case ST_ESTOPPED:        return "ESTOP";
    case ST_ERROR:           return "ERROR";
    default:                 return "UNKNOWN";
  }
}

bool uidEquals(const MFRC522::Uid& uid, const uint8_t* expected, uint8_t expectedLen) {
  if (uid.size != expectedLen) return false;
  return memcmp(uid.uidByte, expected, expectedLen) == 0;
}

void printUidFormatted(const MFRC522::Uid& uid) {
  for (byte i = 0; i < uid.size; i++) {
    if (i > 0) Serial.print(':');
    if (uid.uidByte[i] < 0x10) Serial.print('0');
    Serial.print(uid.uidByte[i], HEX);
  }
}

void printUidArraySnippet(const MFRC522::Uid& uid) {
  Serial.print("{");
  for (byte i = 0; i < uid.size; i++) {
    if (i > 0) Serial.print(", ");
    Serial.printf("0x%02X", uid.uidByte[i]);
  }
  Serial.print("}");
}

void printVersionStatus() {
  const byte ver = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.printf("RC522 VersionReg: 0x%02X -> ", ver);
  switch (ver) {
    case 0x91: Serial.println("OK (MFRC522 v1.0)"); break;
    case 0x92: Serial.println("OK (MFRC522 v2.0)"); break;
    case 0x88: Serial.println("OK (Clone FM17522)"); break;
    case 0x12: Serial.println("OK (Clone/compatible)"); break;
    case 0x00:
    case 0xFF:
      Serial.println("GAGAL! Cek wiring RST=10 MISO=5 MOSI=6 SCK=4 NSS=7 & VCC=3.3V.");
      break;
    default:
      Serial.println("Terdeteksi (versi tidak umum)");
      break;
  }
}

bool ensurePeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

bool sendPacket(uint8_t msgType, uint8_t lockerId) {
  RobotPacket pkt = {};
  pkt.magic = PKT_MAGIC;
  pkt.version = PKT_VERSION;
  pkt.msgType = msgType;
  pkt.lockerId = lockerId;
  pkt.status = ST_IDLE;
  pkt.seq = ++txSeq;

  ensurePeer(RC_MAC_ADDR);
  const esp_err_t res = esp_now_send(RC_MAC_ADDR, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  if (res != ESP_OK) {
    Serial.printf("[ESPNOW] Gagal kirim (err=%d)\n", static_cast<int>(res));
    return false;
  }
  Serial.printf("[TX] msg=%u loker=%u seq=%u -> ", msgType, lockerId, pkt.seq);
  printMac(RC_MAC_ADDR);
  Serial.println();
  return true;
}

void triggerLocker(uint8_t lockerId, const char* source) {
  if (robotBusy && (millis() - lastBusySentMs < BUSY_TIMEOUT_MS)) {
    Serial.printf("[SKIP] Robot masih sibuk! Tunggu selesai atau tekan 'x' (E-STOP). (sumber: %s)\n", source);
    return;
  }
  if (sendPacket(MSG_CMD_GO_LOCKER, lockerId)) {
    robotBusy = true;
    lastBusySentMs = millis();
    Serial.printf("[CMD] Ambil di BASE -> antar & taruh ke LOKER %u (%s).\n", lockerId, source);
  }
}

void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr || len != static_cast<int>(sizeof(RobotPacket))) {
    return;
  }
  RobotPacket incoming = {};
  memcpy(&incoming, data, sizeof(incoming));
  if (incoming.magic != PKT_MAGIC || incoming.version != PKT_VERSION) {
    return;
  }
  portENTER_CRITICAL(&rxMux);
  rxPacketCopy = incoming;
  memcpy(rxSrcMacCopy, info->src_addr, 6);
  hasRxPacket = true;
  portEXIT_CRITICAL(&rxMux);
}

void onEspNowSent(const esp_now_send_info_t* /*tx_info*/, esp_now_send_status_t status) {
  portENTER_CRITICAL(&rxMux);
  lastTxStatus = status;
  hasTxResult = true;
  portEXIT_CRITICAL(&rxMux);
}

void printHelp() {
  Serial.println();
  Serial.println("=== robot_rfid_c3 (2-Board Mode: C3 RFID -> S3 RC+Lengan) ===");
  Serial.print("MAC C3 ini  : ");
  Serial.println(WiFi.macAddress());
  Serial.print("Target S3   : ");
  printMac(RC_MAC_ADDR);
  Serial.println(isBroadcastMac(RC_MAC_ADDR) ? " (BROADCAST - siap uji awal)" : " (UNICAST)");
  Serial.printf("Channel WiFi: %u | Busy: %s\n", WIFI_CHANNEL, robotBusy ? "YA" : "TIDAK");
  Serial.printf("Pin SPI     : SCK=%u MISO=%u MOSI=%u NSS=%u RST=%u\n",
                PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST);
  printVersionStatus();
  Serial.println("Perintah Serial (115200 baud):");
  Serial.println("  1 / 2 : Tes kirim perintah LOKER 1 / LOKER 2 tanpa kartu");
  Serial.println("  x     : Kirim E-STOP ke S3 & reset busy");
  Serial.println("  u     : Lepas kunci busy lokal");
  Serial.println("  v / r : Cek VersionReg / init ulang RC522");
  Serial.println("  m / h : Cetak MAC address & bantuan");
  Serial.println("=============================================================");
}

void handleSerial(char raw) {
  switch (tolower(raw)) {
    case '\r':
    case '\n':
    case '\t':
      break;
    case '1': triggerLocker(1, "Serial"); break;
    case '2': triggerLocker(2, "Serial"); break;
    case 'x':
    case ' ':
      robotBusy = false;
      sendPacket(MSG_CMD_ESTOP, 0);
      Serial.println("[ESTOP] Perintah berhenti darurat dikirim.");
      break;
    case 'u':
      robotBusy = false;
      Serial.println("[INFO] Status busy direset ke IDLE.");
      break;
    case 'v': printVersionStatus(); break;
    case 'r':
      rfid.PCD_Init();
      delay(50);
      printVersionStatus();
      break;
    case 'm':
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  const unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 2500)) {
    delay(10);
  }

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS);
  rfid.PCD_Init();
  delay(50);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] esp_now_init gagal!");
  } else {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSent);
    if (!ensurePeer(RC_MAC_ADDR)) {
      Serial.println("[ERR] Gagal menambah peer ESP-NOW!");
    }
  }

  printHelp();
}

void loop() {
  uint8_t budget = 16;
  while (Serial.available() > 0 && budget-- > 0) {
    handleSerial(static_cast<char>(Serial.read()));
  }

  bool txDone = false;
  esp_now_send_status_t txSt = ESP_NOW_SEND_FAIL;
  portENTER_CRITICAL(&rxMux);
  if (hasTxResult) {
    txDone = true;
    txSt = lastTxStatus;
    hasTxResult = false;
  }
  portEXIT_CRITICAL(&rxMux);
  if (txDone && !isBroadcastMac(RC_MAC_ADDR)) {
    Serial.printf("[TX-ACK] %s\n", (txSt == ESP_NOW_SEND_SUCCESS) ? "OK" : "GAGAL (S3 tidak merespons)");
  }

  bool gotRx = false;
  RobotPacket pkt = {};
  uint8_t srcMac[6] = {};
  portENTER_CRITICAL(&rxMux);
  if (hasRxPacket) {
    gotRx = true;
    pkt = rxPacketCopy;
    memcpy(srcMac, rxSrcMacCopy, 6);
    hasRxPacket = false;
  }
  portEXIT_CRITICAL(&rxMux);

  if (gotRx && pkt.msgType == MSG_EVT_STATUS) {
    Serial.print("[RX-STATUS] dari ");
    printMac(srcMac);
    Serial.printf(" | loker=%u | status=%s | seq=%u\n",
                  pkt.lockerId, statusName(pkt.status), pkt.seq);
    if (pkt.status == ST_IDLE || pkt.status == ST_DONE_AT_BASE ||
        pkt.status == ST_ESTOPPED || pkt.status == ST_ERROR) {
      robotBusy = false;
    }
  }

  if (robotBusy && (millis() - lastBusySentMs >= BUSY_TIMEOUT_MS)) {
    robotBusy = false;
    Serial.println("[WARN] Timeout menunggu selesai dari S3; kunci busy dibuka.");
  }

  const unsigned long now = millis();
  if (now - lastScanMs < SCAN_INTERVAL_MS) {
    return;
  }
  lastScanMs = now;

  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    return;
  }

  Serial.print("[RFID] UID: ");
  printUidFormatted(rfid.uid);
  Serial.print(" | Tipe: ");
  Serial.println(rfid.PICC_GetTypeName(rfid.PICC_GetType(rfid.uid.sak)));

  if (uidEquals(rfid.uid, UID_LOKER_1, UID_LEN_LOKER_1)) {
    triggerLocker(1, "RFID");
  } else if (uidEquals(rfid.uid, UID_LOKER_2, UID_LEN_LOKER_2)) {
    triggerLocker(2, "RFID");
  } else {
    Serial.print("  -> UID belum terdaftar! Salin ke UID_LOKER_1 / UID_LOKER_2: ");
    printUidArraySnippet(rfid.uid);
    Serial.println();
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}
