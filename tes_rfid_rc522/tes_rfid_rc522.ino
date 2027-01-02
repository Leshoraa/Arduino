#include <Arduino.h>
#include <MFRC522.h>
#include <SPI.h>

// ============================================================
// tes_rfid_rc522: Uji baca kartu/tag RFID RC522 (ESP32-C3)
// WAJIB: Hubungkan VCC RC522 ke 3.3 V (JANGAN 5 V!).
// ============================================================
constexpr uint8_t PIN_RST  = 10;
constexpr uint8_t PIN_MISO = 5;
constexpr uint8_t PIN_MOSI = 6;
constexpr uint8_t PIN_SCK  = 4;
constexpr uint8_t PIN_SS   = 7;  // NSS / SDA pada modul RC522

constexpr unsigned long SCAN_INTERVAL_MS = 50;
constexpr unsigned long CONTINUOUS_COOLDOWN_MS = 300;

MFRC522 rfid(PIN_SS, PIN_RST);

bool continuousMode = false;  // false: sekali per tap | true: baca terus saat menempel
unsigned long lastScanMs = 0;
unsigned long lastReadMs = 0;
unsigned long readCount = 0;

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
      Serial.println("GAGAL! Komunikasi SPI bermasalah.");
      Serial.println("  Cek wiring: RST=10 MISO=5 MOSI=6 SCK=4 NSS=7, GND, dan VCC=3.3V.");
      break;
    default:
      Serial.println("Terdeteksi (versi tidak umum)");
      break;
  }
}

void initReader() {
  rfid.PCD_Init();
  delay(50);
  printVersionStatus();
}

void printHelp() {
  Serial.println();
  Serial.println("=== tes_rfid_rc522 (ESP32-C3) ===");
  Serial.printf("Pin SPI: SCK=%u MISO=%u MOSI=%u NSS=%u RST=%u\n",
                PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST);
  Serial.println("Perintah Serial (115200 baud):");
  Serial.println("  v : Cek ulang VersionReg (validasi koneksi SPI)");
  Serial.println("  r : Init / reset ulang modul RC522");
  Serial.println("  t : Jalankan self-test RC522 lalu init ulang");
  Serial.println("  c : Toggle mode SEKALI PER TAP / TERUS-MENERUS");
  Serial.println("  h : Tampilkan bantuan");
  Serial.printf("Mode aktif: %s\n", continuousMode ? "TERUS-MENERUS" : "SEKALI PER TAP");
  printVersionStatus();
  Serial.println("Tempelkan kartu/tag RFID ke RC522...");
  Serial.println("=================================");
}

void printUid(const MFRC522::Uid& uid) {
  readCount++;
  const MFRC522::PICC_Type piccType = rfid.PICC_GetType(uid.sak);

  Serial.printf("[#%lu] UID HEX: ", readCount);
  for (byte i = 0; i < uid.size; i++) {
    if (i > 0) Serial.print(':');
    if (uid.uidByte[i] < 0x10) Serial.print('0');
    Serial.print(uid.uidByte[i], HEX);
  }

  Serial.print(" | COMPACT: ");
  for (byte i = 0; i < uid.size; i++) {
    if (uid.uidByte[i] < 0x10) Serial.print('0');
    Serial.print(uid.uidByte[i], HEX);
  }

  Serial.printf(" | LEN: %u B | SAK: 0x%02X | Tipe: ", uid.size, uid.sak);
  Serial.println(rfid.PICC_GetTypeName(piccType));
}

void handleSerialCommand(char ch) {
  switch (tolower(ch)) {
    case '\r':
    case '\n':
    case '\t':
      break;
    case 'v':
      printVersionStatus();
      break;
    case 'r':
      Serial.println("[RESET] Menginisialisasi ulang RC522...");
      initReader();
      break;
    case 't': {
      Serial.println("[TEST] Menjalankan self-test RC522...");
      const bool ok = rfid.PCD_PerformSelfTest();
      Serial.printf("[TEST] Hasil: %s\n", ok ? "LULUS" : "GAGAL (beberapa clone memang mengembalikan gagal)");
      initReader();
      break;
    }
    case 'c':
      continuousMode = !continuousMode;
      Serial.printf("[MODE] %s\n", continuousMode ? "TERUS-MENERUS" : "SEKALI PER TAP");
      break;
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
  while (!Serial && (millis() - waitStart < 3000)) {
    delay(10);
  }

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS);
  rfid.PCD_Init();
  delay(50);

  printHelp();
}

void loop() {
  uint8_t budget = 32;
  while (Serial.available() > 0 && budget-- > 0) {
    handleSerialCommand(static_cast<char>(Serial.read()));
  }

  const unsigned long now = millis();
  if (now - lastScanMs < SCAN_INTERVAL_MS) {
    return;
  }
  lastScanMs = now;

  if (continuousMode && (now - lastReadMs < CONTINUOUS_COOLDOWN_MS)) {
    return;
  }

  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    return;
  }

  lastReadMs = now;
  printUid(rfid.uid);

  if (!continuousMode) {
    rfid.PICC_HaltA();  // Agar 1 kali tap hanya tercetak sekali sampai kartu diangkat
  }
  rfid.PCD_StopCrypto1();
}
