#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// ============================================================
// robot_rc_s3: ALL-IN-ONE Robot RC 4WD + TCRT5000 + Lengan 4-DOF
// Board  : ESP32-S3 (USB native /dev/ttyACM0, CDCOnBoot=cdc)
// Pairing: Menerima perintah LOKER 1/2 dari robot_rfid_c3 (ESP32-C3)
//          melalui ESP-NOW (hanya 2 board total!).
//
// Alur Kerja (Masuk cabang sampai depan LOKER -> Mundur ke BASE):
//   1. Terima target Loker 1 / 2 dari robot_rfid_c3 via ESP-NOW
//   2. Di BASE: lengan AMBIL barang (Capit nutup -> L1 naik 2s->90 ->
//      L1 turun 2s->90)
//   3. Maju ikut garis '|' -> belok kiri lengkung 90° -> maju cabang
//      '- - -' sampai tepat di depan LOKER (timer atau bumper CLP)
//   4. Di LOKER: lengan TARUH barang (L1 naik 2s->90 -> Capit buka ->
//      L1 turun 2s->90)
//   5. TANPA putar 360°: mundur keluar cabang -> reverse turn 90° ->
//      mundur lurus kembali ke BASE
// ============================================================

// --- Pinout TB6612FNG (sama dengan tes_jalan.ino) ---
// Catatan: Pada sebagian clone ESP32-S3-DevKitC-1, GPIO 38 ikut terhubung ke RGB LED.
constexpr int PIN_PWMA = 38;
constexpr int PIN_AIN1 = 40;
constexpr int PIN_AIN2 = 10;
constexpr int PIN_PWMB = 17;
constexpr int PIN_BIN1 = 12;
constexpr int PIN_BIN2 = 13;
constexpr int PIN_STBY = 14;

// --- Pinout Sensor Garis TCRT5000 5-Channel + Bumper CLP ---
constexpr int PIN_S1  = 4;   // Paling kiri
constexpr int PIN_S2  = 5;
constexpr int PIN_S3  = 6;   // Tengah
constexpr int PIN_S4  = 7;
constexpr int PIN_S5  = 15;  // Paling kanan
constexpr int PIN_CLP = 16;  // Bumper depan (deteksi tiba di depan loker, opsional)
constexpr int LINE_PINS[5] = {PIN_S1, PIN_S2, PIN_S3, PIN_S4, PIN_S5};

// --- Pinout Lengan 4-DOF (BEBAS BENTROK di ESP32-S3!) ---
// Urutan: Base=1, Shoulder (Lengan 1, 360°)=2, Elbow (Lengan 2, 180°)=47, Gripper (Capit, 360°)=48
// Menghindari: TB6612FNG (10,12,13,14,17,38,40), TCRT5000 (4,5,6,7,15,16),
// USB native (19,20), flash/PSRAM (26-37), strapping (0,3,45,46), UART0 (43,44).
// Catatan: pada beberapa DevKitC-1, GPIO 48 terhubung ke RGB LED onboard (bisa ikut berkedip);
// pada varian WROOM-2/Octal tertentu, GPIO 47/48 mungkin di domain 1.8V.
constexpr int PIN_BASE_180    = 1;   // Base (180° posisi)
constexpr int PIN_LENGAN1_360 = 2;   // Shoulder / Lengan 1 (360°: 0=naik, 90=STOP, 180=turun)
constexpr int PIN_LENGAN2_180 = 47;  // Elbow / Lengan 2 (180° posisi)
constexpr int PIN_CAPIT_360   = 48;  // Gripper / Capit (360°: 0=nutup, 90=STOP, 180=buka)

// --- Konfigurasi LEDC (ESP32-S3 punya 8 ch / 4 timer -> pakai 6 ch / 2 timer) ---
constexpr uint32_t MOTOR_PWM_FREQ_HZ = 20000;
constexpr uint8_t  MOTOR_PWM_BITS    = 8;
constexpr int      PWM_MAX           = 255;

constexpr uint32_t SERVO_FREQ_HZ   = 50;
constexpr uint8_t  SERVO_RES_BITS  = 14;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_TICKS     = (1UL << SERVO_RES_BITS);
constexpr int      MIN_PULSE_US    = 500;
constexpr int      MAX_PULSE_US    = 2500;

// false: hanya aktifkan Lengan 1 (GPIO 2) + Capit (GPIO 48); L2 & Base OFF (hemat arus & cegah BOD)
// true : aktifkan keempat servo (Base, Lengan 1, Lengan 2, Capit)
constexpr bool ENABLE_L2_AND_BASE = false;

// --- Kalibrasi 2 Servo 360° (Lengan 1 & Capit) ---
// Arah disesuaikan hasil uji fisik (sebelumnya 0 malah turun -> ditukar):
constexpr int           L1_UP_VAL        = 180;   // Naik
constexpr int           L1_STOP_VAL      = 90;    // Titik 0 / STOP (sesuaikan 88..93 jika merayap)
constexpr int           L1_DOWN_VAL      = 0;     // Turun
constexpr unsigned long L1_DOWN_TIME_MS  = 2000;  // Maks 2 detik -> wajib kembali ke 90
constexpr unsigned long L1_UP_TIME_MS    = 2000;  // Maks 2 detik -> wajib kembali ke 90
constexpr unsigned long L1_HARD_MAX_MS   = 2000;  // Watchdog keras absolut

constexpr int           CAPIT_CLOSE_VAL   = 0;     // Nutup
constexpr int           CAPIT_STOP_VAL    = 90;    // Titik 0 / STOP
constexpr int           CAPIT_OPEN_VAL    = 180;   // Buka
unsigned long           capitOpenMs       = 350;   // Durasi buka singkat agar tidak mentok/nyangkut (ubah live via '[' / ']')
unsigned long           capitCloseMs      = 500;   // Durasi nutup (ubah live via '-' / '=', <= 2000 ms)
constexpr unsigned long CAPIT_HARD_MAX_MS = 2000;  // Watchdog keras absolut
constexpr bool          CLOSE_CAPIT_AFTER_DROP = false;  // false: hindari gerakan stall ekstra setelah lepas barang
constexpr bool          PICK_OPEN_BEFORE_GRAB  = false;  // false: AMBIL langsung L1 naik -> Capit nutup -> L1 turun
// true: setelah kirim STOP (90) selama STOP_PULSE_HOLD_MS, matikan PWM (duty=0) untuk hemat arus & cegah merayap.
// Set false jika servo masih bergerak/merosot saat PWM OFF.
constexpr bool          RELAX_360_AFTER_STOP   = true;
constexpr unsigned long STOP_PULSE_HOLD_MS     = 250;    // ~12 pulsa netral 90 agar servo 360 benar-benar berhenti
// Soft-start singkat servo 360° dari 90 -> target untuk menekan lonjakan arus start (inrush current)
constexpr unsigned long SOFT_START_360_MS      = 80;

// --- Kalibrasi Lengan 2 & Base (180°) ---
constexpr int           L2_FOLD_DEG   = 30;
constexpr int           L2_MENTOK_DEG = 160;
constexpr int           BASE_HOME_DEG = 90;
constexpr unsigned long POS_STEP_MS   = 15;
constexpr unsigned long STEP_PAUSE_MS           = 800;   // Beri waktu rel daya pulih sesudah L1/Capit jalan
constexpr unsigned long PAUSE_BEFORE_L1_DOWN_MS = 1000;  // Jeda tegas sesudah capit nutup sebelum L1 turun

// --- Kalibrasi Sensor & Motor ---
bool lineActiveLow   = true;   // true: garis hitam = 0 (LOW) | false: garis hitam = 1 (HIGH)
bool clpActiveLow    = true;   // true: CLP terpicu = 0 (LOW)
bool branchStopOnClp = false;  // Set true jika CLP dipasang sebagai bumper depan loker
bool pickAtBaseFirst = true;   // true: ambil barang di BASE dulu sebelum berangkat ke loker
bool skipArmMotion   = false;  // true ('g'): lewati gerak lengan untuk uji jalur dulu

bool invertA       = false;
bool invertB       = false;
bool swapLeftRight = false;    // false: A=Kiri, B=Kanan | true: A=Kanan, B=Kiri

int baseSpeed    = 170;  // Kecepatan jelajah line follower (0..255)
int branchSpeed  = 145;  // Kecepatan masuk cabang menuju loker
int reverseSpeed = 155;  // Kecepatan mundur pulang ke BASE
int revTrimLeft  = 0;    // Koreksi lurus saat mundur (-40..+40)
int revTrimRight = 0;    // Koreksi lurus saat mundur (-40..+40)
int turnOuterSpd = 160;  // Roda kanan saat belok kiri lengkung 90°
int turnInnerSpd = 35;   // Roda kiri saat belok kiri lengkung 90°

constexpr float KP_LINE = 32.0f;
constexpr float KD_LINE = 10.0f;

constexpr unsigned long RAMP_INTERVAL_MS = 2;
constexpr int RAMP_STEP = 20;

// --- Parameter Waktu & Kalibrasi Arena (WAJIB sesuaikan di arena asli!) ---
constexpr unsigned long JUNCTION_MIN_TRAVEL_MS = 350;
constexpr unsigned long JUNCTION_COOLDOWN_MS   = 550;
constexpr unsigned long BRANCH_TURN_LEFT_MS    = 550;
constexpr unsigned long BRANCH_DRIVE_MS        = 950;
constexpr unsigned long BRANCH_REV_TURN_MS     = 550;
constexpr unsigned long BRAKE_SETTLE_MS        = 250;
constexpr float         REV_TIME_SCALE         = 1.00f;
constexpr unsigned long MAX_MAINLINE_MS        = 15000;
constexpr unsigned long CROSS_DETECT_COOLDOWN  = 600;

// --- Konfigurasi ESP-NOW (Hanya 2 board: ESP32-C3 RFID <-> ESP32-S3 RC+Lengan) ---
constexpr uint8_t  WIFI_CHANNEL = 1;
constexpr uint16_t PKT_MAGIC    = 0x5242;  // "RB"
constexpr uint8_t  PKT_VERSION  = 3;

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

// --- State Servo 360° & Lengan ---
struct Servo360 {
  int pin;
  int stopVal;
  unsigned long hardMaxMs;
  bool running;
  bool stopPulseActive;
  int activeVal;
  int lastWrittenVal;
  unsigned long startMs;
  unsigned long runDurMs;
  unsigned long stopPulseStartMs;
};

Servo360 l1    = {PIN_LENGAN1_360, L1_STOP_VAL,    L1_HARD_MAX_MS,    false, false, L1_STOP_VAL,    L1_STOP_VAL,    0, 0, 0};
Servo360 capit = {PIN_CAPIT_360,   CAPIT_STOP_VAL, CAPIT_HARD_MAX_MS, false, false, CAPIT_STOP_VAL, CAPIT_STOP_VAL, 0, 0, 0};

int l2CurrentDeg   = L2_FOLD_DEG;
int l2TargetDeg    = L2_FOLD_DEG;
int baseCurrentDeg = BASE_HOME_DEG;
int baseTargetDeg  = BASE_HOME_DEG;
bool posServosEnabled = false;
unsigned long lastPosStepMs = 0;

enum ArmMode : uint8_t {
  ARM_NONE = 0,
  ARM_PICKUP,  // Ambil barang di BASE
  ARM_DROP     // Taruh barang di LOKER
};

enum ArmSeq : uint8_t {
  AS_IDLE = 0,
  AS_BASE_AIM,
  AS_PICK_CLOSE_FIRST,
  AS_PICK_PAUSE_CLOSE,
  AS_L1_UP,
  AS_PAUSE_1,
  AS_L2_MENTOK,
  AS_PAUSE_2,
  AS_CAPIT_OPEN,
  AS_PAUSE_3,
  AS_CAPIT_CLOSE_GRAB,
  AS_PAUSE_4,
  AS_L2_FOLD,
  AS_L1_DOWN,
  AS_CAPIT_CLOSE_DROP
};

ArmMode armMode = ARM_NONE;
ArmSeq  armSeq  = AS_IDLE;
unsigned long armSeqStartMs = 0;
bool armJustFinished = false;
ArmMode armFinishedMode = ARM_NONE;

// --- State Machine Misi RC ---
enum RunState : uint8_t {
  RS_IDLE = 0,
  RS_WAIT_PICK_AT_BASE,
  RS_FOLLOW_MAINLINE,
  RS_TURN_LEFT_TO_BRANCH,
  RS_DRIVE_TO_LOCKER,
  RS_SETTLE_AT_LOCKER,
  RS_WAIT_DROP_AT_LOCKER,
  RS_REV_OUT_BRANCH,
  RS_REV_TURN_TO_MAINLINE,
  RS_REV_MAINLINE_TO_BASE,
  RS_DONE
};

RunState runState = RS_IDLE;
uint8_t targetLocker = 0;
uint8_t junctionsSeen = 0;
uint8_t revCrossSeen = 0;

unsigned long stateStartMs = 0;
unsigned long mainlineStartMs = 0;
unsigned long mainlineDriveMs = 0;
unsigned long branchDriveMs = 0;
unsigned long lastJunctionMs = 0;
unsigned long lastRevCrossMs = 0;
unsigned long lastRampMs = 0;
unsigned long lastSensorLogMs = 0;
bool streamSensors = false;

float lastLineError = 0.0f;
int targetA = 0, targetB = 0;
int currentA = 0, currentB = 0;
uint16_t txSeq = 0;

portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool hasRxPacket = false;
RobotPacket rxPacketCopy = {};
uint8_t rxSrcMacCopy[6] = {};
uint8_t lastRfidMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// --- Utilitas ESP-NOW ---
void printMac(const uint8_t* mac) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool ensurePeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

void reportStatus(uint8_t status) {
  RobotPacket pkt = {};
  pkt.magic = PKT_MAGIC;
  pkt.version = PKT_VERSION;
  pkt.msgType = MSG_EVT_STATUS;
  pkt.lockerId = targetLocker;
  pkt.status = status;
  pkt.seq = ++txSeq;

  ensurePeer(lastRfidMac);
  esp_now_send(lastRfidMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

// --- Kontrol Servo Lengan 4-DOF ---
uint32_t degToDuty(int val) {
  val = constrain(val, 0, 180);
  const int pulseUs = MIN_PULSE_US +
      static_cast<int>((static_cast<int32_t>(val) * (MAX_PULSE_US - MIN_PULSE_US) + 90) / 180);
  return (static_cast<uint32_t>(pulseUs) * SERVO_TICKS + (SERVO_PERIOD_US / 2)) / SERVO_PERIOD_US;
}

void writeServoRaw(int pin, int val) {
  ledcWrite(pin, degToDuty(val));
}

void stop360(Servo360& sv, const char* label) {
  sv.running = false;
  sv.activeVal = sv.stopVal;
  sv.lastWrittenVal = sv.stopVal;
  sv.runDurMs = 0;
  // Selalu kirim sinyal STOP (90) dulu; jika RELAX_360_AFTER_STOP aktif, PWM dimatikan 50ms kemudian
  writeServoRaw(sv.pin, sv.stopVal);
  if (RELAX_360_AFTER_STOP) {
    sv.stopPulseActive = true;
    sv.stopPulseStartMs = millis();
  } else {
    sv.stopPulseActive = false;
  }
  if (label != nullptr && Serial) {
    Serial.printf("[STOP-360] %s (GPIO %d) -> %d\n", label, sv.pin, sv.stopVal);
  }
}

void start360(Servo360& sv, int targetVal, unsigned long durationMs, const char* label) {
  const unsigned long safeDur = min(durationMs, sv.hardMaxMs);
  if (safeDur == 0) {
    stop360(sv, label);
    return;
  }
  sv.running = true;
  sv.stopPulseActive = false;
  sv.activeVal = constrain(targetVal, 0, 180);
  sv.startMs = millis();
  sv.runDurMs = safeDur;
  // Mulai dari netral (90) lalu ramp halus selama SOFT_START_360_MS untuk meredam lonjakan arus
  const int initialVal = (SOFT_START_360_MS > 0) ? sv.stopVal : sv.activeVal;
  sv.lastWrittenVal = initialVal;
  writeServoRaw(sv.pin, initialVal);
  if (label != nullptr && Serial) {
    Serial.printf("[RUN-360] %s (GPIO %d) val=%d selama %lu ms -> STOP ke %d\n",
                  label, sv.pin, sv.activeVal, safeDur, sv.stopVal);
  }
}

void update360Watchdog(Servo360& sv, unsigned long now, const char* label) {
  if (!sv.running) {
    if (sv.stopPulseActive && (now - sv.stopPulseStartMs >= STOP_PULSE_HOLD_MS)) {
      sv.stopPulseActive = false;
      ledcWrite(sv.pin, 0);
    }
    return;
  }

  const unsigned long elapsed = now - sv.startMs;
  if (elapsed >= sv.runDurMs || elapsed >= sv.hardMaxMs) {
    stop360(sv, label);
    return;
  }

  if (SOFT_START_360_MS > 0 && elapsed < SOFT_START_360_MS) {
    const int ramped = sv.stopVal +
        static_cast<int>((static_cast<int32_t>(sv.activeVal - sv.stopVal) * static_cast<int32_t>(elapsed)) /
                         static_cast<int32_t>(SOFT_START_360_MS));
    if (ramped != sv.lastWrittenVal) {
      sv.lastWrittenVal = ramped;
      writeServoRaw(sv.pin, ramped);
    }
  } else if (sv.lastWrittenVal != sv.activeVal) {
    sv.lastWrittenVal = sv.activeVal;
    writeServoRaw(sv.pin, sv.activeVal);
  }
}

void updatePosServos(unsigned long now) {
  if (!posServosEnabled || (now - lastPosStepMs < POS_STEP_MS)) {
    return;
  }
  lastPosStepMs = now;

  if (l2CurrentDeg < l2TargetDeg) {
    l2CurrentDeg++;
    writeServoRaw(PIN_LENGAN2_180, l2CurrentDeg);
  } else if (l2CurrentDeg > l2TargetDeg) {
    l2CurrentDeg--;
    writeServoRaw(PIN_LENGAN2_180, l2CurrentDeg);
  }

  if (baseCurrentDeg < baseTargetDeg) {
    baseCurrentDeg++;
    writeServoRaw(PIN_BASE_180, baseCurrentDeg);
  } else if (baseCurrentDeg > baseTargetDeg) {
    baseCurrentDeg--;
    writeServoRaw(PIN_BASE_180, baseCurrentDeg);
  }
}

void enterArmSeq(ArmSeq st, unsigned long now) {
  armSeq = st;
  armSeqStartMs = now;
}

void armStartSequence(ArmMode mode) {
  if (armSeq != AS_IDLE) {
    Serial.println("[ARM] Sekuens lengan masih berjalan.");
    return;
  }
  armMode = mode;
  armJustFinished = false;
  if (ENABLE_L2_AND_BASE) {
    posServosEnabled = true;
    baseTargetDeg = BASE_HOME_DEG;
    writeServoRaw(PIN_BASE_180, baseCurrentDeg);
    writeServoRaw(PIN_LENGAN2_180, l2CurrentDeg);
  } else {
    posServosEnabled = false;
  }

  Serial.printf("[ARM] Mulai sekuens %s (%s):\n",
                (mode == ARM_PICKUP) ? "AMBIL BARANG DI BASE" : "TARUH BARANG DI LOKER",
                ENABLE_L2_AND_BASE ? "4-servo" : "Lengan 1 + Capit saja");
  enterArmSeq(AS_BASE_AIM, millis());
}

void updateArmSequence(unsigned long now) {
  const bool isPick = (armMode == ARM_PICKUP);
  const uint8_t pickSteps = (ENABLE_L2_AND_BASE ? 5 : 3) + (PICK_OPEN_BEFORE_GRAB ? 1 : 0);
  const uint8_t dropSteps = (ENABLE_L2_AND_BASE ? 5 : 3) + (CLOSE_CAPIT_AFTER_DROP ? 1 : 0);
  const uint8_t totalSteps = isPick ? pickSteps : dropSteps;

  switch (armSeq) {
    case AS_IDLE:
      break;

    case AS_BASE_AIM:
      if (!ENABLE_L2_AND_BASE || baseCurrentDeg == baseTargetDeg) {
        if (isPick && !PICK_OPEN_BEFORE_GRAB) {
          // AMBIL : 1. Nutup capit dulu -> 2. Naikin L1 -> (L2 mentok/lipat) -> 3. Turunin L1
          Serial.printf("  1/%u Nutup capit (%d selama %lu ms -> %d)\n",
                        totalSteps, CAPIT_CLOSE_VAL, capitCloseMs, CAPIT_STOP_VAL);
          start360(capit, CAPIT_CLOSE_VAL, capitCloseMs, "CAPIT-NUTUP");
          enterArmSeq(AS_PICK_CLOSE_FIRST, now);
        } else {
          // TARUH : 1. Naikin L1 -> (L2 mentok) -> Capit buka -> (L2 lipat) -> Turunin L1
          Serial.printf("  1/%u Naikin lengan 1 (%d selama %lu ms -> %d)\n",
                        totalSteps, L1_UP_VAL, L1_UP_TIME_MS, L1_STOP_VAL);
          start360(l1, L1_UP_VAL, L1_UP_TIME_MS, "L1-NAIK");
          enterArmSeq(AS_L1_UP, now);
        }
      }
      break;

    case AS_PICK_CLOSE_FIRST:
      if (!capit.running) {
        Serial.printf("  [WAIT] Capit berhenti, jeda %lu ms sebelum angkat L1...\n", STEP_PAUSE_MS);
        enterArmSeq(AS_PICK_PAUSE_CLOSE, now);
      }
      break;

    case AS_PICK_PAUSE_CLOSE:
      if (now - armSeqStartMs >= STEP_PAUSE_MS) {
        Serial.printf("  2/%u Naikin lengan 1 (%d selama %lu ms -> %d)\n",
                      totalSteps, L1_UP_VAL, L1_UP_TIME_MS, L1_STOP_VAL);
        start360(l1, L1_UP_VAL, L1_UP_TIME_MS, "L1-NAIK");
        enterArmSeq(AS_L1_UP, now);
      }
      break;

    case AS_L1_UP:
      if (!l1.running) enterArmSeq(AS_PAUSE_1, now);
      break;

    case AS_PAUSE_1:
      if (now - armSeqStartMs >= STEP_PAUSE_MS) {
        if (ENABLE_L2_AND_BASE) {
          Serial.printf("  %u/%u Lengan 2 mentok (-> %d deg)\n",
                        (isPick && !PICK_OPEN_BEFORE_GRAB) ? 3 : 2, totalSteps, L2_MENTOK_DEG);
          l2TargetDeg = L2_MENTOK_DEG;
          enterArmSeq(AS_L2_MENTOK, now);
        } else if (isPick && !PICK_OPEN_BEFORE_GRAB) {
          // Capit sudah nutup & L1 sudah naik -> lanjut jeda sebelum turunin L1
          enterArmSeq(AS_PAUSE_4, now - PAUSE_BEFORE_L1_DOWN_MS);
        } else {
          enterArmSeq(AS_PAUSE_2, now - STEP_PAUSE_MS);
        }
      }
      break;

    case AS_L2_MENTOK:
      if (l2CurrentDeg == l2TargetDeg) {
        if (isPick && !PICK_OPEN_BEFORE_GRAB) {
          enterArmSeq(AS_PAUSE_4, now - PAUSE_BEFORE_L1_DOWN_MS);
        } else {
          enterArmSeq(AS_PAUSE_2, now);
        }
      }
      break;

    case AS_PAUSE_2:
      if (now - armSeqStartMs >= STEP_PAUSE_MS) {
        Serial.printf("  %u/%u Buka capit (%d selama %lu ms -> %d)\n",
                      ENABLE_L2_AND_BASE ? 3 : 2, totalSteps,
                      CAPIT_OPEN_VAL, capitOpenMs, CAPIT_STOP_VAL);
        start360(capit, CAPIT_OPEN_VAL, capitOpenMs, "CAPIT-BUKA");
        enterArmSeq(AS_CAPIT_OPEN, now);
      }
      break;

    case AS_CAPIT_OPEN:
      if (!capit.running) enterArmSeq(AS_PAUSE_3, now);
      break;

    case AS_PAUSE_3:
      if (now - armSeqStartMs >= STEP_PAUSE_MS) {
        if (isPick) {
          Serial.printf("  %u/%u Nutup capit (%d selama %lu ms -> %d)\n",
                        ENABLE_L2_AND_BASE ? 4 : 3, totalSteps,
                        CAPIT_CLOSE_VAL, capitCloseMs, CAPIT_STOP_VAL);
          start360(capit, CAPIT_CLOSE_VAL, capitCloseMs, "CAPIT-NUTUP");
          enterArmSeq(AS_CAPIT_CLOSE_GRAB, now);
        } else if (ENABLE_L2_AND_BASE) {
          Serial.printf("  4/%u Lengan 2 lipat (-> %d deg)\n", totalSteps, L2_FOLD_DEG);
          l2TargetDeg = L2_FOLD_DEG;
          enterArmSeq(AS_L2_FOLD, now);
        } else {
          Serial.printf("  3/%u Turunin lengan 1 (%d selama %lu ms -> %d)\n",
                        totalSteps, L1_DOWN_VAL, L1_DOWN_TIME_MS, L1_STOP_VAL);
          start360(l1, L1_DOWN_VAL, L1_DOWN_TIME_MS, "L1-TURUN");
          enterArmSeq(AS_L1_DOWN, now);
        }
      }
      break;

    case AS_CAPIT_CLOSE_GRAB:
      if (!capit.running) {
        Serial.printf("  [WAIT] Capit berhenti, jeda %lu ms sebelum L1 turun...\n", PAUSE_BEFORE_L1_DOWN_MS);
        enterArmSeq(AS_PAUSE_4, now);
      }
      break;

    case AS_PAUSE_4:
      if (now - armSeqStartMs >= PAUSE_BEFORE_L1_DOWN_MS) {
        if (ENABLE_L2_AND_BASE) {
          Serial.printf("  %u/%u Lengan 2 lipat (-> %d deg)\n",
                        totalSteps - 1, totalSteps, L2_FOLD_DEG);
          l2TargetDeg = L2_FOLD_DEG;
          enterArmSeq(AS_L2_FOLD, now);
        } else {
          Serial.printf("  %u/%u Turunin lengan 1 (%d selama %lu ms -> %d)\n",
                        totalSteps, totalSteps, L1_DOWN_VAL, L1_DOWN_TIME_MS, L1_STOP_VAL);
          start360(l1, L1_DOWN_VAL, L1_DOWN_TIME_MS, "L1-TURUN");
          enterArmSeq(AS_L1_DOWN, now);
        }
      }
      break;

    case AS_L2_FOLD:
      if (l2CurrentDeg == l2TargetDeg) {
        Serial.printf("  %u/%u Turunin lengan 1 (%d selama %lu ms -> %d)\n",
                      isPick ? 6 : 5, totalSteps, L1_DOWN_VAL, L1_DOWN_TIME_MS, L1_STOP_VAL);
        start360(l1, L1_DOWN_VAL, L1_DOWN_TIME_MS, "L1-TURUN");
        enterArmSeq(AS_L1_DOWN, now);
      }
      break;

    case AS_L1_DOWN:
      if (!l1.running) {
        if (!isPick && CLOSE_CAPIT_AFTER_DROP) {
          Serial.printf("  %u/%u Rapikan capit nutup (0 selama %lu ms -> 90)\n",
                        totalSteps, totalSteps, capitCloseMs);
          start360(capit, CAPIT_CLOSE_VAL, capitCloseMs, "CAPIT-RAPI");
          enterArmSeq(AS_CAPIT_CLOSE_DROP, now);
        } else {
          armFinishedMode = armMode;
          armJustFinished = true;
          armMode = ARM_NONE;
          enterArmSeq(AS_IDLE, now);
          Serial.println("[ARM] Sekuens selesai (L1 & Capit di 90).");
        }
      }
      break;

    case AS_CAPIT_CLOSE_DROP:
      if (!capit.running) {
        armFinishedMode = armMode;
        armJustFinished = true;
        armMode = ARM_NONE;
        enterArmSeq(AS_IDLE, now);
        Serial.println("[ARM] Sekuens selesai (L1 & Capit di 90).");
      }
      break;
  }
}

void relaxAllServos() {
  armSeq = AS_IDLE;
  armMode = ARM_NONE;
  armJustFinished = false;
  l1.running = false;
  l1.stopPulseActive = false;
  capit.running = false;
  capit.stopPulseActive = false;
  posServosEnabled = false;
  ledcWrite(PIN_LENGAN1_360, 0);
  if (ENABLE_L2_AND_BASE) {
    ledcWrite(PIN_LENGAN2_180, 0);
    ledcWrite(PIN_BASE_180, 0);
  }
  ledcWrite(PIN_CAPIT_360, 0);
  Serial.println("[ARM] Semua PWM servo OFF (duty=0).");
}

// --- Kontrol Motor TB6612FNG ---
void writeChannel(int pinPwm, int pinIn1, int pinIn2, int speed, bool invert) {
  if (speed == 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, HIGH);
    ledcWrite(pinPwm, 0);
    return;
  }
  const int eff = invert ? -speed : speed;
  const uint32_t duty = static_cast<uint32_t>(constrain(abs(eff), 0, PWM_MAX));
  if (eff > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
  }
  ledcWrite(pinPwm, duty);
}

void applyMotorOutputs() {
  digitalWrite(PIN_STBY, HIGH);
  writeChannel(PIN_PWMA, PIN_AIN1, PIN_AIN2, currentA, invertA);
  writeChannel(PIN_PWMB, PIN_BIN1, PIN_BIN2, currentB, invertB);
}

void setLeftRightTargets(int leftSpd, int rightSpd) {
  leftSpd = constrain(leftSpd, -PWM_MAX, PWM_MAX);
  rightSpd = constrain(rightSpd, -PWM_MAX, PWM_MAX);
  if (swapLeftRight) {
    targetA = rightSpd;
    targetB = leftSpd;
  } else {
    targetA = leftSpd;
    targetB = rightSpd;
  }
}

void brakeImmediate() {
  targetA = 0;
  targetB = 0;
  currentA = 0;
  currentB = 0;
  applyMotorOutputs();
}

void disableMotorDriver() {
  targetA = 0;
  targetB = 0;
  currentA = 0;
  currentB = 0;
  digitalWrite(PIN_STBY, LOW);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

int stepToward(int current, int target) {
  if (current == target) return current;
  if ((current > 0 && target < 0) || (current < 0 && target > 0)) {
    if (abs(current) <= RAMP_STEP) return 0;
    return current > 0 ? current - RAMP_STEP : current + RAMP_STEP;
  }
  if (current < target) return min(current + RAMP_STEP, target);
  return max(current - RAMP_STEP, target);
}

void updateRamp(unsigned long now) {
  if ((currentA != targetA || currentB != targetB) && (now - lastRampMs >= RAMP_INTERVAL_MS)) {
    lastRampMs = now;
    currentA = stepToward(currentA, targetA);
    currentB = stepToward(currentB, targetB);
    applyMotorOutputs();
  }
}

// --- Pembacaan TCRT5000 5ch + CLP ---
uint8_t readLineMask(bool out[5], bool* clpHit = nullptr) {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 5; i++) {
    const int raw = digitalRead(LINE_PINS[i]);
    const bool onLine = lineActiveLow ? (raw == LOW) : (raw == HIGH);
    out[i] = onLine;
    if (onLine) mask |= (1U << i);
  }
  if (clpHit != nullptr) {
    const int clpRaw = digitalRead(PIN_CLP);
    *clpHit = clpActiveLow ? (clpRaw == LOW) : (clpRaw == HIGH);
  }
  return mask;
}

uint8_t countActive(const bool s[5]) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (s[i]) c++;
  }
  return c;
}

bool isLeftBranchJunction(const bool s[5]) {
  const uint8_t cnt = countActive(s);
  if (cnt >= 3) return true;
  if (s[0] && s[1] && s[2]) return true;
  if (s[0] && s[2]) return true;
  return false;
}

void driveFollowLine(const bool s[5], int speed) {
  constexpr int weights[5] = {-2, -1, 0, 1, 2};
  int sum = 0;
  int cnt = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (s[i]) {
      sum += weights[i];
      cnt++;
    }
  }
  float err = lastLineError;
  if (cnt > 0) {
    err = static_cast<float>(sum) / static_cast<float>(cnt);
  }
  const float deriv = err - lastLineError;
  lastLineError = err;

  const int corr = static_cast<int>(KP_LINE * err + KD_LINE * deriv);
  setLeftRightTargets(speed + corr, speed - corr);
}

void enterState(RunState st, unsigned long now) {
  runState = st;
  stateStartMs = now;
}

void startMainlineLeg(unsigned long now) {
  mainlineStartMs = now;
  lastJunctionMs = now;
  lastLineError = 0.0f;
  reportStatus(ST_GOING_TO_LOCKER);
  enterState(RS_FOLLOW_MAINLINE, now);
  Serial.printf("[NAV] Berangkat dari BASE menuju LOKER %u...\n", targetLocker);
}

void emergencyStop(const char* reason) {
  disableMotorDriver();
  armSeq = AS_IDLE;
  armMode = ARM_NONE;
  armJustFinished = false;
  stop360(l1, "Lengan1");
  stop360(capit, "Capit");
  l2TargetDeg = l2CurrentDeg;
  baseTargetDeg = baseCurrentDeg;
  runState = RS_IDLE;
  targetLocker = 0;
  reportStatus(ST_ESTOPPED);
  Serial.printf("[ESTOP] %s (motor rem & servo 360 -> 90)\n", reason);
}

void startMission(uint8_t lockerId, const char* source) {
  if (lockerId != 1 && lockerId != 2) {
    Serial.printf("[WARN] ID loker tidak valid: %u\n", lockerId);
    return;
  }
  if (runState != RS_IDLE || armSeq != AS_IDLE) {
    Serial.println("[SKIP] Misi/lengan sedang berjalan.");
    return;
  }

  targetLocker = lockerId;
  junctionsSeen = 0;
  revCrossSeen = 0;
  mainlineDriveMs = 0;
  branchDriveMs = 0;

  const unsigned long now = millis();
  Serial.printf("\n[MISI] LOKER %u (%s) — Ambil di BASE -> Masuk Cabang -> Taruh -> Mundur BASE\n",
                targetLocker, source);

  if (pickAtBaseFirst) {
    disableMotorDriver();  // Matikan TB6612FNG selama lengan bekerja untuk tekan noise & arus
    reportStatus(ST_PICKING_BASE);
    if (skipArmMotion) {
      Serial.println("[SIM] Skip gerak lengan di BASE (1.5s)...");
    } else {
      armStartSequence(ARM_PICKUP);
    }
    enterState(RS_WAIT_PICK_AT_BASE, now);
  } else {
    startMainlineLeg(now);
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

void printSensorOnce() {
  bool s[5] = {};
  bool clp = false;
  readLineMask(s, &clp);
  Serial.printf("[SENS] S1=%d S2=%d S3=%d S4=%d S5=%d | CLP=%d (raw: %d %d %d %d %d | clp=%d)\n",
                s[0], s[1], s[2], s[3], s[4], clp,
                digitalRead(PIN_S1), digitalRead(PIN_S2), digitalRead(PIN_S3),
                digitalRead(PIN_S4), digitalRead(PIN_S5), digitalRead(PIN_CLP));
}

void printHelp() {
  Serial.println();
  Serial.println("=== robot_rc_s3: ALL-IN-ONE (ESP32-S3 = RC + TCRT5000 + Lengan) ===");
  Serial.print("MAC S3 ini  : ");
  Serial.println(WiFi.macAddress());
  Serial.printf("TB6612FNG   : PWMA=%d AIN1=%d AIN2=%d | PWMB=%d BIN1=%d BIN2=%d | STBY=%d\n",
                PIN_PWMA, PIN_AIN1, PIN_AIN2, PIN_PWMB, PIN_BIN1, PIN_BIN2, PIN_STBY);
  Serial.printf("TCRT5000    : S1=%d S2=%d S3=%d S4=%d S5=%d | CLP=%d | ActiveLow=%d | StopOnClp=%d\n",
                PIN_S1, PIN_S2, PIN_S3, PIN_S4, PIN_S5, PIN_CLP,
                lineActiveLow ? 1 : 0, branchStopOnClp ? 1 : 0);
  Serial.printf("Lengan      : %s | L1_360=%d | CAPIT_360=%d",
                ENABLE_L2_AND_BASE ? "4-SERVO" : "2-SERVO (L1+Capit saja)",
                PIN_LENGAN1_360, PIN_CAPIT_360);
  if (ENABLE_L2_AND_BASE) {
    Serial.printf(" | L2_180=%d | BASE_180=%d", PIN_LENGAN2_180, PIN_BASE_180);
  }
  Serial.println();
  Serial.printf("Servo 360   : L1(naik=%d/stop=%d/turun=%d, max %lums) | Capit(nutup=%d/stop=%d/buka=%d, buka=%lums nutup=%lums)\n",
                L1_UP_VAL, L1_STOP_VAL, L1_DOWN_VAL, L1_HARD_MAX_MS,
                CAPIT_CLOSE_VAL, CAPIT_STOP_VAL, CAPIT_OPEN_VAL, capitOpenMs, capitCloseMs);
  Serial.printf("SkipArm     : %s (ketik 'g') | PickAtBase: %s\n",
                skipArmMotion ? "ON" : "OFF", pickAtBaseFirst ? "YA" : "TIDAK");
  Serial.println("Perintah Serial (115200 baud):");
  Serial.println("  1 / 2   : Tes misi penuh ke LOKER 1 / LOKER 2");
  Serial.println("  p / d   : Tes lengan AMBIL (BASE) / TARUH (LOKER)");
  Serial.printf("  i / k   : Tes Lengan 1 turun (%d, 2s->%d) / naik (%d, 2s->%d)\n",
                L1_DOWN_VAL, L1_STOP_VAL, L1_UP_VAL, L1_STOP_VAL);
  Serial.println("  o / c   : Tes Capit buka (180->90) / nutup (0->90)");
  Serial.println("  [ / ]   : Kurangi / tambah durasi BUKA capit +/-50 ms (100..2000 ms)");
  Serial.println("  - / =   : Kurangi / tambah durasi NUTUP capit +/-50 ms (100..2000 ms)");
  Serial.println("  f / m   : Tes Lengan 2 lipat / mentok");
  Serial.println("  r / l   : Live monitor TCRT5000+CLP / toggle ActiveLOW");
  Serial.println("  g       : Toggle uji jalur tanpa menggerakkan lengan");
  Serial.println("  u       : Relax semua servo (PWM OFF)");
  Serial.println("  x/Spasi : E-STOP darurat (motor rem & servo 360 -> 90)");
  Serial.println("  h / ?   : Tampilkan MAC & bantuan");
  Serial.println("===================================================================");
}

void handleSerial(char raw) {
  switch (tolower(raw)) {
    case '\r':
    case '\n':
    case '\t':
      break;
    case '1': startMission(1, "Serial"); break;
    case '2': startMission(2, "Serial"); break;
    case 'p': armStartSequence(ARM_PICKUP); break;
    case 'd': armStartSequence(ARM_DROP); break;
    case 'i': start360(l1, L1_DOWN_VAL, L1_DOWN_TIME_MS, "TES-L1-TURUN"); break;
    case 'k': start360(l1, L1_UP_VAL, L1_UP_TIME_MS, "TES-L1-NAIK"); break;
    case 'o': start360(capit, CAPIT_OPEN_VAL, capitOpenMs, "TES-CAPIT-BUKA"); break;
    case 'c': start360(capit, CAPIT_CLOSE_VAL, capitCloseMs, "TES-CAPIT-NUTUP"); break;
    case '[':
      capitOpenMs = (capitOpenMs > 150) ? (capitOpenMs - 50) : 100;
      Serial.printf("[CAPIT] durasi BUKA = %lu ms | NUTUP = %lu ms\n", capitOpenMs, capitCloseMs);
      break;
    case ']':
      capitOpenMs = min(capitOpenMs + 50, CAPIT_HARD_MAX_MS);
      Serial.printf("[CAPIT] durasi BUKA = %lu ms | NUTUP = %lu ms\n", capitOpenMs, capitCloseMs);
      break;
    case '-':
    case '_':
      capitCloseMs = (capitCloseMs > 150) ? (capitCloseMs - 50) : 100;
      Serial.printf("[CAPIT] durasi BUKA = %lu ms | NUTUP = %lu ms\n", capitOpenMs, capitCloseMs);
      break;
    case '=':
    case '+':
      capitCloseMs = min(capitCloseMs + 50, CAPIT_HARD_MAX_MS);
      Serial.printf("[CAPIT] durasi BUKA = %lu ms | NUTUP = %lu ms\n", capitOpenMs, capitCloseMs);
      break;
    case 'f':
      if (!ENABLE_L2_AND_BASE) {
        Serial.println("[INFO] L2 sedang OFF (ENABLE_L2_AND_BASE = false).");
        break;
      }
      posServosEnabled = true;
      l2TargetDeg = L2_FOLD_DEG;
      Serial.printf("[TES-L2] Lipat -> %d deg\n", L2_FOLD_DEG);
      break;
    case 'm':
      if (!ENABLE_L2_AND_BASE) {
        Serial.println("[INFO] L2 sedang OFF (ENABLE_L2_AND_BASE = false).");
        break;
      }
      posServosEnabled = true;
      l2TargetDeg = L2_MENTOK_DEG;
      Serial.printf("[TES-L2] Mentok -> %d deg\n", L2_MENTOK_DEG);
      break;
    case 'r':
      streamSensors = !streamSensors;
      if (streamSensors) printSensorOnce();
      Serial.printf("[SENS] Live monitor %s\n", streamSensors ? "ON" : "OFF");
      break;
    case 'l':
      lineActiveLow = !lineActiveLow;
      Serial.printf("[SENS] lineActiveLow = %d\n", lineActiveLow ? 1 : 0);
      printSensorOnce();
      break;
    case 'g':
      skipArmMotion = !skipArmMotion;
      Serial.printf("[SIM] skipArmMotion = %s\n", skipArmMotion ? "ON" : "OFF");
      break;
    case 'u':
      relaxAllServos();
      break;
    case 'x':
    case ' ':
      emergencyStop("Serial E-STOP");
      break;
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      break;
  }
}

void updateMission(unsigned long now) {
  bool s[5] = {};
  bool clp = false;
  // Hanya baca TCRT5000 saat robot benar-benar bernavigasi (tidak spam GPIO saat lengan bekerja)
  const bool needLineRead = (runState == RS_FOLLOW_MAINLINE ||
                             runState == RS_DRIVE_TO_LOCKER ||
                             runState == RS_REV_MAINLINE_TO_BASE);
  if (needLineRead) {
    readLineMask(s, &clp);
  }

  switch (runState) {
    case RS_IDLE:
      break;

    case RS_WAIT_PICK_AT_BASE:
      if (skipArmMotion && (now - stateStartMs >= 1500)) {
        startMainlineLeg(now);
      } else if (armJustFinished && armFinishedMode == ARM_PICKUP) {
        armJustFinished = false;
        startMainlineLeg(now);
      }
      break;

    case RS_FOLLOW_MAINLINE: {
      if (now - mainlineStartMs >= MAX_MAINLINE_MS) {
        brakeImmediate();
        reportStatus(ST_ERROR);
        Serial.println("[ERR] Timeout mainline! Cek garis TCRT5000.");
        enterState(RS_IDLE, now);
        targetLocker = 0;
        break;
      }

      driveFollowLine(s, baseSpeed);

      const bool afterStart = (now - mainlineStartMs >= JUNCTION_MIN_TRAVEL_MS);
      const bool debounced = (now - lastJunctionMs >= JUNCTION_COOLDOWN_MS);
      if (afterStart && debounced && isLeftBranchJunction(s)) {
        lastJunctionMs = now;
        junctionsSeen++;
        Serial.printf("[NAV t=%lu] Pertigaan #%u terdeteksi (target=LOKER %u)\n",
                      now - mainlineStartMs, junctionsSeen, targetLocker);
        if (junctionsSeen >= targetLocker) {
          mainlineDriveMs = now - mainlineStartMs;
          Serial.println("[NAV] Belok kiri 90 deg masuk cabang loker...");
          enterState(RS_TURN_LEFT_TO_BRANCH, now);
        }
      }
      break;
    }

    case RS_TURN_LEFT_TO_BRANCH:
      setLeftRightTargets(turnInnerSpd, turnOuterSpd);
      if (now - stateStartMs >= BRANCH_TURN_LEFT_MS) {
        lastLineError = 0.0f;
        Serial.println("[NAV] Maju di cabang sampai tepat di depan LOKER...");
        enterState(RS_DRIVE_TO_LOCKER, now);
      }
      break;

    case RS_DRIVE_TO_LOCKER:
      driveFollowLine(s, branchSpeed);
      if ((branchStopOnClp && clp) || (now - stateStartMs >= BRANCH_DRIVE_MS)) {
        branchDriveMs = now - stateStartMs;
        brakeImmediate();
        Serial.printf("[NAV] Tiba di depan LOKER %u (cabang=%lu ms%s).\n",
                      targetLocker, branchDriveMs, (branchStopOnClp && clp) ? ", CLP" : "");
        enterState(RS_SETTLE_AT_LOCKER, now);
      }
      break;

    case RS_SETTLE_AT_LOCKER:
      if (now - stateStartMs >= BRAKE_SETTLE_MS) {
        disableMotorDriver();  // Matikan TB6612FNG selama lengan bekerja
        reportStatus(ST_DROPPING_LOCKER);
        if (skipArmMotion) {
          Serial.printf("[SIM] Skip gerak lengan di LOKER %u (1.5s)...\n", targetLocker);
        } else {
          armStartSequence(ARM_DROP);
        }
        enterState(RS_WAIT_DROP_AT_LOCKER, now);
      }
      break;

    case RS_WAIT_DROP_AT_LOCKER:
      if (skipArmMotion && (now - stateStartMs >= 1500)) {
        Serial.println("[SIM] Lanjut mundur keluar cabang...");
        reportStatus(ST_RETURNING_BASE);
        enterState(RS_REV_OUT_BRANCH, now);
      } else if (armJustFinished && armFinishedMode == ARM_DROP) {
        armJustFinished = false;
        Serial.println("[NAV] Barang ditaruh -> mundur keluar cabang!");
        reportStatus(ST_RETURNING_BASE);
        enterState(RS_REV_OUT_BRANCH, now);
      }
      break;

    case RS_REV_OUT_BRANCH: {
      const unsigned long dur = static_cast<unsigned long>(branchDriveMs * REV_TIME_SCALE);
      setLeftRightTargets(-(branchSpeed + revTrimLeft), -(branchSpeed + revTrimRight));
      if (now - stateStartMs >= dur) {
        Serial.println("[NAV] Reverse turn 90 deg kembali ke garis utama...");
        enterState(RS_REV_TURN_TO_MAINLINE, now);
      }
      break;
    }

    case RS_REV_TURN_TO_MAINLINE:
      setLeftRightTargets(-turnInnerSpd, -turnOuterSpd);
      if (now - stateStartMs >= BRANCH_REV_TURN_MS) {
        lastRevCrossMs = now;
        Serial.println("[NAV] Mundur lurus kembali ke BASE...");
        enterState(RS_REV_MAINLINE_TO_BASE, now);
      }
      break;

    case RS_REV_MAINLINE_TO_BASE: {
      const unsigned long targetRevMs = static_cast<unsigned long>(mainlineDriveMs * REV_TIME_SCALE);
      setLeftRightTargets(-(reverseSpeed + revTrimLeft), -(reverseSpeed + revTrimRight));

      if (targetLocker == 2 && (now - lastRevCrossMs >= CROSS_DETECT_COOLDOWN) && isLeftBranchJunction(s)) {
        lastRevCrossMs = now;
        revCrossSeen++;
        Serial.printf("[NAV] Pulang: sensor depan melewati ulang pertigaan #%u\n", revCrossSeen);
      }

      if (now - stateStartMs >= targetRevMs) {
        brakeImmediate();
        enterState(RS_DONE, now);
      }
      break;
    }

    case RS_DONE:
      disableMotorDriver();
      Serial.printf("[DONE] Kembali ke BASE dari LOKER %u (maju=%lu ms, cabang=%lu ms).\n",
                    targetLocker, mainlineDriveMs, branchDriveMs);
      reportStatus(ST_DONE_AT_BASE);
      targetLocker = 0;
      enterState(RS_IDLE, now);
      break;
  }
}

void setup() {
  // Tahan STBY LOW saat boot agar motor tidak menyentak
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);

  // Timer 0 (20 kHz, 8-bit) untuk 2 kanal motor TB6612FNG
  const bool okPwmA = ledcAttach(PIN_PWMA, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_BITS);
  const bool okPwmB = ledcAttach(PIN_PWMB, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_BITS);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);

  // Timer 1 (50 Hz, 14-bit) untuk servo lengan (start duty=0 agar tidak menyentak)
  const bool okL1 = ledcAttach(PIN_LENGAN1_360, SERVO_FREQ_HZ, SERVO_RES_BITS);
  const bool okC  = ledcAttach(PIN_CAPIT_360,   SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcWrite(PIN_LENGAN1_360, 0);
  ledcWrite(PIN_CAPIT_360, 0);
  bool okL2 = true;
  bool okB  = true;
  if (ENABLE_L2_AND_BASE) {
    okL2 = ledcAttach(PIN_LENGAN2_180, SERVO_FREQ_HZ, SERVO_RES_BITS);
    okB  = ledcAttach(PIN_BASE_180,    SERVO_FREQ_HZ, SERVO_RES_BITS);
    ledcWrite(PIN_LENGAN2_180, 0);
    ledcWrite(PIN_BASE_180, 0);
  }

  for (uint8_t i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }
  pinMode(PIN_CLP, INPUT);

  Serial.begin(115200);
  const unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 2500)) {
    delay(10);
  }

  if (!okPwmA || !okPwmB || !okL1 || !okL2 || !okB || !okC) {
    Serial.printf("[ERR] ledcAttach gagal! pwmA=%d pwmB=%d L1=%d L2=%d Base=%d Capit=%d\n",
                  okPwmA, okPwmB, okL1, okL2, okB, okC);
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);
  // Turunkan daya TX Wi-Fi (cukup untuk ESP-NOW jarak meja/ruangan) untuk menekan lonjakan arus radio
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] esp_now_init gagal!");
  } else {
    esp_now_register_recv_cb(onEspNowRecv);
    ensurePeer(lastRfidMac);
    // Beri tahu node RFID bahwa S3 siap (membuka kunci busy jika S3 sempat reset)
    reportStatus(ST_IDLE);
  }

  Serial.printf("[BOOT] Reset reason: %d\n", static_cast<int>(esp_reset_reason()));
  printHelp();
}

void loop() {
  uint8_t budget = 16;
  while (Serial.available() > 0 && budget-- > 0) {
    handleSerial(static_cast<char>(Serial.read()));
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

  if (gotRx) {
    if (pkt.msgType == MSG_CMD_GO_LOCKER) {
      memcpy(lastRfidMac, srcMac, 6);
      ensurePeer(lastRfidMac);
      Serial.print("[RX-RFID] dari ");
      printMac(srcMac);
      Serial.printf(" -> target LOKER %u\n", pkt.lockerId);
      startMission(pkt.lockerId, "ESP-NOW");
    } else if (pkt.msgType == MSG_CMD_ESTOP) {
      emergencyStop("ESP-NOW E-STOP");
    }
  }

  const unsigned long now = millis();
  if (streamSensors && (now - lastSensorLogMs >= 200)) {
    lastSensorLogMs = now;
    printSensorOnce();
  }

  // Watchdog keras 2000 ms untuk kedua servo 360° dijalankan lebih dulu
  update360Watchdog(l1, now, "Lengan1");
  update360Watchdog(capit, now, "Capit");
  updatePosServos(now);
  updateArmSequence(now);
  updateMission(now);
  updateRamp(now);
}
