#include <Arduino.h>
#include <inttypes.h>

// ============================================================
// tes_lengan_4dof: Uji servo 4-DOF (ESP32) — kontrol langsung:
// W/S pin 18 (Base), A/D pin 19 (Shoulder), I/K pin 22 (Elbow),
// Q/E pin 21 (Capit/Gripper).
// Memakai hardware LEDC 50 Hz 14-bit bawaan core esp32 4.0.0.
// ============================================================

constexpr uint8_t NUM_SERVOS = 4;

// Urutan servo: S1=18 (Base), S2=19 (Shoulder), S3=22 (Elbow), S4=21 (Gripper/Capit).
// Keempat pin (18, 19, 21, 22) aman untuk output PWM pada ESP32-WROOM-32 standar.
const int SERVO_PINS[NUM_SERVOS] = {18, 19, 22, 21};
const char* SERVO_NAMES[NUM_SERVOS] = {"Base", "Shoulder", "Elbow", "Gripper"};

// Konfigurasi sinyal servo standar (50 Hz, 500..2500 us untuk 0..180 derajat)
constexpr uint32_t SERVO_FREQ_HZ = 50;
constexpr uint8_t SERVO_RES_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_TICKS = (1UL << SERVO_RES_BITS);  // 16384
constexpr int MIN_PULSE_US = 500;
constexpr int MAX_PULSE_US = 2500;

// Pilihan ukuran langkah (derajat) — ubah saat runtime dengan , / . (< / >)
const int STEP_OPTIONS[] = {1, 2, 5, 10, 15, 20, 30};
constexpr uint8_t NUM_STEP_OPTIONS = sizeof(STEP_OPTIONS) / sizeof(STEP_OPTIONS[0]);
uint8_t stepIndex = 3;  // default: 10 derajat

// Pengaturan tes reaksi ayun kecil (tombol T) dan mode JOG kontinu paralel (tombol V)
constexpr int TEST_SWEEP_SPAN_DEG = 10;
constexpr unsigned long TEST_STEP_MS = 25;
constexpr unsigned long JOG_STEP_MS = 12;  // ~83 deg/detik per servo, bisa jalan bersamaan

// Batas & state masing-masing servo
int minDeg[NUM_SERVOS] = {0, 0, 0, 0};
int maxDeg[NUM_SERVOS] = {180, 180, 180, 180};
int currentDeg[NUM_SERVOS] = {90, 90, 90, 90};
bool servoEnabled[NUM_SERVOS] = {false, false, false, false};  // Start OFF agar tidak menyentak

uint8_t selectedServo = 0;  // Servo aktif untuk +, -, C, T, [, ], R, U

// Mode JOG independen per servo (semua sumbu bisa bergerak bersamaan)
bool jogMode = false;  // false: STEP per ketuk | true: JOG kontinu paralel
int8_t jogDir[NUM_SERVOS] = {0, 0, 0, 0};
int lastJogPrintedDeg[NUM_SERVOS] = {-1, -1, -1, -1};
unsigned long lastJogMs = 0;
unsigned long lastJogCmdMs = 0;
constexpr unsigned long JOG_TIMEOUT_MS = 10000;

// State parser tombol panah ANSI (ESC [ A/B/C/D)
enum EscState : uint8_t {
  ESC_NONE = 0,
  ESC_GOT_ESC,
  ESC_GOT_BRACKET
};
EscState escState = ESC_NONE;
bool escHasParams = false;
unsigned long escStartMs = 0;
constexpr unsigned long ESC_TIMEOUT_MS = 50;

// State animasi tes reaksi kecil non-blocking (tombol T)
struct SweepState {
  bool active;
  uint8_t servoIdx;
  int originDeg;
  int targetDeg;
  uint8_t phase;  // 0: ke +span, 1: ke -span, 2: balik ke origin
  unsigned long lastStepMs;
};
SweepState sweep = {false, 0, 90, 90, 0, 0};

int angleToPulseUs(int deg) {
  deg = constrain(deg, 0, 180);
  return MIN_PULSE_US +
         static_cast<int>((static_cast<int32_t>(deg) * (MAX_PULSE_US - MIN_PULSE_US) + 90) / 180);
}

uint32_t pulseUsToDuty(int pulseUs) {
  pulseUs = constrain(pulseUs, MIN_PULSE_US, MAX_PULSE_US);
  return (static_cast<uint32_t>(pulseUs) * SERVO_TICKS + (SERVO_PERIOD_US / 2)) / SERVO_PERIOD_US;
}

void writeServoOutput(uint8_t idx) {
  if (idx >= NUM_SERVOS) return;
  if (!servoEnabled[idx]) {
    ledcWrite(SERVO_PINS[idx], 0);
    return;
  }
  const int pulseUs = angleToPulseUs(currentDeg[idx]);
  ledcWrite(SERVO_PINS[idx], pulseUsToDuty(pulseUs));
}

void stopAllMotion() {
  sweep.active = false;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    jogDir[i] = 0;
  }
}

void stopServoMotion(uint8_t idx) {
  if (sweep.active && sweep.servoIdx == idx) {
    sweep.active = false;
  }
  if (idx < NUM_SERVOS) {
    jogDir[idx] = 0;
  }
}

void printServoLine(uint8_t idx, const char* note = nullptr) {
  if (!Serial || idx >= NUM_SERVOS) return;
  const int pulseUs = angleToPulseUs(currentDeg[idx]);
  Serial.printf("[S%u G%d] %3d deg %4dus %s%s%s\n",
                idx + 1,
                SERVO_PINS[idx],
                currentDeg[idx],
                pulseUs,
                servoEnabled[idx] ? "ON" : "OFF",
                note ? " " : "",
                note ? note : "");
}

void printAllTable() {
  if (!Serial) return;
  Serial.println();
  Serial.printf("Servo aktif: S%u (%s, GPIO %d) | Step: %d deg | Mode: %s\n",
                selectedServo + 1,
                SERVO_NAMES[selectedServo],
                SERVO_PINS[selectedServo],
                STEP_OPTIONS[stepIndex],
                jogMode ? "JOG (paralel)" : "STEP");
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.printf("  %c %-8s [batas %3d..%3d] ",
                  (i == selectedServo) ? '>' : ' ',
                  SERVO_NAMES[i],
                  minDeg[i],
                  maxDeg[i]);
    printServoLine(i);
  }
  Serial.println("Salin kalibrasi:");
  Serial.printf("  int minDeg[4] = {%d, %d, %d, %d};\n", minDeg[0], minDeg[1], minDeg[2], minDeg[3]);
  Serial.printf("  int maxDeg[4] = {%d, %d, %d, %d};\n", maxDeg[0], maxDeg[1], maxDeg[2], maxDeg[3]);
  Serial.printf("  int posDeg[4] = {%d, %d, %d, %d};\n", currentDeg[0], currentDeg[1], currentDeg[2], currentDeg[3]);
  Serial.println();
}

void printHelp() {
  if (!Serial) return;
  Serial.println();
  Serial.println("=== tes_lengan_4dof: Kontrol Langsung 2+ Servo Sekaligus (ESP32) ===");
  Serial.printf("Pin: S1=%d, S2=%d, S3=%d, S4=%d (LEDC %" PRIu32 " Hz, %u-bit)\n",
                SERVO_PINS[0], SERVO_PINS[1], SERVO_PINS[2], SERVO_PINS[3],
                SERVO_FREQ_HZ, SERVO_RES_BITS);
  Serial.println("Kontrol langsung per pin (tanpa perlu ganti nomor servo):");
  Serial.println("  W / S                  : S1 (GPIO 18) tambah / kurang");
  Serial.println("  A / D                  : S2 (GPIO 19) tambah / kurang");
  Serial.println("  I / K  (atau ↑ / ↓)    : S3 (GPIO 22) tambah / kurang");
  Serial.println("  Q / E  (atau ← / →)    : S4 Capit (GPIO 21) kurang / tambah");
  Serial.println("Kontrol mode & kalibrasi:");
  Serial.println("  V                      : Toggle STEP / JOG paralel (bisa jalan bareng)");
  Serial.println("  Z                      : Stop semua JOG/tes (tahan posisi, PWM tetap ON)");
  Serial.println("  , / .  (atau < / >)    : Perkecil / perbesar step (1..30 deg)");
  Serial.println("  1 / 2 / 3 / 4          : Pilih servo aktif untuk + / - / C / T / [ ] / R / U");
  Serial.println("  + / -                  : Tambah / kurang servo aktif");
  Serial.println("  C                      : Tengah 90 deg (servo aktif)");
  Serial.println("  T                      : Tes ayun halus +/-10 deg (servo aktif)");
  Serial.println("  [ / ]                  : Set batas MIN / MAX di sudut saat ini");
  Serial.println("  R                      : Reset batas servo aktif ke 0..180 deg");
  Serial.println("  U                      : Relax (PWM OFF) servo aktif");
  Serial.println("  Spasi / X              : Relax (PWM OFF) SEMUA servo");
  Serial.println("  P                      : Cetak tabel & snippet kalibrasi C++");
  Serial.println("  H / ?                  : Tampilkan bantuan ini");
  printAllTable();
  Serial.println("====================================================================");
}

void moveServoTo(uint8_t idx, int targetDeg, const char* note = nullptr) {
  if (idx >= NUM_SERVOS) return;
  const int clamped = constrain(targetDeg, minDeg[idx], maxDeg[idx]);
  const char* limitNote = note;
  if (clamped != targetDeg) {
    limitNote = (targetDeg < minDeg[idx]) ? "MENTOK MIN" : "MENTOK MAX";
  }

  servoEnabled[idx] = true;
  currentDeg[idx] = clamped;
  writeServoOutput(idx);
  printServoLine(idx, limitNote);
}

void nudgeServo(uint8_t idx, int deltaDeg) {
  if (idx >= NUM_SERVOS) return;
  if (sweep.active && sweep.servoIdx == idx) {
    sweep.active = false;
  }

  if (jogMode) {
    const int8_t newDir = (deltaDeg > 0) ? 1 : -1;
    if (jogDir[idx] == newDir) {
      // Ketuk arah yang sama lagi untuk menghentikan sumbu ini saja
      jogDir[idx] = 0;
      printServoLine(idx, "JOG STOP");
      return;
    }
    if ((newDir > 0 && currentDeg[idx] >= maxDeg[idx]) ||
        (newDir < 0 && currentDeg[idx] <= minDeg[idx])) {
      jogDir[idx] = 0;
      printServoLine(idx, (newDir > 0) ? "MENTOK MAX" : "MENTOK MIN");
      return;
    }
    jogDir[idx] = newDir;
    lastJogCmdMs = millis();
    servoEnabled[idx] = true;
    lastJogPrintedDeg[idx] = currentDeg[idx];
    if (Serial) {
      Serial.printf("[JOG] S%u G%d %s\n", idx + 1, SERVO_PINS[idx], (newDir > 0) ? "NAIK(+)" : "TURUN(-)");
    }
    return;
  }

  jogDir[idx] = 0;
  moveServoTo(idx, currentDeg[idx] + deltaDeg);
}

void startSweepTest() {
  const uint8_t idx = selectedServo;
  stopServoMotion(idx);
  servoEnabled[idx] = true;
  writeServoOutput(idx);

  sweep.active = true;
  sweep.servoIdx = idx;
  sweep.originDeg = currentDeg[idx];
  sweep.phase = 0;
  sweep.targetDeg = constrain(sweep.originDeg + TEST_SWEEP_SPAN_DEG, minDeg[idx], maxDeg[idx]);
  sweep.lastStepMs = millis();

  if (Serial) {
    Serial.printf("[TEST] S%u G%d ayun %d -> %d -> %d deg\n",
                  idx + 1,
                  SERVO_PINS[idx],
                  sweep.originDeg,
                  sweep.targetDeg,
                  constrain(sweep.originDeg - TEST_SWEEP_SPAN_DEG, minDeg[idx], maxDeg[idx]));
  }
}

void updateSweep(unsigned long now) {
  if (!sweep.active || (now - sweep.lastStepMs < TEST_STEP_MS)) {
    return;
  }
  sweep.lastStepMs = now;

  const uint8_t idx = sweep.servoIdx;
  if (currentDeg[idx] < sweep.targetDeg) {
    currentDeg[idx]++;
    writeServoOutput(idx);
    return;
  }
  if (currentDeg[idx] > sweep.targetDeg) {
    currentDeg[idx]--;
    writeServoOutput(idx);
    return;
  }

  if (sweep.phase == 0) {
    sweep.phase = 1;
    sweep.targetDeg = constrain(sweep.originDeg - TEST_SWEEP_SPAN_DEG, minDeg[idx], maxDeg[idx]);
  } else if (sweep.phase == 1) {
    sweep.phase = 2;
    sweep.targetDeg = sweep.originDeg;
  } else {
    sweep.active = false;
    printServoLine(idx, "TES SELESAI");
  }
}

void updateJog(unsigned long now) {
  if (now - lastJogMs < JOG_STEP_MS) {
    return;
  }
  lastJogMs = now;

  bool anyJog = false;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (jogDir[i] != 0) {
      anyJog = true;
      break;
    }
  }
  if (anyJog && (now - lastJogCmdMs >= JOG_TIMEOUT_MS)) {
    stopAllMotion();
    if (Serial) Serial.println("[HOLD] JOG timeout (10s tanpa input)");
    return;
  }

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (jogDir[i] == 0) continue;

    const int nextDeg = currentDeg[i] + jogDir[i];
    const int clamped = constrain(nextDeg, minDeg[i], maxDeg[i]);
    if (clamped != nextDeg) {
      jogDir[i] = 0;
      printServoLine(i, (nextDeg < minDeg[i]) ? "MENTOK MIN" : "MENTOK MAX");
      continue;
    }

    currentDeg[i] = clamped;
    writeServoOutput(i);
    if (abs(currentDeg[i] - lastJogPrintedDeg[i]) >= 5) {
      lastJogPrintedDeg[i] = currentDeg[i];
      printServoLine(i);
    }
  }
}

void handleByte(uint8_t raw) {
  // Parser tombol panah ANSI murni (ESC [ A/B/C/D); abaikan urutan berparameter (mis. Shift+Up)
  if (escState == ESC_GOT_ESC) {
    if (raw == '[') {
      escState = ESC_GOT_BRACKET;
      escHasParams = false;
      escStartMs = millis();
      return;
    }
    if (raw == 'O') {
      // Abaikan urutan SS3 (F1..F4 = ESC O P/Q/R/S) agar tidak memicu reset-limit 'r'
      escState = ESC_GOT_BRACKET;
      escHasParams = true;
      escStartMs = millis();
      return;
    }
    escState = ESC_NONE;
  } else if (escState == ESC_GOT_BRACKET) {
    if (raw >= 0x20 && raw <= 0x3F) {
      escHasParams = true;
      escStartMs = millis();
      return;
    }
    if (raw >= 0x40 && raw <= 0x7E) {
      const bool plainArrow = !escHasParams;
      escState = ESC_NONE;
      escHasParams = false;
      if (!plainArrow) return;
      const int step = STEP_OPTIONS[stepIndex];
      switch (raw) {
        case 'A': nudgeServo(2, step); return;   // ↑ : S3 (GPIO 22) tambah
        case 'B': nudgeServo(2, -step); return;  // ↓ : S3 (GPIO 22) kurang
        case 'C': nudgeServo(3, step); return;   // → : S4 Capit (GPIO 21) tambah
        case 'D': nudgeServo(3, -step); return;  // ← : S4 Capit (GPIO 21) kurang
        default:  return;
      }
    }
    escState = ESC_NONE;
    escHasParams = false;
    return;
  }

  if (raw == 0x1B) {
    escState = ESC_GOT_ESC;
    escStartMs = millis();
    return;
  }

  if (raw == '\r' || raw == '\n' || raw == '\t') {
    return;
  }

  const char ch = static_cast<char>(tolower(raw));

  // Pilih servo aktif 1..4 (untuk +, -, C, T, [, ], R, U)
  if (ch >= '1' && ch <= '4') {
    selectedServo = static_cast<uint8_t>(ch - '1');
    printServoLine(selectedServo, "DIPILIH");
    return;
  }

  const int step = STEP_OPTIONS[stepIndex];
  switch (ch) {
    // Kontrol langsung pin 18 (S1)
    case 'w': nudgeServo(0, step); break;
    case 's': nudgeServo(0, -step); break;

    // Kontrol langsung pin 19 (S2)
    case 'a': nudgeServo(1, step); break;
    case 'd': nudgeServo(1, -step); break;

    // Kontrol langsung pin 22 (S3)
    case 'i': nudgeServo(2, step); break;
    case 'k': nudgeServo(2, -step); break;

    // Kontrol langsung pin 21 (S4 Capit / Gripper): Q kurang, E tambah
    case 'q': nudgeServo(3, -step); break;
    case 'e': nudgeServo(3, step); break;

    // Servo aktif (dipilih via 1..4)
    case '+':
    case '=':
      nudgeServo(selectedServo, step);
      break;

    case '-':
    case '_':
      nudgeServo(selectedServo, -step);
      break;

    case ',':
    case '<':
      if (stepIndex > 0) stepIndex--;
      if (Serial) Serial.printf("[STEP] %d deg\n", STEP_OPTIONS[stepIndex]);
      break;

    case '.':
    case '>':
      if (stepIndex + 1 < NUM_STEP_OPTIONS) stepIndex++;
      if (Serial) Serial.printf("[STEP] %d deg\n", STEP_OPTIONS[stepIndex]);
      break;

    case 'v':
      stopAllMotion();
      jogMode = !jogMode;
      if (Serial) {
        Serial.printf("[MODE] %s\n",
                      jogMode ? "JOG paralel (ketuk W/S, A/D, Q/E sekali=jalan bareng, Z/Spasi=stop)"
                              : "STEP (ketuk per langkah)");
      }
      break;

    case 'z':
      stopAllMotion();
      if (Serial) Serial.println("[HOLD] Semua JOG/tes berhenti (PWM tetap ON)");
      break;

    case 'c':
      stopServoMotion(selectedServo);
      moveServoTo(selectedServo, 90, "TENGAH");
      break;

    case 't':
      startSweepTest();
      break;

    case '[':
      if (currentDeg[selectedServo] <= maxDeg[selectedServo]) {
        minDeg[selectedServo] = currentDeg[selectedServo];
        printServoLine(selectedServo, "MIN DISIMPAN");
      }
      break;

    case ']':
      if (currentDeg[selectedServo] >= minDeg[selectedServo]) {
        maxDeg[selectedServo] = currentDeg[selectedServo];
        printServoLine(selectedServo, "MAX DISIMPAN");
      }
      break;

    case 'r':
      minDeg[selectedServo] = 0;
      maxDeg[selectedServo] = 180;
      printServoLine(selectedServo, "BATAS RESET 0..180");
      break;

    case 'u':
      stopServoMotion(selectedServo);
      servoEnabled[selectedServo] = false;
      writeServoOutput(selectedServo);
      printServoLine(selectedServo, "RELAX (PWM OFF)");
      break;

    case ' ':
    case 'x':
      stopAllMotion();
      for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        servoEnabled[i] = false;
        writeServoOutput(i);
      }
      if (Serial) Serial.println("[ALL] Semua servo RELAX (PWM OFF)");
      break;

    case 'p':
      printAllTable();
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
  // Attach semua pin dengan duty 0 (OFF) agar tidak ada servo menyentak saat boot
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    ledcAttach(SERVO_PINS[i], SERVO_FREQ_HZ, SERVO_RES_BITS);
    ledcWrite(SERVO_PINS[i], 0);
  }

  Serial.begin(115200);
  const unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 2500)) {
    delay(10);
  }

  printHelp();
}

void loop() {
  uint8_t budget = 32;
  while (Serial.available() > 0 && budget-- > 0) {
    handleByte(static_cast<uint8_t>(Serial.read()));
  }

  const unsigned long now = millis();
  if (escState != ESC_NONE && (now - escStartMs >= ESC_TIMEOUT_MS)) {
    escState = ESC_NONE;
    escHasParams = false;
  }

  updateSweep(now);
  updateJog(now);
}
