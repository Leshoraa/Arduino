#include <Arduino.h>
#include <inttypes.h>

// ============================================================
// Konfigurasi Pin TB6612FNG (ESP32-S3)
// Catatan: Pada sebagian clone ESP32-S3-DevKitC-1, GPIO 38
// juga terhubung ke RGB LED bawaan board.
// ============================================================
const int PIN_PWMA = 38;
const int PIN_AIN1 = 40;
const int PIN_AIN2 = 10;
const int PIN_PWMB = 17;
const int PIN_BIN1 = 12;
const int PIN_BIN2 = 13;
const int PIN_STBY = 14;

// Kalibrasi arah default (bisa diuji langsung via tombol i / o / t)
bool invertA = false;        // true jika arah putaran Motor A terbalik
bool invertB = false;        // true jika arah putaran Motor B terbalik
bool swapLeftRight = false;  // false: A=Kiri, B=Kanan | true: A=Kanan, B=Kiri

// Konfigurasi PWM TB6612FNG (maks 100 kHz; 20 kHz sunyi & halus)
constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint8_t PWM_RES_BITS = 8;
constexpr int PWM_MAX = (1 << PWM_RES_BITS) - 1;  // 255
constexpr int SPEED_STEP = 15;
constexpr int DEFAULT_SPEED = 255;  // Maksimal 100% PWM (bisa diturunkan via 1..8 / '-')
constexpr int TURN_INNER_DIVISOR = 3;  // Roda dalam saat belok halus (q/e/z/c)

// Slew/ramp super cepat untuk meredam lonjakan arus saat balik arah mendadak
// 255 / 16 ≈ 16 langkah × 2 ms ≈ 32 ms (terasa instan)
constexpr unsigned long RAMP_INTERVAL_MS = 2;
constexpr int RAMP_STEP = 16;

// Auto-stop (deadman) agar motor tidak jalan terus jika koneksi/tombol lepas
// 550 ms cocok dengan delay awal key-repeat OS (biasanya 250-500 ms)
constexpr unsigned long DEADMAN_MS = 550;
constexpr unsigned long ESC_TIMEOUT_MS = 50;

enum MotionCmd : uint8_t {
  MOTION_STOP = 0,
  MOTION_FWD,
  MOTION_BWD,
  MOTION_PIVOT_LEFT,
  MOTION_PIVOT_RIGHT,
  MOTION_ARC_FWD_LEFT,
  MOTION_ARC_FWD_RIGHT,
  MOTION_ARC_BWD_LEFT,
  MOTION_ARC_BWD_RIGHT
};

enum EscState : uint8_t {
  ESC_NONE = 0,
  ESC_GOT_ESC,
  ESC_GOT_BRACKET
};

// State kontrol
int baseSpeed = DEFAULT_SPEED;
int targetA = 0;
int targetB = 0;
int currentA = 0;
int currentB = 0;

bool deadmanEnabled = true;  // true: AUTO-STOP 550ms | false: LATCH (jalan terus)
bool useBrake = true;        // true: Short Brake (tegas) | false: Coast/STBY (bebas)
bool useRamp = true;         // true: Ramp ~32ms (aman) | false: Instan (0ms)

MotionCmd currentMotion = MOTION_STOP;
unsigned long lastCmdMs = 0;
unsigned long lastRampMs = 0;

EscState escState = ESC_NONE;
bool escHasParams = false;
unsigned long escStartMs = 0;

// Terapkan output langsung ke 1 kanal TB6612FNG
void writeChannel(int pinPwm, int pinIn1, int pinIn2, int speed, bool invert) {
  if (speed == 0) {
    if (useBrake) {
      // Short brake (IN1=H, IN2=H) — berhenti tegas
      digitalWrite(pinIn1, HIGH);
      digitalWrite(pinIn2, HIGH);
      ledcWrite(pinPwm, 0);
    } else {
      // Coast (IN1=L, IN2=L) — bebas gelinding
      digitalWrite(pinIn1, LOW);
      digitalWrite(pinIn2, LOW);
      ledcWrite(pinPwm, 0);
    }
    return;
  }

  int eff = invert ? -speed : speed;
  uint32_t duty = static_cast<uint32_t>(constrain(abs(eff), 0, PWM_MAX));
  if (eff > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
  }
  ledcWrite(pinPwm, duty);
}

void applyOutputs() {
  if (currentA == 0 && currentB == 0 && !useBrake) {
    // Mode coast: matikan STBY (Hi-Z / hemat daya)
    digitalWrite(PIN_STBY, LOW);
    writeChannel(PIN_PWMA, PIN_AIN1, PIN_AIN2, 0, invertA);
    writeChannel(PIN_PWMB, PIN_BIN1, PIN_BIN2, 0, invertB);
    return;
  }

  digitalWrite(PIN_STBY, HIGH);
  writeChannel(PIN_PWMA, PIN_AIN1, PIN_AIN2, currentA, invertA);
  writeChannel(PIN_PWMB, PIN_BIN1, PIN_BIN2, currentB, invertB);
}

// Ramp 1 sumbu dengan jeda 0 selama 1 siklus saat melewati titik balik arah
int stepToward(int current, int target) {
  if (!useRamp) {
    return target;
  }
  if (current == target) {
    return current;
  }
  if ((current > 0 && target < 0) || (current < 0 && target > 0)) {
    if (abs(current) <= RAMP_STEP) {
      return 0;  // jeda 2ms di 0 agar tidak tembak balik seketika
    }
    return current > 0 ? current - RAMP_STEP : current + RAMP_STEP;
  }
  if (current < target) {
    return min(current + RAMP_STEP, target);
  }
  return max(current - RAMP_STEP, target);
}

const char* motionLabel(MotionCmd m) {
  switch (m) {
    case MOTION_FWD:           return "MAJU";
    case MOTION_BWD:           return "MUNDUR";
    case MOTION_PIVOT_LEFT:    return "PUTAR KIRI";
    case MOTION_PIVOT_RIGHT:   return "PUTAR KANAN";
    case MOTION_ARC_FWD_LEFT:  return "BELOK KIRI HALUS";
    case MOTION_ARC_FWD_RIGHT: return "BELOK KANAN HALUS";
    case MOTION_ARC_BWD_LEFT:  return "MUNDUR KIRI";
    case MOTION_ARC_BWD_RIGHT: return "MUNDUR KANAN";
    default:                   return "STOP";
  }
}

void setLeftRightTargets(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -PWM_MAX, PWM_MAX);
  rightSpeed = constrain(rightSpeed, -PWM_MAX, PWM_MAX);
  if (swapLeftRight) {
    targetA = rightSpeed;
    targetB = leftSpeed;
  } else {
    targetA = leftSpeed;
    targetB = rightSpeed;
  }
}

void stopImmediate(const char* reason) {
  const bool wasActive = (currentMotion != MOTION_STOP || targetA != 0 || targetB != 0 ||
                          currentA != 0 || currentB != 0);
  currentMotion = MOTION_STOP;
  targetA = 0;
  targetB = 0;
  currentA = 0;
  currentB = 0;
  applyOutputs();

  if (wasActive && Serial) {
    Serial.printf("[STOP] %s (%s)\n", reason, useBrake ? "BRAKE" : "COAST");
  }
}

void setMotion(MotionCmd m, bool logChange) {
  const bool changed = (m != currentMotion);
  currentMotion = m;
  lastCmdMs = millis();

  if (m == MOTION_STOP) {
    stopImmediate("manual");
    return;
  }

  const int sp = constrain(baseSpeed, 0, PWM_MAX);
  const int inner = sp / TURN_INNER_DIVISOR;

  switch (m) {
    case MOTION_FWD:           setLeftRightTargets(sp, sp); break;
    case MOTION_BWD:           setLeftRightTargets(-sp, -sp); break;
    case MOTION_PIVOT_LEFT:    setLeftRightTargets(-sp, sp); break;
    case MOTION_PIVOT_RIGHT:   setLeftRightTargets(sp, -sp); break;
    case MOTION_ARC_FWD_LEFT:  setLeftRightTargets(inner, sp); break;
    case MOTION_ARC_FWD_RIGHT: setLeftRightTargets(sp, inner); break;
    case MOTION_ARC_BWD_LEFT:  setLeftRightTargets(-inner, -sp); break;
    case MOTION_ARC_BWD_RIGHT: setLeftRightTargets(-sp, -inner); break;
    default:                   setLeftRightTargets(0, 0); break;
  }

  if (!useRamp) {
    currentA = targetA;
    currentB = targetB;
    applyOutputs();
  }

  if (logChange && changed && Serial) {
    Serial.printf("[CMD] %s | spd=%d | A=%d B=%d\n",
                  motionLabel(m), sp, targetA, targetB);
  }
}

void printStatus() {
  if (!Serial) return;
  Serial.printf("[INFO] spd=%d | mode=%s | stop=%s | ramp=%s | invA=%d invB=%d swapLR=%d\n",
                baseSpeed,
                deadmanEnabled ? "AUTO-STOP(550ms)" : "LATCH",
                useBrake ? "BRAKE" : "COAST",
                useRamp ? "FAST(32ms)" : "INSTANT",
                invertA ? 1 : 0,
                invertB ? 1 : 0,
                swapLeftRight ? 1 : 0);
}

void printHelp() {
  if (!Serial) return;
  Serial.println();
  Serial.println("=== tes_jalan: TB6612FNG Fast Serial Control (ESP32-S3) ===");
  Serial.printf("Pin: PWMA=%d AIN1=%d AIN2=%d | PWMB=%d BIN1=%d BIN2=%d | STBY=%d\n",
                PIN_PWMA, PIN_AIN1, PIN_AIN2, PIN_PWMB, PIN_BIN1, PIN_BIN2, PIN_STBY);
  Serial.printf("PWM: %" PRIu32 " Hz, %u-bit (0..%d)\n", PWM_FREQ_HZ, PWM_RES_BITS, PWM_MAX);
  Serial.println("Gerak:");
  Serial.println("  W / Panah Atas   : Maju         S / Panah Bawah : Mundur");
  Serial.println("  A / Panah Kiri   : Putar kiri   D / Panah Kanan : Putar kanan");
  Serial.println("  Q / E            : Belok maju kiri / kanan halus");
  Serial.println("  Z / C            : Belok mundur kiri / kanan halus");
  Serial.println("  Spasi / X / 0    : STOP instan");
  Serial.println("Kecepatan & Kalibrasi:");
  Serial.println("  1..9             : Preset speed (80..255)   +/- : Ubah +/-15");
  Serial.println("  I / O            : Balik polaritas Motor A / B");
  Serial.println("  T                : Tukar sisi Kiri <-> Kanan (A/B)");
  Serial.println("  M                : Toggle AUTO-STOP (550ms) / LATCH");
  Serial.println("  B                : Toggle BRAKE / COAST");
  Serial.println("  R                : Toggle RAMP (32ms) / INSTANT (0ms)");
  Serial.println("  H / ?            : Tampilkan bantuan ini");
  printStatus();
  Serial.println("============================================================");
}

void handleByte(uint8_t raw) {
  // Parser non-blocking untuk tombol panah ANSI murni (ESC [ A/B/C/D).
  // Abaikan urutan CSI berparameter (mis. Shift+Up = ESC[1;2A) agar tidak salah memicu gerak.
  if (escState == ESC_GOT_ESC) {
    if (raw == '[') {
      escState = ESC_GOT_BRACKET;
      escHasParams = false;
      escStartMs = millis();
      return;
    }
    if (raw == 'O') {
      // Abaikan urutan SS3 (mis. tombol F1..F4 = ESC O P/Q/R/S) agar tidak memicu perintah 'o'/'r'
      escState = ESC_GOT_BRACKET;
      escHasParams = true;
      escStartMs = millis();
      return;
    }
    escState = ESC_NONE;
    // Lanjut proses byte ini sebagai perintah normal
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
      switch (raw) {
        case 'A': setMotion(MOTION_FWD, true); return;
        case 'B': setMotion(MOTION_BWD, true); return;
        case 'C': setMotion(MOTION_PIVOT_RIGHT, true); return;
        case 'D': setMotion(MOTION_PIVOT_LEFT, true); return;
        default:  return;
      }
    }
    escState = ESC_NONE;
    escHasParams = false;
    return;
  }

  if (raw == 0x1B) {  // ESC
    escState = ESC_GOT_ESC;
    escStartMs = millis();
    return;
  }

  if (raw == '\r' || raw == '\n' || raw == '\t') {
    return;
  }

  const char ch = static_cast<char>(tolower(raw));

  // Preset kecepatan 1..9 -> 80..255 (cukup tinggi untuk mengatasi torsi awal motor DC)
  if (ch >= '1' && ch <= '9') {
    const int d = ch - '0';
    baseSpeed = min(80 + (d - 1) * 22, PWM_MAX);
    if (currentMotion != MOTION_STOP) {
      setMotion(currentMotion, false);
    }
    if (Serial) {
      Serial.printf("[SPD] %d\n", baseSpeed);
    }
    return;
  }

  switch (ch) {
    case 'w': setMotion(MOTION_FWD, true); break;
    case 's': setMotion(MOTION_BWD, true); break;
    case 'a': setMotion(MOTION_PIVOT_LEFT, true); break;
    case 'd': setMotion(MOTION_PIVOT_RIGHT, true); break;
    case 'q': setMotion(MOTION_ARC_FWD_LEFT, true); break;
    case 'e': setMotion(MOTION_ARC_FWD_RIGHT, true); break;
    case 'z': setMotion(MOTION_ARC_BWD_LEFT, true); break;
    case 'c': setMotion(MOTION_ARC_BWD_RIGHT, true); break;

    case ' ':
    case 'x':
    case '0':
      stopImmediate("manual");
      break;

    case '+':
    case '=':
      baseSpeed = min(baseSpeed + SPEED_STEP, PWM_MAX);
      if (currentMotion != MOTION_STOP) {
        setMotion(currentMotion, false);
      }
      if (Serial) Serial.printf("[SPD] %d\n", baseSpeed);
      break;

    case '-':
    case '_':
      baseSpeed = max(baseSpeed - SPEED_STEP, 0);
      if (currentMotion != MOTION_STOP) {
        setMotion(currentMotion, false);
      }
      if (Serial) Serial.printf("[SPD] %d\n", baseSpeed);
      break;

    case 'i':
      // Turunkan kanal ke 0 dengan deadtime singkat sebelum membalik polaritas H-bridge
      if (currentA != 0) {
        currentA = 0;
        applyOutputs();
        delay(20);
      }
      invertA = !invertA;
      lastRampMs = millis();
      if (!useRamp && currentMotion != MOTION_STOP) {
        currentA = targetA;
        applyOutputs();
      }
      printStatus();
      break;

    case 'o':
      if (currentB != 0) {
        currentB = 0;
        applyOutputs();
        delay(20);
      }
      invertB = !invertB;
      lastRampMs = millis();
      if (!useRamp && currentMotion != MOTION_STOP) {
        currentB = targetB;
        applyOutputs();
      }
      printStatus();
      break;

    case 't':
      swapLeftRight = !swapLeftRight;
      if (currentMotion != MOTION_STOP) {
        setMotion(currentMotion, false);
      }
      printStatus();
      break;

    case 'm':
      deadmanEnabled = !deadmanEnabled;
      lastCmdMs = millis();
      printStatus();
      break;

    case 'b':
      useBrake = !useBrake;
      applyOutputs();
      printStatus();
      break;

    case 'r':
      useRamp = !useRamp;
      if (!useRamp) {
        currentA = targetA;
        currentB = targetB;
        applyOutputs();
      }
      printStatus();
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
  // Pastikan driver OFF sebelum inisialisasi PWM agar motor tidak menyentak saat boot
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

  ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);

  Serial.begin(115200);
  const unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 2500)) {
    delay(10);
  }

  printHelp();
}

void loop() {
  // Batasi byte yang dibaca per iterasi agar burst serial tidak menunda deadman/ramp
  uint8_t budget = 32;
  while (Serial.available() > 0 && budget-- > 0) {
    handleByte(static_cast<uint8_t>(Serial.read()));
  }

  const unsigned long now = millis();

  // Batalkan status escape jika tombol hanya ESC tunggal (bukan panah)
  if (escState != ESC_NONE && (now - escStartMs >= ESC_TIMEOUT_MS)) {
    escState = ESC_NONE;
    escHasParams = false;
  }

  // Failsafe deadman pada mode AUTO-STOP
  if (deadmanEnabled && currentMotion != MOTION_STOP && (now - lastCmdMs >= DEADMAN_MS)) {
    stopImmediate("timeout");
  }

  // Update ramp super cepat tiap 2 ms
  if (useRamp && (currentA != targetA || currentB != targetB) &&
      (now - lastRampMs >= RAMP_INTERVAL_MS)) {
    lastRampMs = now;
    currentA = stepToward(currentA, targetA);
    currentB = stepToward(currentB, targetB);
    applyOutputs();
  }
}
