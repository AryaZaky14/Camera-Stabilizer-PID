#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Aktifkan Bluetooth Classic: gunakan board ESP32 (bukan S3/C3)
#endif

// ============================================================
//  OBJEK GLOBAL
// ============================================================

BluetoothSerial SerialBT;
Adafruit_MPU6050 mpu;
Servo servoPitch;
Servo servoRoll;

// ============================================================
//  PIN
// ============================================================

#define SERVO_PITCH_PIN  18
#define SERVO_ROLL_PIN   19
#define SDA_PIN          21
#define SCL_PIN          22

// ============================================================
//  CENTER & BATAS SERVO
//  Pitch: 70 ± 50  →  20..120
//  Roll : 120 ± 40 →  80..160
// ============================================================

const int CENTER_PITCH = 70;
const int CENTER_ROLL  = 120;
const int PITCH_MIN    = 20;
const int PITCH_MAX    = 120;
const int ROLL_MIN     = 80;
const int ROLL_MAX     = 160;

// Batas defleksi output PID (derajat dari center)
const float OUT_LIMIT_PITCH = 50.0f;
const float OUT_LIMIT_ROLL  = 40.0f;

// ============================================================
//  ARAH KOREKSI SERVO
//  +1 = koreksi searah output PID
//  -1 = koreksi berlawanan (balik jika servo ikut miring)
// ============================================================

const int DIR_PITCH = 1;
const int DIR_ROLL  = 1;

// ============================================================
//  PARAMETER PID  (default sudah tuned untuk gimbal MG90S)
//  Bisa diubah dari aplikasi MIT App Inventor
// ============================================================

float Kp = 1.0f;
float Ki = 0.01f;
float Kd = 0.005f;

// ============================================================
//  STATE PID — disimpan per sumbu
// ============================================================

// Integral
float integralPitch = 0.0f;
float integralRoll  = 0.0f;

// Derivative-on-Measurement: simpan PENGUKURAN (bukan error)
// agar tidak ada derivative kick saat setpoint berubah
float prevMeasPitch = 0.0f;
float prevMeasRoll  = 0.0f;

// Filtered derivative (LPF α=0.3 → meredam amplifikasi noise)
float filtDervPitch = 0.0f;
float filtDervRoll  = 0.0f;
const float ALPHA_DERIV = 0.3f;

// Timing PID
unsigned long lastPIDTime = 0;

// ============================================================
//  KALIBRASI SENSOR
//  offset dihitung dari rata-rata 500 sampel saat diam
// ============================================================

float calOffsetPitch = 0.0f;
float calOffsetRoll  = 0.0f;
bool  calibrated     = false;

const int   CAL_SAMPLES     = 500;
const float CAL_STABLE_THR  = 0.3f;  // derajat — threshold gyro saat kalibrasi

// ============================================================
//  LOW PASS FILTER SUDUT
// ============================================================

float filteredPitch = 0.0f;
float filteredRoll  = 0.0f;

const float ALPHA_PITCH = 0.75f;
const float ALPHA_ROLL  = 0.70f;

// ============================================================
//  DEADBAND — abaikan getaran kecil di bawah threshold ini
// ============================================================

const float DEADBAND_DEG = 1.5f;

// ============================================================
//  SOFT MOVE — batas laju gerak servo (derajat per loop ~50ms)
//  Mencegah arus spike → mencegah brownout
// ============================================================

const int MAX_STEP_P = 8;
const int MAX_STEP_R = 6;

// ============================================================
//  FREEZE DETECTION — auto-recover MPU bila hang
// ============================================================

int   frozenCount  = 0;
const int FROZEN_LIMIT = 5;

float lastValidPitch = 0.0f;
float lastValidRoll  = 0.0f;

// ============================================================
//  POSISI SERVO TERAKHIR
// ============================================================

int lastPitchPos = CENTER_PITCH;
int lastRollPos  = CENTER_ROLL;

// ============================================================
//  BLUETOOTH
// ============================================================

String btBuffer = "";

unsigned long lastBTSend = 0;
const unsigned long BT_INTERVAL = 1000; // ms — lebih cepat dari 1000ms

// ============================================================
//  METRIK KINERJA PID
//  Dihitung real-time untuk ditampilkan di Serial Monitor
// ============================================================

// Settle window: error dianggap settled jika |error| < 5% × 180°
const float SETTLE_THR_DEG   = 180.0f * 0.05f;  // 9°
const float OVERSHOOT_THR    = 0.0f;            // mulai dari setpoint

// Tracking untuk PITCH
float  peakErrorPitch    = 0.0f;   // puncak error setelah inisiasi
bool   riseStartedPitch  = false;
bool   riseEndPitch      = false;
float  riseStartTimePitch= 0.0f;
float  riseEndTimePitch  = 0.0f;
float  settleStartPitch  = 0.0f;
bool   settledPitch      = false;
float  initErrorPitch    = 0.0f;   // error awal saat gerakan dimulai

// Tracking untuk ROLL
float  peakErrorRoll     = 0.0f;
bool   riseStartedRoll   = false;
bool   riseEndRoll       = false;
float  riseStartTimeRoll = 0.0f;
float  riseEndTimeRoll   = 0.0f;
float  settleStartRoll   = 0.0f;
bool   settledRoll       = false;
float  initErrorRoll     = 0.0f;

// Buffer steady-state error (rata-rata 3 detik = 60 sampel @50ms)
const int SS_BUF = 60;
float ssBufPitch[SS_BUF];
float ssBufRoll [SS_BUF];
int   ssBufIdx   = 0;

// Metrik output (ditampilkan di Serial Monitor tiap 1 detik)
unsigned long lastMetricPrint = 0;

// ============================================================
//  SERIAL PLOTTER MODE
//  true  = output format "Label:Nilai" (Serial Plotter)
//  false = output ringkas (Serial Monitor)
//  Ganti via perintah BT: "PLOTTER:1" atau "PLOTTER:0"
// ============================================================

bool plotterMode = true;

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================

bool  initMPU();
bool  calibrateMPU();
bool  isMPUFrozen(float ax, float ay, float az);
int   softMove(int current, int target, int maxStep);
float computePID(float measurement, int dir,
                 float &integral,
                 float &prevMeas, float &filtDerv,
                 float dt, float outLimit);
void  processBTCommand(String cmd);
void  sendBTData();
void  updateMetrics(float errP, float errR, float nowSec);
void  printMetrics();
void  printPlotter(float errP, float errR,
                   float outP, float outR,
                   int sp, int sr);

// ============================================================
//  INIT MPU
// ============================================================

bool initMPU()
{
  Wire.end();
  delay(50);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(50);

  if (!mpu.begin()) return false;

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_10_HZ);
  return true;
}

// ============================================================
//  KALIBRASI MPU — panggil saat gimbal RATA & DIAM
//  Mengambil 500 sampel, hitung rata-rata sebagai offset
// ============================================================

bool calibrateMPU()
{
  Serial.println("=== KALIBRASI MULAI ===");
  Serial.println("Pastikan gimbal RATA & DIAM selama 5 detik...");

  float sumPitch = 0.0f, sumRoll = 0.0f;
  int   validCount = 0;

  for (int i = 0; i < CAL_SAMPLES; i++)
  {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // Cek apakah sensor cukup diam (gyro < threshold)
    float gyroMag = sqrt(g.gyro.x * g.gyro.x +
                         g.gyro.y * g.gyro.y +
                         g.gyro.z * g.gyro.z)
                    * 180.0f / PI;

    // if (gyroMag > CAL_STABLE_THR)
    // {
    //   // Sensor bergerak — tunggu, jangan hitung
    //   Serial.print("WARN: bergerak (gyro=");
    //   Serial.print(gyroMag, 2);
    //   Serial.println("), tunggu...");
    //   i--;                // ulangi sampel ini
    //   delay(20);
    //   continue;
    // }

    float p = atan2(
                a.acceleration.y,
                sqrt(a.acceleration.x * a.acceleration.x +
                     a.acceleration.z * a.acceleration.z)
              ) * 180.0f / PI;

    float r = atan2(a.acceleration.x, a.acceleration.z)
              * 180.0f / PI;

    sumPitch += p;
    sumRoll  += r;
    validCount++;

    // Progress bar setiap 50 sampel
    if (validCount % 50 == 0)
    {
      Serial.print("Kalibrasi: ");
      Serial.print((validCount * 100) / CAL_SAMPLES);
      Serial.println("%");
    }

    delay(10);
  }

  calOffsetPitch = sumPitch / validCount;
  calOffsetRoll  = sumRoll  / validCount;

  // Init filter dengan nilai yang sudah dikalibrasi
  filteredPitch = 0.0f;
  filteredRoll  = 0.0f;

  Serial.println("=== KALIBRASI SELESAI ===");
  Serial.print("Offset Pitch : "); Serial.print(calOffsetPitch, 4); Serial.println("°");
  Serial.print("Offset Roll  : "); Serial.print(calOffsetRoll,  4); Serial.println("°");

  if (SerialBT.hasClient())
  {
    SerialBT.println("CAL:DONE");
    SerialBT.print("OffsetP:"); SerialBT.println(calOffsetPitch, 3);
    SerialBT.print("OffsetR:"); SerialBT.println(calOffsetRoll,  3);
  }

  calibrated = true;
  return true;
}

// ============================================================
//  DETEKSI MPU FREEZE
// ============================================================

bool isMPUFrozen(float ax, float ay, float az)
{
  return (ax == 0.0f && ay == 0.0f && az == 0.0f);
}

// ============================================================
//  SOFT MOVE
// ============================================================

int softMove(int current, int target, int maxStep)
{
  int diff = target - current;
  if (abs(diff) <= maxStep) return target;
  return current + (diff > 0 ? maxStep : -maxStep);
}

// ============================================================
//  COMPUTE PID — satu sumbu
//
//  Derivative-on-Measurement:
//    D = -Kd × d(measurement)/dt
//    Tanda minus karena error = setpoint - measurement
//    Dengan setpoint=0: d(error)/dt = -d(measurement)/dt
//    → tidak ada derivative kick saat setpoint berubah tiba-tiba
//
//  Integral Anti-Windup (clamping):
//    Akumulasi integral dibatasi sehingga |Ki × integral| ≤ outLimit
//    Jika Ki=0, integral di-reset agar tidak ada sisa akumulasi lama
// ============================================================

float computePID(float measurement, int dir,
                 float &integral,
                 float &prevMeas, float &filtDerv,
                 float dt, float outLimit)
{
  // Error: target = 0° (gimbal harus horizontal)
  float error = dir * (0.0f - measurement);

  // --- Proporsional ---
  float pTerm = Kp * error;

  // --- Derivative-on-Measurement (filtered) ---
  float rawDeriv = (dt > 1e-6f)
                   ? -dir * (measurement - prevMeas) / dt
                   : 0.0f;
  // LPF pada derivative → kurangi noise sensor
  filtDerv  = ALPHA_DERIV * filtDerv + (1.0f - ALPHA_DERIV) * rawDeriv;
  float dTerm = Kd * filtDerv;
  prevMeas = measurement;

  // --- Integral + Anti-Windup ---
  float integralLimit = (Ki > 1e-6f)
                        ? (outLimit / Ki)
                        : 0.0f;

  if (Ki > 1e-6f)
  {
    integral += error * dt;
    integral  = constrain(integral, -integralLimit, integralLimit);
  }
  else
  {
    // Ki = 0 → reset integral agar tidak ada sisa lama
    integral = 0.0f;
  }
  float iTerm = Ki * integral;

  // --- Output total dibatasi rentang defleksi servo ---
  float output = pTerm + iTerm + dTerm;
  output = constrain(output, -outLimit, outLimit);
  return output;
}

// ============================================================
//  PROSES PERINTAH DARI BLUETOOTH
//  Format yang dikenali:
//    "Kp,Ki,Kd"       → set parameter PID
//    "CAL"            → kalibrasi ulang sensor
//    "RESET"          → reset state PID (bersihkan integral)
//    "PLOTTER:1"      → aktifkan Serial Plotter mode
//    "PLOTTER:0"      → matikan Serial Plotter mode
// ============================================================

void processBTCommand(String cmd)
{
  cmd.trim();

  // Kalibrasi ulang
  if (cmd == "CAL")
  {
    // Tahan servo di center selama kalibrasi
    servoPitch.write(CENTER_PITCH);
    servoRoll.write(CENTER_ROLL);
    lastPitchPos = CENTER_PITCH;
    lastRollPos  = CENTER_ROLL;
    integralPitch = 0.0f; integralRoll = 0.0f;
    calibrateMPU();
    return;
  }

  // Reset state PID
  if (cmd == "RESET")
  {
    integralPitch  = 0.0f;
    integralRoll   = 0.0f;
    prevMeasPitch  = 0.0f;
    prevMeasRoll   = 0.0f;
    filtDervPitch  = 0.0f;
    filtDervRoll   = 0.0f;
    Serial.println("PID state di-reset");
    SerialBT.println("ACK:RESET");
    return;
  }

  // Toggle Serial Plotter
  if (cmd.startsWith("PLOTTER:"))
  {
    plotterMode = (cmd.charAt(8) == '1');
    Serial.print("Plotter mode: ");
    Serial.println(plotterMode ? "ON" : "OFF");
    return;
  }

  // Set PID: "Kp,Ki,Kd"
  float kp, ki, kd;
  int n = sscanf(cmd.c_str(), "%f,%f,%f", &kp, &ki, &kd);

  if (n == 3)
  {
    Kp = kp;
    Ki = ki;
    Kd = kd;

    // Reset state agar transisi mulus
    integralPitch = 0.0f; prevMeasPitch = 0.0f; filtDervPitch = 0.0f;
    integralRoll  = 0.0f; prevMeasRoll  = 0.0f; filtDervRoll  = 0.0f;

    Serial.println("===== PID BARU =====");
    Serial.print("Kp="); Serial.print(Kp, 4);
    Serial.print(" Ki="); Serial.print(Ki, 4);
    Serial.print(" Kd="); Serial.println(Kd, 4);

    SerialBT.print("ACK:PID,");
    SerialBT.print(Kp, 3); SerialBT.print(",");
    SerialBT.print(Ki, 3); SerialBT.print(",");
    SerialBT.println(Kd, 3);
  }
  else
  {
    Serial.print("CMD tidak dikenal: ");
    Serial.println(cmd);
  }
}

// ============================================================
//  KIRIM DATA KE APP MIT
//  Format: "Pitch,Roll,ServoPitch,ServoRoll\n"
// ============================================================

void sendBTData()
{
  if (!SerialBT.hasClient()) return;

  String data =
      String(filteredPitch, 1) + "," +
      String(filteredRoll,  1) + "," +
      String(lastPitchPos)     + "," +
      String(lastRollPos)      + "\n";

  SerialBT.print(data);
}

// ============================================================
//  UPDATE METRIK KINERJA PID
//  Dipanggil tiap loop dengan error pitch dan roll saat ini
// ============================================================

void updateMetrics(float errP, float errR, float nowSec)
{
  // ─── Update buffer steady-state error ──────────────────────
  ssBufPitch[ssBufIdx] = abs(errP);
  ssBufRoll [ssBufIdx] = abs(errR);
  ssBufIdx = (ssBufIdx + 1) % SS_BUF;

  // ─── Tracking pitch ─────────────────────────────────────────
  if (abs(errP) > 5.0f && !riseStartedPitch)
  {
    riseStartedPitch = true;
    riseEndPitch     = false;
    settledPitch     = false;
    initErrorPitch   = abs(errP);
    riseStartTimePitch = nowSec;
    peakErrorPitch   = abs(errP);
  }

  if (riseStartedPitch)
  {
    if (abs(errP) > peakErrorPitch)
      peakErrorPitch = abs(errP);

    // Rise time: dari 90% turun ke 10% dari error awal
    if (!riseEndPitch && abs(errP) < initErrorPitch * 0.10f)
    {
      riseEndPitch     = true;
      riseEndTimePitch = nowSec;
    }

    // Settling: masuk window ±5%
    if (!settledPitch && abs(errP) < SETTLE_THR_DEG)
    {
      settleStartPitch = nowSec;
      settledPitch     = true;
    }
    // Keluar lagi dari window → belum settled
    if (settledPitch && abs(errP) >= SETTLE_THR_DEG)
    {
      settledPitch = false;
    }

    // Dianggap selesai jika sudah 2 detik dalam window
    if (settledPitch && (nowSec - settleStartPitch > 2.0f))
    {
      riseStartedPitch = false;
    }
  }

  // ─── Tracking roll ───────────────────────────────────────────
  if (abs(errR) > 5.0f && !riseStartedRoll)
  {
    riseStartedRoll   = true;
    riseEndRoll       = false;
    settledRoll       = false;
    initErrorRoll     = abs(errR);
    riseStartTimeRoll = nowSec;
    peakErrorRoll     = abs(errR);
  }

  if (riseStartedRoll)
  {
    if (abs(errR) > peakErrorRoll)
      peakErrorRoll = abs(errR);

    if (!riseEndRoll && abs(errR) < initErrorRoll * 0.10f)
    {
      riseEndRoll     = true;
      riseEndTimeRoll = nowSec;
    }

    if (!settledRoll && abs(errR) < SETTLE_THR_DEG)
    {
      settleStartRoll = nowSec;
      settledRoll     = true;
    }
    if (settledRoll && abs(errR) >= SETTLE_THR_DEG)
    {
      settledRoll = false;
    }

    if (settledRoll && (nowSec - settleStartRoll > 2.0f))
    {
      riseStartedRoll = false;
    }
  }
}

// ============================================================
//  CETAK METRIK KE SERIAL MONITOR (tiap 1 detik)
// ============================================================

void printMetrics()
{
  // Hitung steady-state error rata-rata dari buffer
  float ssAvgP = 0.0f, ssAvgR = 0.0f;
  for (int i = 0; i < SS_BUF; i++)
  {
    ssAvgP += ssBufPitch[i];
    ssAvgR += ssBufRoll[i];
  }
  ssAvgP /= SS_BUF;
  ssAvgR /= SS_BUF;

  // Steady-state error dalam % dari full range (180°)
  float ssPctP = (ssAvgP / 180.0f) * 100.0f;
  float ssPctR = (ssAvgR / 180.0f) * 100.0f;

  Serial.println("────────────────────────────────");
  Serial.println("METRIK KINERJA PID");

  Serial.print("Kp="); Serial.print(Kp, 3);
  Serial.print(" Ki="); Serial.print(Ki, 3);
  Serial.print(" Kd="); Serial.println(Kd, 3);

  Serial.print("SS Error  P="); Serial.print(ssPctP, 2);
  Serial.print("%  R="); Serial.print(ssPctR, 2); Serial.println("%");

  // Rise time pitch
  if (riseEndPitch)
  {
    Serial.print("Rise Time P=");
    Serial.print(riseEndTimePitch - riseStartTimePitch, 3);
    Serial.println(" s");
  }
  else
  {
    Serial.println("Rise Time P= (belum selesai)");
  }

  // Rise time roll
  if (riseEndRoll)
  {
    Serial.print("Rise Time R=");
    Serial.print(riseEndTimeRoll - riseStartTimeRoll, 3);
    Serial.println(" s");
  }
  else
  {
    Serial.println("Rise Time R= (belum selesai)");
  }

  // Overshoot: hanya bermakna jika ada respons yang tercatat
  if (initErrorPitch > 1.0f)
  {
    float overshootP = max(0.0f, (peakErrorPitch - initErrorPitch));
    float overshootPct = (overshootP / initErrorPitch) * 100.0f;
    Serial.print("Overshoot P="); Serial.print(overshootPct, 1); Serial.println("%");
  }
  if (initErrorRoll > 1.0f)
  {
    float overshootR = max(0.0f, (peakErrorRoll - initErrorRoll));
    float overshootPct = (overshootR / initErrorRoll) * 100.0f;
    Serial.print("Overshoot R="); Serial.print(overshootPct, 1); Serial.println("%");
  }

  // Status kalibrasi
  Serial.print("Kalibrasi: ");
  Serial.println(calibrated ? "OK" : "BELUM");

  if (calibrated)
  {
    Serial.print("Offset P="); Serial.print(calOffsetPitch, 3);
    Serial.print("°  R=");     Serial.print(calOffsetRoll,  3); Serial.println("°");
  }

  Serial.println("────────────────────────────────");
}

// ============================================================
//  CETAK UNTUK SERIAL PLOTTER
//  Format: "Label:Nilai Label:Nilai ..."
//  Serial Plotter Arduino IDE membaca format ini sebagai
//  time-series multi-channel
// ============================================================

void printPlotter(float errP, float errR,
                  float outP, float outR,
                  int sp, int sr)
{
  // Format Serial Plotter: "Key:Value" dipisah spasi
  Serial.print("Pitch:");    Serial.print(filteredPitch, 2);
  Serial.print(" Roll:");    Serial.print(filteredRoll,  2);
  Serial.print(" ErrP:");    Serial.print(errP,          2);
  Serial.print(" ErrR:");    Serial.print(errR,          2);
  Serial.print(" OutP:");    Serial.print(outP,          2);
  Serial.print(" OutR:");    Serial.print(outR,          2);
  Serial.print(" SP:");      Serial.print(sp);
  Serial.print(" SR:");      Serial.println(sr);
}

// ============================================================
//  SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  // ── Bluetooth ─────────────────────────────────────────────
  SerialBT.begin("ESP32_Tubes3");
  Serial.println("BT aktif — nama pairing: ESP32_Tubes3");

  // ── MPU6050 ───────────────────────────────────────────────
  if (!initMPU())
  {
    Serial.println("MPU6050 ERROR — cek wiring SDA=21 SCL=22");
    while (1) delay(500);
  }
  Serial.println("MPU6050 OK");

  // ── Servo — gerak perlahan dari 90° ke center ─────────────
  servoPitch.attach(SERVO_PITCH_PIN);
  servoRoll.attach(SERVO_ROLL_PIN);

  servoPitch.write(CENTER_PITCH);
  servoRoll.write(CENTER_ROLL);

  for (int i = 0; i <= 20; i++)
  {
    servoPitch.write(map(i, 0, 20, 90, CENTER_PITCH));
    servoRoll.write(map(i, 0, 20, 90, CENTER_ROLL));
    delay(40);
  }

  delay(500);

  // ── Kalibrasi sensor otomatis saat boot ───────────────────
  calibrateMPU();

  // ── Init timing ───────────────────────────────────────────
  lastPIDTime    = millis();
  lastBTSend     = millis();
  lastMetricPrint = millis();

  // Inisialisasi buffer steady-state
  memset(ssBufPitch, 0, sizeof(ssBufPitch));
  memset(ssBufRoll,  0, sizeof(ssBufRoll));

  Serial.println("=================================");
  Serial.println("GIMBAL PID READY");
  Serial.print("Default: Kp="); Serial.print(Kp);
  Serial.print(" Ki=");         Serial.print(Ki);
  Serial.print(" Kd=");         Serial.println(Kd);
  Serial.println("Kirim 'CAL' via BT untuk kalibrasi ulang");
  Serial.println("Kirim 'RESET' untuk reset state PID");
  Serial.println("Kirim 'PLOTTER:0' untuk Serial Monitor biasa");
  Serial.println("=================================");
}

// ============================================================
//  LOOP
// ============================================================

void loop()
{
  // ── Terima perintah dari Bluetooth ──────────────────────────
  while (SerialBT.available())
  {
    char c = SerialBT.read();

    if (c == '\n' || c == '\r' || c == '/')
    {
      if (btBuffer.length() > 0)
      {
        processBTCommand(btBuffer);
        btBuffer = "";
      }
    }
    else if (c >= 32 && c < 127)  // karakter printable saja
    {
      btBuffer += c;
    }
  }

  // ── Baca MPU6050 ─────────────────────────────────────────────
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // ── Deteksi freeze ───────────────────────────────────────────
  if (isMPUFrozen(a.acceleration.x, a.acceleration.y, a.acceleration.z))
  {
    frozenCount++;
    if (frozenCount >= FROZEN_LIMIT)
    {
      Serial.println("MPU FREEZE — reset I2C...");
      initMPU();
      frozenCount = 0;
    }
    return;
  }
  frozenCount = 0;

  // ── Hitung sudut RAW ─────────────────────────────────────────
  float rawPitch = atan2(
                     a.acceleration.y,
                     sqrt(a.acceleration.x * a.acceleration.x +
                          a.acceleration.z * a.acceleration.z)
                   ) * 180.0f / PI;

  float rawRoll = atan2(a.acceleration.x, a.acceleration.z)
                  * 180.0f / PI;

  // ── Kurangi offset kalibrasi ─────────────────────────────────
  float pitch = rawPitch - calOffsetPitch;
  float roll  = rawRoll  - calOffsetRoll;

  // ── Validasi lonjakan ────────────────────────────────────────
  if (abs(pitch - lastValidPitch) > 60.0f ||
      abs(roll  - lastValidRoll)  > 60.0f)
  {
    return;
  }
  lastValidPitch = pitch;
  lastValidRoll  = roll;

  // ── Low-Pass Filter ──────────────────────────────────────────
  filteredPitch = ALPHA_PITCH * filteredPitch + (1.0f - ALPHA_PITCH) * pitch;
  filteredRoll  = ALPHA_ROLL  * filteredRoll  + (1.0f - ALPHA_ROLL)  * roll;

  // ── Deadband ─────────────────────────────────────────────────
  float inputPitch = (abs(filteredPitch) < DEADBAND_DEG) ? 0.0f : filteredPitch;
  float inputRoll  = (abs(filteredRoll)  < DEADBAND_DEG) ? 0.0f : filteredRoll;

  // ── Timing dt untuk PID ──────────────────────────────────────
  unsigned long nowMs = millis();
  float dt = (nowMs - lastPIDTime) / 1000.0f;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.05f;
  lastPIDTime = nowMs;

  float nowSec = nowMs / 1000.0f;

  // ── PID ──────────────────────────────────────────────────────
  // Cross-coupling: servoPitch melawan roll sensor, servoRoll melawan pitch
  float outPitch = computePID(
                     inputRoll, DIR_PITCH,
                     integralPitch, prevMeasPitch, filtDervPitch,
                     dt, OUT_LIMIT_PITCH);

  float outRoll  = computePID(
                     inputPitch, DIR_ROLL,
                     integralRoll, prevMeasRoll, filtDervRoll,
                     dt, OUT_LIMIT_ROLL);

  // ── Target servo ─────────────────────────────────────────────
  int targetPitch = CENTER_PITCH + (int)lroundf(outPitch);
  int targetRoll  = CENTER_ROLL  + (int)lroundf(outRoll);

  targetPitch = constrain(targetPitch, PITCH_MIN, PITCH_MAX);
  targetRoll  = constrain(targetRoll,  ROLL_MIN,  ROLL_MAX);

  // ── Soft Move ────────────────────────────────────────────────
  int spPos = softMove(lastPitchPos, targetPitch, MAX_STEP_P);
  int srPos = softMove(lastRollPos,  targetRoll,  MAX_STEP_R);

  // ── Update servo ─────────────────────────────────────────────
  if (spPos != lastPitchPos)
  {
    servoPitch.write(spPos);
    lastPitchPos = spPos;
  }
  if (srPos != lastRollPos)
  {
    servoRoll.write(srPos);
    lastRollPos = srPos;
  }

  // ── Error aktual (untuk metrik) ──────────────────────────────
  float errP = 0.0f - filteredPitch;
  float errR = 0.0f - filteredRoll;

  // ── Update metrik kinerja ────────────────────────────────────
  updateMetrics(errP, errR, nowSec);

  // ── Output Serial (Plotter atau Monitor) ─────────────────────
  if (plotterMode)
  {
    printPlotter(errP, errR, outPitch, outRoll, spPos, srPos);
  }

  // ── Cetak metrik tiap 1 detik (hanya di Serial Monitor) ──────
  if (!plotterMode && (nowMs - lastMetricPrint >= 1000))
  {
    printMetrics();
    lastMetricPrint = nowMs;
  }

  // ── Kirim data ke app MIT (interval 500ms) ───────────────────
  if (nowMs - lastBTSend >= BT_INTERVAL)
  {
    sendBTData();
    lastBTSend = nowMs;
  }

  delay(50);
}

// ============================================================
//  END OF FILE
// ============================================================
