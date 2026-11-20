/*
  imu_uno.ino - CFP sensor code

  Reads the SparkFun ICM-20948 IMU at 100 Hz and sends each sample to the
  laptop over USB as one line of text:

      t_us,n,ax,ay,az,gx,gy,gz

  t_us  = Arduino time in microseconds when the sample was read
  n     = sample number (goes up by 1 every 10 ms, so a missing number = a missed sample)
  ax..gz = raw sensor counts. The laptop script converts them:
           accel: 2048 counts = 1 g      (range ±16 g)
           gyro:  16.4 counts = 1 deg/s  (range ±2000 deg/s)

  We send raw counts on purpose: the client wants raw data, and whole numbers
  are shorter and faster to print than decimals.

  Wiring (Uno R3 <- Qwiic jumper cable):
    black -> GND, red -> 3.3V, blue -> A4 (SDA), yellow -> A5 (SCL)

  Library: "SparkFun 9DoF IMU Breakout - ICM 20948" (Arduino Library Manager)
*/

#include "ICM_20948.h"

ICM_20948_I2C imu;

const unsigned long PERIOD_US = 10000;   // 10 ms between samples = 100 Hz
const bool USE_LOW_PASS = true;          // sensor's built-in ~50 Hz filter, see note in setup()

unsigned long nextSampleUs;
unsigned long sampleNum = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);  // fast I2C so each read takes well under 1 ms

  // Keep trying until the IMU answers (usually a loose wire if this repeats)
  while (true) {
    imu.begin(Wire, 1);   // 1 = default address 0x69 (ADR jumper open)
    if (imu.status == ICM_20948_Stat_Ok) break;
    Serial.print("# IMU not found: ");
    Serial.println(imu.statusString());
    delay(500);
  }

  // Ranges. The library starts at ±2 g and ±250 deg/s, which is too small:
  // a wheel can spin ~560 deg/s (R6) and bumps can go past 2 g (R7).
  ICM_20948_fss_t range;
  range.a = gpm16;     // ±16 g
  range.g = dps2000;   // ±2000 deg/s
  imu.setFullScale((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), range);

  // Let the sensor run fast internally (~1.1 kHz). We still only read it every
  // 10 ms, but this way every read gets a fresh value.
  ICM_20948_smplrt_t rate;
  rate.a = 0;
  rate.g = 0;
  imu.setSampleRate((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), rate);

  // Built-in low-pass filter (~24 Hz) --> a sensor setting, not processing
  // afterwards: it stops fast vibration (bumpy floors) from showing up as fake
  // slow motion when we only sample at 100 Hz. Set USE_LOW_PASS to false to turn off.
  ICM_20948_dlpcfg_t filter;
  filter.a = acc_d23bw9_n34bw4; // accelerometer low-pass ~24 Hz
  filter.g = gyr_d23bw9_n35bw9; // gyroscope low-pass ~24 Hz
  imu.setDLPFcfg((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), filter);
  imu.enableDLPF(ICM_20948_Internal_Acc, USE_LOW_PASS);
  imu.enableDLPF(ICM_20948_Internal_Gyr, USE_LOW_PASS);

  // Lines starting with # are notes; the laptop script ignores them.
  Serial.println("# ICM-20948 ready: 100 Hz, +-16 g, +-2000 dps");
  Serial.println("t_us,n,ax,ay,az,gx,gy,gz");   // header = data starts now

  nextSampleUs = micros();
}

void loop() {
  unsigned long now = micros();

  // Not time for the next sample yet
  if ((long)(now - nextSampleUs) < 0) return;

  // If we fell more than one period behind, skip those slots instead of
  // reading back-to-back. Skipped slots show up as missing sample numbers.
  while ((long)(now - nextSampleUs) >= (long)PERIOD_US) {
    nextSampleUs += PERIOD_US;
    sampleNum++;
  }
  nextSampleUs += PERIOD_US;

  unsigned long t = micros();
  imu.getAGMT();   // reads accel, gyro, mag and temperature (we only send accel + gyro)

  Serial.print(t);                    Serial.print(',');
  Serial.print(sampleNum);            Serial.print(',');
  Serial.print(imu.agmt.acc.axes.x);  Serial.print(',');
  Serial.print(imu.agmt.acc.axes.y);  Serial.print(',');
  Serial.print(imu.agmt.acc.axes.z);  Serial.print(',');
  Serial.print(imu.agmt.gyr.axes.x);  Serial.print(',');
  Serial.print(imu.agmt.gyr.axes.y);  Serial.print(',');
  Serial.println(imu.agmt.gyr.axes.z);

  sampleNum++;
}
