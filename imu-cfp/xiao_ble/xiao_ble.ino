/*
  xiao_ble.ino - wireless sensor node code (XIAO nRF52840 Sense)

  Reads the built-in LSM6DS3TR-C IMU at 100 Hz and sends the samples to the
  laptop over Bluetooth Low Energy (BLE). Same data as imu_uno.ino, sent as bytes:

      t_us, n, ax, ay, az, gx, gy, gz

  t_us   = node time in microseconds when the sample was read
  n      = sample number (goes up by 1 every 10 ms, so a missing number = a missed sample)
  ax..gz = raw sensor counts. The laptop script converts them:
           accel: 2049.2 counts = 1 g      (range ±16 g)
           gyro:  14.29 counts = 1 deg/s   (range ±2000 deg/s)

  Each BLE message holds up to 5 samples: 4 bytes for the first sample number,
  then 16 bytes per sample (t_us as uint32, then the six values as int16).

  Set NODE_NAME before uploading: every board needs its own name.
  Board: Seeed nRF52 Boards -> Seeed XIAO nRF52840 Sense (not the mbed-enabled package)
*/

#include <bluefruit.h>
#include <Wire.h>

#define NODE_NAME "IMU-1"   // change for each board: "IMU-1", "IMU-2", ...

const uint32_t PERIOD_US = 10000;        // 10 ms between samples = 100 Hz
const int SAMPLES_PER_PACKET = 5;        // max samples per BLE message (up to 15 fit)
const uint32_t BATTERY_EVERY_MS = 5000;  // send battery voltage every 5 s

// IMU registers (LSM6DS3TR-C datasheet)
const uint8_t IMU_ADDR = 0x6A;
const uint8_t REG_WHO_AM_I = 0x0F;       // reads 0x6A
const uint8_t REG_CTRL1_XL = 0x10;       // accel settings
const uint8_t REG_CTRL2_G = 0x11;        // gyro settings
const uint8_t REG_CTRL3_C = 0x12;        // general settings
const uint8_t REG_CTRL8_XL = 0x17;       // accel filter settings
const uint8_t REG_OUTX_L_G = 0x22;       // start of data: gyro x,y,z then accel x,y,z

// BLE IDs, must match imu_ble.py
BLEService imuService("4f2a0001-8c1e-4b7a-9d3e-6a1b2c3d4e5f");
BLECharacteristic dataChar("4f2a0002-8c1e-4b7a-9d3e-6a1b2c3d4e5f");     // samples
BLECharacteristic batteryChar("4f2a0003-8c1e-4b7a-9d3e-6a1b2c3d4e5f");  // battery mV

uint8_t packet[4 + SAMPLES_PER_PACKET * 16];
int packetCount = 0;        // samples in the packet so far
uint32_t packetFirstN = 0;  // sample number of the first one

uint32_t nextSampleUs;
uint32_t sampleNum = 0;
uint32_t lastBatteryMs = 0;

// Helper functions

/*
  Starts a 1 MHz hardware timer as the node clock. micros() on this board
  only updates about once per ms, which is too coarse for our timing checks.
  Parameters: none
  Returns: nothing
*/
void startClock() {
  sd_clock_hfclk_request();                  // use the crystal so the clock is accurate
  NRF_TIMER4->TASKS_STOP = 1;
  NRF_TIMER4->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER4->PRESCALER = 4;                 // 16 MHz / 2^4 = 1 MHz
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->TASKS_START = 1;
}

/*
  Reads the node clock.
  Parameters: none
  Returns: microseconds since startClock() (goes back to 0 after ~71.6 min)
*/
uint32_t nodeMicros() {
  NRF_TIMER4->TASKS_CAPTURE[0] = 1;
  return NRF_TIMER4->CC[0];
}

/*
  Writes one byte to an IMU register.
  Parameters: reg = register address, value = byte to write
  Returns: true if the IMU answered
*/
bool imuWrite(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

/*
  Reads one byte from an IMU register.
  Parameters: reg = register address
  Returns: the byte, or 0 if the IMU didn't answer
*/
uint8_t imuRead(uint8_t reg) {
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return 0;
  if (Wire1.requestFrom(IMU_ADDR, (size_t)1) != 1) return 0;
  return Wire1.read();
}

/*
  Turns on the IMU, sets its ranges and the accelerometer's low-pass filter,
  then reads the settings back to check the chip really took them.
  Parameters: none
  Returns: true if the IMU was found and every setting was accepted
*/
bool setupImu() {
  // The IMU has its own power pin (P1.08), set to high drive like Seeed's library does
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  NRF_P1->PIN_CNF[8] = ((uint32_t)NRF_GPIO_PIN_DIR_OUTPUT << GPIO_PIN_CNF_DIR_Pos)
                     | ((uint32_t)NRF_GPIO_PIN_INPUT_DISCONNECT << GPIO_PIN_CNF_INPUT_Pos)
                     | ((uint32_t)NRF_GPIO_PIN_NOPULL << GPIO_PIN_CNF_PULL_Pos)
                     | ((uint32_t)NRF_GPIO_PIN_H0H1 << GPIO_PIN_CNF_DRIVE_Pos)
                     | ((uint32_t)NRF_GPIO_PIN_NOSENSE << GPIO_PIN_CNF_SENSE_Pos);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(50);

  Wire1.begin();          // Wire1 = the IMU's internal I2C bus
  Wire1.setClock(400000); // fast I2C so each read takes well under 1 ms

  if (imuRead(REG_WHO_AM_I) != 0x6A) return false;
  // The sensor runs faster inside than we read it (208 / 416 Hz vs 100 Hz), so every
  // 10 ms read gets a fresh value.
  // Accel low-pass filter (anti-aliasing): we sample at 100 Hz, so anything above 50 Hz
  // (e.g. floor vibration) would fold back as fake slower motion. LPF2 at ODR/9 =
  // 208/9 = ~23 Hz removes it before we read. (Datasheet tables 52 and 73.)
  bool written = imuWrite(REG_CTRL3_C, 0x44)    // keep bytes of one value together, auto-increment
              && imuWrite(REG_CTRL1_XL, 0x54)   // accel 208 Hz, ±16 g
              && imuWrite(REG_CTRL8_XL, 0xC0)   // accel LPF2 on, cut-off ODR/9 (~23 Hz)
              && imuWrite(REG_CTRL2_G, 0x6C);   // gyro 416 Hz, ±2000 deg/s
  return written
      && imuRead(REG_CTRL1_XL) == 0x54
      && imuRead(REG_CTRL8_XL) == 0xC0
      && imuRead(REG_CTRL2_G) == 0x6C;
}

/*
  Reads accel and gyro in one go.
  Parameters: out = array of 6 to fill
  Returns: true on success, out = {ax, ay, az, gx, gy, gz} in raw counts
*/
bool imuReadAll(int16_t out[6]) {
  uint8_t b[12];
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(REG_OUTX_L_G);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(IMU_ADDR, (size_t)12) != 12) return false;
  for (int i = 0; i < 12; i++) b[i] = Wire1.read();
  for (int i = 0; i < 3; i++) {
    out[3 + i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));        // gyro is first in the chip
    out[i]     = (int16_t)(b[6 + 2 * i] | (b[6 + 2 * i + 1] << 8)); // then accel
  }
  return true;
}

/*
  Reads the battery voltage through the board's 1 MΩ / 510 kΩ divider.
  Parameters: none
  Returns: battery voltage in mV (meaningless with no battery connected)
*/
uint16_t readBatteryMv() {
  float pinVolts = analogRead(PIN_VBAT) * 3.6f / 4096.0f;
  return (uint16_t)(pinVolts * 1510.0f / 510.0f * 1000.0f);
}

/*
  How many samples fit in one BLE message. The size is agreed after
  connecting; before that only 1 sample fits.
  Parameters: none
  Returns: 1 to SAMPLES_PER_PACKET
*/
int samplesThatFit() {
  BLEConnection* conn = Bluefruit.Connection(Bluefruit.connHandle());
  if (!conn) return 1;
  int room = (conn->getMtu() - 3 - 4) / 16;
  return constrain(room, 1, SAMPLES_PER_PACKET);
}

/*
  Sends the samples collected so far as one BLE message.
  Parameters: none
  Returns: nothing. If the laptop isn't listening, the samples are dropped
           (they show up as missing sample numbers).
*/
void sendPacket() {
  if (packetCount == 0) return;
  if (Bluefruit.connected() && dataChar.notifyEnabled()) {
    memcpy(packet, &packetFirstN, 4);
    dataChar.notify(packet, 4 + packetCount * 16);
  }
  packetCount = 0;
}

/*
  Adds one sample to the packet and sends it when full.
  Parameters: t = node time (µs), n = sample number, v = {ax, ay, az, gx, gy, gz}
  Returns: nothing
*/
void addSample(uint32_t t, uint32_t n, const int16_t v[6]) {
  // Numbers in one packet must follow each other, so send early after a skipped sample
  if (packetCount > 0 && n != packetFirstN + packetCount) sendPacket();
  if (packetCount == 0) packetFirstN = n;
  uint8_t* p = packet + 4 + packetCount * 16;
  memcpy(p, &t, 4);
  memcpy(p + 4, v, 12);
  packetCount++;
  if (packetCount >= samplesThatFit()) sendPacket();
}

/*
  Runs when the laptop connects: asks for the biggest message size.
  Parameters: conn_handle = the connection
  Returns: nothing
*/
void onConnect(uint16_t conn_handle) {
  Bluefruit.Connection(conn_handle)->requestMtuExchange(247);
  Serial.println("# connected");
}

/*
  Runs when the laptop disconnects. Advertising restarts by itself.
  Parameters: conn_handle = the connection, reason = Bluetooth error code
  Returns: nothing
*/
void onDisconnect(uint16_t conn_handle, uint8_t reason) {
  Serial.print("# disconnected, reason 0x");
  Serial.println(reason, HEX);
}

/*
  Sets up the BLE service and starts advertising as NODE_NAME.
  Parameters: none
  Returns: nothing
*/
void setupBle() {
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);  // allow big messages (up to 247 bytes)
  Bluefruit.begin();
  Bluefruit.setName(NODE_NAME);
  Bluefruit.setTxPower(4);                       // strongest signal, +4 dBm
  Bluefruit.Periph.setConnInterval(6, 12);       // ask for a radio exchange every 7.5-15 ms
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);

  imuService.begin();
  dataChar.setProperties(CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  dataChar.setMaxLen(244);
  dataChar.begin();
  batteryChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  batteryChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  batteryChar.setFixedLen(2);
  batteryChar.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(imuService);
  Bluefruit.ScanResponse.addName();              // name doesn't fit in the main advert
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);                // advertise until connected
}

void setup() {
  Serial.begin(115200);  // status messages only, data goes over BLE

  // Keep P0.14 LOW the whole time: Seeed warns HIGH can damage P0.31 while charging
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  analogReference(AR_INTERNAL);  // 0-3.6 V
  analogReadResolution(12);

  // Keep trying until the IMU answers and accepts its settings
  while (!setupImu()) {
    Serial.println("# IMU not found, or it didn't accept its settings");
    delay(500);
  }

  setupBle();
  startClock();  // after Bluefruit.begin(), the crystal request needs the BLE stack running
  Serial.println("# " NODE_NAME " ready: 100 Hz, +-16 g, +-2000 dps, accel low-pass ~23 Hz (settings checked)");
  nextSampleUs = nodeMicros();
}

void loop() {
  uint32_t now = nodeMicros();

  // Not time for the next sample yet
  if ((int32_t)(now - nextSampleUs) < 0) return;

  // If we fell more than one period behind, skip those slots instead of
  // reading back-to-back. Skipped slots show up as missing sample numbers.
  while ((int32_t)(now - nextSampleUs) >= (int32_t)PERIOD_US) {
    nextSampleUs += PERIOD_US;
    sampleNum++;
  }
  nextSampleUs += PERIOD_US;

  uint32_t t = nodeMicros();
  int16_t v[6];
  if (imuReadAll(v)) addSample(t, sampleNum, v);  // a failed read counts as a missed sample
  sampleNum++;

  if (millis() - lastBatteryMs >= BATTERY_EVERY_MS) {
    lastBatteryMs = millis();
    if (Bluefruit.connected()) batteryChar.notify16(readBatteryMv());
  }
}
