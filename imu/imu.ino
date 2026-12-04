/*
MPU9250 interrupt-driven tuned read
===================================
MPU6500 (3-axis accel + 3-axis gyro) + AK8963 (3-axis magnetometer).

MPU INT pin (Arduino pin 2 / INT0 on Nano) triggers an external interrupt.
The ISR only sets a flag; loop() performs blocking I2C reads and Serial
printing when the flag is set (Wire/Serial deadlock inside an ISR on AVR).

Serial output format (one line per sample):
    dt_ms  gx gy gz [deg/s]  ax ay az [g]  mx my mz [uT>

Noise settings
--------------
* Gyro FS   : ±250 °/s   (least quantization noise)
* Accel FS  : ±2 g       (least quantization noise)
* Gyro DLPF : 5 Hz
* Accel DLPF: 5 Hz
* MPU rate  : 50 Hz (SMPLRT_DIV = 19)
* Magnetometer: AK8963 16-bit, continuous mode 1 (8 Hz)

Set POLL_FALLBACK to 1 if the hardware interrupt does not fire.
*/

#include <Wire.h>

/* ---------- addresses ---------- */
#define AK8963_ADDR  0x0C
#define INT_PIN      2

/* Interrupt-driven mode only */

/* ---------- MPU9250 / MPU6500 registers ---------- */
#define MPU_RA_PWR_MGMT_1    0x6B
#define MPU_RA_SMPLRT_DIV    0x19
#define MPU_RA_CONFIG        0x1A
#define MPU_RA_GYRO_CONFIG   0x1B
#define MPU_RA_ACCEL_CONFIG  0x1C
#define MPU_RA_ACCEL_CONFIG2 0x1D
#define MPU_RA_INT_PIN_CFG   0x37
#define MPU_RA_INT_ENABLE    0x38
#define MPU_RA_INT_STATUS    0x3A
#define MPU_RA_ACCEL_XOUT_H  0x3B
#define MPU_WHO_AM_I         0x75

/* ---------- gyro full scale ---------- */
#define GYRO_FS_250  0x00
#define GYRO_FS_500  0x01
#define GYRO_FS_1000 0x02
#define GYRO_FS_2000 0x03

/* ---------- accel full scale ---------- */
#define ACCEL_FS_2G   0x00
#define ACCEL_FS_4G   0x01
#define ACCEL_FS_8G   0x02
#define ACCEL_FS_16G  0x03

/* ---------- DLPF ---------- */
#define DLPF_256HZ 0x00
#define DLPF_188HZ 0x01
#define DLPF_98HZ  0x02
#define DLPF_42HZ  0x03
#define DLPF_20HZ  0x04
#define DLPF_10HZ  0x05
#define DLPF_5HZ   0x06

#define GYRO_DLPF  DLPF_5HZ
#define ACCEL_DLPF DLPF_5HZ

/* ---------- AK8963 registers ---------- */
#define AK8963_WIA   0x00
#define AK8963_HXL   0x03
#define AK8963_CNTL1 0x0A

#define AK8963_MODE_PWRDOWN  0x00
#define AK8963_MODE_CONT1    0x02   // 8 Hz continuous
#define AK8963_BIT_16BIT     0x10

/* ---------- scale factors ---------- */
#define GYRO_SCALE   (250.0f / 32768.0f)
#define ACCEL_SCALE  (2.0f / 32768.0f)
#define MAG_SCALE    0.6f

/* ---------- sampling ---------- */
#define SMPLRT_DIV_VAL 19   // 50 Hz @ 1 kHz base

/* ---------- globals ---------- */
uint8_t mpuAddr = 0;
bool hasMag = false;
volatile bool mpuDataReady = false;

// Time tracking for dt in milliseconds
unsigned long t_prev = 0;
unsigned long t_dif_ms = 0;

void mpuIntIsr() {
    mpuDataReady = true;
}

/* ---------- I2C helpers with error reporting ---------- */
/* Returns true if device acknowledged */
static bool i2cPing(uint8_t devAddr) {
    Wire.beginTransmission(devAddr);
    return (Wire.endTransmission() == 0);
}

static void writeReg(uint8_t devAddr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(devAddr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission(); // skip silently on failure
}

static uint8_t readReg(uint8_t devAddr, uint8_t reg) {
    Wire.beginTransmission(devAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return 0xFF;
    }
    Wire.requestFrom(devAddr, (uint8_t)1);
    return Wire.read();
}

static void readRegs(uint8_t devAddr, uint8_t reg, uint8_t count, uint8_t *buf) {
    Wire.beginTransmission(devAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        for (uint8_t i = 0; i < count; i++) buf[i] = 0xFF;
        return;
    }
    Wire.requestFrom(devAddr, count);
    for (uint8_t i = 0; i < count; i++) {
        buf[i] = Wire.read();
    }
}

/* ---------- diagnostics ---------- */
static void printDiagnostics() {
    Serial.print(F("MPU address   = 0x"));
    Serial.println(mpuAddr, HEX);

    Serial.print(F("MPU WHO_AM_I  = 0x"));
    Serial.println(readReg(mpuAddr, MPU_WHO_AM_I), HEX);

    Serial.print(F("AK8963 WHO_AM_I = 0x"));
    Serial.println(readReg(AK8963_ADDR, AK8963_WIA), HEX);

    Serial.print(F("INT_PIN_CFG   = 0x"));
    Serial.println(readReg(mpuAddr, MPU_RA_INT_PIN_CFG), HEX);

    Serial.print(F("INT_ENABLE    = 0x"));
    Serial.println(readReg(mpuAddr, MPU_RA_INT_ENABLE), HEX);

    Serial.print(F("INT_STATUS    = 0x"));
    Serial.println(readReg(mpuAddr, MPU_RA_INT_STATUS), HEX);

    Serial.print(F("INT pin state = "));
    Serial.println(digitalRead(INT_PIN) ? F("HIGH") : F("LOW"));
}

/* ---------- read + print (called from loop, not ISR) ---------- */
void readAndPrintSensors() {
    /* Clear MPU interrupt source */
    readReg(mpuAddr, MPU_RA_INT_STATUS);

    /* Read MPU6500 accel + gyro (14 bytes, 0x3B .. 0x48) */
    uint8_t imu[14];
    readRegs(mpuAddr, MPU_RA_ACCEL_XOUT_H, 14, imu);

    int16_t ax_raw = (int16_t)((uint16_t)imu[0] << 8 | imu[1]);
    int16_t ay_raw = (int16_t)((uint16_t)imu[2] << 8 | imu[3]);
    int16_t az_raw = (int16_t)((uint16_t)imu[4] << 8 | imu[5]);
    // imu[6..7] = temperature (ignored)
    int16_t gx_raw = (int16_t)((uint16_t)imu[8]  << 8 | imu[9]);
    int16_t gy_raw = (int16_t)((uint16_t)imu[10] << 8 | imu[11]);
    int16_t gz_raw = (int16_t)((uint16_t)imu[12] << 8 | imu[13]);

    /* Read AK8963 magnetometer (HXL..HZH, little-endian) */
    float mx = 0, my = 0, mz = 0;
    if (hasMag) {
        uint8_t mag[7];
        readRegs(AK8963_ADDR, AK8963_HXL, 7, mag);

        int16_t mx_raw = (int16_t)((uint16_t)mag[1] << 8 | mag[0]);
        int16_t my_raw = (int16_t)((uint16_t)mag[3] << 8 | mag[2]);
        int16_t mz_raw = (int16_t)((uint16_t)mag[5] << 8 | mag[4]);

        mx = mx_raw * MAG_SCALE;
        my = my_raw * MAG_SCALE;
        mz = mz_raw * MAG_SCALE;
    }

    /* Scale to physical units */
    float gx = gx_raw * GYRO_SCALE;
    float gy = gy_raw * GYRO_SCALE;
    float gz = gz_raw * GYRO_SCALE;

    float ax = ax_raw * ACCEL_SCALE;
    float ay = ay_raw * ACCEL_SCALE;
    float az = az_raw * ACCEL_SCALE;

    /* Calculate dt in milliseconds */
    unsigned long t_now = millis();
    t_dif_ms = t_now - t_prev;
    t_prev = t_now;

    /* Serial output: dt_ms gx gy gz ax ay az [mx my mz] */
    Serial.print(t_dif_ms);
    Serial.print(' ');
    Serial.print(gx, 4);
    Serial.print(' ');
    Serial.print(gy, 4);
    Serial.print(' ');
    Serial.print(gz, 4);
    Serial.print(' ');
    Serial.print(ax, 4);
    Serial.print(' ');
    Serial.print(ay, 4);
    Serial.print(' ');
    Serial.print(az, 4);
    if (hasMag) {
        Serial.print(' ');
        Serial.print(mx, 2);
        Serial.print(' ');
        Serial.print(my, 2);
        Serial.print(' ');
        Serial.print(mz, 2);
    }
    Serial.println();
}

/* ---------- setup ---------- */
void setup() {
    Serial.begin(115200);
    while (!Serial);

    Wire.begin();
    Wire.setClock(400000);

    /* Scan for MPU at 0x68 and 0x69 */
    for (uint8_t a = 0x68; a <= 0x69; a++) {
        if (i2cPing(a)) {
            mpuAddr = a;
            break;
        }
    }

    if (mpuAddr == 0) {
        Serial.println(F("ERROR: No MPU9250 found on I2C bus (tried 0x68 and 0x69)"));
        Serial.println(F("Check wiring: Nano SDA=A4, SCL=A5. Add 4.7k pull-ups if missing."));
        while (1);   // halt
    }

    /* MPU9250: wake up, PLL with X-gyro reference */
    writeReg(mpuAddr, MPU_RA_PWR_MGMT_1, 0x01);
    delay(100);

    /* Gyro: ±250 °/s */
    writeReg(mpuAddr, MPU_RA_GYRO_CONFIG, GYRO_FS_250 << 3);

    /* Accel: ±2 g */
    writeReg(mpuAddr, MPU_RA_ACCEL_CONFIG, ACCEL_FS_2G << 3);

    /* DLPF: 5 Hz gyro + accel */
    writeReg(mpuAddr, MPU_RA_CONFIG,        GYRO_DLPF);
    writeReg(mpuAddr, MPU_RA_ACCEL_CONFIG2, ACCEL_DLPF);

    /* Output rate: 50 Hz */
    writeReg(mpuAddr, MPU_RA_SMPLRT_DIV, SMPLRT_DIV_VAL);

    /* INT pin: I2C bypass enabled, INT active-high push-pull (default) */
    writeReg(mpuAddr, MPU_RA_INT_PIN_CFG, 0x02);

    /* Enable MPU Data Ready interrupt */
    writeReg(mpuAddr, MPU_RA_INT_ENABLE, 0x01);

    /* Detect AK8963 magnetometer */
    hasMag = (readReg(AK8963_ADDR, AK8963_WIA) == 0x48);
    if (hasMag) {
        /* AK8963: power down, then 16-bit continuous mode 1 (8 Hz) */
        writeReg(AK8963_ADDR, AK8963_CNTL1, AK8963_MODE_PWRDOWN);
        delay(10);
        writeReg(AK8963_ADDR, AK8963_CNTL1, AK8963_MODE_CONT1 | AK8963_BIT_16BIT);
        delay(10);
    }

    printDiagnostics();

    /* Attach interrupt: MPU INT defaults to active-high pulse -> RISING */
    pinMode(INT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INT_PIN), mpuIntIsr, RISING);

    // Initialize time reference
    t_prev = millis();

    Serial.println(F("Setup complete. Waiting for data..."));
    Serial.println(F("format: dt_ms gx gy gz ax ay az mx my mz"));
}

/* ---------- main loop ---------- */
void loop() {
    if (!mpuDataReady) return;
    mpuDataReady = false;
    readAndPrintSensors();
}
