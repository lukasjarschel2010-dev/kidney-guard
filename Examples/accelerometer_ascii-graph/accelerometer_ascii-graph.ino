#include "SparkFun_LIS331.h"
#include <Wire.h>

LIS331 xl;

const uint8_t XL_ADDR = 0x19;     // Accelerometer I2C address
const int INT1_PIN = D0;          // Accelerometer INT1 is wired here
const int FULL_SCALE_G = 400;     // Must match CTRL_REG4 setting below
const float INT_THRESHOLD_G = 50.0; // Interrupt fires above this |g|

const int SAMPLES_PER_SEC = 1000; // Must match setODR() below
const int GRAPH_COLS = 50;        // Each column covers 20 samples (20ms)
const int GRAPH_ROWS = 10;
const int SAMPLES_PER_COL = SAMPLES_PER_SEC / GRAPH_COLS;
const float MIN_GRAPH_TOP_G = 2.0; // Keeps a resting ~1g from filling
                                   //  the whole graph

// One second's worth of results, handed from the sampler (loop()) to
//  the printer task. Peaks are raw counts: max |x|,|y|,|z| per column.
struct SecondSummary
{
  uint16_t colPeak[GRAPH_COLS];
  uint32_t missed;      // Samples overwritten before we read them
  uint32_t intEvents;   // INT1 threshold events
  uint32_t i2cErrors;
};

SecondSummary shared;   // Written by loop(), read by printTask
portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t printTaskHandle;

// Burst read using register auto-increment (MSB of the sub-address).
//  The library's readAxes() does six separate transactions, which is
//  too slow to keep up with 1kHz.
bool xlReadBurst(uint8_t reg, uint8_t *data, uint8_t len)
{
  Wire.beginTransmission(XL_ADDR);
  Wire.write(reg | 0x80);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(XL_ADDR, len) != len) return false;
  for (int i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

void xlWriteReg(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(XL_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void setup()
{
  pinMode(INT1_PIN,INPUT); // Interrupt pin input
  Serial.begin(115200);
  Wire.begin();           // Turns on I2C communication
  Wire.setClock(400000);  // Fast mode; 100kHz can't keep up with 1kHz
  xl.setI2CAddr(XL_ADDR); // This MUST be called BEFORE .begin() so
                          //  .begin() can communicate with the chip
  xl.begin(LIS331::USE_I2C); // Selects the bus to be used and sets
                          //  the power up bit on the accelerometer.
                          //  Also zeroes out all accelerometer
                          //  registers that are user writable.
  xl.setODR(LIS331::DR_1000HZ);
  // CTRL_REG4: BDU (bit 7) so a burst read never mixes bytes from two
  //  samples, plus FS=11 for +/-400g. Written directly because the
  //  library's setFullScale() also clears BDU.
  xlWriteReg(CTRL_REG4, 0x80 | (LIS331::HIGH_RANGE << 4));
  // This next section configures an interrupt. It will cause pin
  //  INT1 on the accelerometer to go high when the absolute value
  //  of the reading on the Z-axis exceeds INT_THRESHOLD_G.
  xl.intSrcConfig(LIS331::INT_SRC, 1); // Select the source of the
                          //  signal which appears on pin INT1. In
                          //  this case, we want the corresponding
                          //  interrupt's status to appear.
  xl.latchInterrupt(true, 1); // Hold INT1 high until INT1_SOURCE is
                          //  read, so we count each event once and
                          //  can't miss a short one. Must come AFTER
                          //  intSrcConfig(), which clears this bit.
  xl.setIntDuration(0, 1); // Fire on the first sample over threshold.
  // Threshold register is 7 bits, compared against counts/16. At
  //  +/-400g one register LSB is 16 * 400/2047 = ~3.13g.
  const float gPerThsLsb = 16.0 * FULL_SCALE_G / 2047;
  int ths = (int)(INT_THRESHOLD_G / gPerThsLsb + 0.5);
  if (ths > 127) ths = 127;
  xl.setIntThreshold(ths, 1);
  xl.enableInterrupt(LIS331::Z_AXIS, LIS331::TRIG_ON_HIGH, 1, true);

  // Printing runs on the other core so a slow or blocked serial port
  //  never costs us samples. loop() runs on core 1.
  xTaskCreatePinnedToCore(printTask, "print", 8192, NULL, 1,
                          &printTaskHandle, 0);
}

// Sampler: polls the accelerometer as fast as the bus allows and keeps
//  per-column peaks. Prints nothing.
void loop()
{
  static uint16_t colPeak[GRAPH_COLS];
  static int sampleIdx = 0;
  static uint32_t missed = 0, intEvents = 0, i2cErrors = 0;

  if (digitalRead(INT1_PIN) == HIGH)
  {
    uint8_t src;
    if (xlReadBurst(INT1_SOURCE, &src, 1)) intEvents++; // clears latch
    else i2cErrors++;
  }

  // STATUS_REG followed by OUT_X_L..OUT_Z_H in one transaction.
  uint8_t buf[7];
  if (!xlReadBurst(STATUS_REG, buf, 7))
  {
    i2cErrors++;
    return;
  }
  if (!(buf[0] & 0x08)) return;   // ZYXDA: no new sample yet
  if (buf[0] & 0x80) missed++;    // ZYXOR: a sample was overwritten

  // 12-bit data, left justified; arithmetic shift keeps the sign.
  int x = (int16_t)(buf[1] | buf[2] << 8) >> 4;
  int y = (int16_t)(buf[3] | buf[4] << 8) >> 4;
  int z = (int16_t)(buf[5] | buf[6] << 8) >> 4;
  int peak = max(abs(x), max(abs(y), abs(z)));

  int col = sampleIdx / SAMPLES_PER_COL;
  if (peak > colPeak[col]) colPeak[col] = peak;

  if (++sampleIdx == SAMPLES_PER_SEC)
  {
    portENTER_CRITICAL(&sharedMux);
    memcpy(shared.colPeak, colPeak, sizeof(colPeak));
    shared.missed = missed;
    shared.intEvents = intEvents;
    shared.i2cErrors = i2cErrors;
    portEXIT_CRITICAL(&sharedMux);
    xTaskNotifyGive(printTaskHandle);

    memset(colPeak, 0, sizeof(colPeak));
    sampleIdx = 0;
    missed = intEvents = i2cErrors = 0;
  }
}

void printTask(void *)
{
  SecondSummary s;
  // Rows of "%7.1fg |" + columns + newline, plus header and axis.
  static char out[(GRAPH_ROWS + 4) * (GRAPH_COLS + 16) + 160];

  for (;;)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    portENTER_CRITICAL(&sharedMux);
    s = shared;
    portEXIT_CRITICAL(&sharedMux);

    float colG[GRAPH_COLS];
    float peakG = 0;
    int peakCol = 0;
    for (int c = 0; c < GRAPH_COLS; c++)
    {
      colG[c] = s.colPeak[c] * (float)FULL_SCALE_G / 2047;
      if (colG[c] > peakG)
      {
        peakG = colG[c];
        peakCol = c;
      }
    }
    // Auto-scale to the whole-g ceiling of this second's peak.
    float top = ceilf(peakG);
    if (top < MIN_GRAPH_TOP_G) top = MIN_GRAPH_TOP_G;

    int n = snprintf(out, sizeof(out),
      "\npeak %.1fg @ %d-%dms  int events: %lu  missed: %lu  i2c errs: %lu\n",
      peakG, peakCol * SAMPLES_PER_COL, (peakCol + 1) * SAMPLES_PER_COL,
      (unsigned long)s.intEvents, (unsigned long)s.missed,
      (unsigned long)s.i2cErrors);

    for (int r = GRAPH_ROWS; r >= 1; r--)
    {
      float rowG = top * r / GRAPH_ROWS;
      n += snprintf(out + n, sizeof(out) - n, "%7.1fg |", rowG);
      for (int c = 0; c < GRAPH_COLS; c++)
      {
        // A cell is filled when the column reaches at least halfway
        //  into it, i.e. bar height rounded to the nearest row.
        out[n++] = (colG[c] >= rowG - top / (2 * GRAPH_ROWS)) ? '#' : ' ';
      }
      out[n++] = '\n';
    }
    n += snprintf(out + n, sizeof(out) - n, "         +");
    for (int c = 0; c < GRAPH_COLS; c++) out[n++] = '-';
    n += snprintf(out + n, sizeof(out) - n,
      "\n          0ms%*s1000ms\n", GRAPH_COLS - 9, "");

    Serial.write(out, n);
  }
}
