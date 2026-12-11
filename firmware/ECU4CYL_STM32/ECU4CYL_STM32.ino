/*
 * ============================================================================
 *  ECU4CYL_STM32  -  ECU mesin bensin 4 silinder berbasis STM32F407VET6
 * ============================================================================
 *  Target board : "Black F407VE" (STM32F407VET6, 168 MHz) atau board F407 lain
 *  Core Arduino : STM32duino (STMicroelectronics "STM32 MCU based boards")
 *     Tools > Board            : Generic STM32F4 series
 *     Tools > Board part number: Black F407VE   (atau sesuai board kamu)
 *     Tools > USB support      : CDC (generic 'Serial' supersede U(S)ART)
 *     Tools > U(S)ART support  : Enabled (generic 'Serial')
 *     Tools > Optimize         : Faster (-O2)
 *
 *  Fitur:
 *   - Decoder roda trigger crank 36-1 (bisa diubah: TEETH_TOTAL/TEETH_MISSING)
 *   - Wasted spark 2 koil (1&4, 2&3) + injeksi semi-sequential berpasangan
 *   - Scheduler presisi 1 us memakai TIM2 32-bit (4 channel output compare)
 *   - Speed-density: VE 16x16 (RPM x MAP), tabel advance 16x16
 *   - Koreksi: warm-up (CLT), after-start, IAT density, accel enrichment,
 *     dead-time injektor vs tegangan aki, closed-loop O2 narrowband (opsional)
 *   - Cranking: PW dari tabel CLT, advance tetap, flood clear (TPS > 90%)
 *   - Rev limiter (fuel cut dengan histeresis)
 *   - Fuel pump prime 2 detik + prime pulse injektor, kipas radiator,
 *     idle valve PWM (open-loop vs CLT), tacho, lampu CEL
 *   - Proteksi: overdwell/overpulse watchdog per channel, IWDG,
 *     deteksi sensor rusak + nilai limp-home
 *   - Tuning via Serial (USB CDC), simpan ke flash (EEPROM emulasi)
 *
 *  Semua perhitungan integer / fixed-point (tanpa float).
 *
 *  PERINGATAN: firmware ini titik awal untuk dikembangkan. Uji dulu di meja
 *  dengan simulator trigger + beban dummy (lampu/LED) sebelum dipasang ke
 *  mesin. Tabel default BUKAN hasil tuning untuk mesin tertentu.
 * ============================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <IWatchdog.h>

// ============================================================================
//  KONFIGURASI COMPILE-TIME
// ============================================================================
#define TEETH_TOTAL     36                       // jumlah gigi termasuk yang hilang
#define TEETH_MISSING   1                        // gigi hilang
#define TEETH_REAL      (TEETH_TOTAL - TEETH_MISSING)
#define TOOTH_DEG       (360 / TEETH_TOTAL)      // derajat per gigi
#define GAP_DEG         (TOOTH_DEG * (TEETH_MISSING + 1))

#define STALL_US        500000UL                 // tidak ada gigi 0.5 s = mesin mati
#define MIN_TOOTH_US    40U                      // filter noise absolut
#define FUEL_PRIME_MS   2000UL                   // pompa bensin prime saat kunci ON
#define TUNE_SERIAL     Serial                   // USB CDC

// ============================================================================
//  PIN MAP  (Black F407VE)
// ============================================================================
// Input digital
#define PIN_CRANK   PE0     // dari MAX9926 (VR) / hall crank -> EXTI0
#define PIN_CAM     PE1     // cadangan untuk full-sequential (belum dipakai)
// Input analog (ADC 0..3.3 V)
#define PIN_MAP     PC0     // MPX4250AP via divider 10k/18k
#define PIN_TPS     PC1     // TPS 0-5V via divider 10k/18k
#define PIN_CLT     PC2     // NTC, pull-up 2k49 ke 3V3A
#define PIN_IAT     PC3     // NTC, pull-up 2k49 ke 3V3A
#define PIN_O2      PA4     // O2 narrowband 0-1V (langsung, RC filter)
#define PIN_VBAT    PA5     // aki via divider 47k/10k
// Output injektor & ignition (dikendalikan scheduler TIM2)
#define PIN_INJ_A   PD8     // injektor 1 & 4  (VNLD5090 CH1)
#define PIN_INJ_B   PD9     // injektor 2 & 3  (VNLD5090 CH2)
#define PIN_IGN_A   PD12    // koil 1 & 4 (igniter / IGBT)
#define PIN_IGN_B   PD13    // koil 2 & 3
// Cadangan untuk full-sequential / COP (sudah ada drivernya di PCB)
#define PIN_INJ_3   PD10
#define PIN_INJ_4   PD11
#define PIN_IGN_3   PD14
#define PIN_IGN_4   PD15
// Output tambahan
#define PIN_PUMP    PE7     // relay fuel pump (low-side driver)
#define PIN_FAN     PE8     // relay kipas radiator
#define PIN_IDLE    PE5     // idle valve PWM (TIM9_CH1)
#define PIN_TACH    PE13    // output tachometer (open-drain via 2N7002)
#define PIN_CEL     PE14    // lampu check engine
#define PIN_LED     PA6     // LED onboard D2 (aktif LOW)

// ============================================================================
//  TIPE DATA  (semua struct dideklarasikan sebelum fungsi apa pun)
// ============================================================================
enum { CH_INJ_A = 0, CH_INJ_B, CH_IGN_A, CH_IGN_B, NUM_CH };
enum { ST_IDLE = 0, ST_PENDING, ST_ON };
enum { ENG_STOP = 0, ENG_CRANK, ENG_RUN };
enum { P_U8 = 0, P_U16, P_I8, P_I16 };

struct OutCh {
  GPIO_TypeDef      *port;
  uint32_t           mask;
  volatile uint32_t *ccr;
  uint32_t           srFlag;
  volatile uint8_t   state;
  volatile uint32_t  tOn;
  volatile uint32_t  dur;
};

#define CFG_MAGIC   0xEC41
#define CFG_VERSION 1

struct Config {
  uint16_t magic;
  uint16_t crc;
  uint8_t  version;
  uint8_t  o2Enable;          // 0/1 closed loop narrowband
  int16_t  rpmBins[16];
  int16_t  mapBins[16];       // kPa
  uint8_t  ve[16][16];        // [map][rpm]  %
  int8_t   adv[16][16];       // [map][rpm]  derajat BTDC
  uint16_t reqFuel;           // us per semprotan @ VE100%, MAP 100 kPa, 20C
  uint16_t trigAngle;         // posisi gigi #1 (setelah gap) dalam derajat ATDC silinder 1
  uint16_t injAngle;          // sudut mulai injeksi pasangan A (ATDC cyl 1)
  uint16_t revLimit;          // rpm
  uint16_t crankRpm;          // batas cranking -> running
  int8_t   crankAdv;          // advance saat cranking
  uint8_t  crankEdge;         // 1 = RISING, 0 = FALLING
  uint8_t  fanOn, fanOff;     // derajat C
  uint16_t tpsMinAdc, tpsMaxAdc;
  uint16_t mapMinKpa, mapMaxKpa;   // kPa pada 0 V dan 5 V sensor
  int16_t  cltBins[8];        // C
  uint16_t wue[8];            // % warm-up enrichment
  uint16_t crankPw[8];        // us per semprotan saat cranking
  uint16_t idleDuty[8];       // % duty idle valve
  int16_t  vbatBins[6];       // mV
  uint16_t deadTime[6];       // us
  uint16_t dwellUs[6];        // us
  uint16_t primePw;           // us prime pulse @ WUE 100%
  uint16_t asePct;            // % tambahan after-start
  uint16_t aseMs;             // durasi after-start
  uint16_t aeThresh;          // %/s TPSdot minimum
  uint16_t aeGain;            // % tambahan per 100 %/s
  uint16_t aeMax;             // % maksimum
  uint16_t aeMs;              // durasi AE
  uint16_t o2TargetMv;        // ambang kaya/kurus narrowband
  uint16_t o2MaxTrim;         // % batas koreksi
};

struct Param   { const char *name; void *ptr; uint8_t type; int32_t mn; int32_t mx; };
struct Table1D { const char *name; void *ptr; uint8_t type; uint8_t len; };

// ============================================================================
//  VARIABEL GLOBAL
// ============================================================================
Config cfg;
OutCh  ch[NUM_CH];
HardwareTimer *schedTim = nullptr;

// --- dari ISR crank ---
volatile uint32_t lastToothTime = 0, toothDt = 0, lastGapTime = 0, revTime = 0;
volatile uint8_t  toothNum = 0;
volatile bool     haveGap = false, synced = false;
volatile uint32_t syncLoss = 0, toothCount = 0;

// --- parameter event (ditulis loop, dibaca ISR) ---
volatile uint16_t evAngle[NUM_CH];
volatile uint32_t evDur[NUM_CH];
volatile bool     fuelOn = false, sparkOn = false;
volatile uint16_t trigAngleIsr = 0;

// --- sensor ---
int32_t  adcFilt[6];
uint16_t adcRaw[6];
const uint32_t adcPins[6] = { PIN_MAP, PIN_TPS, PIN_CLT, PIN_IAT, PIN_O2, PIN_VBAT };
enum { A_MAP = 0, A_TPS, A_CLT, A_IAT, A_O2, A_VBAT };

int32_t mapKpa = 100, tpsPct = 0, cltC = 20, iatC = 20, o2Mv = 0, vbatMv = 12000;
bool    faultMap = false, faultTps = false, faultClt = false, faultIat = false;

// --- status mesin ---
uint32_t rpm = 0;
uint8_t  engState = ENG_STOP;
uint32_t aseStartMs = 0;
int32_t  lastTps = 0, tpsDot = 0;
int32_t  aeVal = 0, aeCur = 0;
uint32_t aeStartMs = 0;
int32_t  o2Trim = 0;
bool     revCut = false;
bool     fanState = false;
uint32_t primeEndMs = 0;
bool     primeDone = false;

// --- nilai hasil hitung (untuk live data) ---
int32_t  outPw = 0, outAdv = 0, outDwell = 0, outVe = 0, outCorr = 100;

// --- serial ---
char     rxBuf[64];
uint8_t  rxLen = 0;
bool     liveOn = false;

// --- mode timing tetap (kalibrasi trig dengan timing light), tidak disimpan ---
uint8_t  fixAdvEn = 0;
int8_t   fixAdv   = 10;

// --- kurva NTC GM (pull-up 2k49 ke 3.3V, ADC 12-bit), ADC naik -> suhu turun ---
const int16_t ntcAdc[9] = { 158, 272, 482, 865, 1513, 2398, 3239, 3768, 3996 };
const int16_t ntcC[9]   = { 120, 100,  80,  60,   40,   20,    0,  -20,  -40 };

// --- tabel parameter untuk perintah 'set' ---
const Param params[] = {
  { "reqfuel",  &cfg.reqFuel,    P_U16, 500, 30000 },
  { "trig",     &cfg.trigAngle,  P_U16, 0,   359   },
  { "injang",   &cfg.injAngle,   P_U16, 0,   359   },
  { "revlim",   &cfg.revLimit,   P_U16, 1000, 9000 },
  { "crankrpm", &cfg.crankRpm,   P_U16, 150, 800   },
  { "crankadv", &cfg.crankAdv,   P_I8,  -10, 30    },
  { "edge",     &cfg.crankEdge,  P_U8,  0,   1     },
  { "fanon",    &cfg.fanOn,      P_U8,  60,  120   },
  { "fanoff",   &cfg.fanOff,     P_U8,  50,  115   },
  { "tpsmin",   &cfg.tpsMinAdc,  P_U16, 0,   4095  },
  { "tpsmax",   &cfg.tpsMaxAdc,  P_U16, 0,   4095  },
  { "mapmin",   &cfg.mapMinKpa,  P_U16, 0,   100   },
  { "mapmax",   &cfg.mapMaxKpa,  P_U16, 100, 400   },
  { "primepw",  &cfg.primePw,    P_U16, 0,   20000 },
  { "asepct",   &cfg.asePct,     P_U16, 0,   100   },
  { "asems",    &cfg.aseMs,      P_U16, 0,   60000 },
  { "aethr",    &cfg.aeThresh,   P_U16, 10,  1000  },
  { "aegain",   &cfg.aeGain,     P_U16, 0,   200   },
  { "aemax",    &cfg.aeMax,      P_U16, 0,   200   },
  { "aems",     &cfg.aeMs,       P_U16, 20,  2000  },
  { "o2en",     &cfg.o2Enable,   P_U8,  0,   1     },
  { "o2tgt",    &cfg.o2TargetMv, P_U16, 100, 900   },
  { "o2max",    &cfg.o2MaxTrim,  P_U16, 0,   30    },
  { "fixen",    &fixAdvEn,       P_U8,  0,   1     },
  { "fixadv",   &fixAdv,         P_I8,  0,   30    },
};
const uint8_t NUM_PARAMS = sizeof(params) / sizeof(params[0]);

const Table1D tables1D[] = {
  { "rpmbin",  cfg.rpmBins,  P_I16, 16 },
  { "mapbin",  cfg.mapBins,  P_I16, 16 },
  { "cltbin",  cfg.cltBins,  P_I16, 8  },
  { "wue",     cfg.wue,      P_U16, 8  },
  { "crankpw", cfg.crankPw,  P_U16, 8  },
  { "idle",    cfg.idleDuty, P_U16, 8  },
  { "vbatbin", cfg.vbatBins, P_I16, 6  },
  { "dead",    cfg.deadTime, P_U16, 6  },
  { "dwell",   cfg.dwellUs,  P_U16, 6  },
};
const uint8_t NUM_T1D = sizeof(tables1D) / sizeof(tables1D[0]);

// ============================================================================
//  UTILITAS INTERPOLASI (fixed-point, fraksi 0..256)
// ============================================================================
static void findBin(const int16_t *x, uint8_t n, int32_t v, uint8_t *idx, int32_t *frac) {
  if (v <= x[0])     { *idx = 0;     *frac = 0;   return; }
  if (v >= x[n - 1]) { *idx = n - 2; *frac = 256; return; }
  uint8_t i = 0;
  while (v >= x[i + 1]) i++;
  int32_t span = (int32_t)x[i + 1] - x[i];
  *idx  = i;
  *frac = (span > 0) ? ((v - x[i]) * 256) / span : 0;
}

static int32_t lerp(int32_t a, int32_t b, int32_t f) {
  return a + ((b - a) * f) / 256;
}

static int32_t interpU16(const int16_t *x, const uint16_t *y, uint8_t n, int32_t v) {
  uint8_t i; int32_t f;
  findBin(x, n, v, &i, &f);
  return lerp(y[i], y[i + 1], f);
}

static int32_t tblCell(const void *tbl, bool sgn, uint8_t r, uint8_t c) {
  return sgn ? (int32_t)((const int8_t *)tbl)[r * 16 + c]
             : (int32_t)((const uint8_t *)tbl)[r * 16 + c];
}

static int32_t tbl2D(const void *tbl, bool sgn, int32_t rpmV, int32_t kpaV) {
  uint8_t ri, mi; int32_t rf, mf;
  findBin(cfg.rpmBins, 16, rpmV, &ri, &rf);
  findBin(cfg.mapBins, 16, kpaV, &mi, &mf);
  int32_t a = lerp(tblCell(tbl, sgn, mi,     ri), tblCell(tbl, sgn, mi,     ri + 1), rf);
  int32_t b = lerp(tblCell(tbl, sgn, mi + 1, ri), tblCell(tbl, sgn, mi + 1, ri + 1), rf);
  return lerp(a, b, mf);
}

static int32_t clampI(int32_t v, int32_t lo, int32_t hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

// Ada gigi crank dalam 0.5 s terakhir?
bool toothCount_recent() {
  uint32_t lt;
  noInterrupts(); lt = lastToothTime; interrupts();
  return toothCount > 0 && (uint32_t)(TIM2->CNT - lt) < STALL_US;
}

// ============================================================================
//  KONFIGURASI DEFAULT / SIMPAN / MUAT
// ============================================================================
static uint16_t crc16(const uint8_t *d, uint32_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= *d++;
    for (uint8_t b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xA001 : (c >> 1);
  }
  return c;
}

static uint16_t cfgCrc() {
  uint16_t saved = cfg.crc;
  cfg.crc = 0;
  uint16_t c = crc16((const uint8_t *)&cfg, sizeof(cfg));
  cfg.crc = saved;
  return c;
}

static void loadDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic   = CFG_MAGIC;
  cfg.version = CFG_VERSION;

  const int16_t rb[16] = { 500, 800, 1100, 1400, 1700, 2000, 2500, 3000,
                           3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000 };
  const int16_t mb[16] = { 20, 30, 40, 50, 60, 70, 80, 90,
                           100, 110, 120, 140, 160, 180, 200, 250 };
  memcpy(cfg.rpmBins, rb, sizeof(rb));
  memcpy(cfg.mapBins, mb, sizeof(mb));

  for (uint8_t m = 0; m < 16; m++) {
    for (uint8_t r = 0; r < 16; r++) {
      int32_t hump = (r < 10) ? r * 3 : 27 - (r - 10) * 2;     // puncak VE ~4000 rpm
      cfg.ve[m][r] = (uint8_t)clampI(40 + m * 2 + hump, 20, 100);
      int32_t a = 10 + ((r * 3 > 26) ? 26 : r * 3) - (m * 14) / 15; // MAP tinggi -> advance turun
      cfg.adv[m][r] = (int8_t)clampI(a, 5, 36);
    }
  }

  cfg.reqFuel   = 6000;    // isi sesuai: (cc silinder, cc/min injektor) -> lihat dokumen
  cfg.trigAngle = 270;     // gigi #1 = 90 deg BTDC cyl 1  (umum untuk 36-1)
  cfg.injAngle  = 0;
  cfg.revLimit  = 6500;
  cfg.crankRpm  = 400;
  cfg.crankAdv  = 8;
  cfg.crankEdge = 1;
  cfg.fanOn     = 95;
  cfg.fanOff    = 90;
  cfg.tpsMinAdc = 400;
  cfg.tpsMaxAdc = 3700;
  cfg.mapMinKpa = 10;      // MPX4250AP: ~10 kPa @0V, ~260 kPa @5V
  cfg.mapMaxKpa = 260;

  const int16_t  cb[8]  = { -40, -20, 0, 20, 40, 60, 70, 80 };
  const uint16_t wu[8]  = { 190, 170, 150, 135, 120, 108, 103, 100 };
  const uint16_t cp[8]  = { 14000, 11000, 8500, 6500, 5000, 4000, 3500, 3000 };
  const uint16_t id[8]  = { 70, 65, 58, 50, 42, 35, 32, 30 };
  memcpy(cfg.cltBins, cb, sizeof(cb));
  memcpy(cfg.wue, wu, sizeof(wu));
  memcpy(cfg.crankPw, cp, sizeof(cp));
  memcpy(cfg.idleDuty, id, sizeof(id));

  const int16_t  vb[6] = { 8000, 10000, 12000, 13000, 14000, 15000 };
  const uint16_t dt[6] = { 1800, 1350, 1050, 950, 850, 780 };
  const uint16_t dw[6] = { 5000, 4200, 3500, 3200, 3000, 2800 };
  memcpy(cfg.vbatBins, vb, sizeof(vb));
  memcpy(cfg.deadTime, dt, sizeof(dt));
  memcpy(cfg.dwellUs, dw, sizeof(dw));

  cfg.primePw    = 3000;
  cfg.asePct     = 30;
  cfg.aseMs      = 15000;
  cfg.aeThresh   = 50;
  cfg.aeGain     = 30;
  cfg.aeMax      = 80;
  cfg.aeMs       = 250;
  cfg.o2Enable   = 0;
  cfg.o2TargetMv = 450;
  cfg.o2MaxTrim  = 15;
  cfg.crc = cfgCrc();
}

static bool loadConfig() {
  eeprom_buffer_fill();
  uint8_t *p = (uint8_t *)&cfg;
  for (uint32_t i = 0; i < sizeof(cfg); i++) p[i] = eeprom_buffered_read_byte(i);
  if (cfg.magic != CFG_MAGIC || cfg.version != CFG_VERSION || cfg.crc != cfgCrc()) {
    loadDefaults();
    return false;
  }
  return true;
}

static bool saveConfig() {
  if (rpm != 0 || toothCount_recent()) return false;   // jangan tulis flash saat mesin hidup
  cfg.crc = cfgCrc();
  IWatchdog.set(4000000);                              // erase sektor bisa ~1-2 s
  IWatchdog.reload();
  eeprom_buffer_fill();
  const uint8_t *p = (const uint8_t *)&cfg;
  for (uint32_t i = 0; i < sizeof(cfg); i++) eeprom_buffered_write_byte(i, p[i]);
  eeprom_buffer_flush();
  IWatchdog.set(250000);
  IWatchdog.reload();
  return true;
}

// ============================================================================
//  OUTPUT CEPAT (BSRR, aman dari ISR)
// ============================================================================
static inline void chPinOn(uint8_t i)  { ch[i].port->BSRR = ch[i].mask; }
static inline void chPinOff(uint8_t i) { ch[i].port->BSRR = ch[i].mask << 16; }

GPIO_TypeDef *tachPort; uint32_t tachMask;
static inline void updateTach() {
  if (ch[CH_IGN_A].state == ST_ON || ch[CH_IGN_B].state == ST_ON) tachPort->BSRR = tachMask;
  else tachPort->BSRR = tachMask << 16;
}

// ============================================================================
//  SCHEDULER (TIM2 32-bit, 1 tick = 1 us)
// ============================================================================
// Callback compare: PENDING -> nyalakan & set waktu mati; ON -> matikan.
static void chEvent(uint8_t i) {
  OutCh &c = ch[i];
  if (c.state == ST_PENDING) {
    chPinOn(i);
    c.state = ST_ON;
    uint32_t tEnd = c.tOn + c.dur;
    uint32_t now  = TIM2->CNT;
    if ((int32_t)(tEnd - now) < 3) tEnd = now + 3;
    *c.ccr = tEnd;
  } else if (c.state == ST_ON) {
    chPinOff(i);
    c.state = ST_IDLE;
  }
  if (i >= CH_IGN_A) updateTach();
}

void cbCh0() { chEvent(0); }
void cbCh1() { chEvent(1); }
void cbCh2() { chEvent(2); }
void cbCh3() { chEvent(3); }

// Jadwalkan event mulai pada waktu absolut t (us) dengan durasi dur (us).
static void scheduleAt(uint8_t i, uint32_t t, uint32_t dur) {
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  OutCh &c = ch[i];
  if (c.state == ST_IDLE) {
    uint32_t now = TIM2->CNT;
    if ((int32_t)(t - now) < 5) t = now + 5;
    TIM2->SR = ~c.srFlag;          // buang flag compare lama
    *c.ccr  = t;
    c.tOn   = t;
    c.dur   = (dur < 20) ? 20 : dur;
    c.state = ST_PENDING;
  }
  __set_PRIMASK(pm);
}

static void forceOffAll() {
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  for (uint8_t i = 0; i < NUM_CH; i++) { chPinOff(i); ch[i].state = ST_IDLE; }
  updateTach();
  __set_PRIMASK(pm);
}

static void setupScheduler() {
  const uint32_t pins[NUM_CH] = { PIN_INJ_A, PIN_INJ_B, PIN_IGN_A, PIN_IGN_B };
  volatile uint32_t *ccrs[NUM_CH] = { &TIM2->CCR1, &TIM2->CCR2, &TIM2->CCR3, &TIM2->CCR4 };
  const uint32_t flags[NUM_CH] = { TIM_SR_CC1IF, TIM_SR_CC2IF, TIM_SR_CC3IF, TIM_SR_CC4IF };

  for (uint8_t i = 0; i < NUM_CH; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
    ch[i].port   = digitalPinToPort(pins[i]);
    ch[i].mask   = digitalPinToBitMask(pins[i]);
    ch[i].ccr    = ccrs[i];
    ch[i].srFlag = flags[i];
    ch[i].state  = ST_IDLE;
    evAngle[i] = 0;
    evDur[i]   = 0;
  }

  schedTim = new HardwareTimer(TIM2);
  schedTim->pause();
  schedTim->setPrescaleFactor(schedTim->getTimerClkFreq() / 1000000);
  schedTim->setOverflow(0xFFFFFFFF, TICK_FORMAT);
  for (uint32_t c = 1; c <= 4; c++) schedTim->setMode(c, TIMER_DISABLED);
  schedTim->attachInterrupt(1, cbCh0);
  schedTim->attachInterrupt(2, cbCh1);
  schedTim->attachInterrupt(3, cbCh2);
  schedTim->attachInterrupt(4, cbCh3);
  schedTim->setInterruptPriority(0, 0);
  schedTim->resume();

  // Pastikan counter 32-bit penuh & interrupt compare aktif (register langsung)
  TIM2->ARR  = 0xFFFFFFFFUL;
  TIM2->EGR  = TIM_EGR_UG;
  TIM2->SR   = 0;
  TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = TIM2->CCR4 = 0x80000000UL;
  TIM2->DIER |= TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE;
}

// Pengaman: channel yang macet PENDING / ON terlalu lama dipaksa mati.
static void channelWatchdog() {
  uint32_t now = TIM2->CNT;
  for (uint8_t i = 0; i < NUM_CH; i++) {
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    OutCh &c = ch[i];
    int32_t late = (int32_t)(now - c.tOn);
    if (c.state == ST_PENDING && late > 200000) {
      c.state = ST_IDLE;
    } else if (c.state == ST_ON && late > (int32_t)(c.dur + 5000)) {
      chPinOff(i);          // overdwell / injektor macet
      c.state = ST_IDLE;
    }
    __set_PRIMASK(pm);
  }
  updateTach();
}

// ============================================================================
//  DECODER CRANK 36-1  (ISR)
// ============================================================================
void crankISR() {
  uint32_t now = TIM2->CNT;
  uint32_t dt  = now - lastToothTime;
  uint32_t prev = toothDt;

  if (dt < MIN_TOOTH_US) return;                       // spike
  if (prev && dt < (prev >> 2)) return;                // noise < 25% periode
  lastToothTime = now;
  toothCount++;

  if (dt > STALL_US) {                                 // mulai dari diam
    synced = false; haveGap = false; toothDt = 0;
    return;
  }

  bool gap = prev && (dt > prev + (prev >> 1));        // > 1.5x gigi sebelumnya
  uint8_t dDeg;

  if (gap) {
    if (haveGap && toothNum == TEETH_REAL - 1) {
      synced  = true;
      revTime = now - lastGapTime;
    } else {
      if (synced) syncLoss++;
      synced = false;
    }
    haveGap = true;
    lastGapTime = now;
    toothNum = 0;
    dDeg = GAP_DEG;
  } else {
    if (!haveGap) { toothDt = dt; return; }
    toothNum++;
    if (toothNum >= TEETH_REAL) {                      // gap terlewat -> hilang sinkron
      if (synced) syncLoss++;
      synced = false; haveGap = false; toothNum = 0;
      toothDt = dt;
      return;
    }
    dDeg = TOOTH_DEG;
  }
  toothDt = dt;
  if (!synced) return;

  // ---- jadwalkan event yang jatuh di antara gigi ini dan gigi berikutnya ----
  uint32_t usPerDeg256 = (dt << 8) / dDeg;
  uint16_t cur = (uint16_t)((toothNum * TOOTH_DEG + trigAngleIsr) % 360);
  uint16_t win = (toothNum == TEETH_REAL - 1) ? GAP_DEG : TOOTH_DEG;

  for (uint8_t i = 0; i < NUM_CH; i++) {
    bool en = (i < CH_IGN_A) ? fuelOn : sparkOn;
    if (!en || evDur[i] == 0) continue;
    uint16_t diff = (uint16_t)((evAngle[i] + 360 - cur) % 360);
    if (diff < win) scheduleAt(i, now + ((diff * usPerDeg256) >> 8), evDur[i]);
  }
}

// ============================================================================
//  SENSOR
// ============================================================================
static void readSensors() {
  for (uint8_t i = 0; i < 6; i++) {
    int32_t raw = analogRead(adcPins[i]);
    adcRaw[i] = (uint16_t)raw;
    adcFilt[i] += ((raw << 4) - adcFilt[i]) >> 2;     // IIR 1/4, skala x16
  }
  int32_t aMap  = adcFilt[A_MAP]  >> 4;
  int32_t aTps  = adcFilt[A_TPS]  >> 4;
  int32_t aClt  = adcFilt[A_CLT]  >> 4;
  int32_t aIat  = adcFilt[A_IAT]  >> 4;
  int32_t aO2   = adcFilt[A_O2]   >> 4;
  int32_t aVbat = adcFilt[A_VBAT] >> 4;

  // Aki: divider 47k/10k -> mV = adc * 3300/4095 * 5.7  ~ adc*4703/1024
  vbatMv = (aVbat * 4703) >> 10;

  // MAP: tegangan sensor (mV) = adc * 5133/4095  (divider 10k/18k)
  faultMap = (aMap < 40 || aMap > 4060);
  int32_t mapMv = (aMap * 5133) / 4095;
  int32_t k = cfg.mapMinKpa + (mapMv * ((int32_t)cfg.mapMaxKpa - cfg.mapMinKpa)) / 5000;

  // TPS
  faultTps = (aTps < 40 || aTps > 4060);
  int32_t span = (int32_t)cfg.tpsMaxAdc - cfg.tpsMinAdc;
  tpsPct = faultTps ? 0 : (span > 0 ? clampI(((aTps - cfg.tpsMinAdc) * 100) / span, 0, 100) : 0);

  // MAP limp: perkiraan dari TPS
  mapKpa = faultMap ? (30 + (tpsPct * 7) / 10) : clampI(k, 10, 400);

  // NTC
  faultClt = (aClt < 40 || aClt > 4060);
  faultIat = (aIat < 40 || aIat > 4060);
  uint8_t i; int32_t f;
  findBin(ntcAdc, 9, aClt, &i, &f);
  cltC = faultClt ? 60 : lerp(ntcC[i], ntcC[i + 1], f);
  findBin(ntcAdc, 9, aIat, &i, &f);
  iatC = faultIat ? 25 : lerp(ntcC[i], ntcC[i + 1], f);

  // O2 narrowband 0..1 V
  o2Mv = (aO2 * 3300) / 4095;
}

// ============================================================================
//  PERHITUNGAN MESIN
// ============================================================================
static void calcEngine(uint32_t nowMs) {
  uint32_t rt, lt; bool sy;
  noInterrupts(); rt = revTime; lt = lastToothTime; sy = synced; interrupts();

  // ---- RPM & stall ----
  if ((uint32_t)(TIM2->CNT - lt) > STALL_US || toothCount == 0) {
    noInterrupts(); synced = false; haveGap = false; toothDt = 0; interrupts();
    sy = false; rpm = 0;
  } else if (sy && rt) {
    rpm = 60000000UL / rt;
  }
  if (!sy) rpm = 0;

  // ---- state ----
  uint8_t prevState = engState;
  if (rpm == 0)                                  engState = ENG_STOP;
  else if (rpm < cfg.crankRpm)                   engState = (engState == ENG_RUN && rpm > (uint32_t)cfg.crankRpm - 100) ? ENG_RUN : ENG_CRANK;
  else                                           engState = ENG_RUN;
  if (prevState != ENG_RUN && engState == ENG_RUN) aseStartMs = nowMs;

  if (engState == ENG_STOP) {
    fuelOn = false; sparkOn = false;
    outPw = 0; outDwell = 0;
    return;
  }

  // ---- dwell vs tegangan aki ----
  uint8_t i; int32_t f;
  int32_t dwell = interpU16(cfg.vbatBins, cfg.dwellUs, 6, vbatMv);
  if (dwell > (int32_t)(rt / 2)) dwell = rt / 2;
  uint32_t usPerDeg256 = (rt << 8) / 360;
  int32_t dwellDeg = usPerDeg256 ? (int32_t)(((uint32_t)dwell << 8) / usPerDeg256) : 0;
  if (dwellDeg > 300) dwellDeg = 300;

  // ---- advance ----
  int32_t adv = (engState == ENG_RUN) ? tbl2D(cfg.adv, true, rpm, mapKpa) : cfg.crankAdv;
  if (fixAdvEn) adv = fixAdv;                       // kunci timing untuk timing light
  adv = clampI(adv, -10, 50);
  int32_t sparkAng = 360 - adv;                     // derajat ATDC cyl 1
  int32_t startA = (sparkAng - dwellDeg) % 360;
  if (startA < 0) startA += 360;
  int32_t startB = (startA + 180) % 360;

  // ---- bahan bakar ----
  int32_t pw, ve = 0, corr = 100;
  if (engState == ENG_CRANK) {
    pw = interpU16(cfg.cltBins, cfg.crankPw, 8, cltC);
    if (tpsPct > 90) pw = 0;                        // flood clear
  } else {
    ve = tbl2D(cfg.ve, false, rpm, mapKpa);
    // warm-up
    corr = interpU16(cfg.cltBins, cfg.wue, 8, cltC);
    // after-start (meluruh linier)
    uint32_t el = nowMs - aseStartMs;
    if (el < cfg.aseMs) corr = corr * (100 + (int32_t)cfg.asePct * (int32_t)(cfg.aseMs - el) / cfg.aseMs) / 100;
    // densitas udara IAT (acuan 20 C)
    corr = corr * 29300 / (273 + iatC) / 100;
    // accel enrichment
    corr = corr * (100 + aeCur) / 100;
    // closed loop O2
    corr = corr * (100 + o2Trim) / 100;

    pw = (int32_t)cfg.reqFuel * ve / 100;
    pw = pw * mapKpa / 100;
    pw = pw * corr / 100;
  }
  findBin(cfg.vbatBins, 6, vbatMv, &i, &f);
  int32_t dead = lerp(cfg.deadTime[i], cfg.deadTime[i + 1], f);
  if (pw > 0) pw += dead;
  int32_t pwMax = (int32_t)(rt * 85 / 100);         // maks 85% duty (1 semprot/putaran)
  if (pw > pwMax) pw = pwMax;

  // ---- rev limiter (fuel cut, histeresis 200 rpm) ----
  if (rpm > cfg.revLimit) revCut = true;
  else if (rpm < (uint32_t)cfg.revLimit - 200) revCut = false;

  // ---- publikasikan ke ISR ----
  noInterrupts();
  evAngle[CH_IGN_A] = (uint16_t)startA;
  evAngle[CH_IGN_B] = (uint16_t)startB;
  evDur[CH_IGN_A]   = (uint32_t)dwell;
  evDur[CH_IGN_B]   = (uint32_t)dwell;
  evAngle[CH_INJ_A] = cfg.injAngle % 360;
  evAngle[CH_INJ_B] = (cfg.injAngle + 180) % 360;
  evDur[CH_INJ_A]   = (uint32_t)pw;
  evDur[CH_INJ_B]   = (uint32_t)pw;
  trigAngleIsr      = cfg.trigAngle % 360;
  sparkOn = sy;
  fuelOn  = sy && !revCut && pw > 0;
  interrupts();

  outPw = pw; outAdv = adv; outDwell = dwell; outVe = ve; outCorr = corr;
}

// Accel enrichment (tiap 20 ms)
static void calcAE(uint32_t nowMs) {
  tpsDot = (tpsPct - lastTps) * 50;                  // %/detik
  lastTps = tpsPct;
  if (engState == ENG_RUN && tpsDot > (int32_t)cfg.aeThresh) {
    int32_t v = clampI(tpsDot * cfg.aeGain / 100, 0, cfg.aeMax);
    if (v > aeCur) { aeVal = v; aeStartMs = nowMs; }
  }
  uint32_t el = nowMs - aeStartMs;
  aeCur = (el < cfg.aeMs) ? aeVal * (int32_t)(cfg.aeMs - el) / cfg.aeMs : 0;
}

// Closed loop narrowband (tiap 100 ms)
static void calcO2() {
  bool ok = cfg.o2Enable && engState == ENG_RUN && cltC > 60 && rpm > 1200 && rpm < 4500 &&
            tpsPct < 60 && aeCur == 0 && (millis() - aseStartMs) > cfg.aseMs;
  if (!ok) { o2Trim = 0; return; }
  if (o2Mv > (int32_t)cfg.o2TargetMv) o2Trim--;      // kaya -> kurangi
  else                                 o2Trim++;      // kurus -> tambah
  o2Trim = clampI(o2Trim, -(int32_t)cfg.o2MaxTrim, cfg.o2MaxTrim);
}

// Output tambahan (tiap 100 ms)
static void auxOutputs(uint32_t nowMs) {
  bool turning = toothCount_recent();
  bool pump = (nowMs < primeEndMs) || turning;
  digitalWrite(PIN_PUMP, pump ? HIGH : LOW);

  if (cltC >= cfg.fanOn) fanState = true;
  else if (cltC <= cfg.fanOff) fanState = false;
  digitalWrite(PIN_FAN, (fanState || faultClt) ? HIGH : LOW);

  int32_t duty = interpU16(cfg.cltBins, cfg.idleDuty, 8, cltC);
  if (engState == ENG_CRANK) duty += 10;
  duty = clampI(duty, 0, 100);
  analogWrite(PIN_IDLE, (duty * 255) / 100);

  bool fault = faultMap || faultTps || faultClt || faultIat || (vbatMv < 9000 && engState == ENG_RUN);
  bool cel = fault || (engState == ENG_STOP);         // lampu cek saat kunci ON
  digitalWrite(PIN_CEL, cel ? HIGH : LOW);

  bool sy; noInterrupts(); sy = synced; interrupts();
  digitalWrite(PIN_LED, sy ? LOW : ((nowMs / 500) & 1) ? LOW : HIGH);
}

// ============================================================================
//  SERIAL / TUNING
// ============================================================================
static void printHelp() {
  Stream &s = TUNE_SERIAL;
  s.println(F("== ECU4CYL perintah =="));
  s.println(F("?            status"));
  s.println(F("l            live data CSV on/off (10 Hz)"));
  s.println(F("p            tampilkan semua parameter"));
  s.println(F("set <nama> <nilai>"));
  s.println(F("t1 <tabel> <idx> <nilai>   (rpmbin mapbin cltbin wue crankpw idle vbatbin dead dwell)"));
  s.println(F("ve <m> <r> <nilai>  |  adv <m> <r> <nilai>   (m=MAP idx, r=RPM idx 0..15)"));
  s.println(F("dump ve | dump adv"));
  s.println(F("cal tpsmin | cal tpsmax   (ambil ADC TPS sekarang)"));
  s.println(F("test inja|injb|igna|ignb [n]  (mesin mati saja)"));
  s.println(F("save | load | def"));
}

static void printStatus() {
  Stream &s = TUNE_SERIAL;
  s.printf("RPM=%lu state=%u sync=%u loss=%lu\r\n", rpm, engState, synced ? 1 : 0, syncLoss);
  s.printf("MAP=%ld kPa TPS=%ld%% CLT=%ld C IAT=%ld C O2=%ld mV VBAT=%ld mV\r\n",
           mapKpa, tpsPct, cltC, iatC, o2Mv, vbatMv);
  s.printf("PW=%ld us ADV=%ld dwell=%ld us VE=%ld corr=%ld%% AE=%ld%% O2trim=%ld%%\r\n",
           outPw, outAdv, outDwell, outVe, outCorr, aeCur, o2Trim);
  s.printf("Fault MAP=%u TPS=%u CLT=%u IAT=%u revcut=%u\r\n",
           faultMap, faultTps, faultClt, faultIat, revCut);
}

static void printLive() {
  TUNE_SERIAL.printf("%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%lu\r\n",
           millis(), rpm, mapKpa, tpsPct, cltC, iatC, o2Mv, vbatMv,
           outPw, outAdv, outDwell, outVe, outCorr, synced ? 1 : 0, syncLoss);
}

static int32_t readParam(const void *p, uint8_t t) {
  switch (t) {
    case P_U8:  return *(const uint8_t *)p;
    case P_I8:  return *(const int8_t *)p;
    case P_U16: return *(const uint16_t *)p;
    default:    return *(const int16_t *)p;
  }
}

static void writeParam(void *p, uint8_t t, int32_t v) {
  switch (t) {
    case P_U8:  *(uint8_t *)p  = (uint8_t)v;  break;
    case P_I8:  *(int8_t *)p   = (int8_t)v;   break;
    case P_U16: *(uint16_t *)p = (uint16_t)v; break;
    default:    *(int16_t *)p  = (int16_t)v;  break;
  }
}

static void printParams() {
  Stream &s = TUNE_SERIAL;
  for (uint8_t i = 0; i < NUM_PARAMS; i++)
    s.printf("%-9s = %ld\r\n", params[i].name, readParam(params[i].ptr, params[i].type));
  for (uint8_t t = 0; t < NUM_T1D; t++) {
    s.printf("%-8s:", tables1D[t].name);
    uint8_t sz = (tables1D[t].type == P_U8 || tables1D[t].type == P_I8) ? 1 : 2;
    for (uint8_t j = 0; j < tables1D[t].len; j++)
      s.printf(" %ld", readParam((uint8_t *)tables1D[t].ptr + j * sz, tables1D[t].type));
    s.println();
  }
}

static void dumpTable(bool adv) {
  Stream &s = TUNE_SERIAL;
  s.print(F("kPa\\RPM"));
  for (uint8_t r = 0; r < 16; r++) s.printf("%5d", cfg.rpmBins[r]);
  s.println();
  for (int8_t m = 15; m >= 0; m--) {
    s.printf("%7d", cfg.mapBins[m]);
    for (uint8_t r = 0; r < 16; r++) s.printf("%5d", adv ? cfg.adv[m][r] : cfg.ve[m][r]);
    s.println();
  }
}

static void runTest(const char *what, int n) {
  if (toothCount_recent()) { TUNE_SERIAL.println(F("ERR: mesin berputar")); return; }
  int8_t c = -1;
  uint32_t dur = 3000;
  if (!strcmp(what, "inja")) c = CH_INJ_A;
  else if (!strcmp(what, "injb")) c = CH_INJ_B;
  else if (!strcmp(what, "igna")) c = CH_IGN_A;
  else if (!strcmp(what, "ignb")) c = CH_IGN_B;
  if (c < 0) { TUNE_SERIAL.println(F("ERR: channel")); return; }
  if (n < 1) n = 10;
  if (n > 100) n = 100;
  for (int k = 0; k < n; k++) {
    scheduleAt(c, TIM2->CNT + 10, dur);
    delay(100);
    IWatchdog.reload();
  }
  TUNE_SERIAL.println(F("OK test"));
}

static void handleCommand(char *line) {
  Stream &s = TUNE_SERIAL;
  char *tok = strtok(line, " \t");
  if (!tok) return;

  if (!strcmp(tok, "?"))         { printStatus(); return; }
  if (!strcmp(tok, "h") || !strcmp(tok, "help")) { printHelp(); return; }
  if (!strcmp(tok, "l"))         { liveOn = !liveOn; return; }
  if (!strcmp(tok, "p"))         { printParams(); return; }
  if (!strcmp(tok, "def"))       { loadDefaults(); s.println(F("OK default (belum disimpan)")); return; }
  if (!strcmp(tok, "load"))      { s.println(loadConfig() ? F("OK load") : F("ERR flash kosong -> default")); return; }
  if (!strcmp(tok, "save"))      { s.println(saveConfig() ? F("OK save") : F("ERR: matikan mesin dulu")); return; }

  if (!strcmp(tok, "set")) {
    char *n = strtok(NULL, " \t"); char *v = strtok(NULL, " \t");
    if (!n || !v) { s.println(F("ERR format")); return; }
    for (uint8_t i = 0; i < NUM_PARAMS; i++) {
      if (!strcmp(n, params[i].name)) {
        int32_t val = atol(v);
        if (val < params[i].mn || val > params[i].mx) { s.println(F("ERR range")); return; }
        writeParam(params[i].ptr, params[i].type, val);
        s.println(F("OK")); return;
      }
    }
    s.println(F("ERR nama")); return;
  }

  if (!strcmp(tok, "t1")) {
    char *n = strtok(NULL, " \t"); char *ix = strtok(NULL, " \t"); char *v = strtok(NULL, " \t");
    if (!n || !ix || !v) { s.println(F("ERR format")); return; }
    for (uint8_t t = 0; t < NUM_T1D; t++) {
      if (!strcmp(n, tables1D[t].name)) {
        int idx = atoi(ix);
        if (idx < 0 || idx >= tables1D[t].len) { s.println(F("ERR idx")); return; }
        writeParam((uint8_t *)tables1D[t].ptr + idx * 2, tables1D[t].type, atol(v));
        s.println(F("OK")); return;
      }
    }
    s.println(F("ERR tabel")); return;
  }

  if (!strcmp(tok, "ve") || !strcmp(tok, "adv")) {
    bool isAdv = !strcmp(tok, "adv");
    char *a = strtok(NULL, " \t"); char *b = strtok(NULL, " \t"); char *v = strtok(NULL, " \t");
    if (!a || !b || !v) { s.println(F("ERR format")); return; }
    int m = atoi(a), r = atoi(b); long val = atol(v);
    if (m < 0 || m > 15 || r < 0 || r > 15) { s.println(F("ERR idx")); return; }
    if (isAdv) cfg.adv[m][r] = (int8_t)clampI(val, -10, 50);
    else       cfg.ve[m][r]  = (uint8_t)clampI(val, 0, 255);
    s.println(F("OK")); return;
  }

  if (!strcmp(tok, "dump")) {
    char *w = strtok(NULL, " \t");
    dumpTable(w && !strcmp(w, "adv"));
    return;
  }

  if (!strcmp(tok, "cal")) {
    char *w = strtok(NULL, " \t");
    uint16_t a = (uint16_t)(adcFilt[A_TPS] >> 4);
    if (w && !strcmp(w, "tpsmin"))      { cfg.tpsMinAdc = a; s.printf("tpsmin=%u\r\n", a); }
    else if (w && !strcmp(w, "tpsmax")) { cfg.tpsMaxAdc = a; s.printf("tpsmax=%u\r\n", a); }
    else s.println(F("ERR"));
    return;
  }

  if (!strcmp(tok, "test")) {
    char *w = strtok(NULL, " \t"); char *n = strtok(NULL, " \t");
    if (!w) { s.println(F("ERR")); return; }
    runTest(w, n ? atoi(n) : 10);
    return;
  }

  s.println(F("ERR perintah, ketik 'help'"));
}

static void serialTask() {
  while (TUNE_SERIAL.available()) {
    char c = (char)TUNE_SERIAL.read();
    if (c == '\r' || c == '\n') {
      if (rxLen) { rxBuf[rxLen] = 0; handleCommand(rxBuf); rxLen = 0; }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

// ============================================================================
//  SETUP & LOOP
// ============================================================================
void setup() {
  // Output dulu dalam keadaan OFF (aman)
  pinMode(PIN_PUMP, OUTPUT); digitalWrite(PIN_PUMP, LOW);
  pinMode(PIN_FAN,  OUTPUT); digitalWrite(PIN_FAN,  LOW);
  pinMode(PIN_TACH, OUTPUT); digitalWrite(PIN_TACH, LOW);
  pinMode(PIN_CEL,  OUTPUT); digitalWrite(PIN_CEL,  HIGH);
  pinMode(PIN_LED,  OUTPUT); digitalWrite(PIN_LED,  HIGH);
  pinMode(PIN_INJ_3, OUTPUT); digitalWrite(PIN_INJ_3, LOW);   // cadangan: tetap OFF
  pinMode(PIN_INJ_4, OUTPUT); digitalWrite(PIN_INJ_4, LOW);
  pinMode(PIN_IGN_3, OUTPUT); digitalWrite(PIN_IGN_3, LOW);
  pinMode(PIN_IGN_4, OUTPUT); digitalWrite(PIN_IGN_4, LOW);
  tachPort = digitalPinToPort(PIN_TACH);
  tachMask = digitalPinToBitMask(PIN_TACH);

  setupScheduler();

  analogReadResolution(12);
  analogWriteResolution(8);
  analogWriteFrequency(200);           // idle valve 2-kawat ~200 Hz
  analogWrite(PIN_IDLE, 0);

  TUNE_SERIAL.begin(115200);

  bool ok = loadConfig();

  // Isi filter ADC dengan nilai awal
  for (uint8_t i = 0; i < 6; i++) adcFilt[i] = ((int32_t)analogRead(adcPins[i])) << 4;
  for (uint8_t k = 0; k < 8; k++) readSensors();
  lastTps = tpsPct;

  // Input crank
  pinMode(PIN_CRANK, INPUT);
  pinMode(PIN_CAM, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_CRANK), crankISR, cfg.crankEdge ? RISING : FALLING);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 1);   // setara TIM2, di atas USB

  primeEndMs = millis() + FUEL_PRIME_MS;

  IWatchdog.begin(250000);                   // 250 ms

  TUNE_SERIAL.println(F("ECU4CYL STM32F407 siap"));
  TUNE_SERIAL.println(ok ? F("Config dari flash") : F("Config DEFAULT (ketik 'save' setelah setting)"));
}

void loop() {
  static uint32_t t1 = 0, t20 = 0, t100 = 0, tLive = 0;
  uint32_t nowMs = millis();

  if (nowMs - t1 >= 1) {                     // 1 kHz
    t1 = nowMs;
    readSensors();
    calcEngine(nowMs);
    channelWatchdog();
  }

  if (nowMs - t20 >= 20) {                   // 50 Hz
    t20 = nowMs;
    calcAE(nowMs);
  }

  if (nowMs - t100 >= 100) {                 // 10 Hz
    t100 = nowMs;
    calcO2();
    auxOutputs(nowMs);

    // Prime pulse injektor satu kali, 500 ms setelah kunci ON
    if (!primeDone && nowMs > 500 && !toothCount_recent()) {
      int32_t wue = interpU16(cfg.cltBins, cfg.wue, 8, cltC);
      uint32_t pp = (uint32_t)cfg.primePw * wue / 100;
      if (pp > 0) {
        scheduleAt(CH_INJ_A, TIM2->CNT + 100, pp);
        scheduleAt(CH_INJ_B, TIM2->CNT + 100, pp);
      }
      primeDone = true;
    }
  }

  if (liveOn && nowMs - tLive >= 100) {
    tLive = nowMs;
    printLive();
  }

  serialTask();
  IWatchdog.reload();
}
