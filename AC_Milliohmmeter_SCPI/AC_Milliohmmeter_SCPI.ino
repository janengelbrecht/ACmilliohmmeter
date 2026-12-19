/*
 * ============================================================================================================================================================
 * PROJEKT:      PRÆCISIONS AC MILLIOHMMETER / BATTERI-IMPEDANSTESTER (0,01 mΩ - 200 Ω)
 * FILNAVN:      AC_Milliohmmeter_SCPI.ino
 * VERSION:      2.5.3 (REV. 2.5 + QA/Sikkerheds-hærdet, Flash-optimeret)
 * PLATFORM:     Arduino Nano V3 (ATmega328P, 16 MHz, 32 KB Flash, 2 KB SRAM)
 * ARKITEKTUR:   5 V THT Analog Lock-In, Galvanisk Isoleret SCPI, 36 V DC Beskyttelse
 * ============================================================================================================================================================
 *
 * SYSTEMOVERSIGT & ADR-HENVISNINGER (REV. 2.5):
 *  - ADR-001: Galvanisk isoleret SCPI (115200 8N1) via ADuM1201ARZ (2500 Vrms).
 *  - ADR-002: Hybrid forsyning (MT3608 7,2 V + LC + L7805CV + D6 P6KE6.8A + LM4040AIZ-2.5).
 *  - ADR-003: Analog Lock-In (U4A + 74HC4053N U5) -> 4,82 Hz LPF -> ADS1115 (16 SPS).
 *  - ADR-004: 2-trins MCP6022 INA (21,0x * 1,50x = 31,5x, C14=100 pF) + TS922IN Howland.
 *  - ADR-005: C1/C2=22 µF MKP, C3/C4=4,7 µF MKP, P6KE43CA bidirektionel, FORCE V_CLAMP.
 *  - ADR-006: Monolitisk .ino uden heap (ingen String, new, malloc, free, delay).
 *  - ADR-007: Direkte I2C SSD1306 del-chunket tekstdriver (< 0,9 ms/loop, inkl. Ω-glyph).
 *  - ADR-008: Timer1 Mode 14 (31,25 kHz / 976,5625 Hz) + double-buffered OCR1B (0..16383, nul deadband).
 *  - ADR-009: WDT (WDTO_2S aktiv før POST), BOD 4,3 V, POST, A/B EEPROM og 9-puls I2C-bus-recovery.
 *  - ADR-010: Open-lead afbryder (LM393 U8 -> FAULT_N D2/INT0, EXC_EN D5 -> Q3 -> U9, <= 4 ms burst).
 *
 * HUKOMMELSESBUDGET (REV. 2.5.3): Flash ~16.600 B (<= 18.000 B), SRAM ~770 B (<= 1.000 B).
 * ARDUINO IDE: Board "Arduino Nano", Processor "ATmega328P". Ingen eksterne
 *              biblioteker kræves. Anbefalet Extended Fuse = 0xFC (BOD = 4,3 V).
 *              VIGTIGT (HW-INT-010): Frakobl batteri og DUT før USB-programmering!
 *
 * KOMPLET GPIO-OVERSIGTSTABEL (ATmega328P / ARDUINO NANO V3 - REV. 2.5):
 * | Ben (AVR) | Netnavn     | Fysisk tilslutning              | Retning / Niveau / Reset | Præcis funktion og konstruktionsbegrundelse                       |
 * |-----------|-------------|---------------------------------|--------------------------|-------------------------------------------------------------------|
 * | D0 (PD0)  | MCU_RX      | U6.2 (ADuM1201 VOA)             | INPUT / 5V CMOS / High-Z | UART0 RX til galvanisk isoleret SCPI (115200 8N1, ADR-001).       |
 * | D1 (PD1)  | MCU_TX      | U6.3 (ADuM1201 VIB)             | OUTPUT / 5V CMOS / HIGH  | UART0 TX til PC gennem ADuM1201, <LF>-afsluttede ASCII-svar.      |
 * | D2 (PD2)  | FAULT_N     | U8.1/U8.7 (LM393) + 10 kΩ PU    | INPUT (INT0) / Aktiv LAV | Open-lead vindueskomparator ±0,90 V; låser EXC_EN=LOW i INT0 ISR. |
 * | D3 (PD3)  | TEMP_1W     | U7.2 (DS18B20) + 4,7 kΩ PU      | Open-drain / 5V / INPUT  | Non-blocking 1-Wire FSM m. CRC-8 til ±15 ppm/°C kompensering.     |
 * | D4 (PD4)  | RELAY_CTRL  | K1.5 (SIL05-1C72-71D 1C) + D5   | OUTPUT / 5V / LOW reset  | Relæ K1: LOW=NC (20 Ω/25 mA), HIGH=NO (2 kΩ/0,25 mA, SW-FUN-009). |
 * | D5 (PD5)  | EXC_EN      | D14 (1N4148) -> Q3 base -> U9   | OUTPUT / 5V / LOW først  | Slukker eksitation i setup()/POST og ved FAULT_N (SW-SAF-027/28). |
 * | D9 (PB1)  | PWM_1KHZ    | R1.1 (Sallen-Key -> U1A TS922)  | OUTPUT (OC1A) / 5V / LOW | 31,25 kHz Fast PWM sinus (976,5625 Hz, <= 0,100 Vp på DUT).       |
 * | D10 (PB2) | LOCKIN_SYNC | R24 (1 kΩ) -> U5.11 (A)         | OUTPUT (PB2 SW) / LOW    | Double-buffered OCR1B + OVF/COMPB ISR (0,022° fuld 0..16383).     |
 * | A0 (PC0)  | VREF_2V5    | U4.7 (LM4040AIZ-2.5 buf.)       | INPUT (ADC0) / 2,500 V   | Måler ekstern 2,500 V ref mod AVCC (VCC = 2,500*1023/ADC_A0).     |
 * | A4 (PC4)  | I2C_SDA     | ADS1115 + OLED + 2,2 kΩ PU      | Open-drain (TWI) / 5V    | 400 kHz I2C data; overvåges under 9-puls SCL bus-recovery.        |
 * | A5 (PC5)  | I2C_SCL     | ADS1115 + OLED + 2,2 kΩ PU      | Open-drain (TWI) / 5V    | 400 kHz I2C clock; midlertidig GPIO ved låst I2C-bus (ADR-009).   |
 * ============================================================================================================================================================
 */

#include <Wire.h>          // Indlæser Arduinos TWI/I2C-bibliotek til kommunikation med ADS1115 (0x48) og SSD1306 OLED (0x3C)
#include <avr/eeprom.h>    // Indlæser lavniveau AVR-EEPROM-rutiner (eeprom_read_block / eeprom_update_block) uden Arduino EEPROM-wrapper
#include <avr/pgmspace.h>  // Indlæser PROGMEM-makroer så tabeller og strengkonstanter lagres i Flash i stedet for SRAM
#include <avr/wdt.h>       // Indlæser hardware Watchdog Timer-makroer (wdt_enable, wdt_reset, wdt_disable)
#include <math.h>          // Indlæser matematiske funktioner som fabsf() og isfinite()
#include <string.h>        // Indlæser C-strengfunktioner (strlen, memset, strcpy_P, strcasecmp_P m.fl.)
#include <stdint.h>        // Indlæser fastbredde-heltalstyper (uint8_t, int16_t, uint32_t osv.)

// ================================================================================================================================================================================
// SEKTOR 1: KONSTANTER OG HARDWARE PIN-DEFINITIONER (REV. 2.5.1)
// ================================================================================================================================================================================
static constexpr uint8_t PIN_FAULT_N    = 2U;  // PD2 / INT0 (aktiv lav fra LM393 U8)
static constexpr uint8_t PIN_TEMP_1W    = 3U;  // PD3 (DS18B20 1-Wire)
static constexpr uint8_t PIN_RELAY_CTRL = 4U;  // PD4 (Standex-Meder SIL05-1C72-71D K1)
static constexpr uint8_t PIN_EXC_EN     = 5U;  // PD5 (LOW = eksitation slukket via D14/Q3/U9)
static constexpr uint8_t PIN_PWM_EXCITE = 9U;  // PB1 / OC1A (31,25 kHz Fast PWM)
static constexpr uint8_t PIN_LOCKIN_SYN = 10U; // PB2 (software-togglet i Timer1 COMPB ISR)
static constexpr uint8_t PIN_VREF_ADC   = A0;  // PC0 (LM4040AIZ-2.5 til VCC-kompensation)
static constexpr uint8_t PIN_I2C_SDA    = A4;  // PC4 (I2C data-linje til ADS1115 og SSD1306 OLED)
static constexpr uint8_t PIN_I2C_SCL    = A5;  // PC5 (I2C clock-linje; styres som GPIO under 9-puls bus-recovery)

static constexpr uint8_t  I2C_ADDR_ADS1115    = 0x48U;     // 7-bit I2C-adresse for ADS1115 (ADDR forbundet til GND_SYS)
static constexpr uint8_t  I2C_ADDR_OLED       = 0x3CU;     // 7-bit I2C-adresse for 128x64 SSD1306 OLED-display
static constexpr uint32_t I2C_CLOCK_HZ        = 400000UL;  // I2C Fast Mode clockfrekvens (400 kHz)
static constexpr uint16_t I2C_TIMEOUT_US      = 10000U;    // Timeout for I2C-transaktioner (10 ms) for at forhindre bus-låsning
static constexpr uint16_t TIMER1_TOP          = 511U;      // ICR1 TOP-værdi for Timer1 Fast PWM Mode 14 (16 MHz / 512 = 31,25 kHz)
static constexpr uint8_t  SINE_LUT_SIZE       = 32U;       // Antal punkter i sinustabellen (31,25 kHz / 32 = 976,5625 Hz eksitation)
static constexpr uint16_t PHASE_TICKS_MAX     = 16383U;    // Maks. fase-offset i timer-ticks (32 slots * 512 ticks - 1 = 0x3FFF)
static constexpr uint16_t PHASE_HALF_PERIOD   = 8192U;     // Halv sinusperiode i timer-ticks (180° = 16 slots * 512 ticks)
static constexpr uint16_t PWM_MIDPOINT_DC     = 256U;      // 50 % duty-cycle (svarer til DC midtpunkt / VREF_2V5 under POST)
static constexpr uint16_t OCR1B_INACTIVE      = 0xFFFFU;   // Over ICR1=511 -> kan aldrig matche

static constexpr float    NOMINAL_VCC_V       = 5.000f;                                        // Nominel forsyningsspænding fra L7805CV (5,000 V)
static constexpr float    EXTERNAL_VREF_V     = 2.500f;                                        // Ekstern præcisionsreference fra LM4040AIZ-2.5 (2,500 V)
static constexpr float    LOCKIN_SYSTEM_GAIN  = 28.36f;                                        // Samlet DC-gain: (2/pi)*sqrt(2)*21,0*1,50 = 28,36 V/V
static constexpr float    DEFAULT_I_LOW_A     = 0.025f;                                        // Standard eksitationsstrøm i lavt område (25,0 mA RMS, R11=20 Ω)
static constexpr float    DEFAULT_I_HIGH_A    = 0.00025f;                                      // Standard eksitationsstrøm i højt område (0,25 mA RMS, R12=2 kΩ)
static constexpr float    DEFAULT_SCALE_LOW   = 1.0f / (LOCKIN_SYSTEM_GAIN * DEFAULT_I_LOW_A); // Standard Ohm/V-skalafaktor i RANGE_LOW (~1,4104 Ω/V)
static constexpr float    DEFAULT_SCALE_HIGH  = 1.0f / (LOCKIN_SYSTEM_GAIN * DEFAULT_I_HIGH_A);// Standard Ohm/V-skalafaktor i RANGE_HIGH (~141,04 Ω/V)
static constexpr float    TEMP_ALPHA_PER_C    = 15.0e-6f;                                      // Temperaturkoefficient for præcisionsmodstande (+15 ppm/°C)
static constexpr float    DEFAULT_CAL_TEMP_C  = 25.0f;                                         // Fallback kalibreringstemperatur (25,0 °C) hvis DS18B20 fejler

static constexpr float    RANGE_UP_OHM        = 2.10f;   // Auto-range øvre skiftegrænse LOW -> HIGH (hysterese mod klapren)
static constexpr float    RANGE_DOWN_OHM      = 1.85f;   // Auto-range nedre skiftegrænse HIGH -> LOW
static constexpr float    RANGE_UP_ADC_V      = 1.48f;   // Sikkerhedsgrænse på |V_adc| for skift til HIGH før ADC-mætning
static constexpr uint32_t RELAY_SWITCH_MS      = 8UL;     // Koldskift af K1 (EXC_EN=LOW) i 8 ms uden blindet open-lead
static constexpr uint32_t RELAY_SETTLE_MS      = 250UL;   // Indsvingningstid efter relæskift (> 5*tau_out på C15)
static constexpr uint32_t I2C_FAULT_BACKOFF_MS = 500UL;  // Backoff ved ADS1115 I2C-fejl så bus ikke stormes
static constexpr uint32_t FAULT_RETRY_MS       = 500UL;   // SW-SAF-027: Genforsøg hvert 500 ms
static constexpr uint32_t FAULT_BURST_US       = 4000UL;  // SW-SAF-027: 4,0 ms via micros() (garanteret <= 5,0 ms)
static constexpr float    OPEN_LEAD_VOLT_TH    = 1.90f;   // Software open-lead spændingstærskel i RANGE_HIGH (1,90 V DC)
static constexpr uint32_t OPEN_LEAD_TIME_MS    = 100UL;   // Varighed over tærskel før software udløser STATUS_OPEN_LEAD
static constexpr float    EMA_ALPHA_STABLE     = 0.25f;   // Udglatningsfaktor for eksponentielt glidende gennemsnit (EMA)
static constexpr float    EMA_STEP_REL_TH      = 0.05f;   // Relativ springtærskel (5 %) for nulstilling af EMA-filter ved DUT-skift
static constexpr float    EMA_STEP_ABS_MIN_V   = 0.00015f;// Absolut minimum springtærskel (150 µV) for EMA-nulstilling

static constexpr uint32_t CAL_MAGIC_HEADER     = 0x4D4F484DUL; // ASCII "MOHM" identifikations-header i EEPROM
static constexpr uint16_t CAL_STRUCT_VERSION   = 0x0004U;      // Strukturversionsnummer til validering ved firmwareopgradering
static constexpr uint16_t EEPROM_SLOT_A_ADDR   = 0U;           // Redundant A/B EEPROM-lagring mod strømsvigt
static constexpr uint16_t EEPROM_SLOT_B_ADDR   = 64U;          // Byte-offset i EEPROM for backup-kopi B af CalData
static constexpr uint32_t SCPI_BAUDRATE        = 115200UL;     // UART baudrate til galvanisk isoleret SCPI (ADuM1201)
static constexpr uint8_t  SCPI_RX_BUF_LEN      = 64U;          // Fast statisk modtagebuffer for SCPI-kommandoer (ingen heap)
static constexpr uint32_t SCPI_RX_TIMEOUT_MS   = 2000UL;       // Rydder uafsluttet kommandolinje ved afbrudt UART
static constexpr uint32_t OLED_REFRESH_MS      = 200UL;        // Opdateringsinterval for OLED-display (5 Hz)
static constexpr float    POST_VREF_MAX_ERR_V  = 0.010f;       // Maks. tilladt nulpunktsafvigelse under POST (±10 mV)

enum RangeMode     : uint8_t { MODE_AUTO = 0U, MODE_MANUAL = 1U };                                                          // Områdevalg: automatisk eller manuelt låst
enum ActiveRange   : uint8_t { RANGE_LOW = 0U, RANGE_HIGH = 1U };                                                           // Fysisk måleområde: LOW (25 mA) eller HIGH (0,25 mA)
enum AdsPga        : uint8_t { PGA_6_144V = 0U, PGA_2_048V = 1U, PGA_0_256V = 2U };                                         // ADS1115 forstærkertrin (full-scale spænding)
enum MeasStatus    : uint8_t { STATUS_OK = 0U, STATUS_SETTLING = 1U, STATUS_OPEN_LEAD = 2U, STATUS_HW_FAULT = 3U };         // Aktuel målestatus for SCPI og OLED
enum ScpiErrorCode : int16_t { ERR_NONE = 0, ERR_SYNTAX_LEN = -100, ERR_RANGE = -200, ERR_POST_HW = -300, ERR_OPEN_LEAD = -400 }; // SCPI fejlkoder til SYST:ERR?

// ================================================================================================================================================================================
// SEKTOR 2: PROGMEM SINUSTABEL, CALDATA STRUCT OG 5x7 INSTRUMENT-FONT (INKL. Ω)
// ================================================================================================================================================================================
// 32-punkts sinustabel i Flash (PROGMEM) centreret om 255/256, skaleret til <= 0,100 Vp over DUT
static const uint16_t SINE_LUT[SINE_LUT_SIZE] PROGMEM = {
  256U, 275U, 294U, 311U, 326U, 338U, 347U, 353U,  // Kvartperiode 0°..90°
  355U, 353U, 347U, 338U, 326U, 311U, 294U, 275U,  // Kvartperiode 90°..180°
  255U, 236U, 217U, 200U, 185U, 173U, 164U, 158U,  // Kvartperiode 180°..270°
  156U, 158U, 164U, 173U, 185U, 200U, 217U, 236U   // Kvartperiode 270°..360°
};

// Pakket kalibreringsstruktur (ingen padding-bytes) til deterministisk EEPROM-lagring og CRC-16
struct __attribute__((packed)) CalData {
  uint32_t magic_header;   // Identifikationsværdi (CAL_MAGIC_HEADER = "MOHM")
  uint16_t struct_version; // Strukturversion (CAL_STRUCT_VERSION = 0x0004)
  float    offset_v[2][3]; // Nulpunkts-offset i Volt for [RANGE][PGA]
  float    scale_low;      // Kalibreret Ohm/V-faktor i RANGE_LOW (inkl. K1-kontaktmodstand)
  float    scale_high;     // Kalibreret Ohm/V-faktor i RANGE_HIGH (inkl. K1-kontaktmodstand)
  float    i_test_low;     // Faktisk målt eksitationsstrøm i RANGE_LOW (A RMS)
  float    i_test_high;    // Faktisk målt eksitationsstrøm i RANGE_HIGH (A RMS)
  float    t_cal;          // Omgivelsestemperatur ved seneste kalibrering (°C)
  uint16_t phase_offset;   // Lock-In fase-offset i Timer1-ticks (0..16383)
  uint16_t crc16;          // CRC-16-CCITT kontrolsum over alle foregående bytes i struct'en
};

// 46 tegn (index 0..45): ' ', '-', '.', '/', ':', '[', ']', '+', 'm', '0'..'9', 'A'..'Z', '~' (= Ω)
static const uint8_t INST_FONT_5X7[46][5] PROGMEM = {
  {0x00,0x00,0x00,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, // ' ', '-', '.'
  {0x40,0x20,0x10,0x08,0x04}, {0x00,0x24,0x24,0x00,0x00}, {0x00,0x7F,0x41,0x41,0x00}, // '/', ':', '['
  {0x00,0x41,0x41,0x7F,0x00}, {0x08,0x08,0x3E,0x08,0x08}, {0x7C,0x04,0x38,0x04,0x78}, // ']', '+', 'm'
  {0x3E,0x41,0x41,0x41,0x3E}, {0x00,0x44,0x7F,0x40,0x00}, {0x62,0x51,0x49,0x49,0x46}, // '0', '1', '2'
  {0x22,0x49,0x49,0x49,0x36}, {0x0F,0x08,0x08,0x7F,0x08}, {0x2F,0x49,0x49,0x49,0x31}, // '3', '4', '5'
  {0x3E,0x49,0x49,0x49,0x32}, {0x01,0x61,0x19,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36}, // '6', '7', '8'
  {0x26,0x49,0x49,0x49,0x3E}, {0x7C,0x12,0x11,0x12,0x7C}, {0x7F,0x49,0x49,0x49,0x36}, // '9', 'A', 'B'
  {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, // 'C', 'D', 'E'
  {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x3A}, {0x7F,0x08,0x08,0x08,0x7F}, // 'F', 'G', 'H'
  {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, // 'I', 'J', 'K'
  {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x06,0x18,0x06,0x7F}, {0x7F,0x06,0x18,0x30,0x7F}, // 'L', 'M', 'N'
  {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, // 'O', 'P', 'Q'
  {0x7F,0x09,0x19,0x29,0x46}, {0x26,0x49,0x49,0x49,0x32}, {0x01,0x01,0x7F,0x01,0x01}, // 'R', 'S', 'T'
  {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x7F,0x30,0x1C,0x30,0x7F}, // 'U', 'V', 'W'
  {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, // 'X', 'Y', 'Z'
  {0x4E,0x71,0x01,0x71,0x4E}                                                         // '~' (Ω-glyph)
};

// ================================================================================================================================================================================
// SEKTOR 3: HARDWARE-NÆRE DRIVERE (SignalGen, FAULT_N INT0, ADS1115, DS18B20)
// ================================================================================================================================================================================
static volatile uint8_t g_hw_fault_latched = 0U; // Sættes af INT0_vect ved FAULT_N lav
static volatile uint8_t g_ignore_fault_isr = 1U; // Ignorerer FAULT_N under POST / STATUS_SETTLING

ISR(INT0_vect) {                                 // Ekstern interrupt-rutine for faldende flanke på FAULT_N (D2/PD2)
  if (g_ignore_fault_isr == 0U) {                // Udfør kun afbrydelse hvis overvågningen ikke er maskeret
    PORTD &= static_cast<uint8_t>(~_BV(PD5));    // EXC_EN (D5) = LOW øjeblikkeligt (< 20 cyklusser)
    g_hw_fault_latched = 1U;                     // Lås fejlflaget så hovedløkken registrerer open-lead
  }
}

class SignalGenerator {                          // Styrer Timer1 Fast PWM DDS-sinus og software-togglet Lock-In reference
public:
  static volatile uint8_t  lut_idx_;             // Aktuelt indeks (0..31) i SINE_LUT
  static volatile uint8_t  rise_slot_;           // PWM-slot (0..31) hvor D10/PB2 skal sættes HIGH
  static volatile uint8_t  fall_slot_;           // PWM-slot (0..31) hvor D10/PB2 skal sættes LOW
  static volatile uint16_t edge_tick_;           // Timer1 compare-tick (0..511) inde i rise/fall-slot
  static volatile uint8_t  next_edge_is_rise_;   // Flag til COMPB-ISR: 1 = stigende flanke, 0 = faldende flanke
  static volatile uint8_t  dc_midpoint_mode_;    // 1 = tving PWM til 50 % DC (VREF_2V5) under POST
  static volatile uint16_t isr_heartbeat_;       // Tælles op i OVF-ISR; overvåges i loop() før wdt_reset()
  static uint16_t          phase_offset_;        // Gemt fase-offset i ticks (0..16383)

  void begin(uint16_t initial_phase) {           // Initialiserer Timer1, udgange og startfase
    SPCR &= static_cast<uint8_t>(~_BV(SPE));     // Deaktivér SPI eksplicit så PB2/D10 er fri
    pinMode(PIN_PWM_EXCITE, OUTPUT);             // Sæt D9 (OC1A) som udgang
    pinMode(PIN_LOCKIN_SYN, OUTPUT);             // Sæt D10 (PB2) som udgang
    digitalWrite(PIN_PWM_EXCITE, LOW);           // Hold PWM lav indtil Timer1 startes
    digitalWrite(PIN_LOCKIN_SYN, LOW);           // Hold Lock-In sync lav ved opstart
    const uint8_t sreg = SREG;                   // Gem aktuel global interrupt-status
    cli();                                       // Deaktivér interrupts under atomisk Timer1-konfiguration
    TCCR1A = 0U; TCCR1B = 0U; TCNT1 = 0U;        // Nulstil Timer1 kontrolregistre og tæller
    ICR1 = TIMER1_TOP;                           // Sæt TOP-værdi til 511 (31,25 kHz PWM-frekvens)
    lut_idx_ = 0U; dc_midpoint_mode_ = 0U; isr_heartbeat_ = 0U; // Nulstil tilstandsvariable
    OCR1A = pgm_read_word(&SINE_LUT[0]);         // Indlæs første sinusværdi fra PROGMEM
    OCR1B = OCR1B_INACTIVE;                      // Kan ikke matche før OVF-ISR forud-armer næste slot
    // SW-FUN-008 / ADR-008: COM1B1:0 = 00 (PB2 styres som GPIO i COMPB ISR, double-buffered OCR1B)
    TCCR1A = static_cast<uint8_t>(_BV(COM1A1) | _BV(WGM11));               // Non-inverting PWM på OC1A, del af Mode 14
    TCCR1B = static_cast<uint8_t>(_BV(WGM13)  | _BV(WGM12) | _BV(CS10));   // Fast PWM Mode 14 (TOP=ICR1), prescaler = 1
    TIFR1  = static_cast<uint8_t>(_BV(TOV1)   | _BV(OCF1B));               // Ryd eventuelle ventende interrupt-flag
    TIMSK1 = static_cast<uint8_t>(_BV(TOIE1));                             // Aktivér Timer1 Overflow-interrupt (31,25 kHz)
    SREG = sreg;                                 // Gendan forrige interrupt-status
    setPhaseOffset(initial_phase);               // Beregn og indlæs fase-slots ud fra EEPROM-kalibrering
  }

  void setPhaseOffset(uint16_t ticks) {          // Opdaterer Lock-In referencefase (0..16383 ticks = 0°..360°)
    const uint16_t c = static_cast<uint16_t>(ticks & PHASE_TICKS_MAX);                        // Begræns til 0..16383
    const uint16_t f = static_cast<uint16_t>((c + PHASE_HALF_PERIOD) & PHASE_TICKS_MAX);      // Faldende flanke = +180°
    const uint16_t tick_mod = static_cast<uint16_t>(c & 511U);                                // Identisk for rise og fall (8192 = 16*512)
    const uint8_t sreg = SREG;                   // Gem interrupt-status
    cli();                                       // Atomisk opdatering af slot- og tick-variable
    TIMSK1 &= static_cast<uint8_t>(~_BV(OCIE1B));// Slå COMPB-interrupt fra under opdatering
    TIFR1   = static_cast<uint8_t>(_BV(OCF1B));  // Ryd ventende COMPB-flag
    OCR1B   = OCR1B_INACTIVE;                    // Undgå forældet compare ved faseskift midt i slot
    phase_offset_ = c;                           // Gem aktiv fase-offset
    rise_slot_    = static_cast<uint8_t>(c >> 9U);// Dividér med 512 for at finde LUT-slot for stigende flanke
    fall_slot_    = static_cast<uint8_t>(f >> 9U);// Dividér med 512 for at finde LUT-slot for faldende flanke
    edge_tick_    = tick_mod;                    // Gem tick-position (0..511) inden i PWM-perioden
    SREG = sreg;                                 // Gendan interrupt-status
  }

  uint16_t getPhaseOffset() const { return phase_offset_; }                       // Returnerer aktiv fase-offset
  void setDcMidpointMode(bool en) { dc_midpoint_mode_ = en ? 1U : 0U; }           // Skifter mellem sinus og fast DC-midtpunkt
  void setExcitationEnabled(bool en) {                                            // Tænder/slukker eksitation via EXC_EN (D5/PD5)
    if (en) { PORTD |= static_cast<uint8_t>(_BV(PD5)); }                          // HIGH = eksitation til
    else    { PORTD &= static_cast<uint8_t>(~_BV(PD5)); }                         // LOW  = eksitation fra (via D14/Q3/U9)
  }
  uint16_t getHeartbeat() const {                                                 // Atomisk udlæsning af 16-bit ISR-heartbeat
    const uint8_t sreg = SREG; cli();                                             // Deaktivér interrupts for at undgå delt læsning
    const uint16_t hb = isr_heartbeat_;                                           // Kopiér 16-bit tæller
    SREG = sreg;                                                                  // Gendan interrupt-status
    return hb;                                                                    // Returnér heartbeat-værdi
  }
};

volatile uint8_t  SignalGenerator::lut_idx_           = 0U;   // Statisk definition af aktuelt LUT-indeks
volatile uint8_t  SignalGenerator::rise_slot_         = 0U;   // Statisk definition af stigende flanke-slot
volatile uint8_t  SignalGenerator::fall_slot_         = 16U;  // Statisk definition af faldende flanke-slot (+180°)
volatile uint16_t SignalGenerator::edge_tick_         = 0U;   // Statisk definition af tick-offset i slot
volatile uint8_t  SignalGenerator::next_edge_is_rise_ = 1U;   // Statisk definition af flankeretningsflag
volatile uint8_t  SignalGenerator::dc_midpoint_mode_  = 0U;   // Statisk definition af DC-midtpunktstilstand
volatile uint16_t SignalGenerator::isr_heartbeat_     = 0U;   // Statisk definition af ISR-heartbeat
uint16_t          SignalGenerator::phase_offset_      = 0U;   // Statisk definition af fase-offset

// SW-FUN-008: Driver D10 (PB2) på eksakt TCNT1==OCR1B (0..511, nul deadband) og slår OCIE1B fra
ISR(TIMER1_COMPB_vect) {                                                      // Kører præcist ved fase-flanken i den aktive PWM-periode
  if (SignalGenerator::next_edge_is_rise_ != 0U) { PORTB |= static_cast<uint8_t>(_BV(PB2)); }  // Sæt D10 HIGH ved stigende flanke
  else { PORTB &= static_cast<uint8_t>(~_BV(PB2)); }                                           // Sæt D10 LOW ved faldende flanke
  TIMSK1 &= static_cast<uint8_t>(~_BV(OCIE1B));                               // Deaktivér COMPB-interrupt til næste valgte slot
}

// SW-FUN-006 / SW-FUN-008: 31,25 kHz DDS-opdatering (<= 38 cyklusser) + double-buffered OCR1B arming.
// I Fast PWM Mode 14 overføres både OCR1A og OCR1B fra buffer til aktivt register på næste BOTTOM
// (= start af next_idx). Det giver 0,022° opløsning over alle 0..16383 ticks uden mistet compare.
ISR(TIMER1_OVF_vect) {                                                        // Kører hver 32,0 µs (31,25 kHz)
  const uint8_t next_idx = static_cast<uint8_t>((SignalGenerator::lut_idx_ + 1U) & 31U); // Næste indeks (modulo 32)
  SignalGenerator::lut_idx_ = next_idx;                                       // Gem nyt LUT-indeks
  SignalGenerator::isr_heartbeat_++;                                          // Inkrementér heartbeat til WDT-overvågning
  OCR1A = (SignalGenerator::dc_midpoint_mode_ != 0U) ? PWM_MIDPOINT_DC : pgm_read_word(&SINE_LUT[next_idx]); // Opdatér PWM duty-cycle
  if (next_idx == SignalGenerator::rise_slot_) {                              // Hvis næste slot er stigende Lock-In flanke
    OCR1B = SignalGenerator::edge_tick_;                                      // Forud-indlæs compare-tick
    SignalGenerator::next_edge_is_rise_ = 1U;                                 // Markér næste flanke som stigende
    TIFR1  = static_cast<uint8_t>(_BV(OCF1B));                                // Ryd ventende compare-flag
    TIMSK1 |= static_cast<uint8_t>(_BV(OCIE1B));                              // Aktivér COMPB-interrupt
  } else if (next_idx == SignalGenerator::fall_slot_) {                       // Hvis næste slot er faldende Lock-In flanke
    OCR1B = SignalGenerator::edge_tick_;                                      // Forud-indlæs compare-tick
    SignalGenerator::next_edge_is_rise_ = 0U;                                 // Markér næste flanke som faldende
    TIFR1  = static_cast<uint8_t>(_BV(OCF1B));                                // Ryd ventende compare-flag
    TIMSK1 |= static_cast<uint8_t>(_BV(OCIE1B));                              // Aktivér COMPB-interrupt
  } else {
    OCR1B = OCR1B_INACTIVE; // Bufferet til efterfølgende slot; påvirker ikke igangværende edge-slot
  }
}

class Ads1115Driver {                                                         // Ikke-blokerende I2C-driver til 16-bit ADS1115 ADC
private:
  static constexpr uint8_t  REG_CONV    = 0x00U;                              // ADS1115 konverteringsresultat-register
  static constexpr uint8_t  REG_CFG     = 0x01U;                              // ADS1115 konfigurationsregister
  static constexpr uint32_t MIN_CONV_MS = 64UL;  // 16 SPS nominel 62,5 ms; tjekker OS-bit efter 64 ms
  static constexpr uint32_t MAX_CONV_MS = 100UL; // Dækker ADS1115 ±10 % oscillatortolerance (op til 69,4 ms)
  static constexpr uint32_t OS_POLL_MS  = 2UL;                                // Minimumsinterval mellem polling af OS-bit
  AdsPga pga_; bool busy_; uint32_t start_ms_; uint32_t last_os_poll_ms_;     // Tilstand for aktiv PGA og igangværende konvertering
  int16_t last_raw_; bool bus_fault_; uint8_t err_cnt_;                       // Seneste råværdi og I2C-fejlstatus
  bool in_fault_backoff_; uint32_t fault_backoff_ms_;                         // Pause-timer efter gentagne I2C-fejl

  static uint16_t pgaBits(AdsPga p) {                                         // Konverterer PGA-enum til bitfelt (bits 11:9) i REG_CFG
    if (p == PGA_6_144V) { return 0x0000U; }                                  // ±6,144 V full-scale
    if (p == PGA_0_256V) { return 0x0A00U; }                                  // ±0,256 V full-scale (høj opløsning)
    return 0x0400U;                                                           // ±2,048 V full-scale (standard)
  }
  void recordI2cError(uint32_t now_ms) {                                      // Registrerer I2C-fejl og aktiverer backoff ved 3 fejl i træk
    busy_ = false;                                                            // Nulstil igangværende konvertering
    if (err_cnt_ < 3U) { err_cnt_++; }                                        // Tæl fortløbende fejl op til maks. 3
    if (err_cnt_ >= 3U) {                                                     // Ved 3 fejl erklæres bus-fejl
      bus_fault_ = true;                                                      // Markér permanent fejlstatus til hovedløkken
      in_fault_backoff_ = true;                                               // Start pause før næste I2C-forsøg
      fault_backoff_ms_ = now_ms;                                             // Gem starttidspunkt for backoff
    }
  }
  bool writeReg16(uint8_t reg, uint16_t val) {                                // Skriver 16-bit værdi (big-endian) til et ADS1115-register
    Wire.beginTransmission(I2C_ADDR_ADS1115);                                 // Adresser ADS1115
    Wire.write(reg); Wire.write(static_cast<uint8_t>(val >> 8U)); Wire.write(static_cast<uint8_t>(val & 0xFFU)); // Send register + MSB + LSB
    if (Wire.endTransmission(true) != 0U) { recoverI2cBus(); return false; }  // Ved fejl: kør 9-puls I2C-recovery
    return true;                                                              // Skrivning lykkedes
  }
  bool readReg16(uint8_t reg, uint16_t& out) {                                // Læser 16-bit værdi (big-endian) fra et ADS1115-register
    Wire.beginTransmission(I2C_ADDR_ADS1115); Wire.write(reg);                // Vælg register
    if (Wire.endTransmission(true) != 0U) { recoverI2cBus(); return false; }  // Ved fejl: kør bus-recovery
    if (Wire.requestFrom(I2C_ADDR_ADS1115, static_cast<uint8_t>(2U)) != 2U) { recoverI2cBus(); return false; } // Bed om 2 bytes
    const uint8_t hi = Wire.read(); const uint8_t lo = Wire.read();           // Læs MSB og LSB
    out = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8U) | lo);      // Saml til 16-bit unsigned heltal
    return true;                                                              // Læsning lykkedes
  }

public:
  Ads1115Driver()                                                             // Konstruktør med sikre standardværdier
    : pga_(PGA_2_048V), busy_(false), start_ms_(0UL), last_os_poll_ms_(0UL),
      last_raw_(0), bus_fault_(false), err_cnt_(0U),
      in_fault_backoff_(false), fault_backoff_ms_(0UL) {}
  void begin() {                                                              // Initialiserer hardware I2C/TWI-bussen
    Wire.begin(); Wire.setClock(I2C_CLOCK_HZ);                                // Start I2C ved 400 kHz
#ifdef WIRE_HAS_TIMEOUT
    Wire.setWireTimeout(I2C_TIMEOUT_US, true);                                // Aktivér 10 ms timeout + auto-reset hvis understøttet af Wire
#endif
    pga_ = PGA_2_048V; busy_ = false; bus_fault_ = false; err_cnt_ = 0U; in_fault_backoff_ = false; // Nulstil driverstatus
  }
  void recoverI2cBus() {                                                      // ADR-009: 9-puls SCL bus-recovery ved hængende SDA-linje
    TWCR &= static_cast<uint8_t>(~_BV(TWEN));                                 // Deaktivér hardware TWI-modul midlertidigt
    pinMode(PIN_I2C_SDA, INPUT); pinMode(PIN_I2C_SCL, OUTPUT);                // Frigiv SDA og styr SCL som GPIO
    for (uint8_t i = 0U; i < 9U; ++i) {                                       // Send op til 9 clock-pulser for at låse slaven op
      digitalWrite(PIN_I2C_SCL, LOW); delayMicroseconds(5U);                  // SCL lav i 5 µs
      digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5U);                 // SCL høj i 5 µs
      if (digitalRead(PIN_I2C_SDA) == HIGH) { break; }                        // Stop hvis SDA er frigivet
    }
    pinMode(PIN_I2C_SDA, OUTPUT);                                             // Generér manuel I2C STOP-betingelse
    digitalWrite(PIN_I2C_SDA, LOW); delayMicroseconds(5U);                    // SDA lav
    digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5U);                   // SCL høj
    digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(5U);                   // SDA høj mens SCL er høj = STOP
    Wire.begin(); Wire.setClock(I2C_CLOCK_HZ);                                // Genstart hardware TWI ved 400 kHz
#ifdef WIRE_HAS_TIMEOUT
    Wire.setWireTimeout(I2C_TIMEOUT_US, true);                                // Genaktivér 10 ms timeout
#endif
  }
  bool pingAddress(uint8_t addr) {                                            // Tjekker om en I2C-enhed svarer med ACK
    Wire.beginTransmission(addr);                                             // Start transmission til adressen
    if (Wire.endTransmission(true) == 0U) { return true; }                    // Returnér true hvis enheden svarede
    recoverI2cBus();                                                          // Prøv bus-recovery ved manglende svar
    Wire.beginTransmission(addr);                                             // Prøv én gang mere
    return (Wire.endTransmission(true) == 0U);                                // Returnér resultat af andet forsøg
  }
  static float lsbForPga(AdsPga p) {                                          // Returnerer Volt pr. LSB for det valgte PGA-trin
    if (p == PGA_6_144V) { return 0.0001875f; }                               // 187,5 µV/LSB
    if (p == PGA_0_256V) { return 0.0000078125f; }                            // 7,8125 µV/LSB
    return 0.0000625f;                                                        // 62,5 µV/LSB
  }
  AdsPga  getCurrentPga() const    { return pga_; }                           // Returnerer aktiv PGA-indstilling
  int16_t getLastRawCounts() const { return last_raw_; }                      // Returnerer seneste rå 16-bit ADC-tal
  bool    hasBusFault() const      { return bus_fault_; }                     // Returnerer true ved aktiv I2C-busfejl
  void    setPga(AdsPga p)         { pga_ = p; busy_ = false; }               // Tvinger PGA-trin og nulstiller aktiv konvertering

  bool startConversion(uint32_t now_ms) {                                     // Starter single-shot differential måling (AIN0-AIN1, 16 SPS)
    const uint16_t cfg = static_cast<uint16_t>(0x8000U | pgaBits(pga_) | 0x0123U); // OS=1, MUX=000 (AIN0-AIN1), MODE=1 (single), DR=16 SPS
    if (!writeReg16(REG_CFG, cfg)) {                                          // Skriv konfiguration til ADS1115
      recordI2cError(now_ms);                                                 // Registrér fejl ved mislykket skrivning
      return false;                                                           // Returnér fejl
    }
    busy_ = true; start_ms_ = now_ms; last_os_poll_ms_ = now_ms;              // Markér konvertering som aktiv og gem starttid
    err_cnt_ = 0U; bus_fault_ = false; in_fault_backoff_ = false;             // Nulstil fejlflag ved vellykket kommunikation
    return true;                                                              // Returnér succes
  }
  bool pollConversion(uint32_t now_ms, float& out_v, AdsPga& out_pga, bool& pga_changed, bool& saturated) { // Poller færdig ADC-konvertering
    pga_changed = false; saturated = false;                                   // Nulstil udgangsflag
    if (in_fault_backoff_) {                                                  // Hvis i fejl-backoff: vent før nyt forsøg
      if ((now_ms - fault_backoff_ms_) < I2C_FAULT_BACKOFF_MS) { return false; }
      in_fault_backoff_ = false;                                              // Afslut backoff efter pause
    }
    if (!busy_) { startConversion(now_ms); return false; }                    // Start ny måling hvis ingen kører
    const uint32_t elapsed = now_ms - start_ms_;                              // Forløbet tid siden start
    if (elapsed < MIN_CONV_MS) { return false; }                              // Vent mindst 64 ms før OS-polling
    if ((now_ms - last_os_poll_ms_) < OS_POLL_MS) { return false; }           // Begræns OS-polling til hvert 2. ms
    last_os_poll_ms_ = now_ms;                                                // Gem tidspunkt for denne poll

    // Poller ADS1115 OS-bit (bit 15 == 1 -> færdig) for sikker drift ved ±10 % intern clock-drift
    uint16_t cfg_val = 0U;                                                    // Buffer til konfigurationsregister
    if (!readReg16(REG_CFG, cfg_val)) { recordI2cError(now_ms); return false; }// Læs OS-bit
    if ((cfg_val & 0x8000U) == 0U) {                                          // Hvis konvertering stadig kører
      if (elapsed >= MAX_CONV_MS) { recordI2cError(now_ms); }                 // Registrér timeout-fejl efter 100 ms
      return false;                                                           // Returnér ikke klar endnu
    }

    uint16_t raw_u = 0U;                                                      // Buffer til rå ADC-værdi
    if (!readReg16(REG_CONV, raw_u)) { recordI2cError(now_ms); return false; }// Læs 16-bit resultat
    busy_ = false; err_cnt_ = 0U; bus_fault_ = false; in_fault_backoff_ = false; // Nulstil fejlstatus
    last_raw_ = static_cast<int16_t>(raw_u);                                  // Konvertér til signed 16-bit (-32768..32767)
    out_pga = pga_; out_v = static_cast<float>(last_raw_) * lsbForPga(out_pga);// Beregn spænding i Volt
    const float av = fabsf(out_v);                                            // Numerisk spænding til PGA-vurdering
    saturated = (last_raw_ >= 32500) || (last_raw_ <= -32500);                // Tjek nær-mætning på ADC
    AdsPga next = pga_;                                                       // Beregn eventuelt næste PGA-trin med hysterese
    if (pga_ == PGA_0_256V) { if (saturated || (av >= 0.240f)) { next = PGA_2_048V; } }
    else if (pga_ == PGA_2_048V) { if (saturated || (av >= 2.000f)) { next = PGA_6_144V; } else if (av < 0.220f) { next = PGA_0_256V; } }
    else { if (av < 0.220f) { next = PGA_0_256V; } else if (av < 1.880f) { next = PGA_2_048V; } }
    if (next != pga_) { pga_ = next; pga_changed = true; }                    // Opdatér PGA og sæt ændringsflag
    startConversion(now_ms);                                                  // Start straks næste single-shot konvertering
    return true;                                                              // Returnér at ny måling er klar
  }
  bool readSingleForPost(float& out_v) {                                      // Blokerende enkeltmåling udelukkende brugt under POST
    setPga(PGA_2_048V);                                                       // Brug ±2,048 V under nulpunktstest
    const uint32_t t0 = millis();                                             // Starttidspunkt
    if (!startConversion(t0)) { return false; }                               // Start konvertering
    bool ready = false;                                                       // Flag for færdig måling
    while ((millis() - t0) < MAX_CONV_MS) {                                   // Vent op til 100 ms
      wdt_reset();                                                            // Hold watchdog i live under ventetid
      if ((millis() - t0) >= MIN_CONV_MS) {                                   // Poll OS-bit efter 64 ms
        uint16_t cfg_val = 0U;
        if (!readReg16(REG_CFG, cfg_val)) { busy_ = false; return false; }
        if ((cfg_val & 0x8000U) != 0U) { ready = true; break; }               // Afbryd løkke når OS-bit er sat
      }
    }
    if (!ready) { busy_ = false; return false; } // Fejl hvis OS-bit aldrig blev 1 (fastfrosset ADC)
    uint16_t raw_u = 0U;
    if (!readReg16(REG_CONV, raw_u)) { busy_ = false; return false; }         // Læs resultatregister
    busy_ = false; last_raw_ = static_cast<int16_t>(raw_u);                   // Gem råværdi
    out_v = static_cast<float>(last_raw_) * lsbForPga(PGA_2_048V);            // Konvertér til Volt
    return true;                                                              // Returnér succes
  }
};

// Non-blocking 1-Wire FSM (<= 0,58 ms pr. loop-gennemløb) med fuld 9-byte scratchpad & Maxim CRC-8
class Ds18b20Driver {
private:
  enum OwState : uint8_t {                                                    // Tilstande i 1-Wire tilstandsmaskine
    OW_IDLE = 0U, OW_RST1_LOW, OW_RST1_REC, OW_CMD_CONV, OW_WAIT_CONV,
    OW_RST2_LOW, OW_RST2_REC, OW_CMD_READ, OW_READ_SP
  };
  OwState  state_;                                                            // Nuværende FSM-tilstand
  uint32_t last_ms_;                                                          // Tidspunkt (ms) for seneste venteinterval
  uint32_t step_us_;                                                          // Tidspunkt (µs) for seneste 1-Wire reset-puls
  uint8_t  sp_[9];                                                            // 9-byte scratchpad-buffer fra DS18B20
  uint8_t  sp_idx_;                                                           // Læseindeks (0..8) i scratchpad
  uint8_t  fail_cnt_;                                                         // Antal fortløbende fejl (fallback ved 3 fejl)
  float    temp_c_;                                                           // Seneste gyldige temperaturmåling (°C)

  static uint8_t crc8Maxim(const uint8_t* data, uint8_t len) {                // Beregner Dallas/Maxim CRC-8 (polynomium 0x8C reflekteret)
    uint8_t crc = 0U;                                                         // Startværdi 0
    for (uint8_t i = 0U; i < len; ++i) {                                      // Gennemløb alle bytes
      uint8_t inb = data[i];                                                  // Aktuel byte
      for (uint8_t b = 0U; b < 8U; ++b) {                                     // Behandl alle 8 bits LSB-først
        const uint8_t mix = static_cast<uint8_t>((crc ^ inb) & 0x01U);        // XOR LSB af CRC og data-bit
        crc >>= 1U;                                                           // Skift CRC én bit til højre
        if (mix != 0U) { crc ^= 0x8CU; }                                      // XOR med reflekteret polynomium hvis bit var 1
        inb >>= 1U;                                                           // Næste data-bit
      }
    }
    return crc;                                                               // Returnér beregnet CRC-8
  }
  // Direkte PD3-portoperationer reducerer maks. cli() fra ~29 µs til ~2,3 µs (< 1/13 af Timer1-slot)
  static void owDriveLow() {                                                  // Trækker 1-Wire-linjen (PD3) lav som output
    const uint8_t s = SREG; cli();                                            // Gem interrupt-status og lås
    PORTD &= static_cast<uint8_t>(~_BV(PD3));                                 // Sæt output-latch lav
    DDRD  |= static_cast<uint8_t>(_BV(PD3));                                  // Sæt pin som udgang
    SREG = s;                                                                 // Gendan interrupt-status
  }
  static void owRelease() {                                                   // Frigiver 1-Wire-linjen (PD3) til ekstern 4,7 kΩ pull-up
    const uint8_t s = SREG; cli();
    DDRD  &= static_cast<uint8_t>(~_BV(PD3));                                 // Sæt pin som indgang (high-Z)
    PORTD &= static_cast<uint8_t>(~_BV(PD3));                                 // Slå intern pull-up fra
    SREG = s;
  }
  static void owWriteByte(uint8_t b) {                                        // Skriver én byte (8 bits LSB-først) på 1-Wire-bussen
    for (uint8_t i = 0U; i < 8U; ++i) {
      if ((b & (1U << i)) != 0U) {                                            // Skriv '1'-bit: kort lav puls (2 µs) + slip
        const uint8_t s = SREG; cli();
        PORTD &= static_cast<uint8_t>(~_BV(PD3));
        DDRD  |= static_cast<uint8_t>(_BV(PD3));
        delayMicroseconds(2U);
        DDRD  &= static_cast<uint8_t>(~_BV(PD3));
        SREG = s;
        delayMicroseconds(62U);                                               // Rest af 64 µs write-slot
      } else {                                                                // Skriv '0'-bit: lang lav puls (60 µs) + slip
        owDriveLow();
        delayMicroseconds(60U);
        owRelease();
        delayMicroseconds(6U);                                                // Recovery-tid mellem bits
      }
    }
  }
  static uint8_t owReadByte() {                                               // Læser én byte (8 bits LSB-først) fra 1-Wire-bussen
    uint8_t r = 0U;
    for (uint8_t i = 0U; i < 8U; ++i) {
      const uint8_t s = SREG; cli();                                          // Kort kritisk sektion for read-init-puls
      PORTD &= static_cast<uint8_t>(~_BV(PD3));
      DDRD  |= static_cast<uint8_t>(_BV(PD3));
      delayMicroseconds(2U);                                                  // 2 µs lav startpuls
      DDRD  &= static_cast<uint8_t>(~_BV(PD3));                               // Frigiv linjen
      SREG = s;
      delayMicroseconds(10U);                                                 // Vent til DS18B20 har lagt bit ud
      if ((PIND & _BV(PD3)) != 0U) { r |= static_cast<uint8_t>(1U << i); }    // Sample bitværdi
      delayMicroseconds(52U);                                                 // Vent resten af read-slot
    }
    return r;
  }
  static bool releaseAndSamplePresence() {                                    // Frigiver reset-puls og aflæser DS18B20 presence-puls
    owRelease();
    delayMicroseconds(68U);
    return ((PIND & _BV(PD3)) == 0U);                                         // True hvis sensoren trækker bussen lav
  }
  void recordFailure() {                                                      // Tæller fejl og falder tilbage til 25 °C efter 3 fejl
    if (fail_cnt_ < 3U) { fail_cnt_++; }
    if (fail_cnt_ >= 3U) { temp_c_ = DEFAULT_CAL_TEMP_C; }
  }
public:
  Ds18b20Driver() : state_(OW_IDLE), last_ms_(0UL), step_us_(0UL), sp_idx_(0U), fail_cnt_(0U), temp_c_(DEFAULT_CAL_TEMP_C) {
    memset(sp_, 0, sizeof(sp_));                                              // Nulstil scratchpad-buffer
  }
  void begin() { owRelease(); state_ = OW_IDLE; fail_cnt_ = 0U; last_ms_ = millis(); } // Initialiserer 1-Wire FSM
  void update(uint32_t now_ms) {                                              // Kaldes fra loop(); udfører ét lille FSM-trin ad gangen
    const uint32_t now_us = micros();
    switch (state_) {
      case OW_IDLE:                                                           // Vent 2 sekunder mellem temperaturmålinger
        if ((now_ms - last_ms_) >= 2000UL) {
          last_ms_ = now_ms; owDriveLow();
          step_us_ = now_us; state_ = OW_RST1_LOW;
        }
        break;
      case OW_RST1_LOW:                                                       // Hold første reset-puls lav i 480 µs
        if ((now_us - step_us_) >= 480UL) {
          if (releaseAndSamplePresence()) { step_us_ = micros(); state_ = OW_RST1_REC; }
          else { recordFailure(); state_ = OW_IDLE; }
        }
        break;
      case OW_RST1_REC:                                                       // Recovery efter reset, send Skip ROM (0xCC)
        if ((now_us - step_us_) >= 410UL) { owWriteByte(0xCCU); state_ = OW_CMD_CONV; }
        break;
      case OW_CMD_CONV:                                                       // Send Convert T kommando (0x44)
        owWriteByte(0x44U); last_ms_ = now_ms; state_ = OW_WAIT_CONV;
        break;
      case OW_WAIT_CONV:                                                      // Vent 800 ms på 12-bit konvertering (maks. 750 ms)
        if ((now_ms - last_ms_) >= 800UL) {
          owDriveLow(); step_us_ = now_us; state_ = OW_RST2_LOW;
        }
        break;
      case OW_RST2_LOW:                                                       // Hold anden reset-puls lav i 480 µs
        if ((now_us - step_us_) >= 480UL) {
          if (releaseAndSamplePresence()) { step_us_ = micros(); state_ = OW_RST2_REC; }
          else { recordFailure(); last_ms_ = now_ms; state_ = OW_IDLE; }
        }
        break;
      case OW_RST2_REC:                                                       // Recovery efter reset, send Skip ROM (0xCC)
        if ((now_us - step_us_) >= 410UL) { owWriteByte(0xCCU); state_ = OW_CMD_READ; }
        break;
      case OW_CMD_READ:                                                       // Send Read Scratchpad kommando (0xBE)
        owWriteByte(0xBEU); sp_idx_ = 0U; state_ = OW_READ_SP;
        break;
      case OW_READ_SP:                                                        // Læs 1 byte pr. loop() indtil alle 9 bytes er læst
        sp_[sp_idx_++] = owReadByte();
        if (sp_idx_ >= 9U) {
          // Afvis både CRC-fejl og kortsluttet/åben 1-Wire bus (all-0x00 / all-0xFF) via DS18B20 config-byte sp_[4]
          const bool cfg_ok = ((sp_[4] & 0x9FU) == 0x1FU);
          if (cfg_ok && (crc8Maxim(sp_, 8U) == sp_[8])) {                     // Validér både config-byte og CRC-8
            const int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(sp_[1]) << 8U) | sp_[0]); // Saml 16-bit temperatur
            const float t = static_cast<float>(raw) * 0.0625f;                // Skaler (1 LSB = 0,0625 °C)
            if ((raw != 0x0550) && (t >= -20.0f) && (t <= 80.0f)) { temp_c_ = t; fail_cnt_ = 0U; } // Afvis power-on resetværdi (85 °C)
            else { recordFailure(); }
          } else {
            recordFailure();
          }
          last_ms_ = now_ms; state_ = OW_IDLE;                                // Tilbage til idle og vent 2 s
        }
        break;
      default:
        state_ = OW_IDLE;
        break;
    }
  }
  float getTemperatureC() const { return temp_c_; }                           // Returnerer seneste validerede temperatur
};

class VccMonitor {                                                            // Måler VCC_5V indirekte via ekstern 2,500 V reference på A0
private:
  float vcc_v_; uint32_t last_ms_;                                            // Filtreret VCC-spænding og opdateringstimer
public:
  VccMonitor() : vcc_v_(NOMINAL_VCC_V), last_ms_(0UL) {}                      // Konstruktør med nominel 5,000 V
  void begin() {                                                              // Foretager 4-sample opstartsmåling af VCC
    analogReference(DEFAULT);                                                 // Brug AVCC (VCC_5V) som ADC-reference
    (void)analogRead(PIN_VREF_ADC); // Kassér første sample efter ADC-mux valg
    uint16_t acc = 0U;
    for (uint8_t i = 0U; i < 4U; ++i) { acc = static_cast<uint16_t>(acc + static_cast<uint16_t>(analogRead(PIN_VREF_ADC))); }
    const uint16_t avg = static_cast<uint16_t>(acc >> 2U);                    // Gennemsnit af 4 målinger
    vcc_v_ = ((avg >= 440U) && (avg <= 590U)) ? ((EXTERNAL_VREF_V * 1023.0f) / static_cast<float>(avg)) : NOMINAL_VCC_V; // Beregn VCC
    last_ms_ = millis();
  }
  void update(uint32_t now_ms) {                                              // Opdaterer VCC-estimatet hvert 500 ms med let EMA-filter
    if ((now_ms - last_ms_) < 500UL) { return; }
    last_ms_ = now_ms;
    const int raw = analogRead(PIN_VREF_ADC);
    if ((raw >= 440) && (raw <= 590)) {                                       // Sanity-check (svarer til ~4,3 V .. 5,8 V)
      const float meas = (EXTERNAL_VREF_V * 1023.0f) / static_cast<float>(raw);
      vcc_v_ = (0.85f * vcc_v_) + (0.15f * meas);                             // Udglat VCC-måling
    } else { vcc_v_ = NOMINAL_VCC_V; }                                        // Fallback ved åben/defekt reference
  }
  float getVccV() const { return vcc_v_; }                                    // Returnerer aktuelt VCC-estimat (Volt)
};

// ================================================================================================================================================================================
// SEKTOR 4: FORRETNINGSLOGIK (CalibrationMgr, RangeMgr, MeasurementCore)
// ================================================================================================================================================================================
class CalibrationManager {                                                    // Håndterer CalData i redundant A/B EEPROM med CRC-16
private:
  CalData cal_; bool valid_;                                                  // Aktiv kalibreringsdata og gyldighedsflag
  static bool isCalStructSane(const CalData& d) {                             // Grænsekontrol mod korrupte eller NaN-værdier i EEPROM
    for (uint8_t r = 0U; r < 2U; ++r) {
      for (uint8_t p = 0U; p < 3U; ++p) {
        if (!isfinite(d.offset_v[r][p]) || (fabsf(d.offset_v[r][p]) > 0.50f)) { return false; }
      }
    }
    if (!isfinite(d.scale_low)  || (d.scale_low < 0.5f)   || (d.scale_low > 5.0f))    { return false; }
    if (!isfinite(d.scale_high) || (d.scale_high < 50.0f) || (d.scale_high > 500.0f)) { return false; }
    if (!isfinite(d.i_test_low) || (d.i_test_low < 0.010f) || (d.i_test_low > 0.050f)) { return false; }
    if (!isfinite(d.i_test_high) || (d.i_test_high < 0.0001f) || (d.i_test_high > 0.001f)) { return false; }
    if (!isfinite(d.t_cal) || (d.t_cal < -20.0f) || (d.t_cal > 85.0f)) { return false; }
    return true;
  }
public:
  CalibrationManager() : valid_(false) { resetDefaults(); }                   // Konstruktør starter med standardværdier
  static uint16_t computeCrc16(const uint8_t* buf, size_t len) {              // CRC-16-CCITT (polynomium 0x1021, start 0xFFFF)
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
      crc ^= static_cast<uint16_t>(buf[i]) << 8U;
      for (uint8_t b = 0U; b < 8U; ++b) {
        crc = ((crc & 0x8000U) != 0U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U) : static_cast<uint16_t>(crc << 1U);
      }
    }
    return crc;
  }
  void resetDefaults() {                                                      // Sætter fabriks-/teoretiske standardparametre
    cal_.magic_header = CAL_MAGIC_HEADER; cal_.struct_version = CAL_STRUCT_VERSION;
    for (uint8_t r = 0U; r < 2U; ++r) { for (uint8_t p = 0U; p < 3U; ++p) { cal_.offset_v[r][p] = 0.0f; } }
    cal_.scale_low = DEFAULT_SCALE_LOW; cal_.scale_high = DEFAULT_SCALE_HIGH;
    cal_.i_test_low = DEFAULT_I_LOW_A; cal_.i_test_high = DEFAULT_I_HIGH_A;
    cal_.t_cal = DEFAULT_CAL_TEMP_C; cal_.phase_offset = 0U;
    cal_.crc16 = computeCrc16(reinterpret_cast<const uint8_t*>(&cal_), sizeof(CalData) - 2U);
  }
  static bool loadSlot(uint16_t addr, CalData& out) {                         // Læser og verificerer én EEPROM-slot (A eller B)
    CalData tmp;
    eeprom_read_block(&tmp, reinterpret_cast<const void*>(addr), sizeof(CalData));
    const uint16_t exp = computeCrc16(reinterpret_cast<const uint8_t*>(&tmp), sizeof(CalData) - 2U);
    if ((tmp.magic_header == CAL_MAGIC_HEADER) && (tmp.struct_version == CAL_STRUCT_VERSION) &&
        (tmp.crc16 == exp) && isCalStructSane(tmp)) {
      out = tmp; out.phase_offset &= PHASE_TICKS_MAX; return true;            // Returnér true hvis header, version, CRC og grænser er OK
    }
    return false;
  }
  bool load() {                                                               // Prøver Slot A og derefter backup Slot B
    if (loadSlot(EEPROM_SLOT_A_ADDR, cal_) || loadSlot(EEPROM_SLOT_B_ADDR, cal_)) {
      valid_ = true; return true;
    }
    resetDefaults(); valid_ = false; return false;                            // Brug standardværdier hvis begge slots er ugyldige
  }
  bool save() {                                                               // Gemmer valideret CalData i både Slot A og Slot B
    if (!isCalStructSane(cal_)) { return false; }
    cal_.magic_header = CAL_MAGIC_HEADER; cal_.struct_version = CAL_STRUCT_VERSION;
    cal_.phase_offset &= PHASE_TICKS_MAX;
    cal_.crc16 = computeCrc16(reinterpret_cast<const uint8_t*>(&cal_), sizeof(CalData) - 2U);
    wdt_reset();                                                              // Nulstil WDT før langsom EEPROM-skrivning
    eeprom_update_block(&cal_, reinterpret_cast<void*>(EEPROM_SLOT_A_ADDR), sizeof(CalData));
    wdt_reset();                                                              // Nulstil WDT mellem Slot A og Slot B
    eeprom_update_block(&cal_, reinterpret_cast<void*>(EEPROM_SLOT_B_ADDR), sizeof(CalData));
    wdt_reset();
    valid_ = true; return true;
  }
  CalData& data() { return cal_; }                                            // Skrivbar reference til kalibreringsdata
  const CalData& data() const { return cal_; }                                // Read-only reference til kalibreringsdata
  bool isValid() const { return valid_; }                                     // True hvis data er indlæst/gemt gyldigt
};

class RangeManager {                                                          // Styrer relæ K1 (Form C), auto-range hysterese og koldskift
private:
  RangeMode mode_; ActiveRange active_; bool switching_; uint32_t switch_ms_;
  bool settling_; uint32_t settle_ms_;
  void applyHardware(ActiveRange target, uint32_t now_ms) {                   // Udfører sikkert koldskift af reed-relæ K1
    if (target != active_) {
      // Koldskift af K1 (Form C): sluk eksitation i 8 ms, skift relæ, genarmér INT0 før EXC_EN=HIGH
      PORTD &= static_cast<uint8_t>(~_BV(PD5));                               // EXC_EN = LOW (sluk strøm under relæskift)
      g_ignore_fault_isr = 1U;                                                // Maskér FAULT_N mens kontakterne skifter
      active_ = target;                                                       // Opdatér aktivt område
      digitalWrite(PIN_RELAY_CTRL, (active_ == RANGE_HIGH) ? HIGH : LOW);     // LOW = NC (R11 20 Ω), HIGH = NO (R12 2 kΩ)
      switching_ = true; switch_ms_ = now_ms;                                 // Start 8 ms koldskifts-timer
      settling_ = true; settle_ms_ = now_ms;                                  // Start 250 ms indsvingnings-timer
    }
  }
public:
  RangeManager() : mode_(MODE_AUTO), active_(RANGE_LOW), switching_(false), switch_ms_(0UL), settling_(true), settle_ms_(0UL) {}
  void begin() {                                                              // Initialiserer relæ-udgang i RANGE_LOW (NC)
    pinMode(PIN_RELAY_CTRL, OUTPUT); digitalWrite(PIN_RELAY_CTRL, LOW);
    mode_ = MODE_AUTO; active_ = RANGE_LOW; switching_ = false; settling_ = true; settle_ms_ = millis();
  }
  void setAutoMode() { mode_ = MODE_AUTO; }                                   // Aktiverer automatisk områdeskift
  void setManualRange(ActiveRange r, uint32_t now_ms) {                       // Låser til manuelt valgt område
    mode_ = MODE_MANUAL;
    if (r != active_) { applyHardware(r, now_ms); }
    else { triggerSettling(now_ms); }
  }
  void resetToDefaultLow(uint32_t now_ms) {                                   // Bruges af *RST: Auto-Range med start i LOW
    mode_ = MODE_AUTO;
    if (active_ != RANGE_LOW) { applyHardware(RANGE_LOW, now_ms); }
    else { triggerSettling(now_ms); }
  }
  void forceSafeHighIfAuto(uint32_t now_ms) { if ((mode_ == MODE_AUTO) && (active_ == RANGE_LOW)) { applyHardware(RANGE_HIGH, now_ms); } } // Skifter til sikker 0,25 mA ved open-lead
  void triggerSettling(uint32_t now_ms) { settling_ = true; settle_ms_ = now_ms; } // Starter 250 ms indsvingningsvindue
  bool isRelaySwitching(uint32_t now_ms, bool& just_finished) {               // Overvåger 8 ms koldskift og genarmérer INT0 når færdig
    just_finished = false;
    if (switching_ && ((now_ms - switch_ms_) >= RELAY_SWITCH_MS)) {
      switching_ = false;
      just_finished = true;
      EIFR = static_cast<uint8_t>(_BV(INTF0));                                // Ryd gammelt INT0-flag fra selve skiftet
      g_hw_fault_latched = 0U;                                                // Ryd låst fejlflag
      g_ignore_fault_isr = 0U;                                                // Genaktivér hardware open-lead overvågning
    }
    return switching_;
  }
  bool isSwitchingNow() const { return switching_; }                          // Returnerer true under det 8 ms koldskift
  bool isSettling(uint32_t now_ms) {                                          // Returnerer true i 250 ms efter skift
    if (settling_ && ((now_ms - settle_ms_) >= RELAY_SETTLE_MS)) { settling_ = false; }
    return settling_;
  }
  bool evaluateAutoRange(float r_ohm, float abs_v_adc, uint32_t now_ms) {     // Vurderer auto-range skift med hysterese
    if ((mode_ != MODE_AUTO) || switching_ || isSettling(now_ms)) { return false; }
    const float ar = fabsf(r_ohm);
    if (active_ == RANGE_LOW) {
      if ((ar > RANGE_UP_OHM) || (abs_v_adc > RANGE_UP_ADC_V)) { applyHardware(RANGE_HIGH, now_ms); return true; }
    } else if ((ar < RANGE_DOWN_OHM) && (abs_v_adc < RANGE_UP_ADC_V)) {
      applyHardware(RANGE_LOW, now_ms); return true;
    }
    return false;
  }
  RangeMode getMode() const { return mode_; }                                 // Returnerer MODE_AUTO eller MODE_MANUAL
  ActiveRange getActiveRange() const { return active_; }                      // Returnerer RANGE_LOW eller RANGE_HIGH
};

class MeasurementEngine {                                                     // DSP-filtrering (3-pt median + adaptiv EMA) og modstandsberegning
private:
  float med_[3]; uint8_t med_cnt_; uint8_t med_idx_; float ema_v_; bool ema_init_;
  float last_raw_v_; ActiveRange last_range_; AdsPga last_pga_;
  float res_ohm_; MeasStatus status_; bool open_timing_; uint32_t open_start_ms_;
  static float median3(float a, float b, float c) {                           // Sorterer 3 tal og returnerer medianen (fjerner spikes)
    if (a > b) { const float t = a; a = b; b = t; }
    if (b > c) { const float t = b; b = c; c = t; }
    if (a > b) { const float t = a; a = b; b = t; }
    return b;
  }
public:
  MeasurementEngine()
    : med_cnt_(0U), med_idx_(0U), ema_v_(0.0f), ema_init_(false), last_raw_v_(0.0f),
      last_range_(RANGE_LOW), last_pga_(PGA_2_048V),
      res_ohm_(0.0f), status_(STATUS_SETTLING), open_timing_(false), open_start_ms_(0UL) {
    med_[0] = med_[1] = med_[2] = 0.0f;
  }
  void resetFilter() { med_cnt_ = 0U; med_idx_ = 0U; ema_init_ = false; open_timing_ = false; } // Rydder median- og EMA-historik
  void setStatus(MeasStatus st) {                                             // Opdaterer status og sætter passende visningsværdi
    status_ = st;
    if (st == STATUS_OPEN_LEAD) { res_ohm_ = 999.999f; }
    else if ((st == STATUS_SETTLING) || (st == STATUS_HW_FAULT)) { res_ohm_ = 0.0f; }
  }
  void processSample(float raw_v, ActiveRange r, AdsPga p, const CalData& cal, float temp_c, float vcc_v, uint32_t now_ms) { // Behandler én ADC-måling
    if ((r != last_range_) || (p != last_pga_)) { resetFilter(); }            // Nulstil filter ved område- eller PGA-skift
    last_raw_v_ = raw_v; last_range_ = r; last_pga_ = p;
    const float v_corr = raw_v - cal.offset_v[r][p];                          // Fratræk kalibreret nulpunkts-offset
    med_[med_idx_] = v_corr; med_idx_ = static_cast<uint8_t>((med_idx_ + 1U) % 3U);
    if (med_cnt_ < 3U) { med_cnt_++; }
    const float mv = (med_cnt_ == 3U) ? median3(med_[0], med_[1], med_[2]) : v_corr; // Brug median når 3 samples er samlet
    if (!ema_init_) { ema_v_ = mv; ema_init_ = true; }                        // Initialisér EMA ved første sample
    else {
      const float rel = EMA_STEP_REL_TH * fabsf(ema_v_);
      const float th  = (rel > EMA_STEP_ABS_MIN_V) ? rel : EMA_STEP_ABS_MIN_V;
      ema_v_ = (fabsf(mv - ema_v_) > th) ? mv : ((EMA_ALPHA_STABLE * mv) + ((1.0f - EMA_ALPHA_STABLE) * ema_v_)); // Nulstil ved stort spring, ellers glat
    }
    if ((r == RANGE_HIGH) && (fabsf(raw_v) > OPEN_LEAD_VOLT_TH)) {            // Software open-lead detektion i RANGE_HIGH
      if (!open_timing_) { open_timing_ = true; open_start_ms_ = now_ms; }
      else if ((now_ms - open_start_ms_) >= OPEN_LEAD_TIME_MS) { status_ = STATUS_OPEN_LEAD; res_ohm_ = 999.999f; return; }
    } else { open_timing_ = false; }
    const float t_comp   = 1.0f + (TEMP_ALPHA_PER_C * (temp_c - cal.t_cal));  // Temperaturkompensation (±15 ppm/°C)
    const float vcc_comp = NOMINAL_VCC_V / ((vcc_v > 3.5f) ? vcc_v : NOMINAL_VCC_V); // Kompensation for L7805CV spændingsdrift
    res_ohm_ = ema_v_ * ((r == RANGE_LOW) ? cal.scale_low : cal.scale_high) * t_comp * vcc_comp; // Beregn endelig modstand i Ohm
    status_  = STATUS_OK;
  }
  bool performZeroCal(ActiveRange r, CalData& cal, float temp_c) {            // Udfører CAL:ZERO (nulpunktskalibrering ved kortslutning)
    if ((status_ != STATUS_OK) || !ema_init_ || (r != last_range_)) { return false; }
    // Brug filtreret råspænding fra aktiv PGA og synkronisér alle 3 PGA-trin (analogt front-end offset)
    const float filt_raw = ema_v_ + cal.offset_v[last_range_][last_pga_];
    if (!isfinite(filt_raw) || (fabsf(filt_raw) > 0.50f)) { return false; }
    for (uint8_t p = 0U; p < 3U; ++p) { cal.offset_v[last_range_][p] = filt_raw; }
    cal.t_cal = temp_c;
    resetFilter();
    return true;
  }
  bool performValueCal(float ref_ohm, ActiveRange r, CalData& cal, float temp_c, float vcc_v) { // Udfører CAL:VAL mod kendt referencemodstand
    if ((status_ != STATUS_OK) || !ema_init_ || (r != last_range_)) { return false; }
    if (!isfinite(ref_ohm) || (ref_ohm <= 0.0f) || (ref_ohm > 500.0f)) { return false; }
    if (fabsf(ema_v_) < 0.00005f) { return false; }
    const float vcc_comp = NOMINAL_VCC_V / ((vcc_v > 3.5f) ? vcc_v : NOMINAL_VCC_V);
    const float ns = ref_ohm / (ema_v_ * vcc_comp);                           // Beregn ny Ohm/V-skalafaktor
    if (!isfinite(ns)) { return false; }
    if (r == RANGE_LOW) {
      if ((ns < 0.5f) || (ns > 5.0f)) { return false; }
      cal.scale_low = ns;
    } else {
      if ((ns < 50.0f) || (ns > 500.0f)) { return false; }
      cal.scale_high = ns;
    }
    cal.t_cal = temp_c; resetFilter(); return true;
  }
  bool setMeasuredCurrent(float cur_a, ActiveRange r, CalData& cal) {         // Udfører CAL:CURR med faktisk målt eksitationsstrøm
    if (!isfinite(cur_a) || (cur_a <= 0.0f)) { return false; }
    if (r == RANGE_LOW) {
      if ((cur_a < 0.010f) || (cur_a > 0.050f)) { return false; }
      cal.i_test_low = cur_a; cal.scale_low = 1.0f / (LOCKIN_SYSTEM_GAIN * cur_a);
    } else {
      if ((cur_a < 0.0001f) || (cur_a > 0.001f)) { return false; }
      cal.i_test_high = cur_a; cal.scale_high = 1.0f / (LOCKIN_SYSTEM_GAIN * cur_a);
    }
    resetFilter();
    return true;
  }
  float getResistanceOhm() const { return res_ohm_; }                         // Returnerer seneste modstand i Ohm
  float getFilteredAdcV() const { return ema_v_; }                            // Returnerer filtreret demoduleret DC-spænding
  MeasStatus getStatus() const { return status_; }                            // Returnerer aktuel målestatus
};

// ================================================================================================================================================================================
// SEKTOR 5: LETVÆGTS FORMATERING/PARSING, KOMMUNIKATION OG UI (SPARER ~6 KB FLASH)
// ================================================================================================================================================================================
// Erstatter AVR-libc snprintf_P, dtostrf, strtod og strtol så Flash forbliver <= 18 KB
static char* appendP(char* dst, PGM_P src) {                                  // Kopierer PROGMEM-streng til dst og returnerer ny slut-pointer
  strcpy_P(dst, src);
  return dst + strlen(dst);
}

static char* formatUIntRight(uint16_t v, uint8_t width, char* out) {          // Formaterer unsigned heltal højrejusteret med mellemrum
  char tmp[8];
  uint8_t pos = 0U;
  do {
    tmp[pos++] = static_cast<char>('0' + (v % 10U));                          // Udtræk mindst betydende ciffer
    v = static_cast<uint16_t>(v / 10U);
  } while (v > 0U);
  while (pos < width) { tmp[pos++] = ' '; }                                   // Udfyld med foranstillede mellemrum
  for (uint8_t i = 0U; i < pos; ++i) { out[i] = tmp[pos - 1U - i]; }          // Vend strengen i rigtig rækkefølge
  out[pos] = '\0';
  return out + pos;
}

static char* formatFixed(float v, uint8_t width, uint8_t dec, char* out) {    // Formaterer float som fastpunktstal uden AVR dtostrf()
  if (!isfinite(v)) { v = 0.0f; }
  char tmp[18];
  uint8_t pos = 0U;
  bool neg = (v < 0.0f);
  float av = neg ? -v : v;
  if (av > 999999.0f) { av = 999999.0f; }
  uint32_t scale = 1UL;
  for (uint8_t i = 0U; i < dec; ++i) { scale *= 10UL; }                       // Beregn 10^dec
  uint32_t ip = static_cast<uint32_t>(av);                                    // Heltalsdel
  const float rem = (av - static_cast<float>(ip)) * static_cast<float>(scale);
  uint32_t fp = static_cast<uint32_t>(rem + 0.5f);                            // Afrundet brøkdel
  if (fp >= scale) { fp -= scale; ip++; }                                     // Håndtér overflow ved afrunding (fx 1.999 -> 2.00)
  if ((ip == 0UL) && (fp == 0UL)) { neg = false; }                            // Undgå visning af "-0.00"
  if (dec > 0U) {
    for (uint8_t i = 0U; i < dec; ++i) {                                      // Skriv decimaler bagfra
      tmp[pos++] = static_cast<char>('0' + (fp % 10UL));
      fp /= 10UL;
    }
    tmp[pos++] = '.';
  }
  do {                                                                        // Skriv heltalsdel bagfra
    tmp[pos++] = static_cast<char>('0' + (ip % 10UL));
    ip /= 10UL;
  } while (ip > 0UL);
  if (neg) { tmp[pos++] = '-'; }                                              // Tilføj minustegn
  while (pos < width) { tmp[pos++] = ' '; }                                   // Højrejustér med mellemrum
  for (uint8_t i = 0U; i < pos; ++i) { out[i] = tmp[pos - 1U - i]; }          // Vend til korrekt rækkefølge
  out[pos] = '\0';
  return out + pos;
}

static bool parseIntStrict(const char* s, int32_t& out) {                     // Streng parser til heltal (afviser efterfølgende skrammel)
  if (*s == '\0') { return false; }
  bool neg = false;
  if (*s == '-') { neg = true; ++s; }
  else if (*s == '+') { ++s; }
  if ((*s < '0') || (*s > '9')) { return false; }
  int32_t acc = 0L;
  while ((*s >= '0') && (*s <= '9')) {
    if (acc < 100000L) { acc = (acc * 10L) + static_cast<int32_t>(*s - '0'); }
    ++s;
  }
  if (*s != '\0') { return false; }
  out = neg ? -acc : acc;
  return true;
}

static bool parseFloatStrict(const char* s, float& out) {                     // Streng parser til float inkl. videnskabelig notation (e/E)
  if (*s == '\0') { return false; }
  bool neg = false;
  if (*s == '-') { neg = true; ++s; }
  else if (*s == '+') { ++s; }
  float acc = 0.0f;
  uint8_t digits = 0U;
  while ((*s >= '0') && (*s <= '9')) {                                        // Læs heltalsdel
    acc = (acc * 10.0f) + static_cast<float>(*s - '0');
    ++digits; ++s;
  }
  if (*s == '.') {                                                            // Læs decimaldel
    ++s;
    float frac = 0.1f;
    while ((*s >= '0') && (*s <= '9')) {
      acc += static_cast<float>(*s - '0') * frac;
      frac *= 0.1f;
      ++digits; ++s;
    }
  }
  if (digits == 0U) { return false; }
  if ((*s == 'e') || (*s == 'E')) {                                           // Læs eksponent (fx 2.5e-3)
    ++s;
    bool eneg = false;
    if (*s == '-') { eneg = true; ++s; }
    else if (*s == '+') { ++s; }
    if ((*s < '0') || (*s > '9')) { return false; }
    uint16_t exp_v = 0U;
    while ((*s >= '0') && (*s <= '9')) {
      if (exp_v < 100U) { exp_v = static_cast<uint16_t>((exp_v * 10U) + static_cast<uint16_t>(*s - '0')); }
      ++s;
    }
    if (exp_v > 30U) { return false; }
    for (uint16_t i = 0U; i < exp_v; ++i) { acc *= eneg ? 0.1f : 10.0f; }
  }
  if (*s != '\0') { return false; }
  if (neg) { acc = -acc; }
  if (!isfinite(acc)) { return false; }
  out = acc;
  return true;
}

class ScpiInterpreter {                                                       // IEEE 488.2 / SCPI kommandofortolker over galvanisk isoleret UART0
private:
  static constexpr uint8_t ERR_QUEUE_CAP = 4U;                                // Maks. antal gemte fejl i FIFO-fejlkø
  char rx_[SCPI_RX_BUF_LEN]; uint8_t len_; bool discard_; bool last_was_cr_; uint32_t rx_last_ms_;
  ScpiErrorCode err_q_[ERR_QUEUE_CAP]; uint8_t err_head_; uint8_t err_cnt_;

  void pushError(ScpiErrorCode c) {                                           // Lægger en fejlkode bagerst i FIFO-køen
    if (c == ERR_NONE) { return; }
    if (err_cnt_ < ERR_QUEUE_CAP) {
      const uint8_t idx = static_cast<uint8_t>((err_head_ + err_cnt_) % ERR_QUEUE_CAP);
      err_q_[idx] = c;
      err_cnt_++;
    }
  }
  ScpiErrorCode popError() {                                                  // Henter og fjerner ældste fejlkode fra FIFO-køen
    if (err_cnt_ == 0U) { return ERR_NONE; }
    const ScpiErrorCode c = err_q_[err_head_];
    err_head_ = static_cast<uint8_t>((err_head_ + 1U) % ERR_QUEUE_CAP);
    err_cnt_--;
    return c;
  }
  void clearErrors() { err_head_ = 0U; err_cnt_ = 0U; }                       // Tømmer hele fejlkøen

  static char* trim(char* s) {                                                // Fjerner mellemrum, tab og CR i start og slut af streng
    while ((*s == ' ') || (*s == '\t') || (*s == '\r')) { ++s; }
    size_t n = strlen(s);
    while ((n > 0U) && ((s[n - 1U] == ' ') || (s[n - 1U] == '\t') || (s[n - 1U] == '\r'))) { s[--n] = '\0'; }
    return s;
  }
  static void printFloatLn(float v, uint8_t dec) {                            // Udskriver float med fast antal decimaler + <LF>
    char b[20];
    if (!isfinite(v)) { Serial.print(F("9.9E+37\n")); return; }
    (void)formatFixed(v, 0U, dec, b);
    Serial.print(b); Serial.print('\n');
  }
  void execute(char* line, SignalGenerator& sig, RangeManager& rng, Ads1115Driver& adc,
               MeasurementEngine& meas, CalibrationManager& cal, Ds18b20Driver& tmp,
               VccMonitor& vcc, bool& open_locked, bool& burst_active, bool post_ok, uint32_t now_ms) { // Udfører én parset SCPI-kommando
    char* cmd = trim(line);
    if (cmd[0] == '\0') { return; }
    if (strcasecmp_P(cmd, PSTR("*IDN?")) == 0) { Serial.print(F("DIY-INST,AC-MILLIOHM-36V,SN001,2.4\n")); return; }
    if (strcasecmp_P(cmd, PSTR("*RST")) == 0) {                               // Nulstil instrument til default Auto-Range
      rng.resetToDefaultLow(now_ms); adc.setPga(PGA_2_048V); meas.resetFilter(); clearErrors();
      if (post_ok) {
        open_locked = false; burst_active = false;
        meas.setStatus(STATUS_SETTLING);
        if (!rng.isSwitchingNow()) {
          EIFR = static_cast<uint8_t>(_BV(INTF0));
          g_hw_fault_latched = 0U; g_ignore_fault_isr = 0U;
          sig.setExcitationEnabled(true);
        }
      }
      return;
    }
    if (strcasecmp_P(cmd, PSTR("MEAS:RES?")) == 0) {                          // Returnér målt modstand i Ohm eller SCPI NaN (9.9E+37)
      const MeasStatus st = meas.getStatus();
      if (st == STATUS_OPEN_LEAD)     { pushError(ERR_OPEN_LEAD); Serial.print(F("9.9E+37\n")); }
      else if (st == STATUS_HW_FAULT) { pushError(ERR_POST_HW);   Serial.print(F("9.9E+37\n")); }
      else if (st == STATUS_SETTLING) { Serial.print(F("9.9E+37\n")); }
      else { printFloatLn(meas.getResistanceOhm(), 6U); }
      return;
    }
    if (strcasecmp_P(cmd, PSTR("MEAS:VOLT:ADC?")) == 0) { printFloatLn(meas.getFilteredAdcV(), 6U); return; }
    if (strcasecmp_P(cmd, PSTR("MEAS:ADC:RAW?")) == 0)  { Serial.print(adc.getLastRawCounts()); Serial.print('\n'); return; }
    if (strcasecmp_P(cmd, PSTR("MEAS:TEMP?")) == 0)     { printFloatLn(tmp.getTemperatureC(), 2U); return; }
    if (strcasecmp_P(cmd, PSTR("CONF:RANG?")) == 0) {                         // Returnér "AUTO/MAN,LOW/HIGH"
      Serial.print((rng.getMode() == MODE_AUTO) ? F("AUTO,") : F("MAN,"));
      Serial.print((rng.getActiveRange() == RANGE_LOW) ? F("LOW\n") : F("HIGH\n")); return;
    }
    if (strncasecmp_P(cmd, PSTR("CONF:RANG "), 10U) == 0) {                   // Sæt AUTO, LOW eller HIGH område
      char* a = trim(cmd + 10U);
      if (strcasecmp_P(a, PSTR("AUTO")) == 0) { rng.setAutoMode(); }
      else if (strcasecmp_P(a, PSTR("LOW")) == 0) {
        rng.setManualRange(RANGE_LOW, now_ms); meas.resetFilter(); adc.setPga(PGA_2_048V);
        if (post_ok && !open_locked) { meas.setStatus(STATUS_SETTLING); }
      } else if (strcasecmp_P(a, PSTR("HIGH")) == 0) {
        rng.setManualRange(RANGE_HIGH, now_ms); meas.resetFilter(); adc.setPga(PGA_2_048V);
        if (post_ok && !open_locked) { meas.setStatus(STATUS_SETTLING); }
      } else { pushError(ERR_RANGE); }
      return;
    }
    if (strcasecmp_P(cmd, PSTR("CAL:ZERO")) == 0) {                           // Nulpunktskalibrering (kortsluttede prober)
      if (!meas.performZeroCal(rng.getActiveRange(), cal.data(), tmp.getTemperatureC())) {
        const MeasStatus st = meas.getStatus();
        pushError((st == STATUS_OPEN_LEAD) ? ERR_OPEN_LEAD : ((st == STATUS_HW_FAULT) ? ERR_POST_HW : ERR_RANGE));
      }
      return;
    }
    if (strncasecmp_P(cmd, PSTR("CAL:CURR "), 9U) == 0) {                     // Gem faktisk målt teststrøm (A RMS)
      float v = 0.0f;
      if (!parseFloatStrict(trim(cmd + 9U), v)) { pushError(ERR_SYNTAX_LEN); }
      else if (!meas.setMeasuredCurrent(v, rng.getActiveRange(), cal.data())) { pushError(ERR_RANGE); }
      return;
    }
    if (strncasecmp_P(cmd, PSTR("CAL:VAL "), 8U) == 0) {                      // Kalibrér skala mod referencemodstand (Ohm)
      float v = 0.0f;
      if (!parseFloatStrict(trim(cmd + 8U), v)) { pushError(ERR_SYNTAX_LEN); }
      else if (!meas.performValueCal(v, rng.getActiveRange(), cal.data(), tmp.getTemperatureC(), vcc.getVccV())) {
        const MeasStatus st = meas.getStatus();
        pushError((st == STATUS_OPEN_LEAD) ? ERR_OPEN_LEAD : ((st == STATUS_HW_FAULT) ? ERR_POST_HW : ERR_RANGE));
      }
      return;
    }
    if (strncasecmp_P(cmd, PSTR("CAL:PHAS "), 9U) == 0) {                     // Juster Lock-In fase-offset (0..16383)
      int32_t p = 0L;
      if (!parseIntStrict(trim(cmd + 9U), p)) { pushError(ERR_SYNTAX_LEN); }
      else if ((p < 0L) || (p > static_cast<int32_t>(PHASE_TICKS_MAX))) { pushError(ERR_RANGE); }
      else { cal.data().phase_offset = static_cast<uint16_t>(p); sig.setPhaseOffset(static_cast<uint16_t>(p)); meas.resetFilter(); }
      return;
    }
    if (strcasecmp_P(cmd, PSTR("CAL:SAVE")) == 0) {                           // Skriv CalData til redundant A/B EEPROM
      if (!cal.save()) { pushError(ERR_RANGE); }
      return;
    }
    if (strcasecmp_P(cmd, PSTR("SYST:ERR?")) == 0) {                          // Returnér næste fejl i SCPI-fejlkøen
      const ScpiErrorCode e = popError();
      Serial.print(static_cast<int>(e)); Serial.print(F(",\""));
      switch (e) {
        case ERR_NONE: Serial.print(F("No error")); break;
        case ERR_SYNTAX_LEN: Serial.print(F("Syntax/length error")); break;
        case ERR_RANGE: Serial.print(F("Range error")); break;
        case ERR_POST_HW: Serial.print(F("POST/Hardware fault")); break;
        case ERR_OPEN_LEAD: Serial.print(F("Open lead")); break;
        default: Serial.print(F("Unknown error")); break;
      }
      Serial.print(F("\"\n")); return;
    }
    pushError(ERR_SYNTAX_LEN);                                                // Ukendt kommando
  }
public:
  ScpiInterpreter() : len_(0U), discard_(false), last_was_cr_(false), rx_last_ms_(0UL), err_head_(0U), err_cnt_(0U) { rx_[0] = '\0'; }
  void begin() { Serial.begin(SCPI_BAUDRATE, SERIAL_8N1); len_ = 0U; discard_ = false; last_was_cr_ = false; rx_last_ms_ = millis(); clearErrors(); }
  void setError(ScpiErrorCode c) { pushError(c); }                            // Giver andre moduler mulighed for at melde fejl
  void poll(SignalGenerator& sig, RangeManager& rng, Ads1115Driver& adc, MeasurementEngine& meas,
            CalibrationManager& cal, Ds18b20Driver& tmp, VccMonitor& vcc,
            bool& open_locked, bool& burst_active, bool post_ok, uint32_t now_ms) { // Ikke-blokerende UART-polling
    if (((len_ > 0U) || discard_) && ((now_ms - rx_last_ms_) >= SCPI_RX_TIMEOUT_MS)) { // Ryd uafsluttet linje ved timeout
      len_ = 0U; discard_ = false; last_was_cr_ = false;
    }
    while (Serial.available() > 0) {
      const uint8_t b = static_cast<uint8_t>(Serial.read());
      rx_last_ms_ = now_ms;
      if (b == static_cast<uint8_t>('\r')) {                                  // CR afslutter kommando
        last_was_cr_ = true;
        if (discard_) { discard_ = false; len_ = 0U; pushError(ERR_SYNTAX_LEN); }
        else { rx_[len_] = '\0'; len_ = 0U; execute(rx_, sig, rng, adc, meas, cal, tmp, vcc, open_locked, burst_active, post_ok, now_ms); }
        return;
      }
      if (b == static_cast<uint8_t>('\n')) {                                  // LF afslutter kommando (med mindre del af CRLF)
        if (last_was_cr_) { last_was_cr_ = false; continue; } // Ignorér LF-del af CRLF
        if (discard_) { discard_ = false; len_ = 0U; pushError(ERR_SYNTAX_LEN); }
        else { rx_[len_] = '\0'; len_ = 0U; execute(rx_, sig, rng, adc, meas, cal, tmp, vcc, open_locked, burst_active, post_ok, now_ms); }
        return;
      }
      last_was_cr_ = false;
      // Afvis NUL, kontroltegn (< 0x20 udover TAB) og ikke-ASCII/UTF-8 (>= 0x7F)
      if (((b < 0x20U) && (b != static_cast<uint8_t>('\t'))) || (b >= 0x7FU)) { discard_ = true; continue; }
      if (!discard_) {
        if (len_ < (SCPI_RX_BUF_LEN - 1U)) { rx_[len_++] = static_cast<char>(b); }
        else { discard_ = true; }                                             // Kassér resten af linjen ved buffer-overflow
      }
    }
  }
};

// Del-chunket SSD1306-driver: hver update() sender <= 38 bytes (< 0,85 ms ved 400 kHz I2C)
class DisplayUI {
private:
  bool present_; bool in_backoff_; uint8_t step_; uint8_t sub_; uint8_t i2c_err_;
  uint32_t frame_ms_; uint32_t backoff_ms_; char buf_[24];

  static uint8_t charToGlyph(char c) {                                        // Mapper ASCII-tegn til indeks i INST_FONT_5X7
    if (c == '~') { return 45U; } // Indbygget 5x7 Ω-glyph i PROGMEM
    if (c == 'm') { return 8U; }
    if ((c >= 'a') && (c <= 'z')) { c = static_cast<char>(c - 32); }          // Konvertér små bogstaver til store
    if ((c >= '0') && (c <= '9')) { return static_cast<uint8_t>(9U + (c - '0')); }
    if ((c >= 'A') && (c <= 'Z')) { return static_cast<uint8_t>(19U + (c - 'A')); }
    switch (c) { case '-': return 1U; case '.': return 2U; case '/': return 3U; case ':': return 4U; case '[': return 5U; case ']': return 6U; case '+': return 7U; default: return 0U; }
  }
  static bool sendCmd(uint8_t cmd) {                                          // Sender én kommando-byte (control byte 0x00) til SSD1306
    Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x00U); Wire.write(cmd);
    return (Wire.endTransmission(true) == 0U);
  }
  static bool setCursor(uint8_t page, uint8_t col) {                          // Flytter SSD1306 skriveposition til given side (0..7) og kolonne (0..127)
    Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x00U);
    Wire.write(static_cast<uint8_t>(0xB0U | (page & 0x07U)));
    Wire.write(static_cast<uint8_t>(0x00U | (col & 0x0FU)));
    Wire.write(static_cast<uint8_t>(0x10U | ((col >> 4U) & 0x0FU)));
    return (Wire.endTransmission(true) == 0U);
  }
  static uint8_t stretchNibble(uint8_t n) {                                   // Strækker 4 lodrette pixels til 8 pixels (2x høj skrift)
    return static_cast<uint8_t>(((n & 1U) ? 0x03U : 0U) | ((n & 2U) ? 0x0CU : 0U) | ((n & 4U) ? 0x30U : 0U) | ((n & 8U) ? 0xC0U : 0U));
  }
  static void clearPage(uint8_t p) {                                          // Rydder én hel 128-kolonne display-side med 0x00
    if (!setCursor(p, 0U)) { return; }
    for (uint8_t k = 0U; k < 8U; ++k) {
      Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x40U);
      for (uint8_t i = 0U; i < 16U; ++i) { Wire.write(0x00U); }
      if (Wire.endTransmission(true) != 0U) { return; }
    }
  }
  bool drawLineChunk(uint8_t page, const char* txt, uint8_t sub) {            // Tegner en 1/4 chunk af en almindelig 5x7 tekstlinje
    static const uint8_t START_CH[4] = {0U, 5U, 10U, 15U};
    static const uint8_t CNT_CH[4]   = {5U, 5U, 5U, 6U};
    const uint8_t start_c = START_CH[sub];
    const uint8_t count_c = CNT_CH[sub];
    if (!setCursor(page, static_cast<uint8_t>(start_c * 6U))) { return false; }
    const size_t n = strlen(txt);
    uint8_t idx = start_c;
    // Send i maks. 3-tegns I2C-pakker (18 data-bytes <= 32 B AVR Wire-buffer)
    uint8_t rem = count_c;
    while (rem > 0U) {
      const uint8_t batch = (rem > 3U) ? 3U : rem;
      Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x40U);
      for (uint8_t t = 0U; t < batch; ++t) {
        const uint8_t gi = charToGlyph((idx < n) ? txt[idx] : ' '); ++idx;
        for (uint8_t c = 0U; c < 5U; ++c) { Wire.write(pgm_read_byte(&INST_FONT_5X7[gi][c])); }
        Wire.write(0x00U);
      }
      if ((sub == 3U) && (rem == batch)) { Wire.write(0x00U); Wire.write(0x00U); }
      if (Wire.endTransmission(true) != 0U) { return false; }
      rem = static_cast<uint8_t>(rem - batch);
    }
    return true;
  }
  bool drawLargeHalfChunk(uint8_t page, const char* txt, bool lower, uint8_t sub) { // Tegner øvre eller nedre halvdel af 2x skaleret hovedtal
    static const uint8_t START_CH[4] = {0U, 2U, 5U, 8U};
    static const uint8_t CNT_CH[4]   = {2U, 3U, 3U, 2U};
    static const uint8_t COL_OFF[4]  = {0U, 28U, 64U, 100U};
    if (!setCursor(page, COL_OFF[sub])) { return false; }
    if (sub == 0U) {
      Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x40U);
      for (uint8_t m = 0U; m < 4U; ++m) { Wire.write(0x00U); }
      if (Wire.endTransmission(true) != 0U) { return false; }
    }
    const size_t n = strlen(txt);
    const uint8_t first = START_CH[sub];
    const uint8_t end   = static_cast<uint8_t>(first + CNT_CH[sub]);
    for (uint8_t i = first; i < end; ++i) {
      const uint8_t gi = charToGlyph((i < n) ? txt[i] : ' ');
      Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x40U);
      for (uint8_t c = 0U; c < 5U; ++c) {
        const uint8_t raw = pgm_read_byte(&INST_FONT_5X7[gi][c]);
        const uint8_t st = stretchNibble(lower ? static_cast<uint8_t>(raw >> 4U) : static_cast<uint8_t>(raw & 0x0FU));
        Wire.write(st); Wire.write(st);
      }
      Wire.write(0x00U); Wire.write(0x00U);
      if (Wire.endTransmission(true) != 0U) { return false; }
    }
    if (sub == 3U) {
      Wire.beginTransmission(I2C_ADDR_OLED); Wire.write(0x40U);
      for (uint8_t m = 0U; m < 4U; ++m) { Wire.write(0x00U); }
      if (Wire.endTransmission(true) != 0U) { return false; }
    }
    return true;
  }
  void formatMain(const MeasurementEngine& m) {                               // Formaterer hovedtallet (modstand eller fejltilstand)
    if (m.getStatus() == STATUS_OPEN_LEAD) { strcpy_P(buf_, PSTR(" OPEN LEAD")); return; }
    if (m.getStatus() == STATUS_SETTLING)  { strcpy_P(buf_, PSTR(" SETTLING ")); return; }
    if (m.getStatus() == STATUS_HW_FAULT)  { strcpy_P(buf_, PSTR(" HW FAULT ")); return; }
    const float r = m.getResistanceOhm();
    if (!isfinite(r))       { strcpy_P(buf_, PSTR("   ERR    ")); return; }
    if (fabsf(r) >= 999.9f) { strcpy_P(buf_, PSTR(" OVERFLOW ")); return; }
    // '~' tegnes som ægte 5x7 Ω-glyph; negative værdier < -0,999 Ω vises i Ω så længden aldrig > 10 tegn
    if ((r >= -0.999f) && (r < 2.0f)) { char* p = formatFixed(r * 1000.0f, 6U, 2U, buf_); (void)appendP(p, PSTR(" m~")); }
    else { char* p = formatFixed(r, 6U, 2U, buf_); (void)appendP(p, PSTR(" ~")); }
  }
  void prepareLine(uint8_t step, const RangeManager& rng, const MeasurementEngine& meas,
                   const CalibrationManager& cal, const SignalGenerator& sig, const Ds18b20Driver& tmp) { // Bygger tekststreng for aktuel linje
    switch (step) {
      case 0U: {                                                              // Top-linje: navn og område
        char* p = appendP(buf_, PSTR("AC MILLIOHM  ["));
        *p++ = (rng.getMode() == MODE_AUTO) ? 'A' : 'M';
        *p++ = ':';
        (void)appendP(p, (rng.getActiveRange() == RANGE_LOW) ? PSTR("LOW ]") : PSTR("HIGH]"));
        break;
      }
      case 1U: case 2U: formatMain(meas); break;                              // Stor hovedværdi (side 2 og 3)
      case 3U: {                                                              // Rå ADC-spænding (mV) og temperatur (°C)
        char* p = appendP(buf_, PSTR("V:"));
        p = formatFixed(meas.getFilteredAdcV() * 1000.0f, 6U, 1U, p);
        p = appendP(p, PSTR("mV T:"));
        p = formatFixed(tmp.getTemperatureC(), 4U, 1U, p);
        *p++ = 'C'; *p = '\0';
        break;
      }
      case 4U:                                                                // Statuslinje: fase-offset eller fejlbesked
        if (meas.getStatus() == STATUS_OPEN_LEAD)     { strcpy_P(buf_, PSTR("OPEN LEAD / EXC OFF  ")); }
        else if (meas.getStatus() == STATUS_HW_FAULT) { strcpy_P(buf_, PSTR("POST / I2C HW FAULT  ")); }
        else {
          char* p = appendP(buf_, PSTR("PH:"));
          p = formatUIntRight(sig.getPhaseOffset(), 5U, p);
          (void)appendP(p, PSTR(" 1KHZ LOCKED "));
        }
        break;
      case 5U: strcpy_P(buf_, cal.isValid() ? PSTR("SCPI:115200 [CAL OK] ") : PSTR("SCPI:115200 [DEF CAL]")); break; // Bundlinje
      default: buf_[0] = '\0'; break;
    }
  }
public:
  DisplayUI() : present_(false), in_backoff_(false), step_(0U), sub_(0U), i2c_err_(0U), frame_ms_(0UL), backoff_ms_(0UL) { buf_[0] = '\0'; }
  void begin(bool ok) {                                                       // Initialiserer SSD1306 med charge-pump og rydder skærmen
    present_ = ok; if (!present_) { return; }
    static const uint8_t INIT[] PROGMEM = {0xAEU,0xD5U,0x80U,0xA8U,0x3FU,0xD3U,0x00U,0x40U,0x8DU,0x14U,0x20U,0x02U,0xA1U,0xC8U,0xDAU,0x12U,0x81U,0xCFU,0xD9U,0xF1U,0xDBU,0x40U,0xA4U,0xA6U,0xAFU};
    for (uint8_t i = 0U; i < sizeof(INIT); ++i) { (void)sendCmd(pgm_read_byte(&INIT[i])); }
    for (uint8_t p = 0U; p < 8U; ++p) { clearPage(p); wdt_reset(); }
    step_ = 0U; sub_ = 0U; i2c_err_ = 0U; in_backoff_ = false; frame_ms_ = millis(); backoff_ms_ = 0UL;
  }
  void update(uint32_t now_ms, Ads1115Driver& adc, const RangeManager& rng, const MeasurementEngine& meas,
              const CalibrationManager& cal, const SignalGenerator& sig, const Ds18b20Driver& tmp) { // Sender én del-chunk pr. loop()
    if (!present_) { return; }
    if (in_backoff_) {
      if ((now_ms - backoff_ms_) < 1000UL) { return; }
      in_backoff_ = false;
    }
    if ((step_ == 0U) && (sub_ == 0U)) {
      if ((now_ms - frame_ms_) < OLED_REFRESH_MS) { return; }
      frame_ms_ = now_ms;
    }
    if (sub_ == 0U) { prepareLine(step_, rng, meas, cal, sig, tmp); }
    bool ok = false;
    switch (step_) {
      case 0U: ok = drawLineChunk(0U, buf_, sub_); break;
      case 1U: ok = drawLargeHalfChunk(2U, buf_, false, sub_); break;
      case 2U: ok = drawLargeHalfChunk(3U, buf_, true,  sub_); break;
      case 3U: ok = drawLineChunk(5U, buf_, sub_); break;
      case 4U: ok = drawLineChunk(6U, buf_, sub_); break;
      case 5U: ok = drawLineChunk(7U, buf_, sub_); break;
      default: ok = true; break;
    }
    if (!ok) {
      i2c_err_++;
      if (i2c_err_ >= 3U) { adc.recoverI2cBus(); i2c_err_ = 0U; in_backoff_ = true; backoff_ms_ = now_ms; step_ = 0U; sub_ = 0U; }
      return;
    }
    i2c_err_ = 0U;
    sub_++;
    if (sub_ >= 4U) { sub_ = 0U; step_ = static_cast<uint8_t>((step_ + 1U) % 6U); }
  }
};

// ================================================================================================================================================================================
// SEKTOR 6: GLOBALE STATISKE INSTANSER, SETUP() OG HOVED-LOOP()
// ================================================================================================================================================================================
static SignalGenerator g_sig; static RangeManager g_range; static Ads1115Driver g_adc;
static Ds18b20Driver g_temp; static VccMonitor g_vcc; static CalibrationManager g_cal;
static MeasurementEngine g_meas; static ScpiInterpreter g_scpi; static DisplayUI g_oled;
static uint16_t g_last_hb = 0U; static uint32_t g_last_hb_ms = 0UL;
static bool g_post_ok = false;
static bool g_open_locked = false; static bool g_burst_active = false;
static bool g_adc_fault_reported = false;
static uint32_t g_fault_retry_ms = 0UL; static uint32_t g_burst_start_us = 0UL;

static void runPowerOnSelfTest() {                                            // Power-On Self-Test: I2C, EEPROM, VREF/nulpunkt
  const bool ads_ok = g_adc.pingAddress(I2C_ADDR_ADS1115); wdt_reset();       // Verificér ADS1115 på 0x48
  const bool oled_ok = g_adc.pingAddress(I2C_ADDR_OLED);   wdt_reset();       // Verificér OLED på 0x3C
  (void)g_cal.load(); g_oled.begin(oled_ok); wdt_reset();                     // Indlæs EEPROM-kalibrering og start OLED
  g_sig.begin(g_cal.data().phase_offset);                                     // Start Timer1 DDS
  g_sig.setDcMidpointMode(true);                                              // Tving PWM til 50 % DC (VREF_2V5)
  g_sig.setExcitationEnabled(false); // SW-SAF-028: EXC_EN forbliver LOW under POST
  bool vref_ok = false;
  if (ads_ok) {
    const uint32_t t0 = millis();
    while ((millis() - t0) < 200UL) { wdt_reset(); } // > 6 * tau_out (198 ms) indsvingning
    float v_zero = 0.0f;
    if (g_adc.readSingleForPost(v_zero)) { vref_ok = (fabsf(v_zero) < POST_VREF_MAX_ERR_V); } // Verificér |V_diff| < 10 mV
  }
  g_sig.setDcMidpointMode(false);                                             // Tilbage til sinustabel
  g_post_ok = (ads_ok && vref_ok);
  if (!g_post_ok) {                                                           // Ved fejl: hold eksitation slukket og meld fejl
    g_sig.setExcitationEnabled(false);
    g_meas.setStatus(STATUS_HW_FAULT); g_scpi.setError(ERR_POST_HW);
  } else {
    // SW-SAF-027/028: Armér INT0 FØR EXC_EN tændes (0 ms blindet open-lead vindue)
    EIFR = static_cast<uint8_t>(_BV(INTF0));
    g_hw_fault_latched = 0U;
    g_ignore_fault_isr = 0U;
    g_sig.setExcitationEnabled(true); // SW-SAF-028: Først HIGH efter bestået POST
    g_meas.setStatus(STATUS_SETTLING); g_range.triggerSettling(millis());
  }
}

void setup() {                                                                // Kører én gang ved opstart / reset
  MCUSR = 0U; wdt_disable();                                                  // Ryd reset-årsagsregister og deaktivér WDT midlertidigt
  // SW-SAF-028: Sæt EXC_EN (D5) som udgang LOW som noget af det allerførste i setup()
  pinMode(PIN_EXC_EN, OUTPUT);
  digitalWrite(PIN_EXC_EN, LOW);
  pinMode(PIN_FAULT_N, INPUT); // Aktiv lav FAULT_N med ekstern 10 kΩ pull-up (R_cl_pu)
  g_ignore_fault_isr = 1U;
  g_hw_fault_latched = 0U;

  // SW-SAF-027: Konfigurér INT0 (D2) før POST så INT0 er aktiv i det øjeblik EXC_EN tændes
  EICRA = static_cast<uint8_t>((EICRA & 0xFCU) | _BV(ISC01));                 // Trigger INT0 på faldende flanke
  EIFR  = static_cast<uint8_t>(_BV(INTF0));                                   // Ryd eventuelt gammelt interrupt-flag
  EIMSK |= static_cast<uint8_t>(_BV(INT0));                                   // Aktivér INT0

  // SW-SAF-019 / ADR-009: Aktivér WDT (2 s) før POST så evt. I2C-låsning under boot genstartes
  wdt_enable(WDTO_2S);

  g_scpi.begin(); g_range.begin(); g_adc.begin(); g_temp.begin(); g_vcc.begin(); // Initialisér alle drivere
  runPowerOnSelfTest();                                                       // Udfør POST

  g_last_hb = g_sig.getHeartbeat(); g_last_hb_ms = millis();                  // Start heartbeat-overvågning
  wdt_reset();
}

void loop() {                                                                 // Ikke-blokerende kooperativ hovedløkke
  const uint32_t now_ms = millis();                                           // Tag fælles tidsstempel for denne iteration
  g_scpi.poll(g_sig, g_range, g_adc, g_meas, g_cal, g_temp, g_vcc, g_open_locked, g_burst_active, g_post_ok, now_ms); // Håndtér SCPI-inddata

  // SW-SAF-027: Koldskift af relæ K1 (8 ms) og øjeblikkelig open-lead beskyttelse uden 250 ms blindt vindue
  if (g_post_ok) {
    bool switch_done = false;
    const bool switching_now = g_range.isRelaySwitching(now_ms, switch_done);
    if (switch_done && !g_open_locked) {
      g_sig.setExcitationEnabled(true); // INT0 er allerede genarméret inde i isRelaySwitching()
    }
    (void)g_range.isSettling(now_ms);
    if (!g_open_locked && !switching_now && ((g_hw_fault_latched != 0U) || (digitalRead(PIN_FAULT_N) == LOW))) {
      g_sig.setExcitationEnabled(false);
      g_range.forceSafeHighIfAuto(now_ms); // Safe-start i RANGE_HIGH (0,25 mA) ved genforbindelse
      g_open_locked = true; g_burst_active = false; g_fault_retry_ms = now_ms;
      g_meas.resetFilter(); g_meas.setStatus(STATUS_OPEN_LEAD); g_scpi.setError(ERR_OPEN_LEAD);
    } else if (g_open_locked) {
      if (!g_burst_active) {
        if (!switching_now && ((now_ms - g_fault_retry_ms) >= FAULT_RETRY_MS)) {
          EIFR = static_cast<uint8_t>(_BV(INTF0));
          g_hw_fault_latched = 0U; g_ignore_fault_isr = 0U;
          g_sig.setExcitationEnabled(true);
          g_burst_active = true; g_burst_start_us = micros();
        }
      } else {
        if ((g_hw_fault_latched != 0U) || (digitalRead(PIN_FAULT_N) == LOW)) {
          g_sig.setExcitationEnabled(false);
          g_burst_active = false; g_fault_retry_ms = now_ms; g_hw_fault_latched = 1U;
        } else if ((micros() - g_burst_start_us) >= FAULT_BURST_US) {
          // Prober genforbundet -> frigiv måling med 250 ms STATUS_SETTLING (INT0 forbliver aktiv!)
          g_open_locked = false; g_burst_active = false;
          g_range.triggerSettling(now_ms); g_meas.resetFilter();
          g_meas.setStatus(STATUS_SETTLING); g_adc.setPga(PGA_2_048V);
        }
      }
    }
  }

  // Under aktiv 4 ms testburst undertrykkes DS18B20 og OLED I/O så bursten aldrig overstiger 5 ms
  if (!g_burst_active) {
    g_temp.update(now_ms);
    g_vcc.update(now_ms);
  }

  float raw_v = 0.0f; AdsPga pga_used = PGA_2_048V; bool pga_changed = false; bool saturated = false;
  if (!g_burst_active && g_adc.pollConversion(now_ms, raw_v, pga_used, pga_changed, saturated)) { // Når en ny ADC-måling er klar
    g_adc_fault_reported = false;
    if (!g_post_ok) { g_meas.setStatus(STATUS_HW_FAULT); }
    else if (g_open_locked) { g_meas.setStatus(STATUS_OPEN_LEAD); }
    else if (g_range.isSettling(now_ms)) { g_meas.setStatus(STATUS_SETTLING); }
    else if (pga_changed) {
      // Øjeblikkeligt RANGE_LOW -> RANGE_HIGH skift ved PGA-mætning eller |V_adc| > 1,48 V (sparer 70-140 ms)
      if ((g_range.getActiveRange() == RANGE_LOW) && ((fabsf(raw_v) > RANGE_UP_ADC_V) || (saturated && (pga_used != PGA_0_256V)))) {
        if (g_range.evaluateAutoRange(999.0f, fabsf(raw_v), now_ms)) {
          g_meas.resetFilter(); g_meas.setStatus(STATUS_SETTLING); g_adc.setPga(PGA_2_048V);
        }
      }
    } else {
      g_meas.processSample(raw_v, g_range.getActiveRange(), pga_used, g_cal.data(), g_temp.getTemperatureC(), g_vcc.getVccV(), now_ms);
      if (g_meas.getStatus() == STATUS_OPEN_LEAD) { g_scpi.setError(ERR_OPEN_LEAD); }
      else if (g_range.evaluateAutoRange(g_meas.getResistanceOhm(), fabsf(raw_v), now_ms)) {
        g_meas.resetFilter(); g_meas.setStatus(STATUS_SETTLING); g_adc.setPga(PGA_2_048V);
      }
    }
  } else if (g_adc.hasBusFault()) {
    g_meas.setStatus(STATUS_HW_FAULT);
    if (!g_adc_fault_reported) { g_scpi.setError(ERR_POST_HW); g_adc_fault_reported = true; }
  }

  if (!g_burst_active) {
    g_oled.update(now_ms, g_adc, g_range, g_meas, g_cal, g_sig, g_temp);
  }
  if ((now_ms - g_last_hb_ms) >= 50UL) {                                      // Nulstil kun WDT hvis Timer1 ISR kører (heartbeat ændrer sig)
    const uint16_t hb = g_sig.getHeartbeat();
    if (hb != g_last_hb) { g_last_hb = hb; g_last_hb_ms = now_ms; wdt_reset(); }
  }
}
