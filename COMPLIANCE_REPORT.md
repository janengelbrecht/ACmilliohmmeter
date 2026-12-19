# COMPLIANCE_REPORT – Fase 7: Endelig verifikation og produktionsfiler

Genereret: 2026-12-19 13:02 af `verify_full_design.py` (KiCad 10, kicad-cli)  
Projekt: `AC_Milliohmmeter` – præcisions AC-milliohmmeter / batteritester (Arduino Nano)  
Køretid: 12 s  
Samlet resultat: **PASS** – 42 krav: 32 PASS, 10 MANUEL (kræver test/procedure), 0 FAIL

## Nøgletal

| Kontrol | Resultat |
|---|---|
| ERC (fejl / advarsler) | 0 / 0 |
| DRC (overtrædelser / uforbundne / paritet) | 0 / 0 / 0 |
| Mindste afstand system ↔ PC-side (HW-SAF-009) | 4,16 mm (krav ≥ 4,0 mm) |
| Pad-til-pad over U6 (EMC-SAF-031) | 6,02 mm (krav ≥ 4,0 mm) |
| Støjnet ↔ SENSE-spor | 20,03 mm (mål ≥ 3,0 mm) |
| Sporbredder under netklasse | 0 |
| Kortmål | 200,0 × 120,0 mm, 2 lag |

## Krav-check-matrix

Status: **PASS** = verificeret af designdata/geometri/beregning; **MANUEL** = kræver måling, mekanik eller procedure (de designforudsætninger, der kan kontrolleres, er tjekket); **FAIL** = ikke opfyldt.

| Krav-ID | Krav (kravspecifikation.md) | Metode | Status | Detalje |
|---|---|---|---|---|
| HW-FUN-001 | Instrumentet skal forsynes fra én 1S Li-Ion celle (BAT1, 3,7 V nominelt, 3,0–4,2 V … | Topologi (padnet i print) | **PASS** | BAT1 (1S Li-Ion 18650 (>= 2000 mAh)) → MOD4 B+/B−; footprint BatteryHolder_MPD_BH-18650-PC |
| HW-PER-001B | Batterilevetiden skal være >= 8 timers kontinuerlig drift ved typisk strømforbrug (~85 … | Beregning | **MANUEL** | Beregnet 9,2 h (2000 mAh · 90 %, I_bat = 7,2 V · 85 mA / 0,85 / 3,7 V = 195 mA) ≥ 8 h. Kræver test: kontinuerlig driftstid |
| HW-SAF-002 | Batteriet skal beskyttes og oplades via MOD4 (TP4056 USB-C med DW01A BMS) med tydelig … | Topologi (padnet i print) | **MANUEL** | Batteriet går kun via MOD4 (TP4056 USB-C + DW01A modul); OUT+ → SW1, OUT− → GND_SYS. Kræver test: lade-/færdig-LED sidder på modulet |
| HW-FUN-003 | Batterispændingen skal føres gennem en afbryder (SW1, SPST) til en step-up-konverter … | Topologi (padnet i print) | **MANUEL** | MOD4 → SW1 → MOD5 (MT3608 step-up, justeret til 7,20 V). Kræver test: MT3608 justeres til 7,20 V før montering |
| HW-PER-004 | Step-up-konverterens udgang (V_RAW_7V2) skal føres gennem et LC-støjfilter (L1 = 47 … | Topologi + beregning | **MANUEL** | LC f0 = 7,341 kHz, teoretisk 89 dB ved 1,2 MHz (> 40 dB); R_damp 1,5 Ω i serie med C_LC; VR1 = L7805CV; D6 = P6KE6,8A (THT-erstatning for SMBJ5,0A) over VCC_5V. Kræver test: PSRR/rippel < 5 mVpp på VCC_5V |
| HW-PER-005 | Ved fuld systemlast (~85 mA) må effekttabet i VR1 ikke overstige 0,20 W (beregnet: … | Beregning | **PASS** | P_VR1 = (7,2 − 5,0) V · 85 mA = 0,187 W ≤ 0,20 W (TO-220 uden køleplade) |
| HW-FUN-006 | Systemet skal etablere en lavimpedant virtuel jord (VREF_2V5 = 2,500 V) ved hjælp af … | Topologi (padnet i print) | **PASS** | VR2 (LM4040AIZ-2,5) katode → VREF_RAW, afkoblet 100 nF + 10 µF; U4B følger (U4,5 +IN, U4,6 = U4,7) |
| HW-PER-007 | Bias-strømmen gennem VR2 skal sættes med R23 = 2,2 kΩ (1 %) til ca | Beregning | **PASS** | I_VR2 = (5,0 − 2,5) V / 2,2 kΩ = 1,136 mA (krav ca. 1,14 mA, område 0,1–15 mA) |
| HW-SAF-008 | SCPI-kommunikationslinjerne (UART TX/RX fra MOD1 D1/D0) skal isoleres galvanisk med U6 … | Topologi (padnet i print) | **PASS** | U6 (ADuM1201ARZ på SOP8→DIP8-adapter): ben 2 VOA → D0/RX, ben 3 VIB ← D1/TX, ben 6 VOB → PC-RXD, ben 7 VIA ← PC-TXD; 2500 Vrms jf. ADuM1201-datablad |
| HW-SAF-009 | PC-siden af U6 (VCC_USB_PC, GND_USB_PC) skal udelukkende forsynes fra MOD6 … | Topologi + geometri (inkl. fyldte zoner) | **PASS** | PC-side-net berører kun MOD6, C27 og U6,5–8; ingen fælles net med GND_SYS/VCC_5V; mindste kobberafstand system ↔ PC-side 4,16 mm ≥ 4,0 mm |
| HW-INT-010 | Arduino Nanos indbyggede USB-port må ikke anvendes til SCPI under måling på … | Procedure | **MANUEL** | Brugsanvisning: Nano-USB kun til programmering med frakoblet batteri (ikke verificerbart i layout) |
| HW-FUN-011 | Eksitationssignalet skal genereres fra MOD1 D9 (31,25 kHz PWM) gennem et 2.-ordens … | Topologi (padnet i print) | **PASS** | D9 → R1 → R2 → U1A (+IN), C16 tilbagekobling fra udgang, C12 til VREF_2V5 (unity-gain Sallen-Key) |
| HW-PER-012 | Lavpasfilterets knækfrekvens skal være 1591,5 Hz, dæmpe 31,25 kHz bærebølgen med > 50 … | Beregning (2.-ordens Sallen-Key) | **PASS** | f0 = 1591,5 Hz (krav 1591,5 Hz), Q = 0,50, dæmpning ved 31,25 kHz = 51,7 dB (krav > 50 dB) |
| HW-PER-013 | Test-sinussen over måleobjektet (DUT) skal ved 1,000 kHz (nominelt 976,56 Hz fra … | Beregning | **PASS** | V_dut,peak = 25 mA · 2 Ω · √2 = 0,0707 Vp (RANGE_LOW), 0,25 mA · 200 Ω · √2 = 0,0707 Vp (RANGE_HIGH) ≤ 0,100 Vp |
| HW-FUN-014 | U1 (både U1A og U1B, samme DIP-8-kapsel) skal være en højstrøms rail-to-rail THT … | Topologi (padnet i print) | **MANUEL** | U1 = TS922IN (begge halvdele); R7–R10 10,0 kΩ 0,1 % ≤ 15 ppm/°C; R_comp 10 Ω (U1,7 → K1.COM, R10 fra SHUNT_COM); C_fb 15 pF C0G U1,7–U1,6; snubber 100 Ω + 100 nF. Kræver test: fasemargin > 45° og compliance ≥ 1,56 Vp (måling) |
| HW-FUN-015 | Områdeskift skal udføres med 5 V SIL reed-relæ K1, 1 Form C (Standex-Meder … | Topologi (padnet i print) | **PASS** | K1 (Standex-Meder SIL05-1C72-71D (5 V, Form C)): 5 = COIL+ ← D4, 3 = COIL−, 7 = COM, 2 = NC → R11, 1 = NO → R12; D5 (1N4148) friløb |
| HW-PER-016 | Ved K1 = NC (D4 LOW, lavt område 0,01 mΩ – 2,0 Ω) skal R11 = 20,0 Ω (0,1 %, 0,5 W) … | Beregning | **PASS** | I = 0,500 V / 20 Ω = 25,0 mA RMS (I_peak = 35,36 mA); R11 = 20,0 Ω 0,1 % 0,5 W |
| HW-PER-017 | Ved K1 = NO (D4 HIGH, højt område 2,0 Ω – 200 Ω) skal R12 = 2,00 kΩ (0,1 %) give en … | Beregning | **PASS** | I = 0,500 V / 2 kΩ = 0,250 mA RMS; R12 = 2,00 kΩ 0,1 % |
| HW-SAF-018 | Under alle driftstilstande, inklusive åbne måleprober (open lead), må spændingen over … | Afledt af HW-SAF-018B | **MANUEL** | Realiseres af open-lead-kredsen (HW-SAF-018B: MANUEL). Kræver test: open-lead-måling på J1 (≤ 0,100 Vp efter ≤ 10 ms) |
| HW-SAF-018B | Open-lead-beskyttelsen skal bestå af vindueskomparator U8 (LM393), som via R45 (10 kΩ) … | Topologi + beregning | **MANUEL** | TH_HI = 3,399 V, TH_LO = 1,601 V (vindue ±0,90 V > normal 0,66 Vp); U8 (LM393N) fællesudgang FAULT_N → Q3 → EXC_OFF → U9.B. Kræver test: responstid < 1 ms (LM393 + BC337 + 74HC4053: µs-område) |
| HW-INT-019 | Tilslutningsstik J1 skal være et 4-polet Kelvin-stik (FORCE+, SENSE+, SENSE-, FORCE-) … | Topologi + silketryk | **PASS** | J1 (4-polet Kelvin-klemme 5,08 mm): 1 FORCE+, 2 SENSE+, 3 SENSE−, 4 FORCE−; silketryk F+, S+, S-, F- |
| HW-SAF-020 | Alle fire Kelvin-linjer skal AC-kobles via polypropylen MKP filmkondensatorer (100 V): … | Topologi (padnet i print) | **PASS** | C1/C2 = 22 µF / 100 V MKP, C3/C4 = 4,7 µF / 100 V MKP (MKP); 1 MΩ bias C1,2/C2,2 → VREF_2V5 (DC-last 36 µA ved 36 V); C2-instrumentside → R48 → GND_SYS |
| HW-PER-021 | Ved 1 kHz skal reaktansen i C3/C4 være ca | Beregning | **PASS** | Xc(C3/C4, 1 kHz) = 33,86 Ω; amplitudetab mod R5 = 100 kΩ: 0,00001 % (< 0,03 %); Xc(C1/C2, 976,56 Hz) = 7,41 Ω |
| HW-SAF-022 | Efter C3 og C4 skal indsættes seriemodstande R3, R4 (220 Ω, 1 %, 0,5 W) og dobbelte … | Topologi + beregning | **PASS** | R3/R4 = 220 Ω 1 % 0,5 W; D1–D4 = 1N5819 mod VCC_5V/GND_SYS; I_peak = (36 − 5) V / 220 Ω = 140,9 mA, τ = 1,03 ms |
| HW-SAF-022B | FORCE-siden skal beskyttes med R47/R48 (4,7 Ω, 1 W pulsbestandig) i serie med C1/C2 og … | Topologi + beregning | **PASS** | R47/R48 = 4,7 Ω 1 W pulsbestandig; D11/D12 = 1N4007; V_CLAMP: C30 470 µF via R43 47 Ω, D13 P6KE6,8A. Peak ≈ (36 − 5 − 0,9) V / 9,4 Ω = 3,20 A, τ = 0,10 ms, ΔV_CLAMP = 0,84 V |
| HW-FUN-023 | R5 og R6 (100 kΩ, 1 %) skal fastholde DC-arbejdspunktet på forstærkerindgangene ved … | Topologi (padnet i print) | **PASS** | R5/R6 = 100 kΩ 1 % fra AMP_IN± til VREF_2V5 |
| HW-ENV-024 | Op-amps U2–U4 skal være THT DIP-8 MCP6022-I/P (GBW = 10 MHz, indgangsstøj = 8,7 … | BOM + footprint | **PASS** | U2–U4 = MCP6022-I/P i DIP-8_W7,62mm; U1 = TS922IN (begge halvdele) |
| HW-FUN-025 | Trin 1 (U2A, U3A, U2B) skal opbygges som en symmetrisk 3-op-amp … | Topologi + beregning | **PASS** | 3-op-amp INA (U2A, U3A, U2B), Gain_1 = (1 + 2·10 kΩ/1 kΩ) · R15B/R15 = 21,0 V/V; C_emi 100 pF C0G |
| HW-FUN-026 | Trin 2 (U3B) skal AC-kobles via C13 (100 nF film/C0G), DC-biases med 100 kΩ … | Topologi + beregning | **PASS** | C13 AC-kobling, R_bias 100 kΩ fra U3,5 til VREF; Gain_2 = 1 + R19/R19B = 1,50 V/V, Gain_total = 31,5×; C14 = 100 pF C0G |
| HW-FUN-027 | U4A (MCP6022 med R20, R21 = 10,0 kΩ 0,1 %, U4,3 (+IN_A) på VREF_2V5) skal frembringe … | Topologi + beregning | **PASS** | U4A inverterende, forstærkning −R21/R20 = −1,00 omkring VREF_2V5 |
| HW-FUN-028 | Analog multiplexer U5 (74HC4053N, DIP-16) skal styres på pin 11 (A) fra MOD1 D10/OC1B … | Topologi (padnet i print) | **PASS** | U5 (74HC4053N): A (11) ← D10/OC1B via R24 1,0 kΩ; C/B (9/10) på GND_SYS; Y0/Y1/Z0/Z1 på VREF_2V5 |
| HW-PER-029 | Udgangen fra U5 (pin 14) skal lavpasfiltreres via R22 (10 kΩ, 1 %) og C15 (3,3 µF / 50 … | Topologi + beregning | **PASS** | R22 10 kΩ + C15 3,3 µF / 50 V film → fc = 4,82 Hz |
| HW-PER-030 | Demoduleret DC-signal skal føres til MOD2 (ADS1115, I2C-adresse 0x48, ADDR=GND) i … | Topologi (padnet i print) | **MANUEL** | MOD2 (ADS1115 modul (0x48)): AIN0 = ADC_SIG_IN, AIN1 = VREF_2V5 (100 nF til GND), ADDR = GND (0x48); VREF_2V5 også på Nano A0 til driftkompensation. Kræver test: nøjagtighed ±(0,05 % + 3 counts) efter CAL:VAL |
| HW-ENV-035 | Kun Through-Hole (THT) og moduler (undtagen U6 på adapterkort). | Padtyper i print | **PASS** | Alle 354 pads er thru_hole/np_thru_hole; U6 er en DIP-8-adapter (SOP8 → DIP8) |
| HW-ENV-035B | Arbejdstemperatur 0–40 °C, indkapsling IP40, ESD ±8 kV kontakt på J1 (IEC 61000-4-2 … | Topologi + procedure | **MANUEL** | ESD: D7–D10 (P6KE43CA, bidirektionel, standoff 36,8 V > 36 V) fra hver J1-linje til GND_SYS: ja. Kræver test: 0–40 °C, IP40-kabinet, ±8 kV kontakt (IEC 61000-4-2) |
| HW-FUN-037 | Temperatursensor U7 (DS18B20) skal tilsluttes MOD1 D3 med 4,7 kΩ pull-up modstand til … | Topologi (padnet i print) | **PASS** | U7 (DS18B20) DQ → D3 med 4,7 kΩ pull-up til VCC_5V |
| HW-FUN-038 | U9 (74HC4053N, DIP-16, afkoblet med C29) skal have Y-kanalen i serie med R7 (Y0 = … | Topologi (padnet i print) | **PASS** | U9 (74HC4053N): Y0 (2) = LPF_OUT, Y1 (1) = VREF, Y (15) → R7; Z0/Z1 (5/3) = VREF, Z (4) → R9; B (10) = EXC_OFF; FAULT_N → D2 (INT0); D5 → D14 → Q3-basis; C29 afkobling |
| EMC-SAF-031 | Mindst 4,0 mm krybe-/luftafstand under U6 (ADuM1201). | Geometri (print) | **PASS** | Keepout-spalte 5,02 mm bred, 0 spor/vias/fyld i eller over spalten; pad-til-pad over U6 (ben 1–4 ↔ 5–8) 6,02 mm ≥ 4,0 mm |
| EMC-PER-032 | FORCE+/SENSE+ (og FORCE-/SENSE-) samles først i klemmen (J1). | Topologi + geometri | **PASS** | FORCE+/SENSE+ og FORCE−/SENSE− er separate net, der først mødes i J1 (SENSE-ben: C3,1, C4,1, D8,1, D9,1, J1,2, J1,3); mindste kobberafstand F ↔ S: 0,79 / 0,79 mm |
| EMC-PER-033 | VREF_2V5 føres i stjernetopologi fra U4,7 med 100 nF afkobling. | Geometri (sporgraf) + topologi | **PASS** | VREF_2V5: 10 grene ud fra U4,7 (10 delkredsløb, grene mødes kun inden for 3 mm af U4,7), 0 spor < 0,5 mm; 100 nF afkobling (C21) VREF_2V5–GND_SYS: ja; støjnet (D9, I2C, D10, MUX) ↔ SENSE ≥ 20,03 mm (mål 3,0 mm) |
| EMC-PER-034 | C5–C8, C9_U5, C10_U6, C11_ISO, C28 og C29 (100 nF / 50 V X7R) maks | Geometri (center-center, kondensatorpad → Vplus-ben) | **PASS** | mm: C5→U1,8 3,59, C6→U2,8 4,58, C7→U3,8 4,58, C8→U4,8 4,02, C25→U5,16 4,58, C26→U6,1 3,52, C27→U6,8 4,29, C28→U8,8 4,58, C21→MOD2,8 4,02, C29→U9,16 4,02 |
| QMS-HW-036 | KiCad 10-projekt med 0 ERC/DRC-fejl og komplet BOM. | kicad-cli ERC/DRC + BOM | **PASS** | ERC: 0 fejl, 0 advarsler (+ 3 dokumenterede undtagelser, ERC_TEST_REPORT.md); DRC: 0 overtrædelser, 0 uforbundne, 0 paritetsfejl; BOM: 118 komponenter (print = plan: ja), 118 footprints fundet i KiCad 10-standardbiblioteket |

## Netklasser og sporbredder (Fase 6)

| Klasse | Sporbredde | Frigang |
|---|---|---|
| Default | 0,25 mm | 0,20 mm |
| Force | 0,50 mm | 0,25 mm |
| I2C | 0,25 mm | 0,20 mm |
| Isoleret_PC | 0,50 mm | 0,25 mm |
| Kelvin_HV | 0,50 mm | 0,60 mm |
| Power | 0,80 mm | 0,20 mm |
| Sense | 0,30 mm | 0,30 mm |
| UART | 0,25 mm | 0,20 mm |
| VREF_2V5 | 0,50 mm | 0,20 mm |

## Produktionsfiler

| Fil | Størrelse |
|---|---|
| `produktion/gerber/AC_Milliohmmeter-B_Mask.gbs` | 14,9 kB |
| `produktion/gerber/AC_Milliohmmeter-B_Silkscreen.gbo` | 14,9 kB |
| `produktion/gerber/AC_Milliohmmeter-Edge_Cuts.gm1` | 0,6 kB |
| `produktion/gerber/AC_Milliohmmeter-F_Mask.gts` | 14,9 kB |
| `produktion/gerber/AC_Milliohmmeter-F_Silkscreen.gto` | 259,0 kB |
| `produktion/gerber/AC_Milliohmmeter-NPTH-drl_map.pdf` | 11,7 kB |
| `produktion/gerber/AC_Milliohmmeter-NPTH.drl` | 0,4 kB |
| `produktion/gerber/AC_Milliohmmeter-PTH-drl_map.pdf` | 30,4 kB |
| `produktion/gerber/AC_Milliohmmeter-PTH.drl` | 10,4 kB |
| `produktion/gerber/AC_Milliohmmeter-bottom_layer.gbl` | 587,8 kB |
| `produktion/gerber/AC_Milliohmmeter-job.gbrjob` | 2,6 kB |
| `produktion/gerber/AC_Milliohmmeter-top_layer.gtl` | 441,2 kB |
| `produktion/AC_Milliohmmeter_skematik.pdf` | 410,8 kB |
| `produktion/AC_Milliohmmeter_print.pdf` | 885,2 kB |
| `produktion/AC_Milliohmmeter_BOM.csv` | 4,4 kB |
| `produktion/AC_Milliohmmeter_gerber_bor.zip` | 301,2 kB |

Borehuller (Excellon): Ø0,40 mm × 258, Ø0,70 mm × 5, Ø0,75 mm × 9, Ø0,80 mm × 229, Ø1,00 mm × 56, Ø1,10 mm × 15, Ø1,20 mm × 20, Ø1,30 mm × 6, Ø1,40 mm × 4, Ø1,50 mm × 2, Ø1,57 mm × 2, Ø3,20 mm × 6 – i alt 612.

## Producentkapabilitet (typisk lavpris 2-lags FR-4)

| Parameter | Design | Typisk minimum | OK |
|---|---|---|---|
| Mindste sporbredde | 0,25 mm | 0,127 mm | ja |
| Mindste frigang | 0,20 mm | 0,127 mm | ja |
| Mindste bor | 0,40 mm | 0,30 mm | ja |
| Mindste via-ring | 0,20 mm | 0,13 mm | ja |

## Guide: bestilling hos PCB-producent

1. Upload `produktion/AC_Milliohmmeter_gerber_bor.zip` (Gerber RS-274X med X2-attributter + Excellon i mm, PTH og NPTH hver for sig) hos producenten (f.eks. JLCPCB, PCBWay, Aisler eller Eurocircuits).
2. Vælg: 2 lag, FR-4, 1,6 mm tykkelse, 1 oz (35 µm) kobber, HASL blyfri eller ENIG, grøn loddestop, hvidt silketryk. Kortmål 200,0 × 120,0 mm (store kort over 100 × 100 mm koster mere hos lavprisproducenter).
3. Kontrollér producentens Gerber-fremviser: kobber på begge sider, U6-isolationsspalten uden kobber, GND-plan på bunden og ingen kobber mellem system- og PC-side.
4. Stykliste: `produktion/AC_Milliohmmeter_BOM.csv` (alle THT, ingen pick-and-place-fil nødvendig).
5. Før montering: justér MOD5 (MT3608) til 7,20 V uden last (HW-FUN-003), og montér U6 på SOP8 → DIP8-adapter.
6. MANUEL-krav i matricen eftervises ved første prototypetest (batterilevetid, PSRR, open-lead-respons, fasemargin, nøjagtighed efter CAL:VAL, temperatur/IP40/ESD).
