# KRAVSSPECIFIKATION (SRS / HRS)
## Præcisions AC Milliohmmeter / Batteri-Impedanstester (0,01 mΩ – 200 Ω)

> **Status:** `BENCHMARK-UDGAVE + FULD ADR` · `MAKS. 0,1 Vp VED 1 kHz` · `FASE 1-VERIFICERET`  
> **Dokument-ID:** `SRS-ACMO-36V-2026-V2.5`  
> **Arkitektur:** 5 V THT Analog Lock-In · Galvanisk Isoleret SCPI · 36 V DC  
> **Udgivelsesdato:** 2026-12-19

| Metadatafelt | Værdi |
| :--- | :--- |
| **Projekt** | Præcisions AC Milliohmmeter / Batteri-Impedanstester |
| **Måleområde** | `0,01 mΩ` (10 µΩ) – `200 Ω` |
| **Dokument-ID** | `SRS-ACMO-36V-2026-V2.5` |
| **Hardware-platform** | KiCad 10 (Through-Hole + moduler, U6 på adapterkort) |
| **Firmware-platform** | C++ i Arduino IDE (ATmega328P, Arduino Nano V3) |
| **Arkitektur** | 5 V THT analog lock-in, galvanisk isoleret SCPI, op til 36 V DC |
| **Status** | Benchmark-udgave + fuld ADR (Fase 1-verificeret) |

---

## Indholdsfortegnelse

1. [Indledning, formål og omfang](#1-indledning-formål-og-omfang)
   - [1.1 Ændringslog (V2.0 – V2.5)](#11-ændringslog-v20--v25)
   - [1.2 Standarder og lovgivningsmæssige rammer](#12-standarder-og-lovgivningsmæssige-rammer)
   - [1.3 Kravnummereringskonvention](#13-kravnummereringskonvention)
   - [1.4 Systemarkitektur (Blokdiagram)](#14-systemarkitektur-blokdiagram)
2. [Hardwarekrav (KiCad 10 diagram og PCB-layout)](#2-hardwarekrav-kicad-10-diagram-og-pcb-layout)
   - [2.1 Strømforsyning, batteristyring og virtuel jord (Blok 1)](#21-strømforsyning-batteristyring-og-virtuel-jord-blok-1)
   - [2.2 Galvanisk isoleret SCPI-kommunikation (Blok 2)](#22-galvanisk-isoleret-scpi-kommunikation-blok-2)
   - [2.3 1 kHz eksitationsgenerator og Howland strømpumpe (Blok 3)](#23-1-khz-eksitationsgenerator-og-howland-strømpumpe-blok-3)
   - [2.4 36 V DC indgangsbeskyttelse og 4-leder Kelvin-indgang (Blok 4)](#24-36-v-dc-indgangsbeskyttelse-og-4-leder-kelvin-indgang-blok-4)
   - [2.5 Instrumentationsforstærker, analog lock-in og ADC (Blok 5)](#25-instrumentationsforstærker-analog-lock-in-og-adc-blok-5)
   - [2.6 PCB-layout, EMC-, miljø- og KiCad 10-krav](#26-pcb-layout-emc--miljø--og-kicad-10-krav)
3. [Softwarekrav (Firmware i Arduino IDE)](#3-softwarekrav-firmware-i-arduino-ide)
   - [3.1 Arkitektur og kvalitetsprincipper](#31-arkitektur-og-kvalitetsprincipper)
   - [3.2 Modul 1: SignalGen](#32-modul-1-signalgen-synkron-dds-sinus-og-lock-in-reference)
   - [3.3 Modul 2: RangeMgr](#33-modul-2-rangemgr-områdevælger-og-hysterese)
   - [3.4 Modul 3: AdcDriver](#34-modul-3-adcdriver-ads1115-i2c-driver-og-dynamisk-pga)
   - [3.5 Modul 4: MeasurementCore](#35-modul-4-measurementcore-dsp-filtrering-og-modstandsberegning)
   - [3.6 Modul 5: CalibrationMgr](#36-modul-5-calibrationmgr-eeprom-og-dataintegritet)
   - [3.7 Modul 6: ScpiParser](#37-modul-6-scpiparser-ieee-4882--scpi-fjernstyring)
   - [3.8 Modul 7: DisplayUI](#38-modul-7-displayui-ssd1306-oled)
4. [Test-, verifikations- og kvalitetskrav](#4-test--verifikations--og-kvalitetskrav-designprocessen)
   - [4.1 Hardware modultests](#41-hardware-modultests)
   - [4.2 Software modultests](#42-software-modultests)
   - [4.3 Integrationstests](#43-integrationstests)
5. [Architecture Decision Record (ADR) – Sporbarhedsmatrix](#5-architecture-decision-record-adr--sporbarhedsmatrix)

---

## 1. Indledning, formål og omfang

Dette dokument udgør det **eneste og bindende grundlag** for konstruktion af hardware (skematik og PCB-layout i **KiCad 10**) samt embedded firmware (**C++ i Arduino IDE**) for et **4-leder (Kelvin) præcisions AC milliohmmeter** til måling af indre modstand (**ESR/IR**) i batterier op til **36 V DC** samt lavohmige komponenter fra **0,01 mΩ (10 µΩ)** til **200 Ω**.

### 1.1 Ændringslog (V2.0 – V2.5)

<details open>
<summary><strong>Version 2.5 (Arkitekturanalyse Fase 1, 2026-12-19)</strong></summary>

- **`HW-FUN-014` / `HW-ENV-024`:** `U1` (begge halvdele) = **TS922IN**, da `U1A` og `U1B` er samme DIP-8-kapsel. `R_comp = 10 Ω` inde i feedbacksløjfen (`R10` fra `SHUNT_COM`); rev. 2.4 gav kun `11,9 mA` teststrøm.
- **`HW-FUN-015`:** `K1` = **Standex-Meder SIL05-1C72-71D** (1 Form C). `HE3621A0510` er 1 Form A uden NC-kontakt. Kontaktmodstand `<= 150 mΩ` (kalibreres ved `CAL:VAL`).
- **`HW-SAF-018B`:** Omskrevet – open-lead eksitationsafbryder (**LM393** `±0,90 V`, aktiv-lav `FAULT_N`, `Q3`, **74HC4053N** `U9`). Ny `HW-FUN-038`. Rev. 2.4's kreds kunne ikke udløse.
- **`HW-SAF-020` / `HW-PER-021`:** `C1/C2 = 22 µF` (Howland-compliance `1,56 Vp` i stedet for `2,82 Vp`); `C2`'s instrumentside til `GND_SYS` via `R48`.
- **`HW-SAF-022B` (Ny):** FORCE-side surgebeskyttelse (`R47/R48`, `1N4007`, `V_CLAMP`).
- **`HW-FUN-026`:** `C14 = 100 pF` (`10 nF` gav `13,7 %` gain-tab ved `976,6 Hz`).
- **`HW-FUN-027`:** `U4A +IN_A` forbundet til `VREF_2V5` (var flydende).
- **`HW-PER-004`:** `D6 = P6KE6.8A` (THT). **`HW-ENV-035B`:** `D_ESD1–4 = P6KE43CA` (bidirektionel).
- **`EMC-PER-034`:** Afkoblingsliste rettet (`C28` til `U8`, `C29` til `U9`).
- **`SW-FUN-008`:** `D10`-synkronsignal toggles i Timer1-ISR (`OC1B`-toggle er ikke mulig i Fast PWM mode 14). Nye **`SW-SAF-027`** (`FAULT_N`/`INT0`) og **`SW-SAF-028`** (`EXC_EN`).

</details>

<details>
<summary><strong>Version 2.4</strong></summary>

- Rettet `D_ESD1–4` til `P6KE43A` (standoff `36,8 V`, uforeneligt med `5,8 V` `P6KE6.8CA`).
- Rettet `VCC_5V`-kompensation i `HW-PER-030` / `SW-PER-007` til ekstern reference (`LM4040AIZ-2.5`) i stedet for intern `1,1 V` bandgap (`±10 %`).
- Tilføjet `HW-SAF-018B`: konkret `LM393` + `Q3` (`BC337`) open-lead klemkreds (`< 1 ms`).
- Tilføjet `THD < 1 %` efter LPF i `HW-PER-012` og `V_in_ac` tolerance `±0,5 %`.
- Defineret `temp_comp_factor`-formel eksplicit i `SW-FUN-017`.
- Afklaret `CAL:VAL` / `CAL:CURR` i `TST-HW-003` og `0,01 %` SMD-referencer i `TST-INT-002`.

</details>

<details>
<summary><strong>Version 2.3</strong></summary>

- Ensrettet Watchdog-timeout i `SW-SAF-025` til præcist `2,0 s` (`WDTO_2S`).
- Dokumenteret maks. `~35 µA` DC-belastning ved `36 V` i `HW-SAF-020` (fra `1 MΩ`).
- Tilføjet `HW-FUN-037` (`DS18B20` på `D3` + `4,7 kΩ`) og SCPI-kommando `MEAS:TEMP?`.
- Opdateret `CAL:PHAS` til `0..16383` timer-ticks via hardware `OC1B` (`0,022°`).
- Ensrettet offset-enhed til `float offset_v[2][3]` (Volt) i `SW-FUN-017/018`.

</details>

<details>
<summary><strong>Version 2.2</strong></summary>

- Præciseret skelnen mellem nominel fuldskala-værdi (`0,0707 Vp`) og absolut grænse (`0,100 Vp`) samt entydigt krav til open-lead (`<= 0,100 Vp` i maks. `10 ms`).
- Tilføjet krav om `1 MΩ` DC-bias på `C1/C2`, `100 kΩ` DC-bias på `U3B`, `R19B.2` til `VREF_2V5`, `U5.9/U5.10` til `GND_SYS`, `C15.2` til `GND_SYS`, TVS `D6` på `VCC_5V` og Howland RC-kompensation.
- Opdateret `MT3608` til `7,2 V` (`P_loss = 0,187 W`), `TST-INT-002` til `0,01 %` referencemodstande, `TST-HW-003` til `0,01 %` strømverifikation og POST-rettelse.
- Tilføjet krav til batterilevetid (`>= 8 timer`), arbejdstemperatur (`0–40 °C`), langtidsdrift (`1000 timer`) og SCPI-fejlkodetabel.

</details>

<details>
<summary><strong>Version 2.1</strong></summary>

- Implementeret komplet *Architecture Decision Record* (`ADR-001` til `ADR-009`) med sporbarhed til krav-ID'er i både hardware- og softwaresektionerne.

</details>

---

### 1.2 Standarder og lovgivningsmæssige rammer

Dokumentet og det resulterende produkt skal opfylde følgende standarder og industrielle praksisser:

| Standard / Praksis | Anvendelsesområde |
| :--- | :--- |
| **IEC 61010-1** | Sikkerhedskrav til elektrisk måle-, styrings- og laboratorieudstyr (galvanisk isolation og transientbeskyttelse). |
| **IEEE 1188 / IEC 61960** | Batteriteststandarder (1 kHz AC-eksitation for at isolere ohmsk modstand fra elektrokemiske diffusionsprocesser). |
| **IEEE 488.2 / SCPI-1999** | Syntaks og semantik for fjernstyringskommandoer. |
| **MISRA-C++:2008 / statisk allokering** | Deterministisk firmware uden heap-allokering. |
| **ISO 9001:2015** | Sporbarhed mellem krav, design, verifikation og test. |
| **Dansk Sprognævn (Retskrivningsordbogen)** | Sproglig standard for al dokumentation og brugergrænsefladetekster. |

---

### 1.3 Kravnummereringskonvention

Alle krav identificeres unikt efter skemaet:

```text
<DOMÆNE>-<TYPE>-<NNN>
```

| Domæne-kode | Beskrivelse | Type-kode | Beskrivelse |
| :--- | :--- | :--- | :--- |
| **`HW`** | Hardwarekrav | **`FUN`** | Funktionelt krav |
| **`SW`** | Software- / firmwarekrav | **`PER`** | Ydelseskrav (*performance*) |
| **`EMC`** | EMC-, isolations- og layoutkrav | **`SAF`** | Sikkerhedskrav |
| **`TST`** | Test- og verifikationskrav | **`INT`** | Grænsefladekrav (*interface*) |
| **`QMS`** | Kvalitetssystems- og sporbarhedskrav | **`ENV`** | Miljø- og komponentkrav |

---

### 1.4 Systemarkitektur (Blokdiagram)

```mermaid
flowchart LR
    subgraph BLK1["Blok 1: Strømforsyning"]
        BAT["BAT1 (1S Li-Ion)<br/>3,0–4,2 V"] --> MOD4["MOD4 (TP4056 + DW01A)"]
        MOD4 --> SW1["SW1"] --> MOD5["MOD5 (MT3608)<br/>7,2 V DC"]
        MOD5 --> LC["LC-filter (47 µH)"] --> VR1["VR1 (L7805CV)<br/>+5,00 V DC"]
        VR1 --> VR2["VR2 (LM4040AIZ-2.5)<br/>+ U4B -> VREF_2V5"]
    end

    subgraph BLK2["Blok 2: Galvanisk Isolation"]
        PC["USB-TTL (MOD6)<br/>VCC_USB_PC / GND_USB_PC"] <--> U6["U6 (ADuM1201ARZ)<br/>min. 2500 Vrms"]
    end

    subgraph BLK3["Blok 3: Eksitation & Howland"]
        MCU["MOD1 (Arduino Nano)<br/>D9 PWM / D10 Sync"] --> LPF["U1A Sallen-Key LPF<br/>1591,5 Hz"]
        LPF --> U9["U9 (74HC4053N)<br/>EXC_OFF"]
        U9 --> HOW["U1B (TS922IN)<br/>Howland + K1"]
    end

    subgraph BLK4["Blok 4: Kelvin & 36 V Beskyttelse"]
        HOW --> PROT["C1/C2 (22 µF) + R47/R48<br/>V_CLAMP / D11-D12"]
        PROT --> J1["J1 (4-leder Kelvin)<br/>DUT ≤ 36 V DC"]
        J1 --> SPROT["C3/C4 (4,7 µF) + R3/R4<br/>D1-D4 (1N5819)"]
    end

    subgraph BLK5["Blok 5: INA, Lock-In & ADC"]
        SPROT --> INA["3-Op-Amp INA (U2/U3)<br/>Gain 31,5x"]
        INA --> LOCK["U4A (-1x) + U5 (74HC4053N)<br/>LPF 4,82 Hz"]
        LOCK --> ADC["MOD2 (ADS1115)<br/>I2C 0x48"]
    end

    U6 <--> MCU
    ADC <--> MCU
    PROT --> LM393["U8 (LM393)<br/>FAULT_N -> D2/INT0"]
    LM393 --> U9
```

---

## 2. Hardwarekrav (KiCad 10 diagram og PCB-layout)

### 2.1 Strømforsyning, batteristyring og virtuel jord (Blok 1)

| Krav-ID | Type | Kravtekst | Nøgletal / Komponent |
| :--- | :---: | :--- | :--- |
| **`HW-FUN-001`** | FUN | Instrumentet skal forsynes fra én 1S Li-Ion celle. | `BAT1`, `3,7 V` nom., `3,0–4,2 V` |
| **`HW-PER-001B`** | PER | Batterilevetiden skal være `>= 8 timers` kontinuerlig drift ved typisk strømforbrug (`~85 mA`). | `>= 8 t` @ `~85 mA` |
| **`HW-SAF-002`** | SAF | Batteriet skal beskyttes og oplades via `MOD4` (TP4056 USB-C med DW01A BMS) med tydelig lade- og færdigindikation (LED). | `MOD4` (TP4056 + DW01A) |
| **`HW-FUN-003`** | FUN | Batterispændingen skal føres gennem en afbryder (`SW1`, SPST) til en step-up-konverter (`MOD5`, MT3608), som skal justeres til `7,2 V DC` før montering (sikrer dropout-margin ved `-20 °C`). | `SW1` (SPST), `MOD5` (`7,2 V DC`) |
| **`HW-PER-004`** | PER | Step-up-konverterens udgang (`V_RAW_7V2`) skal føres gennem et LC-støjfilter og efterreguleres af lineær regulator `VR1` (`L7805CV`, TO-220) til `+5,00 V DC` (`VCC_5V`) med `PSRR > 60 dB` ved `1 kHz` (`< 5 mVpp` rippel). En TVS-diode `D6` (`P6KE6.8A`, DO-15 THT) skal beskytte `VCC_5V` mod back-feeding fra `D1/D3`. | `L1 = 47 µH` (`DCR < 0,5 Ω`, `I_sat > 300 mA`), `R_damp = 1,5 Ω`, `C_LC = 10 µF` lav-ESR, `C_LC_100nF = 100 nF` X7R (`> 40 dB` @ `1,2 MHz`), `D6 = P6KE6.8A` |
| **`HW-PER-005`** | PER | Ved fuld systemlast (`~85 mA`) må effekttabet i `VR1` ikke overstige `0,20 W`, hvorved ekstra køleplade ikke er påkrævet. | `P_loss = 0,187 W` (`<= 0,20 W`) |
| **`HW-FUN-006`** | FUN | Systemet skal etablere en lavimpedant virtuel jord (`VREF_2V5 = 2,500 V`) ved hjælp af præcisionsshuntreferencen `VR2` (`LM4040AIZ-2.5`, `±0,1 %`, TO-92, afkoblet med `100 nF + 10 µF`) og spændingsfølgeren `U4B` (`MCP6022-I/P`). | `VREF_2V5 = 2,500 V ± 0,1 %` |
| **`HW-PER-007`** | PER | Bias-strømmen gennem `VR2` skal sættes med `R23 = 2,2 kΩ` (`1 %`) til ca. `1,14 mA`, inden for komponentens optimale område (`0,1–15 mA`). | `R23 = 2,2 kΩ`, `I_bias ≈ 1,14 mA` |

> **Effektberegning for `VR1` (`HW-PER-005`):**
> $$P_{\text{loss}} = (7{,}2\,\text{V} - 5{,}0\,\text{V}) \times 0{,}085\,\text{A} = 0{,}187\,\text{W} \le 0{,}20\,\text{W}$$

---

### 2.2 Galvanisk isoleret SCPI-kommunikation (Blok 2)

| Krav-ID | Type | Kravtekst |
| :--- | :---: | :--- |
| **`HW-SAF-008`** | SAF | SCPI-kommunikationslinjerne (UART TX/RX fra `MOD1` `D1/D0`) skal isoleres galvanisk med `U6` (`ADuM1201ARZ` på SOP8-til-DIP8-adapter, `pin 2=VOA`, `3=VIB`, `6=VOB`, `7=VIA`), min. **`2500 Vrms`** isolation. |
| **`HW-SAF-009`** | SAF | PC-siden af `U6` (`VCC_USB_PC`, `GND_USB_PC`) skal udelukkende forsynes fra `MOD6` (`FT232RL`/`CP2102` USB-TTL). **Ingen elektrisk forbindelse** må etableres mellem `GND_USB_PC` og `GND_SYS` eller mellem `VCC_USB_PC` og `VCC_5V`. |
| **`HW-INT-010`** | INT | Arduino Nanos indbyggede USB-port må **ikke** anvendes til SCPI under måling på jordforbundne objekter; den er kun til programmering med frakoblet batteri. |

---

### 2.3 1 kHz eksitationsgenerator og Howland strømpumpe (Blok 3)

- **`HW-FUN-011`:** Eksitationssignalet skal genereres fra `MOD1 D9` (`31,25 kHz` PWM) gennem et 2.-ordens Sallen-Key lavpasfilter (`U1A`, `R1 = R2 = 10 kΩ 1 %`, `C16 = C12 = 10 nF` film/C0G).
- **`HW-PER-012`:** Lavpasfilterets knækfrekvens skal være **`1591,5 Hz`**, dæmpe `31,25 kHz` bærebølgen med **`> 50 dB`** og levere sinussignal med **`THD < 1 %`**.
- **`HW-PER-013`:** Test-sinussen over måleobjektet (`DUT`) skal ved `1,000 kHz` (nominelt `976,56 Hz` fra 32-punkts LUT) have en beregnet fuldskala-værdi på **`0,0707 Vp`** (`50,0 mV RMS`, `V_in_ac = 0,500 V RMS ±0,5 %`) og må absolut maksimalt være **`0,100 Vp`**. Dette gælder i både `RANGE_LOW` og `RANGE_HIGH`.
- **`HW-FUN-014`:** `U1` (både `U1A` og `U1B`, samme DIP-8-kapsel) skal være en højstrøms rail-to-rail THT op-amp **`TS922IN`** (`80 mA`, `2,7–12 V`). `U1B` konfigureres som forbedret Howland strømpumpe med:
  - `0,1 %` præcisionsmodstande: `R7–R10 = 10,0 kΩ` (`tempco <= 15 ppm/°C`)
  - `R_comp = 10 Ω` mellem `U1.7` og `K1.COM`, inde i feedbacksløjfen (`R10` tages fra `SHUNT_COM`)
  - `C_fb = 15 pF` fra `U1.7` til `U1.6`
  - RC-snubber (`100 Ω + 100 nF` til `GND_SYS`), fasemargin **`> 45°`**
  - Compliance i `RANGE_LOW` skal være **`>= 1,56 Vp`** (beregnet behov)
- **`HW-FUN-015`:** Områdeskift skal udføres med 5 V SIL reed-relæ **`K1`**, 1 Form C (**`Standex-Meder SIL05-1C72-71D`**, KiCad-pinout: `5=COIL+`, `3=COIL-`, `7=COM`, `1=NO`, `2=NC`, kontaktmodstand `<= 150 mΩ`, kalibreres ud ved `CAL:VAL`) styret af `MOD1 D4` med friløbsdiode `D5` (`1N4148`).
- **`HW-PER-016`:** Ved `K1 = NC` (`D4 LOW`, lavt område `0,01 mΩ – 2,0 Ω`) skal `R11 = 20,0 Ω` (`0,1 %`, `0,5 W`) give en konstant teststrøm på **`25,0 mA RMS`** ved `V_in_ac = 0,500 V RMS` (`I_peak = 35,36 mA`, maks. `V_dut = 0,0707 Vp`).
- **`HW-PER-017`:** Ved `K1 = NO` (`D4 HIGH`, højt område `2,0 Ω – 200 Ω`) skal `R12 = 2,00 kΩ` (`0,1 %`) give en konstant teststrøm på **`0,250 mA RMS`** ved `V_in_ac = 0,500 V RMS` (maks. `V_dut = 50,0 mV RMS = 0,0707 Vp`).
- **`HW-SAF-018`:** Under alle driftstilstande, inklusive åbne måleprober (*open lead*), må spændingen over `J1`'s FORCE-terminaler ikke overstige **`0,100 Vp` i mere end `10 ms`**.
- **`HW-SAF-018B`:** Open-lead-beskyttelsen skal bestå af vindueskomparator `U8` (`LM393`), som via `R45` (`10 kΩ`) overvåger `FORCE_NODE` og ved:
  $$|\text{FORCE\_NODE} - \text{VREF\_2V5}| > 0{,}90\,\text{V} \quad (\text{TH\_HI} = 3{,}399\,\text{V},\ \text{TH\_LO} = 1{,}601\,\text{V})$$
  trækker den aktiv-lave fællesudgang `FAULT_N` lav. `FAULT_N` skal slukke `Q3` (`BC337`), hvorved `EXC_OFF` går høj, og `U9` (`74HC4053N`) skifter Howland-indgangen fra `LPF_OUT` til `VREF_2V5` (`I_out = 0`). Responstid **`< 1 ms`**. Normal drift (maks. `0,66 Vp` på `FORCE_NODE`) må ikke udløse kredsen.
- **`HW-FUN-038`:** `U9` (`74HC4053N`, DIP-16, afkoblet med `C29`) skal have Y-kanalen i serie med `R7` (`Y0 = LPF_OUT`, `Y1 = VREF_2V5`, `B = EXC_OFF`) og Z-kanalen permanent i serie med `R9` (`Z0 = Z1 = VREF_2V5`) for matchet $R_{\text{on}}$. `FAULT_N` skal føres til `MOD1 D2` (`INT0`), og `MOD1 D5` (`EXC_EN`) skal via `D14` (`1N4148`) kunne trække `Q3`'s basis lav.

---

### 2.4 36 V DC indgangsbeskyttelse og 4-leder Kelvin-indgang (Blok 4)

- **`HW-INT-019`:** Tilslutningsstik `J1` skal være et 4-polet Kelvin-stik (`FORCE+`, `SENSE+`, `SENSE-`, `FORCE-`) med tydelig farvekode/pinout-mærkning.
- **`HW-SAF-020`:** Alle fire Kelvin-linjer skal AC-kobles via polypropylen MKP filmkondensatorer (`100 V`):
  - `C1/C2` (FORCE) = **`22 µF`**
  - `C3/C4` (SENSE) = **`4,7 µF`**
  - `C1.2` og `C2.2` skal have `1 MΩ` DC-bias-modstande til `VREF_2V5`, hvilket medfører en maks. kontinuerlig DC-belastning på DUT på ca. **`35 µA` ved `36 V`**.
  - `C2`'s instrumentside skal returnere til `GND_SYS` via `R48` (ikke til `VREF_2V5`).
- **`HW-PER-021`:** Ved `1 kHz` skal reaktansen i `C3/C4` være ca. **`33,86 Ω`**; med indgangsimpedansen `R5 || R6` (`100 kΩ`, `1 %`) skal signaltabet være **`< 0,03 %`**. Reaktansen i `C1/C2` skal være ca. **`7,41 Ω`** ved `976,56 Hz`.
- **`HW-SAF-022`:** Efter `C3` og `C4` skal indsættes seriemodstande `R3`, `R4` (`220 Ω`, `1 %`, `0,5 W`) og dobbelte Schottky-klemmedioder `D1–D4` (`1N5819`, DO-41) mod `VCC_5V` (beskyttet af TVS `D6`) og `GND_SYS` for at begrænse transient ladestrøm ved `36 V DC` til maks. **`140,9 mA`** ($\tau = 1{,}03\,\text{ms}$).
- **`HW-SAF-022B`:** FORCE-siden skal beskyttes med `R47/R48` (`4,7 Ω`, `1 W` pulsbestandig) i serie med `C1/C2` og klemmedioder `D11/D12` (`1N4007`) fra `FORCE_NODE` til beskyttelsesskinnen `V_CLAMP` og til `GND_SYS`. `V_CLAMP` skal bestå af `C30` (`470 µF / 16 V`) forspændt fra `VCC_5V` via `R43` (`47 Ω`) og sikret med `D13` (`P6KE6.8A`). Ved `36 V`-tilslutning: peak **`<= 3,2 A` i `0,10 ms`**, `V_CLAMP`-stigning **`<= 0,84 V`**.
- **`HW-FUN-023`:** `R5` og `R6` (`100 kΩ`, `1 %`) skal fastholde DC-arbejdspunktet på forstærkerindgangene ved `VREF_2V5`.

---

### 2.5 Instrumentationsforstærker, analog lock-in og ADC (Blok 5)

- **`HW-ENV-024`:** Op-amps `U2–U4` skal være THT DIP-8 **`MCP6022-I/P`** (`GBW = 10 MHz`, indgangsstøj = `8,7 nV/√Hz`, dual rail-to-rail). `U1` er **`TS922IN`** (`HW-FUN-014`).
- **`HW-FUN-025`:** Trin 1 (`U2A`, `U3A`, `U2B`) skal opbygges som en symmetrisk 3-op-amp instrumentationsforstærker med `R13–R16`, `R15B`, `R16B = 10,0 kΩ` (`0,1 %`) og `R17 = 1,0 kΩ` (`0,1 %`), hvilket giver **`Gain_1 = 21,0 V/V`**. En `100 pF` C0G kondensator (`C_emi`) sættes mellem `AMP_IN_POS` og `AMP_IN_NEG` mod RF-støj.
- **`HW-FUN-026`:** Trin 2 (`U3B`) skal AC-kobles via `C13` (`100 nF` film/C0G), DC-biases med `100 kΩ` (`R_bias_U3B`) fra `U3.5` til `VREF_2V5` og opbygges med `R18 = 10 kΩ`, `R19 = 15 kΩ` (`0,1 %`), `R19B = 30 kΩ` (`0,1 %`, `R19B.2` til `VREF_2V5`) og `C14 = 100 pF` C0G til **`Gain_2 = 1,50 V/V`** (`Gain_total = 31,5x`).
- **`HW-FUN-027`:** `U4A` (`MCP6022` med `R20`, `R21 = 10,0 kΩ 0,1 %`, `U4.3 (+IN_A)` på `VREF_2V5`) skal frembringe en inverteret (`-1x`) kopi af AC-signalet omkring `VREF_2V5`.
- **`HW-FUN-028`:** Analog multiplexer `U5` (`74HC4053N`, DIP-16) skal styres på pin 11 (`A`) fra `MOD1 D10/OC1B` via `R24` (`1,0 kΩ`). `U5.9(C)` og `U5.10(B)` skal forbindes til `GND_SYS`; ubrugte signalben (`Y0/Y1/Z0/Z1`) til `VREF_2V5`.
- **`HW-PER-029`:** Udgangen fra `U5` (pin 14) skal lavpasfiltreres via `R22` (`10 kΩ`, `1 %`) og `C15` (`3,3 µF / 50 V` film til `GND_SYS`), knækfrekvens **`4,82 Hz`**.
- **`HW-PER-030`:** Demoduleret DC-signal skal føres til `MOD2` (`ADS1115`, I2C-adresse `0x48`, `ADDR=GND`) i differentiel kobling (`AIN0` mod `AIN1=VREF_2V5` med `100 nF` til `GND_SYS`). `VCC_5V`-drift (`-220 ppm/°C` i `L7805CV`) kompenseres mod ekstern reference (`LM4040AIZ-2.5` på `A0`) og kalibreres ved `CAL:VAL` for at opretholde **`±(0,05 % + 3 counts)`**.

---

### 2.6 PCB-layout, EMC-, miljø- og KiCad 10-krav

| Krav-ID | Kravspecifikation |
| :--- | :--- |
| **`EMC-SAF-031`** | Mindst **`4,0 mm`** krybe-/luftafstand under `U6` (`ADuM1201`). |
| **`EMC-PER-032`** | `FORCE+`/`SENSE+` (og `FORCE-`/`SENSE-`) samles først i klemmen (`J1`). |
| **`EMC-PER-033`** | `VREF_2V5` føres i **stjernetopologi** fra `U4.7` med `100 nF` afkobling. |
| **`EMC-PER-034`** | `C5–C8`, `C9_U5`, `C10_U6`, `C11_ISO`, `C28` og `C29` (`100 nF / 50 V X7R`) maks. **`5 mm`** fra forsyningsbenene på `U1–U6`, `U8` og `U9`. |
| **`HW-ENV-035`** | Kun Through-Hole (THT) og moduler (undtagen `U6` på adapterkort). |
| **`HW-ENV-035B`** | Arbejdstemperatur `0–40 °C`, indkapsling `IP40`, ESD `±8 kV` kontakt på `J1` (IEC 61000-4-2 via bidirektionel **`P6KE43CA`**, standoff `36,8 V`; DUT flyder omkring `VREF_2V5`, så begge polariteter forekommer). |
| **`QMS-HW-036`** | KiCad 10-projekt med **`0` ERC/DRC-fejl** og komplet BOM. |
| **`HW-FUN-037`** | Temperatursensor `U7` (`DS18B20`) skal tilsluttes `MOD1 D3` med `4,7 kΩ` pull-up modstand til `VCC_5V` for temperaturkompensation. |

---

## 3. Softwarekrav (Firmware i Arduino IDE)

### 3.1 Arkitektur og kvalitetsprincipper

- **`SW-ENV-001`:** Arduino Nano V3 (`ATmega328P`, `16 MHz`, `2048 B SRAM`, `32 KB Flash`), én samlet `.ino`-fil: `AC_Milliohmmeter_SCPI.ino`.
- **`SW-QMS-002`:** Ingen dynamisk heap-allokering (`new`, `malloc`, `free`, `String`).
- **`SW-PER-003`:** Ikke-blokerende tilstandsmaskine uden `delay()` (`millis()`-baseret).
- **`SW-PER-004`:** Maks. Flash-forbrug **`<= 18.000 bytes`** (`~59 %`), maks. statisk SRAM-forbrug **`<= 1.000 bytes`** (`~49 %`).
- **`SW-SAF-025`:** Hardware Watchdog (WDT) fastsat til **`2,0 s` timeout** (`WDTO_2S`) og **`BOD = 4,3 V`**.
- **`SW-SAF-026`:** Power-On Self-Test (**POST**): verificerer I2C (`0x48`, `0x3C`) og EEPROM `CRC16`. VREF-verifikation sker indirekte via `ADS1115` ved at tvinge Lock-In-udgangen til `VREF_2V5` og verificere **`|V_diff| < 10 mV`**.
- **`SW-SAF-027`:** `FAULT_N` (`MOD1 D2`, `INT0`, faldende flanke, aktiv lav) skal i ISR sætte `EXC_EN LOW`, sætte `STATUS_OPEN_LEAD` (`SYST:ERR? -400`) og låse eksitationen. Genforsøg hvert `500 ms` med testburst `<= 5 ms`. `FAULT_N` ignoreres som fejl i `STATUS_SETTLING` (relæskift).
- **`SW-SAF-028`:** `EXC_EN` (`MOD1 D5`) skal sættes som udgang `LOW` som noget af det første i `setup()` og først sættes `HIGH`, når POST er bestået og måling frigives.

---

### 3.2 Modul 1: SignalGen (Synkron DDS-sinus og lock-in reference)

- **`SW-FUN-005`:** Timer1 Fast PWM Mode 14 (`ICR1 = 511`, `prescaler = 1` → **`31,25 kHz`**).
- **`SW-FUN-006`:** ISR hvert **`32,0 µs`** opdaterer `OCR1A` fra 32-punkts LUT i `PROGMEM` (`976,5625 Hz`; worst-case ISR-tid `<= 40` CPU-cyklusser, højeste prioritet).
- **`SW-PER-007`:** `SINE_LUT` skaleret til `V_in_ac = 0,500 V RMS ±0,5 %` (`0,0707 Vp` nominelt, maks. `0,100 Vp` over DUT). `VCC_5V` måles mod ekstern `LM4040AIZ-2.5` reference og kompenseres i firmware.
- **`SW-FUN-008`:** `D10` (`PB2`, SPI eksplicit deaktiveret via `SPCR &= ~_BV(SPE)`) toggles deterministisk i `TIMER1_OVF`-ISR, når LUT-indekset passerer `phase_offset / 512` (fase-opløsning `360°/32 = 11,25°` i ISR), og finjusteres med `OCR1B`-compare i den valgte PWM-periode (`uint16_t phase_offset` `0..16383` timer-ticks, **`0,022°` opløsning**).

> **Begrundelse:** `COM1B = 01` betyder *"OC1B frakoblet"* i Fast PWM mode 14, og et compare-toggle ville ske hver PWM-periode (`31,25 kHz`).

---

### 3.3 Modul 2: RangeMgr (Områdevælger og hysterese)

- **`SW-FUN-009`:** `D4` styrer `K1` (`LOW` = `RANGE_LOW` `0,01 mΩ–2,0 Ω`, `HIGH` = `RANGE_HIGH`).
- **`SW-FUN-010`:** Auto-Range hysterese:
  - `LOW -> HIGH` ved `R_dut > 2,10 Ω` **eller** `|V_adc| > 1,48 V DC` (sikkerhedsfang).
  - `HIGH -> LOW` ved `R_dut < 1,85 Ω`.
- **`SW-PER-011`:** **`250 ms`** indsvingningsblokering (`STATUS_SETTLING`) efter relæskift.

---

### 3.4 Modul 3: AdcDriver (ADS1115 I2C-driver og dynamisk PGA)

- **`SW-INT-012`:** I2C `400 kHz` Fast Mode (pull-up `R_I2C_SDA/SCL = 2,2 kΩ`) med `10 ms` timeout og automatisk **9-puls SCL-bus-recovery** ved låst bus.
- **`SW-FUN-013`:** Differentiel `AIN0` mod `AIN1`, ikke-blokerende Single-Shot **`16 SPS`** (standard; evt. `8 SPS` ved høj `50 Hz`-støj).
- **`SW-PER-014`:** Dynamisk PGA med hysterese:

| PGA-område | Opløsning (`LSB`) | Skiftekriterium (`|V_adc|`) |
| :--- | :--- | :--- |
| **`PGA_6_144V`** | `187,5 µV/LSB` | `|V_adc| >= 2,000 V` |
| **`PGA_2_048V`** | `62,50 µV/LSB` | `0,240 V <= |V_adc| < 2,000 V` |
| **`PGA_0_256V`** | `7,8125 µV/LSB` | `|V_adc| < 0,240 V` |

---

### 3.5 Modul 4: MeasurementCore (DSP-filtrering og modstandsberegning)

- **`SW-FUN-015`:** 3-punkts medianfilter mod impulsstøj.
- **`SW-FUN-016`:** Adaptivt EMA-filter (`alfa = 0,25` stabilt; reset ved spring `> max(5 % af værdi, 10 * støj-sigma)`).
- **`SW-FUN-017`:** Beregningsformler:

$$V_{\text{diff}} = (\text{ADC\_counts} \times \text{lsb\_voltage}) - \text{offset\_v}[\text{range}][\text{pga}]$$

$$\text{temp\_comp\_factor} = 1 + \alpha \cdot (T_{\text{measured}} - T_{\text{cal}}) \quad (\alpha \approx 15\,\text{ppm/°C})$$

$$R_{\text{dut}} = V_{\text{diff}} \times \text{cal\_gain\_factor}[\text{range}] \times \text{temp\_comp\_factor} \times \frac{5{,}000}{\text{measured\_vcc\_v}}$$

  - Standardværdier ved første opstart: `offset_v = 0,0 V`, `cal_gain_factor = 1/(28,36*0,025)` (`LOW`) / `1/(28,36*0,00025)` (`HIGH`).
  - `STATUS_OPEN_LEAD` sættes hvis `V_dc_out > 1,9 V` i `RANGE_HIGH > 100 ms`, eller når `FAULT_N` udløser (`SW-SAF-027`).

---

### 3.6 Modul 5: CalibrationMgr (EEPROM og dataintegritet)

- **`SW-FUN-018`:** Pakket (`__attribute__((packed))`) `CalData` struct i EEPROM:

```cpp
struct __attribute__((packed)) CalData {
    uint32_t magic_header;     // 0x4D4F484D ("MOHM")
    uint16_t struct_version;   // Datastrukturversion
    float    offset_v[2][3];   // Nulpunkts-offset i Volt [range][pga]
    float    scale_low;        // Skaleringsfaktor for RANGE_LOW
    float    scale_high;       // Skaleringsfaktor for RANGE_HIGH
    float    i_test_low;       // Målt teststrøm i RANGE_LOW (A RMS)
    float    i_test_high;      // Målt teststrøm i RANGE_HIGH (A RMS)
    float    t_cal;            // Kalibreringstemperatur (°C)
    uint16_t phase_offset;     // Lock-in fase-offset (0..16383 timer-ticks)
    uint16_t crc16;            // CRC-16-CCITT checksum
};
```

- **`SW-SAF-019`:** Verificering af `magic_header`, `version` og `crc16` ved opstart.

---

### 3.7 Modul 6: ScpiParser (IEEE 488.2 / SCPI fjernstyring)

- **`SW-INT-020`:** `UART0` **`115200 baud, 8N1`** over `ADuM1201`. Alle svar afsluttes `<LF>`.
- **`SW-MEM-021`:** Statisk `64-byte` char-buffer; ved kommandoer `> 63 tegn` kasseres resten indtil `<LF>`, og `SYST:ERR?` sættes til `-100`.
- **`SW-INT-022`:** Understøttede SCPI-kommandoer:

| Kommando | Beskrivelse / Svarformat |
| :--- | :--- |
| `*IDN?` | Returnerer `"DIY-INST,AC-MILLIOHM-36V,SN001,2.4"` |
| `*RST` | Nulstil til Auto-Range, ryd fejl |
| `MEAS:RES?` | Modstand (`Ohm`) |
| `MEAS:VOLT:ADC?` | Rå demoduleret spænding (`V DC`) |
| `MEAS:ADC:RAW?` | Rå `ADS1115` counts (*diagnostic*) |
| `MEAS:TEMP?` | Temperatur fra `U7`/`DS18B20` (`°C`) |
| `CONF:RANG <AUTO\|LOW\|HIGH>` | Vælg måleområde |
| `CONF:RANG?` | Returner altid 2 felter + `<LF>`: `"AUTO,LOW"`, `"AUTO,HIGH"`, `"MAN,LOW"` eller `"MAN,HIGH"` |
| `CAL:ZERO` | Nulpunktskalibrering |
| `CAL:CURR <float>` | Gem målt teststrøm (`A RMS`) |
| `CAL:VAL <float>` | Kalibrer mod referencemodstand (`Ω`) |
| `CAL:PHAS <0..16383>` | Juster lock-in fase-offset (`OC1B`) |
| `CAL:SAVE` | Gem `CalData` med `CRC16` i EEPROM |
| `SYST:ERR?` | Returner fejlkode og beskrivelse (se tabel herunder) |

**SCPI-fejlkodetabel (`SYST:ERR?`):**

| Fejlkode | Beskrivelse |
| :---: | :--- |
| `0` | `"No error"` |
| `-100` | `"Syntax/length error"` |
| `-200` | `"Range error"` |
| `-300` | `"POST/Hardware fault"` |
| `-400` | `"Open lead"` |

---

### 3.8 Modul 7: DisplayUI (SSD1306 OLED)

- **`SW-MEM-023`:** Maks. **`60 bytes` SRAM** (`U8x8` / `SSD1306Ascii`; ingen `1024 B` buffer).
- **`SW-PER-024`:** **`5 Hz`** opdatering (`200 ms`) opdelt pr. tekstlinje (1 linje pr. `loop()`-gennemløb), så `loop()` aldrig blokerer **`> 1 ms`**.

---

## 4. Test-, verifikations- og kvalitetskrav (designprocessen)

### 4.1 Hardware modultests

- [ ] **`TST-HW-001` (Power):** `BAT1` lader via `MOD4`. `MT3608 = 7,20 V ± 0,10 V`. `VCC_5V = 5,00 V ± 0,05 V` (`< 5 mVpp` rippel). `VREF_2V5 = 2,500 V ± 0,005 V`.
- [ ] **`TST-HW-002` (Isolation):** **`> 10 MΩ`** mellem `GND_SYS` og `GND_USB_PC`; **`>= 4,0 mm`** afstand.
- [ ] **`TST-HW-003` (Generator):** Ren `976,6 Hz` sinus på `U1.1` (`THD < 1 %`); teststrøm måles med `0,01 %` reference-multimeter og lagres med `CAL:CURR`; DUT-spænding `<= 0,071 Vp` (nominelt) og `<= 0,100 Vp` inden for `1 ms` ved open-lead (`FAULT_N` lav, `EXC_OFF` høj, `U9.15 = VREF_2V5`).
- [ ] **`TST-HW-004` (Beskyttelse):** `36 V DC` i `10 s` på `J1` (begge polariteter); `AMP_IN` mellem `-0,3 V` og `+5,3 V`; `FORCE_NODE` mellem `-1,0 V` og `V_CLAMP + 1,0 V`; `V_CLAMP <= 6,0 V`; `P6KE43CA` leder ikke ved `36 V DC`; `VCC_5V <= 5,5 V`.
- [ ] **`TST-HW-005` (Forstærker/Lock-In):** `10 mV RMS` ind → `STAGE1_OUT = 210 mV RMS ± 2 %`, `STAGE2_OUT = 315 mV RMS ± 2 %`, stabil DC på `ADC_SIG_IN`.

---

### 4.2 Software modultests

- [ ] **`TST-SW-001` (SignalGen):** `D9 = 31,25 kHz`, `D10/OC1B = 976,56 Hz`, ISR-tid `<= 40` cyklusser.
- [ ] **`TST-SW-002` (RangeMgr):** Overgang `1,80 → 2,15 → 1,80 Ω` uden relæ-klapren.
- [ ] **`TST-SW-003` (CalibrationMgr):** Gem/hent EEPROM samt `CRC16`- og versionsfejltest.
- [ ] **`TST-SW-004` (ScpiParser):** Test alle kommandoer, `> 63 tegn` fejl (`-100`) og `*IDN?`.
- [ ] **`TST-SW-005` (Hukommelse & Robusthed):** Flash `<= 18.000 B`, SRAM `<= 1.000 B`, I2C 9-puls recovery, netstøjsundertrykkelse via Lock-In + LPF.

---

### 4.3 Integrationstests

- [ ] **`TST-INT-001` (Støj/nul):** Kortslut `J1`, `CAL:ZERO`/`SAVE`, 100 målinger → **`0,00 ± 0,03 mΩ`**, std.afv. **`< 0,02 mΩ`**.
- [ ] **`TST-INT-002` (Nøjagtighed):** Mål `0,01 %` kalibrerede referencemodstande (SMD eller THT, usikkerhed `<= 0,01 %`: `10 mΩ`, `100 mΩ`, `1 Ω`, `10 Ω`, `100 Ω`) → afvigelse **`<= ±(0,05 % + 3 counts)`**, DUT-spænding **`<= 0,100 Vp`**.
- [ ] **`TST-INT-003` (Isolation):** Mål på jordforbundet `12/36 V` batteri med PC-SCPI.
- [ ] **`TST-INT-004` (Stabilitet):** 2 timers polling (`500 ms`) uden frys/genstart/drift **`> ±0,05 mΩ`**.

---

## 5. Architecture Decision Record (ADR) – Sporbarhedsmatrix

| ADR-ID | Status | Arkitekturbeslutning | Sporbarhed (Krav-ID) |
| :--- | :---: | :--- | :--- |
| **`ADR-001`** | `GODKENDT` | Galvanisk isoleret SCPI (`ADuM1201ARZ`) | `HW-SAF-008`, `HW-SAF-009` |
| **`ADR-002`** | `GODKENDT` | Hybrid forsyning (`7,2V` + LC + `L7805` + TVS + AIZ) | `HW-PER-004`, `HW-PER-005` |
| **`ADR-003`** | `GODKENDT` | Analog lock-in (`74HC4053N`, `C15 -> GND_SYS`) | `HW-FUN-028`, `HW-PER-029` |
| **`ADR-004`** | `GODKENDT` | `MCP6022` 2-trins INA + højstrøms buffer | `HW-FUN-014`, `HW-FUN-025` |
| **`ADR-005`** | `GODKENDT` | `100 V` MKP + `1 MΩ` + `P6KE43CA` + FORCE-surge | `HW-SAF-020`, `HW-SAF-022B` |
| **`ADR-006`** | `GODKENDT` | Monolitisk `.ino` uden heap-allokering | `SW-ENV-001`, `SW-QMS-002` |
| **`ADR-007`** | `GODKENDT` | Side-baseret OLED-driver (`< 60 B` SRAM) | `SW-MEM-023` |
| **`ADR-008`** | `GODKENDT` | Timer1 PWM + `OC1B` hardware fase (`0,022°`) | `SW-FUN-005..008` |
| **`ADR-009`** | `GODKENDT` | WDT `2 s`, BOD `4,3 V`, POST, I2C 9-puls rec. | `SW-SAF-025`, `SW-SAF-026` |
| **`ADR-010`** | `GODKENDT` | Open-lead afbryder (`LM393` + `Q3` + `74HC4053` `U9`) | `HW-SAF-018B`, `HW-FUN-038` |