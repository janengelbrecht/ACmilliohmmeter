# Præcisions AC-milliohmmeter / batteritester (Arduino Nano)

Et 4-leder AC-milliohmmeter til måling af batteriers indre modstand og små
modstande fra **0,01 mΩ til 200 Ω** ved **1 kHz** (nominelt 976,56 Hz). Det tåler
**36 V DC** på måleklemmerne og har en **galvanisk isoleret SCPI-grænseflade**
(2500 Vrms).

Hele KiCad 10-projektet, dvs. skematik, 2-lags print og produktionsfiler, er
genereret og verificeret af en deterministisk Python-pipeline ud fra
specifikationerne i dette repository. Der er ingen håndplacerede koordinater:
placering og ledningsføring beregnes ud fra komponenternes faktiske geometri
og de elektriske regler.

| | |
|---|---|
| Måleområder | RANGE_LOW 0,01 mΩ – 2 Ω (25 mA RMS) · RANGE_HIGH 2 Ω – 200 Ω (0,25 mA RMS) |
| Testspænding over DUT | ≤ 50 mV RMS (≤ 0,100 Vp, også ved åbne prober) |
| Målemetode | Howland-strømpumpe, 3-op-amp-INA, analog lock-in, ADS1115 (16 bit) |
| Indgangsbeskyttelse | AC-kobling (MKP 100 V), klemmedioder, P6KE43CA-TVS, open-lead-afbryder |
| Forsyning | 1S Li-Ion 18650 → TP4056/DW01A → MT3608 (7,2 V) → LC-filter → L7805 |
| MCU / visning | Arduino Nano V3 · SSD1306 OLED 128×64 |
| Kommunikation | SCPI over USB-TTL, isoleret med ADuM1201 (115200 8N1) |
| Print | 200 × 120 mm, 2 lag, kun THT-komponenter (118 komponenter) |

## Status

| Kontrol | Resultat |
|---|---|
| ERC | 0 fejl, 0 advarsler (3 dokumenterede undtagelser) |
| DRC | 0 overtrædelser, 0 uforbundne pads, fuld skematikparitet |
| Kravmatrix (42 HW/EMC/QMS-krav) | 32 PASS · 10 MANUEL · 0 FAIL |
| Isolation system ↔ PC-side | 4,16 mm (krav ≥ 4,0 mm) |

**MANUEL** betyder, at kravet kun kan eftervises på en bygget prototype, f.eks.
batterilevetid, PSRR, open-lead-responstid, fasemargin og nøjagtighed efter
kalibrering. Designforudsætningerne for disse krav er beregnet og godkendt.
Se [COMPLIANCE_REPORT.md](COMPLIANCE_REPORT.md).

> [!WARNING]
> Designet er **ikke bygget og testet endnu**. Kropsmålene for modulerne
> MOD2 (ADS1115), MOD3 (OLED) og MOD6 (USB-TTL) i `architecture_plan.json`
> skal kontrolleres mod de faktiske moduler, før printet bestilles.

## Mappestruktur

```
├── kravspecifikation.md         Krav med krav-ID'er (HW-*, EMC-*, QMS-*, SW-*)
├── hardwarebeskrivelse.txt      Funktionsblokke, komponent- og forbindelsesliste
├── softwarebeskrivelse.txt      Firmware og SCPI-kommandoer
├── systembeskrivelse.txt        Systemoversigt
├── CLAUDE.md                    Faseplan og designregler for pipelinen
│
├── architecture_plan.json       Fase 1: blokke, zoner, netklasser, constraints, BOM
├── BOM_FASE1.md                 Fase 1: stykliste med KiCad 10-standardfootprints
├── parse_geometry.py            Fase 2 → component_geometry.json
├── build_schematic.py           Fase 3 → AC_Milliohmmeter.kicad_sch + project_netlist.json
├── verify_electrical.py         Fase 4 → ERC_TEST_REPORT.md
├── place_pcb.py                 Fase 5 → AC_Milliohmmeter.kicad_pcb + PCB_PLACERING_RAPPORT.md
├── route_pcb.py                 Fase 6 → routet print + ROUTING_RAPPORT.md
├── verify_full_design.py        Fase 7 → produktion/ + COMPLIANCE_REPORT.md
│
├── AC_Milliohmmeter.kicad_pro   KiCad 10-projekt (åbn denne i KiCad)
├── AC_Milliohmmeter.kicad_sch   Skematik
├── AC_Milliohmmeter.kicad_pcb   Print
├── produktion/                  Gerber + bor (ZIP), PDF'er, BOM (CSV)
│
├── AC_Milliohmmeter_SCPI/       Arduino-firmware (.ino, ingen eksterne biblioteker)
├── digital_twin_ac_milliohmmeter.py   Digital tvilling / simulator (PySide6)
└── hjaelpefiler/                Plangenerator, placeringsbackup og renderværktøj
```

## Pipeline

```mermaid
flowchart LR
    S[Specifikationer] --> P1[Fase 1<br/>gen_plan.py]
    P1 --> P2[Fase 2<br/>parse_geometry.py]
    P2 --> P3[Fase 3<br/>build_schematic.py]
    P3 --> P4[Fase 4<br/>verify_electrical.py]
    P4 --> P5[Fase 5<br/>place_pcb.py]
    P5 --> P6[Fase 6<br/>route_pcb.py]
    P6 --> P7[Fase 7<br/>verify_full_design.py]
    P7 --> G[Gerber · PDF · BOM<br/>COMPLIANCE_REPORT.md]
```

| Fase | Script | Hvad det gør | Køretid |
|---|---|---|---|
| 1 | `hjaelpefiler/gen_plan.py` | Bygger `architecture_plan.json` (blokke, netliste, constraints) ud fra `plan_base.json` | < 1 s |
| 2 | `parse_geometry.py` | Læser symboler og footprints fra KiCad 10-bibliotekerne; afviser gættede navne | ~7 s |
| 3 | `build_schematic.py` | Placerer funktionsblokke og trækker ortogonale ledninger med A*-routing | ~15 s |
| 4 | `verify_electrical.py` | ERC og elektriske kontroller (flydende indgange, afkobling, isolation, Kelvin) | ~10 s |
| 5 | `place_pcb.py` | Constraint-baseret placering i zoner (simulated annealing) | 3–11 min |
| 6 | `route_pcb.py` | A*-routing på 2 lag, netklasser, VREF-stjerne, GND-plan, DRC | ~1 min |
| 7 | `verify_full_design.py` | Gerber-, bor-, PDF- og BOM-filer og kravmatrix | ~15 s |

### Kør hele kæden

Kræver **KiCad 10** (med `kicad-cli`) og **Python ≥ 3.10**.

```powershell
pip install -r requirements.txt
cd hjaelpefiler; python gen_plan.py plan_base.json; cd ..
python parse_geometry.py
python build_schematic.py
python verify_electrical.py
python place_pcb.py
Copy-Item AC_Milliohmmeter.kicad_pcb hjaelpefiler/AC_Milliohmmeter_fase5_placering.kicad_pcb
python route_pcb.py
python verify_full_design.py
```

`kicad-cli` findes automatisk på standardplaceringen
(`C:\Program Files\KiCad\10.0\bin`), i `PATH` eller via `--kicad-cli <sti>`.
Hvert script afslutter med exit-kode 0 ved PASS og skriver en
Markdown-rapport. `route_pcb.py` overskriver `AC_Milliohmmeter.kicad_pcb`,
derfor gemmes placeringen fra Fase 5 som backup i `hjaelpefiler/`.

Efter en ændring i komponenter eller forbindelser rettes
`hjaelpefiler/gen_plan.py` eller `plan_base.json`, og kæden køres igen fra Fase 1.

## Vigtige designregler

- **4-leder Kelvin:** FORCE± og SENSE± er separate net, der først mødes i
  klemmen J1 (EMC-PER-032). Silketrykket viser F+, S+, S− og F−.
- **Galvanisk isolation:** ≥ 4,0 mm kobberfri spalte under U6 og intet
  GND-fyld på PC-siden (EMC-SAF-031, HW-SAF-009).
- **VREF_2V5 (virtuel jord):** stjernetopologi fra U4.7 med én gren pr.
  delkredsløb og spor på ≥ 0,5 mm (EMC-PER-033).
- **Afkobling:** 100 nF ≤ 5 mm fra forsyningsbenet på U1–U6, U8 og U9 (EMC-PER-034).
- **Netklasser:** Power 0,8 mm · VREF 0,5 mm · Kelvin 0,5 mm / 0,6 mm frigang ·
  Sense 0,3 mm · signal 0,25 mm. GND_SYS-plan på B.Cu.

## Bestilling af print

1. Upload `produktion/AC_Milliohmmeter_gerber_bor.zip` hos en PCB-producent.
2. Vælg 2 lag, FR-4, 1,6 mm, 1 oz kobber, HASL blyfri eller ENIG.
3. Kontrollér i producentens Gerber-fremviser, at U6-spalten og PC-siden er
   uden GND-fyld.
4. Komponenter: `produktion/AC_Milliohmmeter_BOM.csv` (alle THT).

Før montering: justér MT3608 (MOD5) til **7,20 V** uden last, og montér
ADuM1201 (U6) på en SOP8 → DIP8-adapter.

## Firmware

`AC_Milliohmmeter_SCPI/AC_Milliohmmeter_SCPI.ino`: Arduino IDE, board
*Arduino Nano*, processor *ATmega328P*. Der kræves ingen eksterne biblioteker.

Udvalgte SCPI-kommandoer (115200 8N1, linjeskift `<LF>`):

| Kommando | Funktion |
|---|---|
| `*IDN?` | Identifikation |
| `MEAS:RES?` | Seneste modstand i Ω |
| `MEAS:TEMP?` | Temperatur fra DS18B20 |
| `CONF:RANG <AUTO\|LOW\|HIGH>` | Vælg måleområde |
| `CAL:ZERO` / `CAL:VAL <Ω>` / `CAL:SAVE` | Kalibrering, gemmes med CRC16 i EEPROM |
| `SYST:ERR?` | Fejlkø (−400 = åbne prober) |

Den komplette liste står i [softwarebeskrivelse.txt](softwarebeskrivelse.txt).

> [!CAUTION]
> Brug **ikke** Nanos egen USB-port under måling (HW-INT-010). Den er ikke
> isoleret. Frakobl batteri og måleobjekt før programmering, og brug den
> isolerede USB-TTL (MOD6) til SCPI.

## Digital tvilling

`digital_twin_ac_milliohmmeter.py` simulerer signalkæden, firmwarens
DDS/lock-in, SCPI og EEPROM-logikken i en desktop-app:

```powershell
pip install PySide6
python digital_twin_ac_milliohmmeter.py
```

## Licens

Projektet har to licenser, afhængigt af indholdet (se [LICENSE](LICENSE)):

| Indhold | Licens |
|---|---|
| Hardware: KiCad-projekt, produktionsfiler, designdata og hardwaredokumentation | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) |
| Software: Python-pipeline og Arduino-firmware | [MIT](LICENSES/MIT.txt) |

CERN-OHL-S er gensidig: ændrede versioner af hardwaren, som distribueres
eller produceres, skal offentliggøres under samme licens. KiCad-bibliotekernes
symboler og footprints er omfattet af
[KiCad-bibliotekernes licens](https://www.kicad.org/libraries/license/).
