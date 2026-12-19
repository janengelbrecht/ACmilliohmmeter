# ERC_TEST_REPORT – Fase 4: Elektrisk verifikation

Projekt: **Præcisions AC milliohmmeter / batteri-impedanstester** (rev. 2.5)  
Skematik: `AC_Milliohmmeter.kicad_sch`  
Genereret: 2026-12-19 13:06 af `verify_electrical.py`  
Samlet resultat: **PASS – PCB-placering (Fase 5) må påbegyndes**

## Oversigt

| ID | Kontrolpunkt | Krav | Resultat |
|---|---|---|---|
| K1 | ERC – 0 fejl og 0 advarsler (kicad-cli sch erc) | QMS-HW-036 | **PASS** |
| K2 | Netliste-identitet: skematik = architecture_plan.json | QMS-HW-036 | **PASS** |
| K3 | Ingen flydende indgange | HW-FUN-026/027/028, HW-SAF-020, HW-PER-029 | **PASS** |
| K4 | Afkobling mellem VCC_5V og GND_SYS (systemside) / VCC_USB_PC og GND_USB_PC (U6, PC-side) | EMC-PER-034, HW-SAF-009 | **PASS** |
| K5 | Galvanisk adskillelse GND_SYS/VCC_5V ↔ GND_USB_PC/VCC_USB_PC | HW-SAF-008, HW-SAF-009 | **PASS** |
| K6 | Kelvin FORCE/SENSE adskilt helt ud til J1 | EMC-PER-032, HW-INT-019 | **PASS** |
| K7 | No-connect-ben er reelt ubrugte | QMS-HW-036 | **PASS** |

## K1 – ERC – 0 fejl og 0 advarsler (kicad-cli sch erc): **PASS**

- `INFO` Rå ERC (uden undtagelser): 3 overtrædelser (2 fejl, 1 advarsler)
- `PASS` Endelig ERC: 0 fejl, 0 advarsler (kicad-cli exit-kode 0)
- `PASS` 3 dokumenterede undtagelser skrevet, 3 genkendt af KiCad

### Dokumenterede ERC-undtagelser (architecture_plan.json → erc_undtagelser)

| ID | Overtrædelse | Ben | Krav | Begrundelse |
|---|---|---|---|---|
| ERC-U02 | Stifter af typen Output og Power output er forbundet | U4.7, PWR_FLAG | HW-FUN-006, EMC-PER-033 | VREF_2V5 drives af bufferen U4B (pin 7, op-amp-udgang = Output). PWR_FLAG er nødvendig, fordi +2V5-power-symbolerne er Power input, og en op-amp-udgang tæller ikke som forsyningsdriver i KiCads ERC. U4B er nettets eneste driver. |
| ERC-U01 | Stifter af typen Power output og Power output er forbundet | MOD1.27, VR1.3 | HW-FUN-001, HW-PER-005 | Arduino Nano forsynes udefra via +5V-benet (pin 27) fra VR1 (L7805CV). Nanos egen regulator er ubrugt (VIN/pin 30 er no-connect), så VR1 er den eneste reelle driver på VCC_5V. KiCad-symbolet modellerer +5V som Power output, hvilket giver en formel konflikt. |
| ERC-U03 | Stifter af typen Bidirectional og Power output er forbundet | MOD1.19, PWR_FLAG | HW-PER-030 | MOD1 A0 (pin 19) måler VREF_2V5 som analog indgang. Nano-symbolets A0 er typet Bidirectional (digital I/O), hvilket giver en advarsel mod PWR_FLAG. Benet bruges kun som ADC-indgang. |

Undtagelserne er skrevet som `erc_exclusions` i `.kicad_pro` og vises i KiCad 10's ERC-dialog som *Ekskluderet* med ovenstående begrundelse.

KiCad-standardindstillinger, der ignorerer kontroller: Global label only appears once in the schematic; Four connection points are joined together; SPICE model issue; Assigned footprint doesn't match footprint filters.

## K2 – Netliste-identitet: skematik = architecture_plan.json: **PASS**

- `PASS` 69 plannet sammenlignet, 0 afvigelser
- `INFO` 67 af 69 net bærer planens netnavn i KiCad; resten er koblet via project_netlist.json.
- `PASS` project_netlist.json (Fase 3) er i overensstemmelse med skematikken

## K3 – Ingen flydende indgange: **PASS**

- `PASS` U3.5 på STAGE2_IN (forventet STAGE2_IN, 4 forbindelser) [HW-FUN-026]
- `PASS` DC-bias 100 kΩ fra STAGE2_IN til VREF_2V5: R30 [HW-FUN-026]
- `PASS` C1.2 på KELVIN_F_POS (forventet KELVIN_F_POS, 4 forbindelser) [HW-SAF-020]
- `PASS` DC-bias 1 MΩ fra KELVIN_F_POS til VREF_2V5: R28 [HW-SAF-020]
- `PASS` C2.2 på KELVIN_F_NEG (forventet KELVIN_F_NEG, 4 forbindelser) [HW-SAF-020]
- `PASS` DC-bias 1 MΩ fra KELVIN_F_NEG til VREF_2V5: R29 [HW-SAF-020]
- `PASS` R19B.2 (= R42.2) på VREF_2V5 (forventet VREF_2V5, 26 forbindelser) [HW-FUN-026]
- `PASS` U5.9 på GND_SYS (forventet GND_SYS, 61 forbindelser) [HW-FUN-028]
- `PASS` U5.10 på GND_SYS (forventet GND_SYS, 61 forbindelser) [HW-FUN-028]
- `PASS` U4.3 på VREF_2V5 (forventet VREF_2V5, 26 forbindelser) [HW-FUN-027]
- `PASS` C15.2 på GND_SYS (forventet GND_SYS, 61 forbindelser) [HW-PER-029]
- `INFO` MOD1.18 ubrugt, men ikke flydende: AREF – afkoblet med 100 nF til GND på Nano-printet (ADC bruger AVCC)
- `INFO` MOD1.28 ubrugt, men ikke flydende: RESET – 10 kΩ pull-up til 5 V på Nano-printet
- `INFO` MOD1.3 ubrugt, men ikke flydende: RESET – 10 kΩ pull-up til 5 V på Nano-printet
- `INFO` MOD1.30 ubrugt, men ikke flydende: VIN – modulets regulatorindgang; Nano forsynes via +5V (ERC-U01)
- `PASS` Generelt: 62 Input/Power input-ben kontrolleret, 0 uden driver

## K4 – Afkobling mellem VCC_5V og GND_SYS (systemside) / VCC_USB_PC og GND_USB_PC (U6, PC-side): **PASS**

- `PASS` C5 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C5 afkobler U1 ben 8/4 (nettene GND_SYS / VCC_5V)
- `PASS` C6 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C6 afkobler U2 ben 8/4 (nettene GND_SYS / VCC_5V)
- `PASS` C7 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C7 afkobler U3 ben 8/4 (nettene GND_SYS / VCC_5V)
- `PASS` C8 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C8 afkobler U4 ben 8/4 (nettene GND_SYS / VCC_5V)
- `PASS` C9_U5 (= C25) mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C25 afkobler U5 ben 16/8 (nettene GND_SYS / VCC_5V)
- `PASS` C10_U6 (= C26) mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C26 afkobler U6 ben 1/4 (nettene GND_SYS / VCC_5V)
- `PASS` C11_ISO (= C27) mellem GND_USB_PC / VCC_USB_PC (forventet GND_USB_PC / VCC_USB_PC)
- `PASS`   C27 afkobler U6 ben 8/5 (nettene GND_USB_PC / VCC_USB_PC)
- `PASS` C28 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C28 afkobler U8 ben 8/4 (nettene GND_SYS / VCC_5V)
- `PASS` C29 mellem GND_SYS / VCC_5V (forventet GND_SYS / VCC_5V)
- `PASS`   C29 afkobler U9 ben 16/8 (nettene GND_SYS / VCC_5V)
- `PASS` U1 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U2 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U3 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U4 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U5 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U6 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U8 har mindst én korrekt forbundet afkoblingskondensator
- `PASS` U9 har mindst én korrekt forbundet afkoblingskondensator
- `INFO` C21 ved MOD2 ben 8/2: GND_SYS / VREF_2V5 (referenceafkobling, ikke omfattet af EMC-PER-034)

## K5 – Galvanisk adskillelse GND_SYS/VCC_5V ↔ GND_USB_PC/VCC_USB_PC: **PASS**

- `PASS` GND_SYS og GND_USB_PC er adskilte net
- `PASS` VCC_5V og VCC_USB_PC er adskilte net
- `PASS` GND_SYS og VCC_USB_PC er adskilte net
- `PASS` VCC_5V og GND_USB_PC er adskilte net
- `PASS` PC-sidens net (via alle komponenter undtagen U6): GND_USB_PC, ISO_RX_PC, ISO_TX_PC, VCC_USB_PC – ingen systemnet nås
- `PASS` U6 ben 1 (VCC_5V) er på systemsiden
- `PASS` U6 ben 2 (MCU_RX) er på systemsiden
- `PASS` U6 ben 3 (MCU_TX) er på systemsiden
- `PASS` U6 ben 4 (GND_SYS) er på systemsiden
- `PASS` U6 ben 5 (GND_USB_PC) er på PC-siden
- `PASS` U6 ben 6 (ISO_RX_PC) er på PC-siden
- `PASS` U6 ben 7 (ISO_TX_PC) er på PC-siden
- `PASS` U6 ben 8 (VCC_USB_PC) er på PC-siden
- `PASS` MOD6 (USB-TTL) forbinder kun til PC-sidens net: GND_USB_PC, ISO_RX_PC, ISO_TX_PC, VCC_USB_PC

## K6 – Kelvin FORCE/SENSE adskilt helt ud til J1: **PASS**

- `PASS` Fire forskellige net: KELVIN_F_POS, KELVIN_S_POS, KELVIN_S_NEG, KELVIN_F_NEG
- `PASS` KELVIN_F_POS når J1 via præcis ét ben (J1.1)
- `PASS` KELVIN_S_POS når J1 via præcis ét ben (J1.2)
- `PASS` KELVIN_S_NEG når J1 via præcis ét ben (J1.3)
- `PASS` KELVIN_F_NEG når J1 via præcis ét ben (J1.4)

## K7 – No-connect-ben er reelt ubrugte: **PASS**

- `PASS` 22 no-connect-ben kontrolleret, 0 forbundet ved en fejl

## Kørsel

```powershell
python verify_electrical.py
```

Exit-kode 0 = alle kontrolpunkter PASS, 1 = mindst ét FAIL, 2 = opsætningsfejl.
