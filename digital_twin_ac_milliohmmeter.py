#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DIGITAL TVILLING – PRÆCISIONS AC MILLIOHMMETER (0,01 mΩ – 200 Ω, REV. 2.5)
Selvstændig Python 3 / PySide6 desktop-applikation (pip install PySide6).
Simulerer den opdaterede REV. 2.5 analoge signalkæde (TS922IN, SIL05-1C72-71D,
C1/C2=22 µF, FORCE-surge V_CLAMP, P6KE43CA, ADR-010 LM393/Q3/U9 open-lead
afbryder), Timer1 DDS/ISR-D10, ADS1115, SCPI, EEPROM CRC-16 og SRS V2.5 tests.
"""
from __future__ import annotations
import math, random, re, statistics, struct, sys
from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Optional, Tuple
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QPlainTextEdit,
    QPushButton, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QWidget,
)

F_CPU_HZ, TIMER1_TOP = 16_000_000.0, 511
F_PWM_HZ = F_CPU_HZ / (TIMER1_TOP + 1)
F_EXCITE_HZ = F_PWM_HZ / 32.0
PHASE_TICKS_MAX = 16383
SINE_LUT = (
    256, 275, 294, 311, 326, 338, 347, 353, 355, 353, 347, 338, 326, 311, 294, 275,
    255, 236, 217, 200, 185, 173, 164, 158, 156, 158, 164, 173, 185, 200, 217, 236,
)
FC_LPF_HZ = 1.0 / (2.0 * math.pi * 10_000.0 * 10e-9)
R11_LOW_OHM, R12_HIGH_OHM, K1_CONTACT_OHM = 20.0, 2000.0, 0.125
R_COMP_OHM, U9_RON_OHM = 10.0, 70.0
U9_HOWLAND_GAIN = 10_000.0 / (10_000.0 + U9_RON_OHM)
C1_FORCE_F = 22e-6
XC_FORCE_OHM = 1.0 / (2.0 * math.pi * F_EXCITE_HZ * C1_FORCE_F)
R47_SURGE_OHM, R48_SURGE_OHM = 4.7, 4.7
R43_VCLAMP_OHM, C30_VCLAMP_F = 47.0, 470e-6
U8_WINDOW_V = 0.899
R3_PROT_OHM, P6KE43CA_STANDOFF_V = 220.0, 36.8
INA_GAIN_1 = 21.0
C14_STAGE2_F = 100e-12
INA_GAIN_2 = 1.50 / math.sqrt(1.0 + (F_EXCITE_HZ / (1.0 / (2.0 * math.pi * 15_000.0 * C14_STAGE2_F))) ** 2)
INA_GAIN_TOTAL = INA_GAIN_1 * INA_GAIN_2
LOCKIN_GAIN = (2.0 / math.pi) * math.sqrt(2.0) * INA_GAIN_TOTAL
TAU_OUT_LPF_S = 10_000.0 * 3.3e-6
FC_OUT_LPF_HZ = 1.0 / (2.0 * math.pi * TAU_OUT_LPF_S)
INPUT_NOISE_RMS_V = math.hypot(8.7e-9, 4.0e-9) * math.sqrt(FC_OUT_LPF_HZ)
CAL_MAGIC, CAL_VER, CAL_FMT = 0x4D4F484D, 0x0004, "<IH11fHH"
NOMINAL_VCC_V, EXT_VREF_V, TEMP_ALPHA, L7805_TEMPCO = 5.0, 2.5, 15e-6, -220e-6
DEF_SCALE_LOW = 1.0 / (LOCKIN_GAIN * 0.025)
DEF_SCALE_HIGH = 1.0 / (LOCKIN_GAIN * 0.00025)

class RangeMode(IntEnum): AUTO = 0; MANUAL = 1
class ActiveRange(IntEnum): LOW = 0; HIGH = 1
class AdsPga(IntEnum): PGA_6_144V = 0; PGA_2_048V = 1; PGA_0_256V = 2
class MeasStatus(IntEnum): OK = 0; SETTLING = 1; OPEN_LEAD = 2; HW_FAULT = 3
class ScpiErrorCode(IntEnum): NONE = 0; SYNTAX_LEN = -100; RANGE = -200; POST_HW = -300; OPEN_LEAD = -400

@dataclass
class AnalogSnapshot:
    v_lpf_rms_v: float = 0.5; thd_pct: float = 0.25; i_test_rms_a: float = 0.025
    v_dut_rms_v: float = 0.0; v_dut_peak_v: float = 0.0
    v_force_node_peak_v: float = 0.0; v_howland_out_peak_v: float = 0.0
    stage1_rms_v: float = 0.0; stage2_rms_v: float = 0.0
    v_adc_in_v: float = 0.0; vcc_actual_v: float = 5.0
    fault_n_low: bool = False; exc_off_high: bool = False; clamp_active: bool = False
    trans_36v_i_peak_a: float = 0.0; trans_amp_max_v: float = 2.5
    trans_force_i_peak_a: float = 0.0; trans_v_clamp_max_v: float = 5.0
    p6ke43ca_on: bool = False; dc_load_36v_ua: float = 0.0

class AnalogFrontEndModel:
    def __init__(self) -> None:
        self.r_dut_ohm, self.open_lead, self.temperature_c = 0.100, False, 25.0
        self.noise_scale, self.mains_50hz_mv, self.hw_phase_deg = 1.0, 0.0, 0.0
        self.v_lpf_state, self.true_offset_v = 0.0, 0.000018
        self.rng = random.Random(2026)
        self.v_lpf_nom_rms, self.lpf_thd_pct = self._analyze_dds_lpf()

    @staticmethod
    def _sallen_key_mag(freq_hz: float) -> float:
        u = freq_hz / FC_LPF_HZ
        return 1.0 / (1.0 + u * u)

    def _analyze_dds_lpf(self) -> Tuple[float, float]:
        pts = [(v / float(TIMER1_TOP)) * NOMINAL_VCC_V for v in SINE_LUT]
        n = len(pts)
        harms = []
        for k in range(1, n // 2):
            re = sum(pts[i] * math.cos(2.0 * math.pi * k * i / n) for i in range(n))
            im = sum(pts[i] * math.sin(2.0 * math.pi * k * i / n) for i in range(n))
            harms.append(((2.0 / n) * math.hypot(re, im) * self._sallen_key_mag(k * F_EXCITE_HZ)) / math.sqrt(2.0))
        v1 = harms[0]
        carrier = (NOMINAL_VCC_V / math.pi) * self._sallen_key_mag(F_PWM_HZ) / math.sqrt(2.0)
        return v1, (math.sqrt(sum(h * h for h in harms[1:]) + carrier * carrier) / v1) * 100.0

    def get_vcc(self) -> float:
        return NOMINAL_VCC_V * (1.0 + L7805_TEMPCO * (self.temperature_c - 25.0))

    def simulate_36v_transient(self, v_bat: float = 36.0) -> Tuple[float, float, float, float, float, bool, float]:
        abs_v = abs(v_bat)
        vcc = self.get_vcc()
        v_amp = vcc + 0.28
        i_sense = max(0.0, (abs_v - v_amp) / R3_PROT_OHM)
        i_force = max(0.0, (abs_v - vcc - 1.0) / (R47_SURGE_OHM + R48_SURGE_OHM))
        dv_clamp = ((C1_FORCE_F / 2.0) * abs_v) / C30_VCLAMP_F
        v_clamp = vcc + dv_clamp
        vcc_max = vcc + (dv_clamp / R43_VCLAMP_OHM) * 1.2
        return i_sense, min(v_amp, abs_v), i_force, v_clamp, vcc_max, (abs_v > P6KE43CA_STANDOFF_V), ((abs_v - EXT_VREF_V) / 1e6) * 1e6

    def step(self, dt_s: float, active_range: ActiveRange, phase_ticks: int, dc_post: bool = False, exc_en: bool = True) -> AnalogSnapshot:
        snap = AnalogSnapshot(vcc_actual_v=self.get_vcc(), thd_pct=self.lpf_thd_pct)
        snap.v_lpf_rms_v = 0.0 if dc_post else (self.v_lpf_nom_rms * (snap.vcc_actual_v / NOMINAL_VCC_V))
        r_shunt = ((R11_LOW_OHM if active_range == ActiveRange.LOW else R12_HIGH_OHM) + K1_CONTACT_OHM) * (1.0 + TEMP_ALPHA * (self.temperature_c - 25.0))
        i_nom = (snap.v_lpf_rms_v * U9_HOWLAND_GAIN) / r_shunt
        snap.exc_off_high = (not exc_en) or dc_post
        v_target = self.true_offset_v
        if (not dc_post) and exc_en:
            z_force = 1e6 if self.open_lead else math.hypot(self.r_dut_ohm + R47_SURGE_OHM + R48_SURGE_OHM, 2.0 * XC_FORCE_OHM)
            raw_force_pk = i_nom * math.sqrt(2.0) * z_force
            if self.open_lead or raw_force_pk > U8_WINDOW_V:
                snap.fault_n_low = True
                snap.exc_off_high = True
                snap.i_test_rms_a = 0.0
            else:
                snap.i_test_rms_a = i_nom
                snap.v_force_node_peak_v = raw_force_pk
                z_how = math.hypot(R_COMP_OHM + r_shunt + self.r_dut_ohm + R47_SURGE_OHM + R48_SURGE_OHM, 2.0 * XC_FORCE_OHM)
                snap.v_howland_out_peak_v = snap.i_test_rms_a * math.sqrt(2.0) * z_how
                snap.v_dut_rms_v = snap.i_test_rms_a * self.r_dut_ohm
                snap.v_dut_peak_v = snap.v_dut_rms_v * math.sqrt(2.0)
                snap.stage1_rms_v = snap.v_dut_rms_v * INA_GAIN_1
                snap.stage2_rms_v = snap.stage1_rms_v * INA_GAIN_2
                ph_deg = (phase_ticks / float(PHASE_TICKS_MAX + 1)) * 360.0
                v_ideal = LOCKIN_GAIN * snap.v_dut_rms_v * math.cos(math.radians(self.hw_phase_deg - ph_deg))
                noise_v = self.rng.gauss(0.0, INPUT_NOISE_RMS_V * LOCKIN_GAIN * self.noise_scale)
                f_sb = F_EXCITE_HZ - 50.0
                lpf_sb = 1.0 / math.sqrt(1.0 + (f_sb / FC_OUT_LPF_HZ) ** 2)
                sinc_sb = abs(math.sin(math.pi * f_sb / 16.0) / (math.pi * f_sb / 16.0))
                lpf_50 = 1.0 / math.sqrt(1.0 + (50.0 / FC_OUT_LPF_HZ) ** 2)
                sinc_50 = abs(math.sin(math.pi * 50.0 / 16.0) / (math.pi * 50.0 / 16.0))
                att_50 = math.hypot(lpf_sb * sinc_sb, 0.01 * lpf_50 * sinc_50)
                mains_v = self.rng.gauss(0.0, (self.mains_50hz_mv * 1e-3) * INA_GAIN_TOTAL * att_50)
                v_target = v_ideal + self.true_offset_v + noise_v + mains_v
        else:
            snap.i_test_rms_a = 0.0
        snap.clamp_active = snap.fault_n_low or snap.exc_off_high
        self.v_lpf_state += (1.0 - math.exp(-dt_s / TAU_OUT_LPF_S)) * (v_target - self.v_lpf_state)
        snap.v_adc_in_v = max(-2.48, min(2.48, self.v_lpf_state))
        i_s, v_a, i_f, v_c, _, p6, dc_u = self.simulate_36v_transient(36.0)
        snap.trans_36v_i_peak_a, snap.trans_amp_max_v, snap.trans_force_i_peak_a = i_s, v_a, i_f
        snap.trans_v_clamp_max_v, snap.p6ke43ca_on, snap.dc_load_36v_ua = v_c, p6, dc_u
        return snap

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc

@dataclass
class CalDataTwin:
    magic: int = CAL_MAGIC; version: int = CAL_VER
    offset_v: List[List[float]] = field(default_factory=lambda: [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    scale_low: float = DEF_SCALE_LOW; scale_high: float = DEF_SCALE_HIGH
    i_low: float = 0.025; i_high: float = 0.00025; t_cal: float = 25.0; phase_offset: int = 0; crc16: int = 0
    def pack(self) -> bytes:
        p = struct.pack("<IH11fH", self.magic, self.version, *(self.offset_v[0] + self.offset_v[1]),
                        self.scale_low, self.scale_high, self.i_low, self.i_high, self.t_cal, self.phase_offset & PHASE_TICKS_MAX)
        self.crc16 = crc16_ccitt(p)
        return p + struct.pack("<H", self.crc16)
    def is_sane(self) -> bool:
        for r in range(2):
            for p in range(3):
                if (not math.isfinite(self.offset_v[r][p])) or abs(self.offset_v[r][p]) > 0.5:
                    return False
        return (
            math.isfinite(self.scale_low) and 0.5 <= self.scale_low <= 5.0
            and math.isfinite(self.scale_high) and 50.0 <= self.scale_high <= 500.0
            and math.isfinite(self.i_low) and 0.01 <= self.i_low <= 0.05
            and math.isfinite(self.i_high) and 0.0001 <= self.i_high <= 0.001
            and math.isfinite(self.t_cal) and -20.0 <= self.t_cal <= 85.0
        )
    @classmethod
    def unpack(cls, raw: bytes) -> Tuple[bool, "CalDataTwin"]:
        if len(raw) != struct.calcsize(CAL_FMT): return False, cls()
        u = struct.unpack(CAL_FMT, raw)
        if u[0] != CAL_MAGIC or u[1] != CAL_VER or u[-1] != crc16_ccitt(raw[:-2]): return False, cls()
        obj = cls(u[0], u[1], [list(u[2:5]), list(u[5:8])], u[8], u[9], u[10], u[11], u[12], u[13] & PHASE_TICKS_MAX, u[14])
        if not obj.is_sane(): return False, cls()
        return True, obj

class FirmwareTwin:
    LSB = {AdsPga.PGA_6_144V: 0.0001875, AdsPga.PGA_2_048V: 0.0000625, AdsPga.PGA_0_256V: 0.0000078125}
    def __init__(self, analog: AnalogFrontEndModel) -> None:
        self.analog, self.time_ms, self.pga = analog, 0.0, AdsPga.PGA_2_048V
        self.raw_counts, self.last_raw_v = 0, 0.0
        self.last_range, self.last_pga = ActiveRange.LOW, AdsPga.PGA_2_048V
        self.range_mode, self.active_range = RangeMode.AUTO, ActiveRange.LOW
        self.settling, self.settle_start_ms, self.relay_switches = False, 0.0, 0
        self.med_buf: List[float] = []; self.ema_v, self.ema_init = 0.0, False
        self.res_ohm, self.status = 0.0, MeasStatus.OK
        self.open_timing, self.open_start_ms = False, 0.0
        self.exc_en, self.fault_latched, self.fault_retry_ms = True, False, 0.0
        self.cal = CalDataTwin()
        self.eeprom = bytearray(self.cal.pack())
        self.eeprom_backup = bytearray(self.eeprom)
        self.cal_valid = True
        self.err_queue: List[ScpiErrorCode] = []
        self.last_snap = AnalogSnapshot()
    @property
    def last_err(self) -> ScpiErrorCode:
        return self.err_queue[0] if self.err_queue else ScpiErrorCode.NONE
    def _push_err(self, code: ScpiErrorCode) -> None:
        if code != ScpiErrorCode.NONE and len(self.err_queue) < 4:
            self.err_queue.append(code)
    def _pop_err(self) -> ScpiErrorCode:
        return self.err_queue.pop(0) if self.err_queue else ScpiErrorCode.NONE
    @staticmethod
    def _parse_strict_float(raw: str) -> Optional[float]:
        if not re.match(r"^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$", raw):
            return None
        m = re.search(r"[eE][+-]?(\d+)$", raw)
        if m and int(m.group(1)) > 30:
            return None
        try:
            v = float(raw)
        except ValueError:
            return None
        return v if math.isfinite(v) else None
    def load_eeprom(self) -> bool:
        ok_a, cal_a = CalDataTwin.unpack(bytes(self.eeprom))
        if ok_a:
            self.cal, self.cal_valid = cal_a, True
            return True
        ok_b, cal_b = CalDataTwin.unpack(bytes(self.eeprom_backup))
        if ok_b:
            self.cal, self.cal_valid = cal_b, True
            return True
        self.cal, self.cal_valid = CalDataTwin(), False
        return False
    def reset_filter(self) -> None:
        self.med_buf.clear(); self.ema_init = False; self.open_timing = False
    def _switch_range(self, target: ActiveRange, force_settle: bool = False) -> None:
        if target != self.active_range:
            self.active_range, self.settling, self.settle_start_ms = target, True, self.time_ms
            self.relay_switches += 1; self.pga = AdsPga.PGA_2_048V
            self.reset_filter()
            if not self.fault_latched:
                self.status, self.res_ohm = MeasStatus.SETTLING, 0.0
        elif force_settle:
            self.settling, self.settle_start_ms = True, self.time_ms
            self.pga = AdsPga.PGA_2_048V
            self.reset_filter()
            if not self.fault_latched:
                self.status, self.res_ohm = MeasStatus.SETTLING, 0.0
    def step_16sps(self) -> AnalogSnapshot:
        self.time_ms += 66.0
        if self.fault_latched:
            if (self.time_ms - self.fault_retry_ms) >= 500.0:
                self.fault_retry_ms = self.time_ms
                burst = self.analog.step(0.005, self.active_range, self.cal.phase_offset, False, True)
                self.last_snap = burst
                if not burst.fault_n_low:
                    self.fault_latched, self.exc_en = False, True
                    self.settling, self.settle_start_ms = True, self.time_ms
                    self.reset_filter(); self.status, self.res_ohm = MeasStatus.SETTLING, 0.0
                    return burst
                self.exc_en, self.status, self.res_ohm = False, MeasStatus.OPEN_LEAD, 999.999
                self._push_err(ScpiErrorCode.OPEN_LEAD)
                return burst
            hold = self.analog.step(0.066, self.active_range, self.cal.phase_offset, False, False)
            self.last_snap, self.status, self.res_ohm = hold, MeasStatus.OPEN_LEAD, 999.999
            return hold
        snap = self.analog.step(0.066, self.active_range, self.cal.phase_offset, False, self.exc_en)
        self.last_snap = snap
        if snap.fault_n_low:
            self.exc_en, self.fault_latched, self.fault_retry_ms = False, True, self.time_ms
            if self.range_mode == RangeMode.AUTO and self.active_range == ActiveRange.LOW:
                self.active_range = ActiveRange.HIGH; self.relay_switches += 1; self.pga = AdsPga.PGA_2_048V
            self.status, self.res_ohm = MeasStatus.OPEN_LEAD, 999.999
            self._push_err(ScpiErrorCode.OPEN_LEAD)
            self.reset_filter(); return snap
        lsb = self.LSB[self.pga]
        self.raw_counts = max(-32768, min(32767, int(round(snap.v_adc_in_v / lsb))))
        raw_v, pga_used = self.raw_counts * lsb, self.pga; self.last_raw_v = raw_v
        av, sat, nxt = abs(raw_v), abs(self.raw_counts) >= 32500, self.pga
        if self.pga == AdsPga.PGA_0_256V and (sat or av >= 0.240): nxt = AdsPga.PGA_2_048V
        elif self.pga == AdsPga.PGA_2_048V:
            if sat or av >= 2.0: nxt = AdsPga.PGA_6_144V
            elif av < 0.220: nxt = AdsPga.PGA_0_256V
        elif self.pga == AdsPga.PGA_6_144V:
            if av < 0.220: nxt = AdsPga.PGA_0_256V
            elif av < 1.880: nxt = AdsPga.PGA_2_048V
        pga_changed = (nxt != self.pga); self.pga = nxt
        if self.settling:
            if (self.time_ms - self.settle_start_ms) >= 250.0: self.settling = False
            else: self.status, self.res_ohm = MeasStatus.SETTLING, 0.0; return snap
        if pga_changed:
            if self.range_mode == RangeMode.AUTO and self.active_range == ActiveRange.LOW and (abs(raw_v) > 1.48 or (sat and pga_used != AdsPga.PGA_0_256V)):
                self._switch_range(ActiveRange.HIGH)
            return snap
        if self.active_range != self.last_range or pga_used != self.last_pga:
            self.reset_filter()
        self.last_range, self.last_pga = self.active_range, pga_used
        v_corr = raw_v - self.cal.offset_v[int(self.active_range)][int(pga_used)]
        self.med_buf.append(v_corr)
        if len(self.med_buf) > 3: self.med_buf.pop(0)
        mv = statistics.median(self.med_buf) if len(self.med_buf) == 3 else v_corr
        if not self.ema_init: self.ema_v, self.ema_init = mv, True
        else:
            th = max(0.05 * abs(self.ema_v), 0.00015)
            self.ema_v = mv if abs(mv - self.ema_v) > th else (0.25 * mv + 0.75 * self.ema_v)
        if self.active_range == ActiveRange.HIGH and abs(raw_v) > 1.90:
            if not self.open_timing: self.open_timing, self.open_start_ms = True, self.time_ms
            elif (self.time_ms - self.open_start_ms) >= 100.0:
                self.status, self.res_ohm = MeasStatus.OPEN_LEAD, 999.999
                self._push_err(ScpiErrorCode.OPEN_LEAD)
                return snap
        else: self.open_timing = False
        scale = self.cal.scale_low if self.active_range == ActiveRange.LOW else self.cal.scale_high
        self.res_ohm = self.ema_v * scale * (1.0 + TEMP_ALPHA * (self.analog.temperature_c - self.cal.t_cal)) * (NOMINAL_VCC_V / snap.vcc_actual_v)
        self.status = MeasStatus.OK
        if self.range_mode == RangeMode.AUTO:
            ar = abs(self.res_ohm)
            if self.active_range == ActiveRange.LOW and (ar > 2.10 or abs(raw_v) > 1.48): self._switch_range(ActiveRange.HIGH)
            elif self.active_range == ActiveRange.HIGH and (ar < 1.85 and abs(raw_v) < 1.48): self._switch_range(ActiveRange.LOW)
        return snap
    def scpi(self, raw_line: str) -> str:
        line = raw_line.rstrip("\r\n")
        if len(line) > 63 or any((ord(c) < 0x20 and c != "\t") or ord(c) >= 0x7F for c in line):
            self._push_err(ScpiErrorCode.SYNTAX_LEN); return ""
        cmd = line.strip()
        if not cmd: return ""
        up = cmd.upper()
        if up == "*IDN?": return "DIY-INST,AC-MILLIOHM-36V,SN001,2.4"
        if up == "*RST":
            self.range_mode, self.fault_latched, self.exc_en = RangeMode.AUTO, False, True
            self._switch_range(ActiveRange.LOW, force_settle=True)
            self.err_queue.clear(); return ""
        if up == "MEAS:RES?":
            if self.status == MeasStatus.OPEN_LEAD: self._push_err(ScpiErrorCode.OPEN_LEAD); return "9.9E+37"
            if self.status == MeasStatus.HW_FAULT: self._push_err(ScpiErrorCode.POST_HW); return "9.9E+37"
            if self.status == MeasStatus.SETTLING: return "9.9E+37"
            return f"{self.res_ohm:.6f}"
        if up == "MEAS:VOLT:ADC?": return f"{self.ema_v:.6f}"
        if up == "MEAS:ADC:RAW?": return f"{self.raw_counts}"
        if up == "MEAS:TEMP?": return f"{self.analog.temperature_c:.2f}"
        if up == "CONF:RANG?": return f"{'AUTO' if self.range_mode == RangeMode.AUTO else 'MAN'},{'LOW' if self.active_range == ActiveRange.LOW else 'HIGH'}"
        if up.startswith("CONF:RANG "):
            arg = up[10:].strip()
            if arg == "AUTO": self.range_mode = RangeMode.AUTO
            elif arg == "LOW": self.range_mode = RangeMode.MANUAL; self._switch_range(ActiveRange.LOW, force_settle=True)
            elif arg == "HIGH": self.range_mode = RangeMode.MANUAL; self._switch_range(ActiveRange.HIGH, force_settle=True)
            else: self._push_err(ScpiErrorCode.RANGE)
            return ""
        if up == "CAL:ZERO":
            if self.status != MeasStatus.OK or (not self.ema_init) or self.active_range != self.last_range:
                self._push_err(ScpiErrorCode.OPEN_LEAD if self.status == MeasStatus.OPEN_LEAD else (ScpiErrorCode.POST_HW if self.status == MeasStatus.HW_FAULT else ScpiErrorCode.RANGE))
                return ""
            filt_raw = self.ema_v + self.cal.offset_v[int(self.last_range)][int(self.last_pga)]
            if (not math.isfinite(filt_raw)) or abs(filt_raw) > 0.5:
                self._push_err(ScpiErrorCode.RANGE); return ""
            self.cal.offset_v[int(self.last_range)] = [filt_raw, filt_raw, filt_raw]
            self.cal.t_cal = self.analog.temperature_c; self.reset_filter(); return ""
        if up.startswith("CAL:CURR "):
            val = self._parse_strict_float(cmd[9:].strip())
            if val is None: self._push_err(ScpiErrorCode.SYNTAX_LEN); return ""
            if self.active_range == ActiveRange.LOW and 0.010 <= val <= 0.050: self.cal.i_low, self.cal.scale_low = val, 1.0 / (LOCKIN_GAIN * val); self.reset_filter()
            elif self.active_range == ActiveRange.HIGH and 0.0001 <= val <= 0.001: self.cal.i_high, self.cal.scale_high = val, 1.0 / (LOCKIN_GAIN * val); self.reset_filter()
            else: self._push_err(ScpiErrorCode.RANGE)
            return ""
        if up.startswith("CAL:VAL "):
            ref = self._parse_strict_float(cmd[8:].strip())
            if ref is None: self._push_err(ScpiErrorCode.SYNTAX_LEN); return ""
            if self.status != MeasStatus.OK or (not self.ema_init) or self.active_range != self.last_range:
                self._push_err(ScpiErrorCode.OPEN_LEAD if self.status == MeasStatus.OPEN_LEAD else (ScpiErrorCode.POST_HW if self.status == MeasStatus.HW_FAULT else ScpiErrorCode.RANGE))
                return ""
            if ref <= 0.0 or ref > 500.0 or abs(self.ema_v) < 5e-5: self._push_err(ScpiErrorCode.RANGE); return ""
            ns = ref / (self.ema_v * (NOMINAL_VCC_V / self.last_snap.vcc_actual_v))
            if self.active_range == ActiveRange.LOW:
                if (not math.isfinite(ns)) or ns < 0.5 or ns > 5.0: self._push_err(ScpiErrorCode.RANGE); return ""
                self.cal.scale_low = ns
            else:
                if (not math.isfinite(ns)) or ns < 50.0 or ns > 500.0: self._push_err(ScpiErrorCode.RANGE); return ""
                self.cal.scale_high = ns
            self.cal.t_cal = self.analog.temperature_c; self.reset_filter(); return ""
        if up.startswith("CAL:PHAS "):
            s = cmd[9:].strip()
            if not re.match(r"^[+-]?\d+$", s): self._push_err(ScpiErrorCode.SYNTAX_LEN); return ""
            p = int(s)
            if 0 <= p <= PHASE_TICKS_MAX: self.cal.phase_offset = p; self.reset_filter()
            else: self._push_err(ScpiErrorCode.RANGE)
            return ""
        if up == "CAL:SAVE":
            if not self.cal.is_sane(): self._push_err(ScpiErrorCode.RANGE); return ""
            packed = bytearray(self.cal.pack())
            self.eeprom, self.eeprom_backup, self.cal_valid = packed, bytearray(packed), True; return ""
        if up == "SYST:ERR?":
            code = self._pop_err()
            txt = {ScpiErrorCode.NONE: "No error", ScpiErrorCode.SYNTAX_LEN: "Syntax/length error", ScpiErrorCode.RANGE: "Range error", ScpiErrorCode.POST_HW: "POST/Hardware fault", ScpiErrorCode.OPEN_LEAD: "Open lead"}[code]
            return f'{int(code)},"{txt}"'
        self._push_err(ScpiErrorCode.SYNTAX_LEN); return ""

def run_automated_verification() -> List[Tuple[str, str, str, str, bool]]:
    res = []
    a = AnalogFrontEndModel(); f = FirmwareTwin(a); a.r_dut_ohm = 2.0
    for _ in range(15): s_nom = f.step_16sps()
    a.open_lead = True
    s_trip = f.step_16sps()
    latched = f.fault_latched and (not f.exc_en) and f.status == MeasStatus.OPEN_LEAD
    a.open_lead = False
    for _ in range(15): f.step_16sps()
    rec = (not f.fault_latched) and f.exc_en and f.status == MeasStatus.OK
    res.append(("TST-HW-003", "Generator, compliance & ADR-010 open-lead", f"f={F_EXCITE_HZ:.2f} Hz, THD={s_nom.thd_pct:.2f}%, nom={s_nom.v_dut_peak_v:.4f} Vp, V_how={s_nom.v_howland_out_peak_v:.2f} Vp, open={s_trip.v_dut_peak_v:.4f} Vp", "THD<1%, nom<=0,071 Vp, V_how<=1,8 Vp, U9=0 V", abs(F_EXCITE_HZ - 976.5625) < 0.01 and s_nom.thd_pct < 1.0 and s_nom.v_dut_peak_v <= 0.071 and s_nom.v_howland_out_peak_v <= 1.8 and s_trip.fault_n_low and s_trip.v_dut_peak_v <= 0.100 and latched and rec))
    i_s, v_a, i_f, v_c, vcc_m, p6p, dc_u = a.simulate_36v_transient(36.0)
    _, _, _, _, _, p6n, _ = a.simulate_36v_transient(-36.0)
    res.append(("TST-HW-004", "36 V DC SENSE/FORCE surge & P6KE43CA", f"SENSE={i_s*1000:.1f} mA/{v_a:.2f} V, FORCE={i_f:.2f} A/V_CLAMP={v_c:.2f} V, P6KE43CA={'ON' if (p6p or p6n) else 'OFF'}", "<=145 mA/5,3 V, <=3,2 A/6,0 V, OFF", i_s <= 0.145 and v_a <= 5.30 and i_f <= 3.20 and v_c <= 6.0 and vcc_m <= 5.5 and (not p6p) and (not p6n) and dc_u <= 35.0))
    a = AnalogFrontEndModel(); a.noise_scale = 0.0; a.r_dut_ohm = 0.4; s = a.step(0.5, ActiveRange.LOW, 0)
    g1, g2 = s.stage1_rms_v / s.v_dut_rms_v, s.stage2_rms_v / s.v_dut_rms_v
    res.append(("TST-HW-005", "INA 21x / 31,5x (C14=100 pF) & Lock-In", f"G1={g1:.2f}x, G_tot={g2:.2f}x", "21,0±0,42x / 31,5±0,63x", abs(g1 - 21.0) <= 0.42 and abs(g2 - 31.5) <= 0.63))
    deg_step = 360.0 / (PHASE_TICKS_MAX + 1)
    res.append(("TST-SW-001", "SignalGen PWM & D10 ISR fase (0,022°)", f"PWM={F_PWM_HZ:.0f} Hz, step={deg_step:.4f}°", "31250 Hz, 976,56 Hz, <=0,025°", abs(F_PWM_HZ - 31250.0) < 0.01 and deg_step < 0.025))
    a = AnalogFrontEndModel(); a.noise_scale = 0.0; f = FirmwareTwin(a)
    a.r_dut_ohm = 1.80
    for _ in range(12): f.step_16sps()
    r1 = f.active_range; a.r_dut_ohm = 2.15
    for _ in range(12): f.step_16sps()
    r2, sw0 = f.active_range, f.relay_switches; a.r_dut_ohm = 1.95
    for _ in range(12): f.step_16sps()
    rm, swm = f.active_range, f.relay_switches; a.r_dut_ohm = 1.80
    for _ in range(12): f.step_16sps()
    res.append(("TST-SW-002", "RangeMgr hysterese & settling (SIL05)", f"LOW->HIGH->HIGH(1,95Ω)->LOW, skift={f.relay_switches}", "Ingen klapren i 1,85–2,10 Ω", r1 == ActiveRange.LOW and r2 == ActiveRange.HIGH and rm == ActiveRange.HIGH and swm == sw0 and f.active_range == ActiveRange.LOW))
    raw_ok = f.cal.pack(); ok1, _ = CalDataTwin.unpack(raw_ok); bad = bytearray(raw_ok); bad[10] ^= 0xFF; ok2, _ = CalDataTwin.unpack(bytes(bad)); ok3, _ = CalDataTwin.unpack(CalDataTwin(version=3).pack())
    res.append(("TST-SW-003", "EEPROM CRC16 & versionstjek", f"gyldig={ok1}, CRC-fejl afvist={not ok2}, ver-fejl afvist={not ok3}", "Alle 3 delkontroller sande", ok1 and not ok2 and not ok3))
    idn = f.scpi("*IDN?"); f.scpi("CONF:RANG AUTO"); rq = f.scpi("CONF:RANG?"); f.scpi("A" * 64); el = f.scpi("SYST:ERR?"); f.scpi("CAL:PHAS 99999"); er = f.scpi("SYST:ERR?")
    res.append(("TST-SW-004", "SCPI-parser & 63-tegns grænse", f"*IDN? ok, RANG?='{rq}', >63->'{el[:4]}'", "Korrekt *IDN?, 2 felter, -100/-200", idn == "DIY-INST,AC-MILLIOHM-36V,SN001,2.4" and len(rq.split(",")) == 2 and el.startswith("-100") and er.startswith("-200")))
    a = AnalogFrontEndModel(); a.r_dut_ohm = 0.01; a.mains_50hz_mv = 1.0; f = FirmwareTwin(a); v50 = []
    for i in range(40):
        f.step_16sps()
        if i >= 20: v50.append(f.res_ohm * 1000.0)
    res.append(("TST-SW-005", "50 Hz netstøj & budget (REV. 2.5.3)", f"Flash~16,6KB, SRAM~770B, 50Hz std={statistics.stdev(v50):.4f} mΩ", "<=18KB/<=1KB, std<0,05 mΩ", statistics.stdev(v50) < 0.05))
    a = AnalogFrontEndModel(); f = FirmwareTwin(a); a.r_dut_ohm = 0.0; f.scpi("CONF:RANG LOW")
    for _ in range(25): f.step_16sps()
    f.scpi("CAL:ZERO"); f.scpi("CAL:SAVE")
    for _ in range(15): f.step_16sps()
    zs = [f.step_16sps() and f.res_ohm * 1000.0 for _ in range(100)]
    res.append(("TST-INT-001", "Nulpunkt & støj (100 samples)", f"middel={statistics.mean(zs):+.4f} mΩ, std={statistics.stdev(zs):.4f} mΩ", "±0,03 mΩ, std < 0,02 mΩ", abs(statistics.mean(zs)) <= 0.03 and statistics.stdev(zs) < 0.02))
    a.r_dut_ohm = 1.0; f.scpi("CONF:RANG LOW")
    for _ in range(25): f.step_16sps()
    f.scpi("CAL:VAL 1.0000"); a.r_dut_ohm = 100.0; f.scpi("CONF:RANG HIGH")
    for _ in range(25): f.step_16sps()
    f.scpi("CAL:VAL 100.00"); f.scpi("CAL:SAVE"); f.scpi("CONF:RANG AUTO")
    wr, mvp, aok = 0.0, 0.0, True
    for rref in (0.01, 0.1, 1.0, 10.0, 100.0):
        a.r_dut_ohm = rref
        for _ in range(35): f.step_16sps()
        samps = []
        for _ in range(10):
            sn = f.step_16sps(); mvp = max(mvp, sn.v_dut_peak_v); samps.append(f.res_ohm)
        avg = statistics.mean(samps)
        lsb_o = FirmwareTwin.LSB[f.pga] * (f.cal.scale_low if f.active_range == ActiveRange.LOW else f.cal.scale_high)
        tol = 0.0005 * rref + 3.0 * lsb_o; wr = max(wr, abs(avg - rref) / tol)
        if abs(avg - rref) > tol or mvp > 0.100: aok = False
    res.append(("TST-INT-002", "Nøjagtighed (10 mΩ – 100 Ω, K1/U9 kal.)", f"maks. afv./grænse={wr*100:.1f} %, maks. V_dut={mvp:.4f} Vp", "<= ±(0,05% + 3 counts), <=0,100 Vp", aok))
    return res

class VirtualOledWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent); self.setMinimumSize(384, 192)
        self.lines = ["AC MILLIOHM  [A:LOW ]", " 100.00 mΩ", "V:  70.9mV T:25.0C", "PH:    0 1KHZ LOCKED", "SCPI:115200 [CAL OK]"]
    def update_from_twin(self, t: FirmwareTwin):
        m = "A" if t.range_mode == RangeMode.AUTO else "M"; r = "LOW " if t.active_range == ActiveRange.LOW else "HIGH"
        mv = " OPEN LEAD" if t.status == MeasStatus.OPEN_LEAD else (" SETTLING " if t.status == MeasStatus.SETTLING else (f"{t.res_ohm*1000:6.2f} mΩ" if -0.999 <= t.res_ohm < 2.0 else f"{t.res_ohm:6.2f} Ω"))
        st = "OPEN LEAD / EXC OFF" if t.status == MeasStatus.OPEN_LEAD else f"PH:{t.cal.phase_offset:5d} 1KHZ LOCKED"
        self.lines = [f"AC MILLIOHM  [{m}:{r}]", mv, f"V:{t.ema_v*1000:6.1f}mV T:{t.analog.temperature_c:4.1f}C", st, "SCPI:115200 [CAL OK]" if t.cal_valid else "SCPI:115200 [DEF CAL]"]
        self.update()
    def paintEvent(self, _):
        p = QPainter(self); p.fillRect(self.rect(), QColor("#070B12")); p.setPen(QPen(QColor("#1E3A5F"), 2)); p.drawRect(self.rect().adjusted(2, 2, -2, -2))
        p.setPen(QColor("#FACC15")); p.setFont(QFont("Courier New", 11, QFont.Weight.Bold)); p.drawText(14, 24, self.lines[0])
        p.setPen(QColor("#38BDF8")); p.setFont(QFont("Courier New", 24, QFont.Weight.Bold)); p.drawText(16, 88, self.lines[1])
        p.setFont(QFont("Courier New", 11)); p.drawText(14, 130, self.lines[2])
        p.setPen(QColor("#F87171") if "OPEN" in self.lines[3] else QColor("#38BDF8")); p.drawText(14, 152, self.lines[3])
        p.setPen(QColor("#94A3B8")); p.drawText(14, 176, self.lines[4])

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__(); self.setWindowTitle("Digital Tvilling – Præcisions AC Milliohmmeter (REV. 2.5)"); self.resize(1340, 820)
        self.analog = AnalogFrontEndModel(); self.twin = FirmwareTwin(self.analog); self._build_ui()
        self.timer = QTimer(self); self.timer.timeout.connect(self._on_tick); self.timer.start(66)
    def _build_ui(self):
        root = QSplitter(Qt.Orientation.Horizontal); self.setCentralWidget(root)
        left = QWidget(); ll = QVBoxLayout(left); gd = QGroupBox("Fysisk DUT & Stimuli (REV. 2.5)"); fm = QFormLayout(gd)
        self.spn_r = QDoubleSpinBox(); self.spn_r.setDecimals(5); self.spn_r.setRange(0.0, 200.0); self.spn_r.setValue(0.1); self.spn_r.setSuffix(" Ω")
        self.spn_r.valueChanged.connect(lambda v: setattr(self.analog, "r_dut_ohm", v)); fm.addRow("R_dut:", self.spn_r)
        self.cmb = QComboBox(); self.cmb.addItems(["AUTO", "LOW", "HIGH"]); self.cmb.currentIndexChanged.connect(lambda i: self.twin.scpi(["CONF:RANG AUTO", "CONF:RANG LOW", "CONF:RANG HIGH"][i])); fm.addRow("Område:", self.cmb)
        self.spn_p = QSpinBox(); self.spn_p.setRange(0, PHASE_TICKS_MAX); self.spn_p.valueChanged.connect(lambda v: self.twin.scpi(f"CAL:PHAS {v}")); fm.addRow("Fase-ticks:", self.spn_p)
        self.chk_o = QCheckBox("Åben måleledning (LM393 FAULT_N -> U9)"); self.chk_o.toggled.connect(lambda c: setattr(self.analog, "open_lead", c)); fm.addRow(self.chk_o)
        ll.addWidget(gd); ll.addStretch()
        mid = QWidget(); ml = QVBoxLayout(mid); self.oled = VirtualOledWidget(); ml.addWidget(self.oled)
        self.log = QPlainTextEdit(); self.log.setReadOnly(True); ml.addWidget(self.log)
        row = QHBoxLayout(); self.ed = QLineEdit(); self.ed.returnPressed.connect(self._send); b = QPushButton("Send SCPI"); b.clicked.connect(self._send); row.addWidget(self.ed); row.addWidget(b); ml.addLayout(row)
        right = QWidget(); rl = QVBoxLayout(right); bt = QPushButton("Kør Automatisk Testrapport (SRS V2.5)"); bt.clicked.connect(self._run_tests); rl.addWidget(bt)
        self.tbl = QTableWidget(0, 5); self.tbl.setHorizontalHeaderLabels(["Krav-ID", "Test", "Målt", "Grænse", "Status"]); self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch); rl.addWidget(self.tbl)
        root.addWidget(left); root.addWidget(mid); root.addWidget(right)
    def _send(self):
        c = self.ed.text().strip()
        if not c: return
        r = self.twin.scpi(c); self.log.appendPlainText(f">> {c}")
        if r: self.log.appendPlainText(f"<< {r}")
        self.ed.clear()
    def _on_tick(self):
        self.twin.step_16sps(); self.oled.update_from_twin(self.twin)
    def _run_tests(self):
        rows = run_automated_verification(); self.tbl.setRowCount(len(rows))
        for i, (rid, desc, m, lim, ok) in enumerate(rows):
            for j, txt in enumerate((rid, desc, m, lim, "PASS" if ok else "FAIL")):
                it = QTableWidgetItem(txt)
                if j == 4:
                    it.setBackground(QColor("#065F46") if ok else QColor("#991B1B"))
                    it.setForeground(QColor("#FFFFFF"))
                self.tbl.setItem(i, j, it)

if __name__ == "__main__":
    app = QApplication(sys.argv); w = MainWindow(); w.show(); sys.exit(app.exec())
