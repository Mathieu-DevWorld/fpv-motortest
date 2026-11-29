#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FPV MotorTest — Diagnostic moteur universel, intelligent et sécurisé pour drones FPV
Betaflight (1S TinyWhoop, 2S–3S Toothpick/Cinewhoop, 4S–6S Freestyle/Long Range)
via protocole MSP v1.

Commandes d'installation et de lancement :
  - Installation de pyserial :
      pip install pyserial
  - Lancement en mode interface graphique (GUI) :
      python motortest.py --gui
  - Lancement en mode terminal (CLI) :
      python motortest.py --cli

Règles de sécurité matérielle non négociables :
  - Zéro modification permanente (pas de CLI, pas de DFU, pas d'EEPROM_WRITE,
    pas de REBOOT, aucune commande MSP_SET_* autre que MSP_SET_MOTOR = 214).
  - Plafonds codés en dur : gaz max 1500, durée max par palier 3.0 s, rampe douce.
  - Détection automatique du nombre de cellules LiPo (1S–6S) et vérification
    3.50 V/cell <= Vbat/cell <= 4.40 V/cell avant chaque moteur.
  - Contrôle thermique ESC en direct (pause refroidissement si >= 65 °C, coupure >= 85 °C).
  - Arrêt d'urgence garanti (envoi de [1000, 1000, 1000, 1000] x4 minimum)
    sur erreur, déconnexion, Ctrl+C (SIGINT), SIGTERM ou fermeture fenêtre.
"""

from __future__ import annotations

import argparse
import datetime as dt
import html
import math
import queue
import signal
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


# =============================================================================
# CONSTANTES DE SÉCURITÉ NON NÉGOCIABLES (CODÉES EN DUR)
# =============================================================================

THROTTLE_IDLE = 1000
MAX_THROTTLE_SAFE = 1500          # Plafond absolu : 50 % à vide max (tous drones)
MAX_STAGE_DURATION_SAFE = 3.0     # Durée maximale par palier (secondes)

SOFT_RAMP_STEP = 25
SOFT_RAMP_DELAY_S = 0.04

CELL_V_MIN = 3.50                 # Tension min par cellule avant test (V/cell)
CELL_V_MAX = 4.40                 # Tension max LiHV par cellule (V/cell)
CELL_V_SAG_ABORT = 3.35           # Coupure d'urgence si chute critique (V/cell)
CELL_V_SAG_WARN = 0.30            # Alerte sag par cellule (V/cell)

ESC_TEMP_COOLDOWN_TRIGGER_C = 65.0
ESC_TEMP_ABORT_C = 85.0
ESC_TEMP_WARN_C = 68.0
ESC_DELTA_T_WARN_C = 12.0
DSHOT_ERR_ABORT_PCT = 20.0

EMERGENCY_STOP_REPEATS = 4
MOTOR_COOLDOWN_S = 2.0
BASELINE_DURATION_S = 2.0
STAGE_FRICTION_DURATION_S = 0.8
SAMPLE_INTERVAL_S = 0.025

DETECT_THROTTLE = 1100
DETECT_DURATION_S = 0.28
IDENTIFY_PULSE_THROTTLE = 1090
IDENTIFY_PULSE_DURATION_S = 0.14

VIB_NOISE_FLOOR_MIN = 8.0
VIB_REL_WARN_PCT = 35.0
VIB_REL_BAD_PCT = 75.0
CREST_FACTOR_GRIT_THRESHOLD = 4.2
RPM_JITTER_WARN_PCT = 6.0
DSHOT_ERR_WARN_PCT = 1.0
DSHOT_ERR_BAD_PCT = 5.0
CURRENT_DIFF_WARN_PCT = 20.0
EFFICIENCY_DROP_WARN_PCT = 15.0


# =============================================================================
# PROFILS DE DRONES ADAPTATIFS (1S TINYWHOOP -> 6S FREESTYLE / LONG RANGE)
# =============================================================================

@dataclass(frozen=True)
class DroneProfile:
    key: str
    name_fr: str
    name_en: str
    friction_throttle: int
    low_throttle: int
    mid_throttle: int
    low_duration_s: float
    mid_duration_s: float
    current_startup_abort_a: float
    current_low_abort_a: float
    current_abs_abort_a: float
    vib_warn_lsb: float
    vib_bad_lsb: float
    vib_low_abort_lsb: float


DRONE_PROFILES: Dict[str, DroneProfile] = {
    "whoop_1s": DroneProfile(
        key="whoop_1s",
        name_fr="TinyWhoop 1S (65–85 mm, Air65/Air75)",
        name_en="TinyWhoop 1S (65–85 mm, Air65/Air75)",
        friction_throttle=1100,
        low_throttle=1200,
        mid_throttle=1450,
        low_duration_s=2.0,
        mid_duration_s=2.5,
        current_startup_abort_a=4.5,
        current_low_abort_a=8.0,
        current_abs_abort_a=14.0,
        vib_warn_lsb=35.0,
        vib_bad_lsb=75.0,
        vib_low_abort_lsb=120.0,
    ),
    "toothpick_2_3s": DroneProfile(
        key="toothpick_2_3s",
        name_fr="Toothpick / Cinewhoop 2S–3S (2\"–3.5\")",
        name_en="Toothpick / Cinewhoop 2S–3S (2\"–3.5\")",
        friction_throttle=1090,
        low_throttle=1180,
        mid_throttle=1400,
        low_duration_s=2.0,
        mid_duration_s=2.2,
        current_startup_abort_a=6.0,
        current_low_abort_a=10.0,
        current_abs_abort_a=18.0,
        vib_warn_lsb=40.0,
        vib_bad_lsb=85.0,
        vib_low_abort_lsb=135.0,
    ),
    "freestyle_4_6s": DroneProfile(
        key="freestyle_4_6s",
        name_fr="Freestyle / Long Range 4S–6S (4\"–7\")",
        name_en="Freestyle / Long Range 4S–6S (4\"–7\")",
        friction_throttle=1080,
        low_throttle=1150,
        mid_throttle=1320,
        low_duration_s=1.8,
        mid_duration_s=2.0,
        current_startup_abort_a=8.0,
        current_low_abort_a=14.0,
        current_abs_abort_a=25.0,
        vib_warn_lsb=45.0,
        vib_bad_lsb=95.0,
        vib_low_abort_lsb=150.0,
    ),
}


def detect_lipo_cells(vbat: float) -> int:
    """Estime le nombre de cellules LiPo (1S–6S) à partir de la tension totale."""
    for cells in (1, 2, 3, 4, 6, 5):
        if (cells * 3.30) <= vbat <= (cells * 4.45):
            return cells
    return max(1, min(6, round(vbat / 3.85)))


MOTOR_POSITIONS_I18N: Dict[str, Dict[int, str]] = {
    "fr": {1: "Arrière Droit", 2: "Avant Droit", 3: "Arrière Gauche", 4: "Avant Gauche"},
    "en": {1: "Rear Right", 2: "Front Right", 3: "Rear Left", 4: "Front Left"},
}

UI_STRINGS: Dict[str, Dict[str, str]] = {
    "fr": {
        "title": "FPV MotorTest — Diagnostic Moteurs Universel (Betaflight MSP v1)",
        "sec1": "1. Drone, Profil & Position des moteurs (Vue de dessus Quad X — rien coché par défaut)",
        "profile_lbl": "Profil drone :",
        "refresh_usb": "Rafraîchir USB",
        "front": "▲ AVANT ▲",
        "all_motors": "Tous (1,2,3,4)",
        "clear_motors": "Tout décocher",
        "auto_detect": "Auto-détecter moteurs branchés",
        "sec2": "2. Checklist de sécurité obligatoire (requise avant toute rotation)",
        "chk1": "1. Les hélices sont RETIRÉES",
        "chk2": "2. Les moteurs sont VISSÉS sur le châssis (surface stable / refroidissante)",
        "chk3": "3. Betaflight Configurator est FERMÉ",
        "chk4": "4. La batterie LiPo (1S–6S) est BRANCHÉE et chargée (>= 3.50 V/cellule)",
        "confirm_lbl": "Confirmation obligatoire (tapez OUI en majuscules) :",
        "start_btn": "LANCER LE DIAGNOSTIC",
        "rerun_btn": "+ RELANCER & MOYENNER",
        "new_btn": "NOUVEAU TEST (RAZ)",
        "open_html": "OUVRIR RAPPORT HTML",
        "stop_btn": "STOP D'URGENCE (ESPACE)",
        "live_title": "Télémétrie & Graphes en direct (Vibration RMS vs Courant)",
        "ready": "Prêt. Sélectionnez votre profil et les moteurs.",
        "tab_report": "Rapport Interactif, Graphes & Identification",
        "tab_logs": "Journal détaillé (Logs)",
        "beep_btn": "Faire biper M{m}",
        "placeholder": "Lancez le diagnostic pour afficher les graphes comparatifs, la moyenne multi-passes et les boutons 'Faire biper'.",
        "healthy": "SAIN",
        "watch": "À SURVEILLER",
        "bad": "VIBRATION ANORMALE / ROULEMENT SUSPECT",
        "no_anomaly": "Aucune anomalie détectée. Moteur fluide, efficace et apte au vol.",
        "runs_banner": "Session : {n} passe(s) — Profil : {prof} — Moyenne & répétabilité",
    },
    "en": {
        "title": "FPV MotorTest — Universal Motor Diagnostic (Betaflight MSP v1)",
        "sec1": "1. Drone, Profile & Motor Layout (Top-Down Quad X — none checked by default)",
        "profile_lbl": "Drone profile:",
        "refresh_usb": "Refresh USB",
        "front": "▲ FRONT ▲",
        "all_motors": "All (1,2,3,4)",
        "clear_motors": "Clear all",
        "auto_detect": "Auto-detect connected motors",
        "sec2": "2. Mandatory Safety Checklist (required before any spin)",
        "chk1": "1. Propellers are REMOVED",
        "chk2": "2. Motors are SCREWED onto the frame (stable / cooling pad)",
        "chk3": "3. Betaflight Configurator is CLOSED",
        "chk4": "4. LiPo battery (1S–6S) is PLUGGED IN (>= 3.50 V/cell)",
        "confirm_lbl": "Mandatory confirmation (type YES or OUI in uppercase):",
        "start_btn": "START DIAGNOSTIC",
        "rerun_btn": "+ RE-RUN & AVERAGE",
        "new_btn": "NEW TEST (RESET)",
        "open_html": "OPEN HTML REPORT",
        "stop_btn": "EMERGENCY STOP (SPACE)",
        "live_title": "Live Telemetry & Real-Time Graphs (Gyro RMS vs Current)",
        "ready": "Ready. Select drone profile and motors.",
        "tab_report": "Interactive Report, Charts & Identification",
        "tab_logs": "Detailed Logs",
        "beep_btn": "Beep / Pulse M{m}",
        "placeholder": "Run the diagnostic to view comparison charts, multi-run averaging and 'Beep' buttons.",
        "healthy": "HEALTHY",
        "watch": "MONITOR",
        "bad": "ABNORMAL VIBRATION / SUSPECT BEARING",
        "no_anomaly": "No anomaly detected. Smooth, efficient and flight-ready.",
        "runs_banner": "Session: {n} pass(es) — Profile: {prof} — Multi-run average",
    },
}


# =============================================================================
# IDENTIFIANTS PROTOCOLE MSP v1
# =============================================================================

MSP_API_VERSION = 1
MSP_FC_VARIANT = 2
MSP_RAW_IMU = 102
MSP_ANALOG = 110
MSP_MOTOR_TELEMETRY = 139
MSP_SET_MOTOR = 214

FORBIDDEN_MSP_COMMANDS = {68, 250}


class SecurityViolationError(RuntimeError):
    """Erreur levée si une limite de sécurité matérielle est enfreinte."""


class SafetyAbortError(RuntimeError):
    """Erreur levée lors d'une annulation de sécurité."""


class MSPProtocolError(RuntimeError):
    """Erreur de communication ou de trame MSP v1."""


class MSPUnsupportedError(MSPProtocolError):
    """Commande MSP non supportée par la carte ($M!)."""


# =============================================================================
# STRUCTURES DE DONNÉES
# =============================================================================

@dataclass
class AnalogSample:
    vbat: float
    current_a: float
    mah_drawn: int
    rssi: int


@dataclass
class ImuSample:
    gyro_x: int
    gyro_y: int
    gyro_z: int


@dataclass
class MotorTelemetrySample:
    rpm: int
    invalid_pct: float
    esc_temp_c: Optional[int]
    esc_voltage_v: float
    esc_current_a: float


@dataclass
class StageMetrics:
    throttle: int
    duration_s: float
    sample_count: int
    rms_x: float
    rms_y: float
    rms_z: float
    rms_total: float
    crest_factor: float
    dominant_axis: str
    vbat_start: float
    vbat_mean: float
    vbat_min: float
    voltage_sag: float
    current_mean_a: float
    current_max_a: float
    rpm_mean: Optional[float]
    rpm_jitter_pct: Optional[float]
    dshot_err_pct: Optional[float]
    esc_temp_max_c: Optional[float]
    esc_temp_delta_c: Optional[float]

    @property
    def efficiency_rpm_per_watt(self) -> Optional[float]:
        if self.rpm_mean is None or self.current_mean_a <= 0.05 or self.vbat_mean <= 0.5:
            return None
        return self.rpm_mean / (self.vbat_mean * self.current_mean_a)


@dataclass
class MotorDiagnosticItem:
    symptome: str
    causes_probables: str
    action_recommandee: str
    gravite: str


@dataclass
class MotorTestResult:
    motor_index: int
    friction_ok: bool
    friction_note: str
    stage_low: StageMetrics
    stage_mid: StageMetrics
    cells_detected: int = 1
    rel_vib_diff_pct: float = 0.0
    health_score: int = 100
    run_count: int = 1
    repeatability_std_lsb: float = 0.0
    verdict: str = "SAIN"
    diagnostics: List[MotorDiagnosticItem] = field(default_factory=list)
    aborted_reason: Optional[str] = None


# =============================================================================
# CLIENT MSP v1 SÉCURISÉ
# =============================================================================

def build_msp_v1_packet(cmd_id: int, payload: bytes = b"") -> bytes:
    if not (0 <= cmd_id <= 255):
        raise ValueError(f"Code MSP invalide : {cmd_id}")
    if len(payload) > 255:
        raise ValueError(f"Payload MSP trop long : {len(payload)}")
    checksum = len(payload) ^ cmd_id
    for b in payload:
        checksum ^= b
    return b"$M<" + struct.pack("<BB", len(payload), cmd_id) + payload + bytes([checksum])


class SafeMSPClient:
    """Client série MSP v1 avec garde-fous stricts en écriture."""

    ALLOWED_COMMANDS = {
        MSP_API_VERSION,
        MSP_FC_VARIANT,
        MSP_RAW_IMU,
        MSP_ANALOG,
        MSP_MOTOR_TELEMETRY,
        MSP_SET_MOTOR,
    }

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 0.35) -> None:
        if serial is None:
            raise RuntimeError(
                "Le module 'pyserial' est requis. Installez-le avec : pip install pyserial"
            )
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()

    def connect(self) -> None:
        self._ser = serial.Serial(
            port=self.port, baudrate=self.baudrate, timeout=self.timeout, write_timeout=0.5
        )
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()
        time.sleep(0.1)

    def close(self) -> None:
        if self._ser is not None:
            try:
                if self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
            finally:
                self._ser = None

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def _validate_command_security(self, cmd_id: int) -> None:
        if cmd_id in FORBIDDEN_MSP_COMMANDS or cmd_id not in self.ALLOWED_COMMANDS:
            raise SecurityViolationError(
                f"Commande MSP {cmd_id} bloquée par la politique de sécurité."
            )

    def request(self, cmd_id: int, payload: bytes = b"") -> bytes:
        self._validate_command_security(cmd_id)
        if not self.is_connected or self._ser is None:
            raise MSPProtocolError("Port série non connecté.")
        packet = build_msp_v1_packet(cmd_id, payload)
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(packet)
            self._ser.flush()
            return self._read_response(expected_cmd=cmd_id)

    def _read_response(self, expected_cmd: int) -> bytes:
        assert self._ser is not None
        deadline = time.monotonic() + max(self.timeout, 0.5)
        while time.monotonic() < deadline:
            b1 = self._ser.read(1)
            if not b1:
                continue
            if b1 == b"$":
                b2 = self._ser.read(1)
                if b2 == b"M":
                    direction = self._ser.read(1)
                    if direction in (b">", b"!"):
                        header = self._ser.read(2)
                        if len(header) < 2:
                            raise MSPProtocolError("En-tête MSP incomplet.")
                        size, cmd = header[0], header[1]
                        data = self._ser.read(size)
                        if len(data) < size:
                            raise MSPProtocolError("Payload MSP tronqué.")
                        chk_raw = self._ser.read(1)
                        if len(chk_raw) < 1:
                            raise MSPProtocolError("Checksum MSP manquant.")
                        expected_chk = size ^ cmd
                        for byte_val in data:
                            expected_chk ^= byte_val
                        if chk_raw[0] != expected_chk:
                            raise MSPProtocolError("Checksum MSP invalide.")
                        if direction == b"!":
                            raise MSPUnsupportedError(f"Commande MSP {cmd} non supportée ($M!).")
                        if cmd != expected_cmd:
                            continue
                        return data
        raise MSPProtocolError(f"Timeout en attente de la réponse MSP {expected_cmd}.")

    def get_fc_variant(self) -> str:
        return self.request(MSP_FC_VARIANT)[:4].decode("ascii", errors="replace")

    def get_api_version(self) -> Tuple[int, int, int]:
        data = self.request(MSP_API_VERSION)
        if len(data) < 3:
            raise MSPProtocolError("Réponse MSP_API_VERSION invalide.")
        return data[0], data[1], data[2]

    def get_raw_imu(self) -> ImuSample:
        data = self.request(MSP_RAW_IMU)
        if len(data) < 18:
            raise MSPProtocolError("Réponse MSP_RAW_IMU invalide.")
        values = struct.unpack("<9h", data[:18])
        return ImuSample(gyro_x=values[3], gyro_y=values[4], gyro_z=values[5])

    def get_analog(self) -> AnalogSample:
        data = self.request(MSP_ANALOG)
        if len(data) < 7:
            raise MSPProtocolError("Réponse MSP_ANALOG invalide.")
        vbat_legacy = data[0] / 10.0
        mah_drawn, rssi, amperage_raw = struct.unpack("<HHh", data[1:7])
        vbat = vbat_legacy
        if len(data) >= 9:
            vbat_precise = struct.unpack("<H", data[7:9])[0] / 100.0
            if vbat_precise > 0.1:
                vbat = vbat_precise
        return AnalogSample(vbat=vbat, current_a=amperage_raw / 100.0, mah_drawn=mah_drawn, rssi=rssi)

    def get_motor_telemetry(self) -> Optional[List[MotorTelemetrySample]]:
        try:
            data = self.request(MSP_MOTOR_TELEMETRY)
        except MSPUnsupportedError:
            return None
        if not data:
            return None
        motor_count = data[0]
        entry_size = 13
        if len(data) < 1 + motor_count * entry_size:
            return None
        samples: List[MotorTelemetrySample] = []
        offset = 1
        for _ in range(motor_count):
            rpm, invalid_raw, temp_c, volt_raw, curr_raw, _ = struct.unpack(
                "<IHBHHH", data[offset : offset + entry_size]
            )
            offset += entry_size
            samples.append(
                MotorTelemetrySample(
                    rpm=rpm,
                    invalid_pct=invalid_raw / 100.0,
                    esc_temp_c=temp_c if temp_c > 0 else None,
                    esc_voltage_v=volt_raw / 100.0,
                    esc_current_a=curr_raw / 100.0,
                )
            )
        return samples

    def set_motors(self, values_1_to_4: Sequence[int]) -> None:
        if len(values_1_to_4) != 4:
            raise ValueError("Exactement 4 valeurs moteur (M1..M4) sont attendues.")
        sanitized: List[int] = []
        for val in values_1_to_4:
            ival = int(val)
            if ival < THROTTLE_IDLE or ival > MAX_THROTTLE_SAFE:
                raise SecurityViolationError(
                    f"Commande gaz {ival} hors plage sécurisée [{THROTTLE_IDLE}, {MAX_THROTTLE_SAFE}]."
                )
            sanitized.append(ival)
        payload = struct.pack("<8H", *sanitized, 1000, 1000, 1000, 1000)
        self.request(MSP_SET_MOTOR, payload)

    def emergency_stop(self) -> None:
        if not self.is_connected:
            return
        for _ in range(EMERGENCY_STOP_REPEATS):
            try:
                self.set_motors([THROTTLE_IDLE, THROTTLE_IDLE, THROTTLE_IDLE, THROTTLE_IDLE])
            except Exception:
                try:
                    if self._ser and self._ser.is_open:
                        raw = build_msp_v1_packet(
                            MSP_SET_MOTOR, struct.pack("<8H", *([THROTTLE_IDLE] * 8))
                        )
                        self._ser.write(raw)
                        self._ser.flush()
                except Exception:
                    pass
            time.sleep(0.02)


# =============================================================================
# VÉRIFICATION BATTERIE MULTI-CELLULES, AUTO-DÉTECTION & IDENTIFICATION
# =============================================================================

def validate_lipo_voltage(vbat: float) -> int:
    """Détecte le nombre de cellules (1S–6S) et valide 3.50 V/cell <= V <= 4.40 V/cell."""
    if vbat < CELL_V_MIN:
        raise SafetyAbortError(
            f"Batterie absente ou trop faible ({vbat:.2f} V < {CELL_V_MIN:.2f} V)."
        )
    cells = detect_lipo_cells(vbat)
    v_per_cell = vbat / cells
    if v_per_cell < CELL_V_MIN or v_per_cell > CELL_V_MAX:
        raise SafetyAbortError(
            f"Tension LiPo {cells}S hors plage ({vbat:.2f} V = {v_per_cell:.2f} V/cell). "
            f"Plage autorisée : {CELL_V_MIN:.2f} – {CELL_V_MAX:.2f} V/cell."
        )
    return cells


def detect_connected_motors(
    client: SafeMSPClient,
    log_fn: Callable[[str], None] = print,
    stop_event: Optional[threading.Event] = None,
    lang: str = "fr",
) -> List[int]:
    detected: List[int] = []
    pos_map = MOTOR_POSITIONS_I18N.get(lang, MOTOR_POSITIONS_I18N["fr"])
    try:
        analog = client.get_analog()
        validate_lipo_voltage(analog.vbat)

        idle_samples: List[ImuSample] = []
        t_end = time.monotonic() + 0.4
        while time.monotonic() < t_end:
            idle_samples.append(client.get_raw_imu())
            time.sleep(0.025)
        n = max(len(idle_samples), 1)
        mx = sum(s.gyro_x for s in idle_samples) / n
        my = sum(s.gyro_y for s in idle_samples) / n
        mz = sum(s.gyro_z for s in idle_samples) / n
        idle_rms = math.sqrt(
            sum((s.gyro_x - mx) ** 2 + (s.gyro_y - my) ** 2 + (s.gyro_z - mz) ** 2 for s in idle_samples) / n
        )

        for m in (1, 2, 3, 4):
            if stop_event and stop_event.is_set():
                break
            cmd = [THROTTLE_IDLE] * 4
            cmd[m - 1] = DETECT_THROTTLE
            client.set_motors(cmd)

            rpm_samples: List[int] = []
            telem_supported = False
            gyro_samples: List[ImuSample] = []
            t_spin = time.monotonic() + DETECT_DURATION_S
            while time.monotonic() < t_spin:
                analog_loop = client.get_analog()
                if analog_loop.current_a > 8.0:
                    raise SafetyAbortError(f"Surintensité détectée sur M{m} ({analog_loop.current_a:.2f} A)")
                gyro_samples.append(client.get_raw_imu())
                telem = client.get_motor_telemetry()
                if telem is not None and (m - 1) < len(telem):
                    telem_supported = True
                    rpm_samples.append(telem[m - 1].rpm)
                time.sleep(0.03)

            client.emergency_stop()
            time.sleep(0.45)

            rpm_max = max(rpm_samples) if rpm_samples else 0
            gn = max(len(gyro_samples), 1)
            spin_rms = math.sqrt(
                sum((s.gyro_x - mx) ** 2 + (s.gyro_y - my) ** 2 + (s.gyro_z - mz) ** 2 for s in gyro_samples) / gn
            )

            is_present = (rpm_max > 800) if telem_supported else (spin_rms > max(idle_rms * 2.2, idle_rms + 18.0))
            pos = pos_map.get(m, "")
            if is_present:
                detected.append(m)
                log_fn(f"  [Auto-Détection] M{m} ({pos}) : BRANCHÉ (RPM={rpm_max}, Vib={spin_rms:.1f})")
            else:
                log_fn(f"  [Auto-Détection] M{m} ({pos}) : non branché (RPM={rpm_max})")
    finally:
        client.emergency_stop()
    return detected


def pulse_identify_motor(client: SafeMSPClient, motor_idx: int) -> None:
    if motor_idx not in (1, 2, 3, 4):
        raise ValueError("Numéro moteur invalide.")
    analog = client.get_analog()
    validate_lipo_voltage(analog.vbat)

    try:
        for _ in range(2):
            cmd = [THROTTLE_IDLE] * 4
            cmd[motor_idx - 1] = IDENTIFY_PULSE_THROTTLE
            client.set_motors(cmd)
            time.sleep(IDENTIFY_PULSE_DURATION_S)
            client.set_motors([THROTTLE_IDLE] * 4)
            time.sleep(0.12)
    finally:
        client.emergency_stop()


# =============================================================================
# CALCULS VIBRATIONS, MOYENNE MULTI-PASSES & DIAGNOSTIC ADAPTATIF
# =============================================================================

def compute_rms_crest_and_axis(
    samples: List[ImuSample],
    baseline_mean: Tuple[float, float, float],
    baseline_rms: Tuple[float, float, float],
) -> Tuple[float, float, float, float, float, str]:
    if not samples:
        return 0.0, 0.0, 0.0, 0.0, 1.0, "Équilibré"

    bx, by, bz = baseline_mean
    rx0, ry0, rz0 = baseline_rms
    n = len(samples)

    sx = sum((s.gyro_x - bx) ** 2 for s in samples) / n
    sy = sum((s.gyro_y - by) ** 2 for s in samples) / n
    sz = sum((s.gyro_z - bz) ** 2 for s in samples) / n

    rms_x = math.sqrt(max(0.0, sx - rx0 ** 2))
    rms_y = math.sqrt(max(0.0, sy - ry0 ** 2))
    rms_z = math.sqrt(max(0.0, sz - rz0 ** 2))
    rms_total = math.sqrt(rms_x ** 2 + rms_y ** 2 + rms_z ** 2)

    peaks = [
        math.sqrt((s.gyro_x - bx) ** 2 + (s.gyro_y - by) ** 2 + (s.gyro_z - bz) ** 2)
        for s in samples
    ]
    raw_mag_rms = math.sqrt(sx + sy + sz)
    crest = (max(peaks) / raw_mag_rms) if raw_mag_rms > VIB_NOISE_FLOOR_MIN else 1.0

    energy_total = rms_x ** 2 + rms_y ** 2 + rms_z ** 2
    dominant = "Équilibré"
    if energy_total > VIB_NOISE_FLOOR_MIN ** 2:
        if (rms_x ** 2) / energy_total > 0.60:
            dominant = "X (latéral)"
        elif (rms_y ** 2) / energy_total > 0.60:
            dominant = "Y (latéral)"
        elif (rms_z ** 2) / energy_total > 0.60:
            dominant = "Z (vertical)"

    return rms_x, rms_y, rms_z, rms_total, crest, dominant


def _avg_stage(stages: List[StageMetrics]) -> StageMetrics:
    n = len(stages)
    ref = stages[-1]

    def avg_opt(vals: List[Optional[float]]) -> Optional[float]:
        valid = [v for v in vals if v is not None]
        return (sum(valid) / len(valid)) if valid else None

    return StageMetrics(
        throttle=ref.throttle,
        duration_s=ref.duration_s,
        sample_count=sum(s.sample_count for s in stages),
        rms_x=sum(s.rms_x for s in stages) / n,
        rms_y=sum(s.rms_y for s in stages) / n,
        rms_z=sum(s.rms_z for s in stages) / n,
        rms_total=sum(s.rms_total for s in stages) / n,
        crest_factor=sum(s.crest_factor for s in stages) / n,
        dominant_axis=ref.dominant_axis,
        vbat_start=sum(s.vbat_start for s in stages) / n,
        vbat_mean=sum(s.vbat_mean for s in stages) / n,
        vbat_min=min(s.vbat_min for s in stages),
        voltage_sag=sum(s.voltage_sag for s in stages) / n,
        current_mean_a=sum(s.current_mean_a for s in stages) / n,
        current_max_a=max(s.current_max_a for s in stages),
        rpm_mean=avg_opt([s.rpm_mean for s in stages]),
        rpm_jitter_pct=avg_opt([s.rpm_jitter_pct for s in stages]),
        dshot_err_pct=avg_opt([s.dshot_err_pct for s in stages]),
        esc_temp_max_c=max([s.esc_temp_max_c for s in stages if s.esc_temp_max_c is not None], default=None),
        esc_temp_delta_c=avg_opt([s.esc_temp_delta_c for s in stages]),
    )


def aggregate_session_runs(
    runs: List[List[MotorTestResult]],
    profile: DroneProfile = DRONE_PROFILES["whoop_1s"],
    lang: str = "fr",
) -> List[MotorTestResult]:
    if not runs:
        return []
    if len(runs) == 1:
        res = runs[0]
        evaluate_motor_health(res, profile=profile, lang=lang)
        return res

    by_motor: Dict[int, List[MotorTestResult]] = {}
    for run in runs:
        for r in run:
            by_motor.setdefault(r.motor_index, []).append(r)

    aggregated: List[MotorTestResult] = []
    for motor_idx in sorted(by_motor.keys()):
        items = by_motor[motor_idx]
        aborted = next((i.aborted_reason for i in items if i.aborted_reason), None)
        s_low_avg = _avg_stage([i.stage_low for i in items])
        s_mid_avg = _avg_stage([i.stage_mid for i in items])
        v_mid_list = [i.stage_mid.rms_total for i in items if not i.aborted_reason]
        std_lsb = 0.0
        if len(v_mid_list) >= 2:
            m_v = sum(v_mid_list) / len(v_mid_list)
            std_lsb = math.sqrt(sum((x - m_v) ** 2 for x in v_mid_list) / len(v_mid_list))

        aggregated.append(
            MotorTestResult(
                motor_index=motor_idx,
                friction_ok=all(i.friction_ok for i in items),
                friction_note=next((i.friction_note for i in items if not i.friction_ok), items[-1].friction_note),
                stage_low=s_low_avg,
                stage_mid=s_mid_avg,
                cells_detected=items[-1].cells_detected,
                run_count=len(items),
                repeatability_std_lsb=std_lsb,
                aborted_reason=aborted,
            )
        )

    evaluate_motor_health(aggregated, profile=profile, lang=lang)
    return aggregated


def evaluate_motor_health(
    results: List[MotorTestResult],
    profile: DroneProfile = DRONE_PROFILES["whoop_1s"],
    lang: str = "fr",
) -> None:
    if not results:
        return
    is_en = lang == "en"

    valid_vibs = [r.stage_mid.rms_total for r in results if not r.aborted_reason]
    best_vib = max(min(valid_vibs), VIB_NOISE_FLOOR_MIN) if valid_vibs else VIB_NOISE_FLOOR_MIN

    valid_currents = [
        r.stage_mid.current_mean_a
        for r in results
        if not r.aborted_reason and r.stage_mid.current_mean_a > 0.05
    ]
    min_current = min(valid_currents) if valid_currents else None

    valid_effs = [
        r.stage_mid.efficiency_rpm_per_watt
        for r in results
        if not r.aborted_reason and r.stage_mid.efficiency_rpm_per_watt is not None
    ]
    best_eff = max(valid_effs) if valid_effs else None

    for res in results:
        diags: List[MotorDiagnosticItem] = []
        severity = 0
        score = 100

        if res.aborted_reason:
            res.verdict = UI_STRINGS[lang]["bad"]
            res.health_score = 0
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Safety abort triggered' if is_en else 'Arrêt de sécurité déclenché'} : {res.aborted_reason}",
                    causes_probables=(
                        "Motor jammed by mud, winding short, detached magnet or extreme imbalance."
                        if is_en
                        else "Moteur bloqué par la boue, court-circuit bobinage, aimant décollé ou balourd extrême."
                    ),
                    action_recommandee=(
                        "DO NOT FLY. Remove bell, inspect stator/magnets and clean bearings."
                        if is_en
                        else "NE PAS VOLER. Démonter la cloche, inspecter le stator/aimants et nettoyer les roulements."
                    ),
                    gravite="CRITIQUE",
                )
            )
            res.diagnostics = diags
            continue

        s_low = res.stage_low
        s_mid = res.stage_mid
        res.rel_vib_diff_pct = ((s_mid.rms_total - best_vib) / best_vib) * 100.0

        if not res.friction_ok:
            severity = max(severity, 2)
            score -= 40
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Rough startup' if is_en else 'Démarrage difficile / broutage'} @ {profile.friction_throttle} ({res.friction_note})",
                    causes_probables="Dried mud, sand or hair inside bearing / stator gap." if is_en else "Boue séchée, sable ou herbe dans le roulement.",
                    action_recommandee="Remove bell, flush with isopropyl alcohol and dry." if is_en else "Retirer la cloche, nettoyer à l'alcool isopropylique et souffler.",
                    gravite="CRITIQUE",
                )
            )

        if s_mid.rms_total >= profile.vib_bad_lsb or (len(results) > 1 and res.rel_vib_diff_pct >= VIB_REL_BAD_PCT):
            severity = max(severity, 2)
            score -= 35
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'High vibration' if is_en else 'Forte vibration'} @ {s_mid.throttle} ({s_mid.rms_total:.1f} LSB, {res.rel_vib_diff_pct:+.0f}% vs best, {s_mid.dominant_axis})",
                    causes_probables="Bent motor shaft, dented bell after crash, or worn/gritty bearing." if is_en else "Axe moteur voilé, cloche déformée après choc, ou roulement usé/grippé.",
                    action_recommandee="Spin bell by hand to feel grit/wobble; replace bell or motor." if is_en else "Tourner la cloche à la main pour sentir un point dur ; remplacer cloche ou moteur.",
                    gravite="CRITIQUE",
                )
            )
        elif s_mid.rms_total >= profile.vib_warn_lsb or (len(results) > 1 and res.rel_vib_diff_pct >= VIB_REL_WARN_PCT):
            severity = max(severity, 1)
            score -= 18
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Moderate vibration' if is_en else 'Vibration modérée'} @ {s_mid.throttle} ({s_mid.rms_total:.1f} LSB, {res.rel_vib_diff_pct:+.0f}% vs best)",
                    causes_probables="Early bearing wear, slight shaft bend or loose motor screws." if is_en else "Début d'usure de roulement, léger voile d'axe ou vis desserrée.",
                    action_recommandee="Tighten motor screws gently and check axial shaft play." if is_en else "Resserrer les vis moteur et vérifier le jeu axial.",
                    gravite="ATTENTION",
                )
            )

        if s_low.rms_total >= profile.vib_warn_lsb and s_mid.rms_total < s_low.rms_total * 0.72:
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Low-RPM frame resonance' if is_en else 'Résonance châssis à bas régime'} ({s_low.rms_total:.1f} -> {s_mid.rms_total:.1f} LSB @ {s_mid.throttle})",
                    causes_probables="Harmonic resonance of the frame at low RPM (smooths out at mid RPM)." if is_en else "Résonance harmonique normale du châssis à bas régime.",
                    action_recommandee="Normal if mid-RPM is smooth; check for cracked ducts/arms." if is_en else "Normal si le mi-régime est propre ; vérifier l'absence de fissure sur le châssis.",
                    gravite="INFO",
                )
            )
        elif s_low.rms_total > VIB_NOISE_FLOOR_MIN and (s_mid.rms_total / s_low.rms_total) >= 1.35 and s_mid.rms_total >= profile.vib_warn_lsb:
            score -= 10
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Vibration grows with RPM' if is_en else 'Vibration croissante avec le régime'} ({s_low.rms_total:.1f} -> {s_mid.rms_total:.1f} LSB)",
                    causes_probables="Classic mechanical imbalance signature (bent shaft or ovalized bell)." if is_en else "Signature typique d'un balourd mécanique (axe tordu ou cloche ovalisée).",
                    action_recommandee="Inspect bell-to-frame gap while rotating slowly." if is_en else "Observer l'écart cloche/châssis en tournant doucement à la main.",
                    gravite="ATTENTION",
                )
            )

        if s_low.crest_factor >= CREST_FACTOR_GRIT_THRESHOLD or s_mid.crest_factor >= CREST_FACTOR_GRIT_THRESHOLD:
            severity = max(severity, 1)
            score -= 15
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Impulsive spikes / grit' if is_en else 'Chocs / pics impulsionnels'} (crest {max(s_low.crest_factor, s_mid.crest_factor):.1f})",
                    causes_probables="Mud/sand particles in bearing or cracked magnet rubbing." if is_en else "Grains de boue/sable dans le roulement ou aimant fêlé.",
                    action_recommandee="Clean bearings and inspect magnets inside the bell." if is_en else "Nettoyer les roulements et vérifier les aimants.",
                    gravite="ATTENTION",
                )
            )

        eff = s_mid.efficiency_rpm_per_watt
        if best_eff and eff and len(results) > 1:
            eff_drop = ((best_eff - eff) / best_eff) * 100.0
            if eff_drop >= EFFICIENCY_DROP_WARN_PCT:
                severity = max(severity, 1)
                score -= 15
                diags.append(
                    MotorDiagnosticItem(
                        symptome=f"{'Lower efficiency' if is_en else 'Rendement inférieur'} (-{eff_drop:.0f}% RPM/W vs best)",
                        causes_probables="Internal mechanical drag or partial winding damage." if is_en else "Frottement interne (boue/roulement sec) ou bobinage affaibli.",
                        action_recommandee="Compare free-spin resistance by hand against the healthy motor." if is_en else "Comparer la rotation libre à la main avec le moteur sain.",
                        gravite="ATTENTION",
                    )
                )

        if min_current and s_mid.current_mean_a > 0.05 and len(results) > 1:
            curr_diff = ((s_mid.current_mean_a - min_current) / min_current) * 100.0
            if curr_diff >= CURRENT_DIFF_WARN_PCT:
                severity = max(severity, 1)
                score -= 10
                diags.append(
                    MotorDiagnosticItem(
                        symptome=f"{'Higher current draw' if is_en else 'Surconsommation'} (+{curr_diff:.0f}% : {s_mid.current_mean_a:.2f} A vs {min_current:.2f} A)",
                        causes_probables="Mechanical drag or early winding short." if is_en else "Frottement mécanique ou début de court-circuit entre spires.",
                        action_recommandee="Check motor temperature by touch after test." if is_en else "Vérifier au toucher si ce moteur chauffe plus que l'autre.",
                        gravite="ATTENTION",
                    )
                )

        if s_mid.rpm_jitter_pct is not None and s_mid.rpm_jitter_pct >= RPM_JITTER_WARN_PCT:
            severity = max(severity, 1)
            score -= 12
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'Unstable RPM' if is_en else 'Régime RPM instable'} (±{s_mid.rpm_jitter_pct:.1f}%)",
                    causes_probables="Intermittent rub, loose magnet or cold solder joint." if is_en else "Frottement intermittent, aimant desserré ou soudure froide.",
                    action_recommandee="Inspect motor plug/solder pads on the AIO/ESC." if is_en else "Inspecter la prise/soudures du moteur sur l'ESC.",
                    gravite="ATTENTION",
                )
            )

        for st in (s_low, s_mid):
            if st.dshot_err_pct is not None:
                if st.dshot_err_pct >= DSHOT_ERR_BAD_PCT:
                    severity = max(severity, 2)
                    score -= 30
                    diags.append(
                        MotorDiagnosticItem(
                            symptome=f"{'Critical DShot errors' if is_en else 'Erreurs DShot critiques'} @ {st.throttle} ({st.dshot_err_pct:.2f}%)",
                            causes_probables="ESC/motor desync or damaged wire." if is_en else "Désynchronisation ESC/moteur ou fil coupé.",
                            action_recommandee="Inspect all 3 wires and ESC pads." if is_en else "Inspecter les 3 fils et soudures.",
                            gravite="CRITIQUE",
                        )
                    )
                elif st.dshot_err_pct >= DSHOT_ERR_WARN_PCT:
                    severity = max(severity, 1)
                    score -= 10
                    diags.append(
                        MotorDiagnosticItem(
                            symptome=f"{'DShot errors' if is_en else 'Erreurs DShot'} @ {st.throttle} ({st.dshot_err_pct:.2f}%)",
                            causes_probables="Micro-dropouts on ESC line." if is_en else "Micro-coupures sur la ligne ESC.",
                            action_recommandee="Check motor connector/solder joints." if is_en else "Vérifier le connecteur / soudures.",
                            gravite="ATTENTION",
                        )
                    )

        sag_warn_total = res.cells_detected * CELL_V_SAG_WARN
        if s_mid.voltage_sag >= sag_warn_total:
            score -= 5
            diags.append(
                MotorDiagnosticItem(
                    symptome=f"{'High battery sag' if is_en else 'Chute de tension importante'} (-{s_mid.voltage_sag:.2f} V on {res.cells_detected}S)",
                    causes_probables="Aging LiPo or oxidized battery connector." if is_en else "LiPo fatiguée ou connecteur oxydé.",
                    action_recommandee="Test with a freshly charged LiPo." if is_en else "Tester avec une LiPo fraîchement chargée.",
                    gravite="INFO",
                )
            )

        if res.run_count >= 2:
            if res.repeatability_std_lsb <= 5.0 and severity >= 1:
                diags.append(
                    MotorDiagnosticItem(
                        symptome=f"{'Consistent across' if is_en else 'Défaut répétable sur'} {res.run_count} {'runs' if is_en else 'passes'} (σ={res.repeatability_std_lsb:.1f} LSB)",
                        causes_probables="Confirmed permanent state, not a one-off glitch." if is_en else "État confirmé sur plusieurs passes (pas une mesure isolée).",
                        action_recommandee="Follow the diagnostic actions above." if is_en else "Suivre les actions ci-dessus avant de voler.",
                        gravite="INFO",
                    )
                )
            elif res.repeatability_std_lsb > 10.0:
                diags.append(
                    MotorDiagnosticItem(
                        symptome=f"{'Variable results across runs' if is_en else 'Mesure variable entre passes'} (σ={res.repeatability_std_lsb:.1f} LSB)",
                        causes_probables="Loose debris moving inside bell or intermittent contact." if is_en else "Débris mobile dans la cloche ou contact intermittent.",
                        action_recommandee="Clean bell thoroughly and re-test." if is_en else "Nettoyer la cloche et refaire une passe.",
                        gravite="ATTENTION",
                    )
                )

        res.health_score = max(0, min(100, score))
        if severity == 0:
            res.verdict = UI_STRINGS[lang]["healthy"]
        elif severity == 1:
            res.verdict = UI_STRINGS[lang]["watch"]
        else:
            res.verdict = UI_STRINGS[lang]["bad"]
        res.diagnostics = diags


# =============================================================================
# MOTEUR DE TEST SÉCURISÉ
# =============================================================================

class MotorTestRunner:
    def __init__(
        self,
        client: SafeMSPClient,
        motors: List[int],
        profile: DroneProfile = DRONE_PROFILES["whoop_1s"],
        log_fn: Callable[[str], None] = print,
        progress_fn: Optional[
            Callable[[float, str, Optional[float], Optional[float], Optional[float], Optional[float], Optional[int]], None]
        ] = None,
        stop_event: Optional[threading.Event] = None,
        lang: str = "fr",
    ) -> None:
        self.client = client
        self.motors = motors
        self.profile = profile
        self.log = log_fn
        self.progress_fn = progress_fn
        self.stop_event = stop_event or threading.Event()
        self.lang = lang

    def _emit_progress(
        self,
        pct: float,
        status: str,
        vbat: Optional[float] = None,
        curr: Optional[float] = None,
        vib: Optional[float] = None,
        temp_c: Optional[float] = None,
        rpm: Optional[int] = None,
    ) -> None:
        if self.progress_fn:
            self.progress_fn(pct, status, vbat, curr, vib, temp_c, rpm)

    def _check_abort(self) -> None:
        if self.stop_event.is_set():
            raise KeyboardInterrupt("Arrêt d'urgence demandé par l'utilisateur.")

    def _check_battery(self) -> Tuple[AnalogSample, int]:
        analog = self.client.get_analog()
        cells = validate_lipo_voltage(analog.vbat)
        return analog, cells

    def _wait_esc_cooldown_if_needed(self, motor_idx: int) -> None:
        telem = self.client.get_motor_telemetry()
        if not telem or (motor_idx - 1) >= len(telem):
            return
        temp = telem[motor_idx - 1].esc_temp_c
        if temp is None:
            return
        if temp >= ESC_TEMP_ABORT_C:
            raise SafetyAbortError(f"Température ESC critique ({temp} °C) avant démarrage.")
        if temp >= ESC_TEMP_COOLDOWN_TRIGGER_C:
            self.log(f"  [Thermique] ESC M{motor_idx} chaud ({temp} °C) — pause refroidissement...")
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                self._check_abort()
                time.sleep(1.0)
                t2 = self.client.get_motor_telemetry()
                if t2 and (motor_idx - 1) < len(t2) and t2[motor_idx - 1].esc_temp_c is not None:
                    if t2[motor_idx - 1].esc_temp_c < ESC_TEMP_COOLDOWN_TRIGGER_C - 4.0:
                        break

    def _soft_ramp(self, motor_idx: int, start_val: int, target_val: int) -> None:
        if target_val > MAX_THROTTLE_SAFE:
            raise SecurityViolationError(
                f"Plafond de sécurité dépassé : {target_val} > {MAX_THROTTLE_SAFE}."
            )
        step = SOFT_RAMP_STEP if target_val >= start_val else -SOFT_RAMP_STEP
        current = start_val
        while (step > 0 and current < target_val) or (step < 0 and current > target_val):
            self._check_abort()
            current += step
            if (step > 0 and current > target_val) or (step < 0 and current < target_val):
                current = target_val
            cmd = [THROTTLE_IDLE] * 4
            cmd[motor_idx - 1] = current
            self.client.set_motors(cmd)
            time.sleep(SOFT_RAMP_DELAY_S)

    def calibrate_baseline(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        self.log(f"[Calibration] Mesure du bruit de fond gyro ({BASELINE_DURATION_S:.1f} s)...")
        self._emit_progress(5.0, "Calibration gyro...")
        self.client.set_motors([THROTTLE_IDLE] * 4)
        samples: List[ImuSample] = []
        end_t = time.monotonic() + BASELINE_DURATION_S
        while time.monotonic() < end_t:
            self._check_abort()
            samples.append(self.client.get_raw_imu())
            time.sleep(SAMPLE_INTERVAL_S)

        n = max(len(samples), 1)
        mx = sum(s.gyro_x for s in samples) / n
        my = sum(s.gyro_y for s in samples) / n
        mz = sum(s.gyro_z for s in samples) / n
        rx = math.sqrt(sum((s.gyro_x - mx) ** 2 for s in samples) / n)
        ry = math.sqrt(sum((s.gyro_y - my) ** 2 for s in samples) / n)
        rz = math.sqrt(sum((s.gyro_z - mz) ** 2 for s in samples) / n)
        self.log(f"[Calibration] Bruit de fond RMS : X={rx:.1f}, Y={ry:.1f}, Z={rz:.1f} LSB")
        return (mx, my, mz), (rx, ry, rz)

    def _run_stage(
        self,
        motor_idx: int,
        start_throttle: int,
        target_throttle: int,
        duration_s: float,
        cells: int,
        baseline_mean: Tuple[float, float, float],
        baseline_rms: Tuple[float, float, float],
        vbat_start: float,
        base_progress: float,
    ) -> StageMetrics:
        if duration_s > MAX_STAGE_DURATION_SAFE:
            raise SecurityViolationError(
                f"Durée palier {duration_s}s > plafond {MAX_STAGE_DURATION_SAFE}s."
            )

        self._soft_ramp(motor_idx, start_throttle, target_throttle)
        time.sleep(0.15)

        imu_samples: List[ImuSample] = []
        vbat_list: List[float] = []
        curr_list: List[float] = []
        rpm_list: List[int] = []
        err_list: List[float] = []
        temp_list: List[int] = []
        pos_map = MOTOR_POSITIONS_I18N.get(self.lang, MOTOR_POSITIONS_I18N["fr"])

        end_t = time.monotonic() + duration_s
        while time.monotonic() < end_t:
            self._check_abort()
            imu = self.client.get_raw_imu()
            analog = self.client.get_analog()

            if (analog.vbat / cells) < CELL_V_SAG_ABORT:
                raise SafetyAbortError(f"Chute de tension critique ({analog.vbat:.2f} V sur {cells}S)")
            if analog.current_a > self.profile.current_abs_abort_a:
                raise SafetyAbortError(f"Surintensité critique ({analog.current_a:.2f} A)")
            if target_throttle <= self.profile.low_throttle and analog.current_a > self.profile.current_low_abort_a:
                raise SafetyAbortError(f"Surintensité à bas régime ({analog.current_a:.2f} A)")

            imu_samples.append(imu)
            vbat_list.append(analog.vbat)
            curr_list.append(analog.current_a)

            live_temp: Optional[float] = None
            live_rpm: Optional[int] = None
            telem = self.client.get_motor_telemetry()
            if telem is not None and (motor_idx - 1) < len(telem):
                mt = telem[motor_idx - 1]
                live_rpm = mt.rpm
                rpm_list.append(mt.rpm)
                err_list.append(mt.invalid_pct)
                if mt.invalid_pct > DSHOT_ERR_ABORT_PCT:
                    raise SafetyAbortError(f"Perte de synchro DShot ({mt.invalid_pct:.1f}%)")
                if mt.esc_temp_c is not None:
                    temp_list.append(mt.esc_temp_c)
                    live_temp = float(mt.esc_temp_c)
                    if mt.esc_temp_c >= ESC_TEMP_ABORT_C:
                        raise SafetyAbortError(f"Surchauffe ESC ({mt.esc_temp_c}°C)")

            inst_vib = math.sqrt(
                (imu.gyro_x - baseline_mean[0]) ** 2
                + (imu.gyro_y - baseline_mean[1]) ** 2
                + (imu.gyro_z - baseline_mean[2]) ** 2
            )
            self._emit_progress(
                base_progress,
                f"M{motor_idx} ({pos_map.get(motor_idx, '')}) @ {target_throttle}",
                analog.vbat,
                analog.current_a,
                inst_vib,
                live_temp,
                live_rpm,
            )
            time.sleep(SAMPLE_INTERVAL_S)

        rms_x, rms_y, rms_z, rms_total, crest, dom_axis = compute_rms_crest_and_axis(
            imu_samples, baseline_mean, baseline_rms
        )

        if target_throttle == self.profile.low_throttle and rms_total >= self.profile.vib_low_abort_lsb:
            raise SafetyAbortError(
                f"Vibration extrême dès {self.profile.low_throttle} ({rms_total:.1f} LSB) — arrêt avant {self.profile.mid_throttle}"
            )

        vbat_mean = sum(vbat_list) / len(vbat_list)
        vbat_min = min(vbat_list)

        rpm_mean: Optional[float] = None
        rpm_jitter_pct: Optional[float] = None
        if rpm_list:
            rpm_mean = sum(rpm_list) / len(rpm_list)
            if rpm_mean > 100:
                rpm_std = math.sqrt(sum((x - rpm_mean) ** 2 for x in rpm_list) / len(rpm_list))
                rpm_jitter_pct = (rpm_std / rpm_mean) * 100.0

        return StageMetrics(
            throttle=target_throttle,
            duration_s=duration_s,
            sample_count=len(imu_samples),
            rms_x=rms_x,
            rms_y=rms_y,
            rms_z=rms_z,
            rms_total=rms_total,
            crest_factor=crest,
            dominant_axis=dom_axis,
            vbat_start=vbat_start,
            vbat_mean=vbat_mean,
            vbat_min=vbat_min,
            voltage_sag=max(0.0, vbat_start - vbat_mean),
            current_mean_a=sum(curr_list) / len(curr_list),
            current_max_a=max(curr_list),
            rpm_mean=rpm_mean,
            rpm_jitter_pct=rpm_jitter_pct,
            dshot_err_pct=(sum(err_list) / len(err_list)) if err_list else None,
            esc_temp_max_c=float(max(temp_list)) if temp_list else None,
            esc_temp_delta_c=float(max(temp_list) - temp_list[0]) if len(temp_list) >= 2 else None,
        )

    def _test_friction_startup(self, motor_idx: int) -> Tuple[bool, str]:
        self._soft_ramp(motor_idx, THROTTLE_IDLE, self.profile.friction_throttle)
        rpm_samples: List[int] = []
        err_samples: List[float] = []
        end_t = time.monotonic() + STAGE_FRICTION_DURATION_S
        while time.monotonic() < end_t:
            self._check_abort()
            analog = self.client.get_analog()
            if analog.current_a > self.profile.current_startup_abort_a:
                raise SafetyAbortError(
                    f"Moteur bloqué au démarrage {self.profile.friction_throttle} (courant {analog.current_a:.2f} A)"
                )
            telem = self.client.get_motor_telemetry()
            if telem is not None and (motor_idx - 1) < len(telem):
                rpm_samples.append(telem[motor_idx - 1].rpm)
                err_samples.append(telem[motor_idx - 1].invalid_pct)
            time.sleep(0.05)

        if rpm_samples:
            avg_rpm = sum(rpm_samples) / len(rpm_samples)
            max_err = max(err_samples) if err_samples else 0.0
            if avg_rpm < 100:
                raise SafetyAbortError(f"Moteur bloqué à {self.profile.friction_throttle} (RPM nul)")
            if max_err > 5.0:
                return False, f"Broutage au démarrage (erreurs DShot {max_err:.1f}%)"
        return True, "Démarrage fluide"

    def run_all(self) -> List[MotorTestResult]:
        results: List[MotorTestResult] = []
        pos_map = MOTOR_POSITIONS_I18N.get(self.lang, MOTOR_POSITIONS_I18N["fr"])
        try:
            baseline_mean, baseline_rms = self.calibrate_baseline()
            total_motors = max(len(self.motors), 1)

            for idx, motor_num in enumerate(self.motors):
                self._check_abort()
                analog_pre, cells = self._check_battery()
                self._wait_esc_cooldown_if_needed(motor_num)
                pos_label = pos_map.get(motor_num, "")
                self.log(f"\n--- M{motor_num} ({pos_label}) | Batterie {cells}S : {analog_pre.vbat:.2f} V ---")

                aborted_reason: Optional[str] = None
                friction_ok = True
                friction_note = "OK"
                stage_low: Optional[StageMetrics] = None
                stage_mid: Optional[StageMetrics] = None

                base_pct = 10.0 + (idx / total_motors) * 85.0
                try:
                    self.log(f"  [M{motor_num}] Démarrage doux ({self.profile.friction_throttle})...")
                    self._emit_progress(base_pct, f"M{motor_num} ({pos_label}) : {self.profile.friction_throttle}...")
                    friction_ok, friction_note = self._test_friction_startup(motor_num)

                    self.log(f"  [M{motor_num}] Palier bas régime ({self.profile.low_throttle}, {self.profile.low_duration_s}s)...")
                    stage_low = self._run_stage(
                        motor_idx=motor_num,
                        start_throttle=self.profile.friction_throttle,
                        target_throttle=self.profile.low_throttle,
                        duration_s=self.profile.low_duration_s,
                        cells=cells,
                        baseline_mean=baseline_mean,
                        baseline_rms=baseline_rms,
                        vbat_start=analog_pre.vbat,
                        base_progress=base_pct + 25.0 / total_motors,
                    )

                    self.log(f"  [M{motor_num}] Palier mi-régime ({self.profile.mid_throttle}, {self.profile.mid_duration_s}s)...")
                    stage_mid = self._run_stage(
                        motor_idx=motor_num,
                        start_throttle=self.profile.low_throttle,
                        target_throttle=self.profile.mid_throttle,
                        duration_s=self.profile.mid_duration_s,
                        cells=cells,
                        baseline_mean=baseline_mean,
                        baseline_rms=baseline_rms,
                        vbat_start=analog_pre.vbat,
                        base_progress=base_pct + 60.0 / total_motors,
                    )
                except SafetyAbortError as exc:
                    aborted_reason = str(exc)
                    self.log(f"  [!] COUPURE SÉCURITÉ M{motor_num} : {aborted_reason}")
                finally:
                    self.client.emergency_stop()

                empty_stage = StageMetrics(
                    0, 0.0, 0, 0.0, 0.0, 0.0, 0.0, 1.0, "N/D",
                    analog_pre.vbat, analog_pre.vbat, analog_pre.vbat, 0.0, 0.0, 0.0,
                    None, None, None, None, None
                )
                results.append(
                    MotorTestResult(
                        motor_index=motor_num,
                        friction_ok=friction_ok,
                        friction_note=friction_note,
                        stage_low=stage_low or empty_stage,
                        stage_mid=stage_mid or empty_stage,
                        cells_detected=cells,
                        aborted_reason=aborted_reason,
                    )
                )

                if idx < len(self.motors) - 1:
                    self.log(f"  Pause de sécurité ({MOTOR_COOLDOWN_S:.1f} s)...")
                    time.sleep(MOTOR_COOLDOWN_S)

            evaluate_motor_health(results, profile=self.profile, lang=self.lang)
            self._emit_progress(100.0, "Terminé !" if self.lang == "fr" else "Done!")
            return results
        finally:
            self.client.emergency_stop()


# =============================================================================
# FORMATAGE TABLEAU, SYNTHÈSE, EXPORT CSV & RAPPORT HTML COMPLET
# =============================================================================

def format_comparison_table(results: List[MotorTestResult], lang: str = "fr") -> str:
    pos_map = MOTOR_POSITIONS_I18N.get(lang, MOTOR_POSITIONS_I18N["fr"])
    t_low = results[0].stage_low.throttle if results else 1200
    t_mid = results[0].stage_mid.throttle if results else 1450
    headers = [
        "Moteur", "Score", f"RMS {t_low} (X/Y/Z | Tot)", f"RMS {t_mid} (X/Y/Z | Tot)",
        "Écart%", "RPM moy", "RPM/W", "DShot%", "Courant", "Chute V", "ESC °C", "Verdict",
    ]
    rows: List[List[str]] = []
    for r in results:
        s1, s2 = r.stage_low, r.stage_mid
        v1 = f"{s1.rms_x:.0f}/{s1.rms_y:.0f}/{s1.rms_z:.0f} | {s1.rms_total:.1f}"
        v2 = f"{s2.rms_x:.0f}/{s2.rms_y:.0f}/{s2.rms_z:.0f} | {s2.rms_total:.1f}"
        rpm_str = f"{s2.rpm_mean:.0f}" if s2.rpm_mean is not None else "N/D"
        eff_str = f"{s2.efficiency_rpm_per_watt:.0f}" if s2.efficiency_rpm_per_watt is not None else "N/D"
        dshot_str = f"{s2.dshot_err_pct:.2f}%" if s2.dshot_err_pct is not None else "N/D"
        temp_str = f"{s2.esc_temp_max_c:.0f}°C" if s2.esc_temp_max_c is not None else "N/D"
        pos = pos_map.get(r.motor_index, "")
        rows.append([
            f"M{r.motor_index} ({pos})", f"{r.health_score}/100", v1, v2,
            f"{r.rel_vib_diff_pct:+.0f}%", rpm_str, eff_str, dshot_str,
            f"{s2.current_mean_a:.2f} A", f"{s2.voltage_sag:.2f} V", temp_str, r.verdict,
        ])

    widths = [max(len(h), *(len(row[i]) for row in rows)) for i, h in enumerate(headers)]
    sep = "+-" + "-+-".join("-" * w for w in widths) + "-+"
    lines = [sep, "| " + " | ".join(h.ljust(widths[i]) for i, h in enumerate(headers)) + " |", sep]
    for row in rows:
        lines.append("| " + " | ".join(row[i].ljust(widths[i]) for i in range(len(headers))) + " |")
    lines.append(sep)
    return "\n".join(lines)


def format_synthesis(results: List[MotorTestResult], lang: str = "fr") -> str:
    pos_map = MOTOR_POSITIONS_I18N.get(lang, MOTOR_POSITIONS_I18N["fr"])
    s_ok = UI_STRINGS[lang]["healthy"]
    s_watch = UI_STRINGS[lang]["watch"]
    healthy = [f"M{r.motor_index}" for r in results if r.verdict == s_ok]
    watch = [f"M{r.motor_index}" for r in results if r.verdict == s_watch]
    bad = [f"M{r.motor_index}" for r in results if r.verdict not in (s_ok, s_watch)]

    lines = [
        "=== SYNTHÈSE & DIAGNOSTIC DÉTAILLÉ ===" if lang == "fr" else "=== SUMMARY & DETAILED DIAGNOSTIC ===",
        f"  Aptes au vol ({s_ok}) : {', '.join(healthy) if healthy else 'Aucun'}",
        f"  À surveiller ({s_watch}) : {', '.join(watch) if watch else 'Aucun'}",
        f"  Risque mécanique : {', '.join(bad) if bad else 'Aucun'}",
    ]
    for r in results:
        pos = pos_map.get(r.motor_index, "")
        lines.append(f"\n  [M{r.motor_index} — {pos}] {r.verdict} (Score {r.health_score}/100, {r.cells_detected}S, passes={r.run_count})")
        if not r.diagnostics:
            lines.append(f"    • {UI_STRINGS[lang]['no_anomaly']}")
        for d in r.diagnostics:
            lines.append(f"    • [{d.gravite}] {d.symptome}")
            lines.append(f"      ↳ Cause : {d.causes_probables}")
            lines.append(f"      ↳ Action : {d.action_recommandee}")
    return "\n".join(lines)


def export_results_csv(results: List[MotorTestResult], output_dir: Path = Path("reports"), lang: str = "fr") -> Path:
    import csv
    output_dir.mkdir(parents=True, exist_ok=True)
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = output_dir / f"motortest_{ts}.csv"
    pos_map = MOTOR_POSITIONS_I18N.get(lang, MOTOR_POSITIONS_I18N["fr"])
    fieldnames = [
        "motor", "position", "cells_s", "runs", "health_score", "verdict", "friction_ok", "friction_note",
        "throttle_low", "rms_low_x", "rms_low_y", "rms_low_z", "rms_low_total", "crest_low",
        "throttle_mid", "rms_mid_x", "rms_mid_y", "rms_mid_z", "rms_mid_total", "crest_mid",
        "dominant_axis_mid", "rel_vib_diff_pct", "repeatability_std_lsb",
        "rpm_mid_mean", "efficiency_rpm_per_w", "rpm_mid_jitter_pct", "dshot_err_mid_pct",
        "current_mid_mean_a", "voltage_sag_mid_v", "esc_temp_mid_max_c", "anomalies",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for r in results:
            s1, s2 = r.stage_low, r.stage_mid
            eff = s2.efficiency_rpm_per_watt
            writer.writerow({
                "motor": f"M{r.motor_index}",
                "position": pos_map.get(r.motor_index, ""),
                "cells_s": f"{r.cells_detected}S",
                "runs": r.run_count,
                "health_score": r.health_score,
                "verdict": r.verdict,
                "friction_ok": r.friction_ok,
                "friction_note": r.friction_note,
                "throttle_low": s1.throttle,
                "rms_low_x": f"{s1.rms_x:.2f}",
                "rms_low_y": f"{s1.rms_y:.2f}",
                "rms_low_z": f"{s1.rms_z:.2f}",
                "rms_low_total": f"{s1.rms_total:.2f}",
                "crest_low": f"{s1.crest_factor:.2f}",
                "throttle_mid": s2.throttle,
                "rms_mid_x": f"{s2.rms_x:.2f}",
                "rms_mid_y": f"{s2.rms_y:.2f}",
                "rms_mid_z": f"{s2.rms_z:.2f}",
                "rms_mid_total": f"{s2.rms_total:.2f}",
                "crest_mid": f"{s2.crest_factor:.2f}",
                "dominant_axis_mid": s2.dominant_axis,
                "rel_vib_diff_pct": f"{r.rel_vib_diff_pct:.1f}",
                "repeatability_std_lsb": f"{r.repeatability_std_lsb:.2f}",
                "rpm_mid_mean": f"{s2.rpm_mean:.0f}" if s2.rpm_mean is not None else "",
                "efficiency_rpm_per_w": f"{eff:.0f}" if eff is not None else "",
                "rpm_mid_jitter_pct": f"{s2.rpm_jitter_pct:.2f}" if s2.rpm_jitter_pct is not None else "",
                "dshot_err_mid_pct": f"{s2.dshot_err_pct:.2f}" if s2.dshot_err_pct is not None else "",
                "current_mid_mean_a": f"{s2.current_mean_a:.3f}",
                "voltage_sag_mid_v": f"{s2.voltage_sag:.3f}",
                "esc_temp_mid_max_c": f"{s2.esc_temp_max_c:.1f}" if s2.esc_temp_max_c is not None else "",
                "anomalies": " | ".join(d.symptome for d in r.diagnostics),
            })
    return csv_path


def export_results_html(results: List[MotorTestResult], output_dir: Path = Path("reports"), lang: str = "fr") -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    date_human = dt.datetime.now().strftime("%d/%m/%Y %H:%M:%S")
    html_path = output_dir / f"rapport_moteurs_{ts}.html"
    pos_map = MOTOR_POSITIONS_I18N.get(lang, MOTOR_POSITIONS_I18N["fr"])
    s_ok = UI_STRINGS[lang]["healthy"]
    s_watch = UI_STRINGS[lang]["watch"]
    max_vib = max([max(r.stage_low.rms_total, r.stage_mid.rms_total) for r in results] + [1.0])

    rows_html = []
    cards_html = []
    charts_html = []
    for r in results:
        s1, s2 = r.stage_low, r.stage_mid
        pos = pos_map.get(r.motor_index, "")
        badge_cls = "ok" if r.verdict == s_ok else ("warn" if r.verdict == s_watch else "bad")
        p1 = min(100, int((s1.rms_total / max_vib) * 100))
        p2 = min(100, int((s2.rms_total / max_vib) * 100))
        rpm_txt = f"{s2.rpm_mean:.0f}" if s2.rpm_mean is not None else "N/D"
        eff_txt = f"{s2.efficiency_rpm_per_watt:.0f}" if s2.efficiency_rpm_per_watt is not None else "N/D"
        dshot_txt = f"{s2.dshot_err_pct:.2f}%" if s2.dshot_err_pct is not None else "N/D"
        temp_txt = f"{s2.esc_temp_max_c:.0f} °C" if s2.esc_temp_max_c is not None else "N/D"

        charts_html.append(f"""
        <div class="chart-row">
          <div class="chart-lbl"><strong>M{r.motor_index}</strong> ({html.escape(pos)})<br><small>{r.cells_detected}S — Score {r.health_score}/100</small></div>
          <div class="chart-bars">
            <div class="bar-line"><span>{s1.throttle}: {s1.rms_total:.1f} LSB</span><div class="bar-bg"><div class="bar-fill info" style="width:{p1}%"></div></div></div>
            <div class="bar-line"><span>{s2.throttle}: {s2.rms_total:.1f} LSB</span><div class="bar-bg"><div class="bar-fill {badge_cls}" style="width:{p2}%"></div></div></div>
          </div>
        </div>""")

        rows_html.append(f"""
        <tr>
          <td><strong>M{r.motor_index}</strong> <small>({html.escape(pos)})</small></td>
          <td>{r.run_count}</td>
          <td><strong>{r.health_score}/100</strong></td>
          <td>{s1.rms_total:.1f} <small>({s1.rms_x:.0f}/{s1.rms_y:.0f}/{s1.rms_z:.0f})</small></td>
          <td>{s2.rms_total:.1f} <small>({s2.rms_x:.0f}/{s2.rms_y:.0f}/{s2.rms_z:.0f})</small></td>
          <td>{r.rel_vib_diff_pct:+.0f}%</td>
          <td>{rpm_txt}</td>
          <td>{eff_txt}</td>
          <td>{dshot_txt}</td>
          <td>{s2.current_mean_a:.2f} A</td>
          <td>-{s2.voltage_sag:.2f} V</td>
          <td>{temp_txt}</td>
          <td><span class="badge {badge_cls}">{html.escape(r.verdict)}</span></td>
        </tr>""")

        if not r.diagnostics:
            diag_list = f"<li class='ok-item'>{html.escape(UI_STRINGS[lang]['no_anomaly'])}</li>"
        else:
            items = []
            for d in r.diagnostics:
                g_cls = "bad" if d.gravite == "CRITIQUE" else ("warn" if d.gravite == "ATTENTION" else "info")
                items.append(
                    f"<li><span class='badge {g_cls}'>{html.escape(d.gravite)}</span> "
                    f"<strong>{html.escape(d.symptome)}</strong><br>"
                    f"<small><b>{'Cause' if lang == 'en' else 'Cause probable'} :</b> {html.escape(d.causes_probables)}<br>"
                    f"<b>{'Action' if lang == 'en' else 'Action recommandée'} :</b> {html.escape(d.action_recommandee)}</small></li>"
                )
            diag_list = "".join(items)

        cards_html.append(f"""
        <div class="card">
          <h3>M{r.motor_index} ({html.escape(pos)}) — {r.health_score}/100 — <span class="badge {badge_cls}">{html.escape(r.verdict)}</span></h3>
          <ul>{diag_list}</ul>
        </div>""")

    title_txt = "Rapport de Diagnostic Moteurs FPV" if lang == "fr" else "FPV Motor Diagnostic Report"
    content = f"""<!DOCTYPE html>
<html lang="{lang}">
<head>
<meta charset="utf-8">
<title>{title_txt} — {date_human}</title>
<style>
  body {{ font-family: 'Segoe UI', system-ui, sans-serif; background:#0f172a; color:#e2e8f0; margin:0; padding:24px; }}
  .container {{ max-width:1260px; margin:auto; }}
  h1 {{ color:#38bdf8; margin-bottom:4px; }}
  .subtitle {{ color:#94a3b8; margin-bottom:20px; }}
  .chart-box {{ background:#1e293b; border-radius:10px; padding:16px 20px; margin-bottom:20px; border:1px solid #334155; }}
  .chart-row {{ display:flex; align-items:center; margin-bottom:10px; }}
  .chart-lbl {{ width:210px; font-size:13px; }}
  .chart-bars {{ flex:1; }}
  .bar-line {{ display:flex; align-items:center; gap:10px; margin:3px 0; font-size:12px; }}
  .bar-line span {{ width:110px; color:#cbd5e1; }}
  .bar-bg {{ flex:1; background:#0f172a; height:10px; border-radius:5px; overflow:hidden; }}
  .bar-fill {{ height:10px; border-radius:5px; }}
  table {{ width:100%; border-collapse:collapse; background:#1e293b; border-radius:10px; overflow:hidden; margin-bottom:24px; }}
  th, td {{ padding:10px 9px; border-bottom:1px solid #334155; text-align:left; font-size:13px; }}
  th {{ background:#0f172a; color:#94a3b8; font-weight:600; }}
  .badge {{ padding:3px 9px; border-radius:999px; font-size:12px; font-weight:700; display:inline-block; }}
  .ok {{ background:#14532d; color:#86efac; }}
  .warn {{ background:#78350f; color:#fde047; }}
  .bad {{ background:#7f1d1d; color:#fca5a5; }}
  .info {{ background:#1e3a8a; color:#93c5fd; }}
  .card {{ background:#1e293b; border-radius:10px; padding:16px 20px; margin-bottom:14px; border:1px solid #334155; }}
  .card h3 {{ margin-top:0; }}
  ul {{ margin:8px 0 0 18px; padding:0; }}
  li {{ margin-bottom:10px; line-height:1.45; }}
  .ok-item {{ color:#86efac; }}
</style>
</head>
<body>
<div class="container">
  <h1>{title_txt}</h1>
  <div class="subtitle">{date_human} — MSP v1 (1500 max / 3.0 s max)</div>
  <div class="chart-box">{''.join(charts_html)}</div>
  <table>
    <thead>
      <tr>
        <th>Motor</th><th>Runs</th><th>Score</th><th>RMS Low</th><th>RMS Mid</th><th>Diff</th>
        <th>RPM</th><th>RPM/W</th><th>DShot</th><th>Current</th><th>Sag</th><th>ESC</th><th>Verdict</th>
      </tr>
    </thead>
    <tbody>{''.join(rows_html)}</tbody>
  </table>
  {''.join(cards_html)}
</div>
</body>
</html>"""
    html_path.write_text(content, encoding="utf-8")
    return html_path


# =============================================================================
# DÉTECTION DES PORTS SÉRIE & PARSING MOTEURS
# =============================================================================

def list_available_ports() -> List[Tuple[str, str]]:
    if serial is None:
        return []
    ports = []
    for p in serial.tools.list_ports.comports():
        desc = p.description or "Port série"
        if p.vid == 0x0483:
            desc += " [STM32 / Betaflight détecté]"
        ports.append((p.device, desc))
    ports.sort(key=lambda item: 0 if "STM32" in item[1] else 1)
    return ports


def parse_motor_selection(raw: str) -> List[int]:
    parts = [p.strip() for p in raw.split(",") if p.strip()]
    motors: List[int] = []
    for p in parts:
        if not p.isdigit():
            raise ValueError(f"Numéro moteur invalide : {p}")
        num = int(p)
        if num not in (1, 2, 3, 4):
            raise ValueError(f"Le numéro moteur doit être entre 1 et 4 (reçu {num}).")
        if num not in motors:
            motors.append(num)
    if not motors:
        raise ValueError("Aucun moteur sélectionné.")
    return motors


# =============================================================================
# MODE TERMINAL (CLI)
# =============================================================================

def run_cli(lang: str = "fr", profile_key: str = "whoop_1s") -> int:
    print("=" * 72)
    print("  FPV MOTORTEST — Universal Betaflight Motor Diagnostic (MSP v1)")
    print("=" * 72)

    ports = list_available_ports()
    if not ports:
        print("ERREUR : Aucun port série détecté. Branchez le drone en USB.")
        return 1

    print("\nPorts série détectés :")
    for i, (dev, desc) in enumerate(ports, 1):
        print(f"  [{i}] {dev} — {desc}")

    choice = input(f"\nChoisissez le numéro du port [1-{len(ports)}] (défaut 1) : ").strip()
    port_idx = int(choice) - 1 if choice else 0
    if not (0 <= port_idx < len(ports)):
        print("Sélection de port invalide.")
        return 1
    selected_port = ports[port_idx][0]

    profile = DRONE_PROFILES.get(profile_key, DRONE_PROFILES["whoop_1s"])
    print(f"\nProfil actif : {profile.name_fr}")
    print("Positions Quad X : M4=Avant Gauche | M2=Avant Droit | M3=Arrière Gauche | M1=Arrière Droit")
    motors_raw = input("Moteurs à tester (ex: 1,4 ou AUTO) [défaut AUTO] : ").strip() or "AUTO"

    print("\n" + "!" * 72)
    print("  CHECKLIST : Hélices retirées, moteurs vissés, Configurator fermé, LiPo branchée.")
    confirm = input("Tapez OUI (ou YES) en majuscules pour confirmer : ").strip()
    if confirm not in ("OUI", "YES"):
        print("Test annulé.")
        return 0

    client = SafeMSPClient(selected_port)
    stop_event = threading.Event()

    def _handle_signal(signum, _frame) -> None:
        stop_event.set()
        client.emergency_stop()
        raise KeyboardInterrupt(f"Signal {signum} reçu")

    signal.signal(signal.SIGINT, _handle_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_signal)

    try:
        client.connect()
        variant = client.get_fc_variant()
        api = client.get_api_version()
        if variant != "BTFL":
            print(f"ERREUR : Carte '{variant}' non reconnue comme Betaflight (BTFL).")
            return 1
        print(f"\nConnexion validée : Betaflight ({variant}), API MSP {api[1]}.{api[2]}")

        if motors_raw.upper() == "AUTO":
            motors = detect_connected_motors(client, log_fn=print, stop_event=stop_event, lang=lang)
            if not motors:
                print("Aucun moteur branché détecté.")
                return 1
        else:
            motors = parse_motor_selection(motors_raw)

        runner = MotorTestRunner(client, motors, profile=profile, log_fn=print, stop_event=stop_event, lang=lang)
        results = runner.run_all()

        print("\n" + format_comparison_table(results, lang=lang))
        print("\n" + format_synthesis(results, lang=lang))
        csv_path = export_results_csv(results, lang=lang)
        html_path = export_results_html(results, lang=lang)
        print(f"\nCSV     : {csv_path.resolve()}")
        print(f"HTML    : {html_path.resolve()}")
        return 0

    except KeyboardInterrupt:
        print("\n[ARRÊT D'URGENCE] Moteurs coupés.")
        return 130
    except (SafetyAbortError, SecurityViolationError, MSPProtocolError, ValueError) as exc:
        print(f"\n[ARRÊT SÉCURITÉ] {exc}")
        return 1
    finally:
        client.emergency_stop()
        client.close()


# =============================================================================
# MODE INTERFACE GRAPHIQUE — UNIVERSEL (1S–6S), SCROLL PAGE ENTIÈRE, DRAPEAUX
# =============================================================================

def _draw_flag(canvas_widget, code: str) -> None:
    canvas_widget.delete("all")
    if code == "fr":
        canvas_widget.create_rectangle(0, 0, 8, 16, fill="#0055A4", outline="")
        canvas_widget.create_rectangle(8, 0, 16, 16, fill="#FFFFFF", outline="")
        canvas_widget.create_rectangle(16, 0, 24, 16, fill="#EF4135", outline="")
    else:
        canvas_widget.create_rectangle(0, 0, 24, 16, fill="#012169", outline="")
        canvas_widget.create_line(0, 0, 24, 16, fill="#FFFFFF", width=3)
        canvas_widget.create_line(24, 0, 0, 16, fill="#FFFFFF", width=3)
        canvas_widget.create_line(0, 0, 24, 16, fill="#C8102E", width=1)
        canvas_widget.create_line(24, 0, 0, 16, fill="#C8102E", width=1)
        canvas_widget.create_rectangle(10, 0, 14, 16, fill="#FFFFFF", outline="")
        canvas_widget.create_rectangle(0, 6, 24, 10, fill="#FFFFFF", outline="")
        canvas_widget.create_rectangle(11, 0, 13, 16, fill="#C8102E", outline="")
        canvas_widget.create_rectangle(0, 7, 24, 9, fill="#C8102E", outline="")


def run_gui(initial_lang: str = "fr") -> int:
    import tkinter as tk
    from tkinter import messagebox, scrolledtext, ttk

    root = tk.Tk()
    root.geometry("1080x860")
    try:
        base_dir = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
        ico_path = base_dir / "icon.ico"
        if ico_path.exists():
            root.iconbitmap(str(ico_path))
    except Exception:
        pass

    current_lang = {"code": initial_lang}
    log_q: queue.Queue[str] = queue.Queue()
    prog_q: queue.Queue[
        Tuple[float, str, Optional[float], Optional[float], Optional[float], Optional[float], Optional[int]]
    ] = queue.Queue()
    stop_event = threading.Event()
    active_client: Dict[str, Optional[SafeMSPClient]] = {"client": None}
    last_html_path: Dict[str, Optional[Path]] = {"path": None}
    session_runs: List[List[MotorTestResult]] = []
    last_aggregated: Dict[str, Optional[List[MotorTestResult]]] = {"res": None}

    vib_history: List[float] = []
    curr_history: List[float] = []

    def tr(key: str) -> str:
        return UI_STRINGS[current_lang["code"]][key]

    def enqueue_log(msg: str) -> None:
        log_q.put(msg)

    def enqueue_prog(
        pct: float, status: str, vbat: Optional[float], curr: Optional[float], vib: Optional[float], temp_c: Optional[float], rpm: Optional[int]
    ) -> None:
        prog_q.put((pct, status, vbat, curr, vib, temp_c, rpm))

    root.title(tr("title"))

    # --- Scroll de page entière ---
    main_canvas = tk.Canvas(root, highlightthickness=0)
    main_scroll = ttk.Scrollbar(root, orient="vertical", command=main_canvas.yview)
    page = ttk.Frame(main_canvas, padding=10)
    page.bind("<Configure>", lambda _e: main_canvas.configure(scrollregion=main_canvas.bbox("all")))
    page_win = main_canvas.create_window((0, 0), window=page, anchor="nw")
    main_canvas.bind("<Configure>", lambda e: main_canvas.itemconfigure(page_win, width=e.width))
    main_canvas.configure(yscrollcommand=main_scroll.set)
    main_canvas.pack(side="left", fill="both", expand=True)
    main_scroll.pack(side="right", fill="y")

    root.bind_all("<MouseWheel>", lambda e: main_canvas.yview_scroll(int(-1 * (e.delta / 120)), "units"))

    # --- Barre supérieure avec Drapeaux FR / EN ---
    lang_bar = ttk.Frame(page)
    lang_bar.pack(fill="x", pady=(0, 6))
    ttk.Label(lang_bar, text="FPV MotorTest", font=("Segoe UI", 12, "bold")).pack(side="left")

    flag_en_frame = ttk.Frame(lang_bar)
    flag_en_frame.pack(side="right", padx=6)
    en_canvas = tk.Canvas(flag_en_frame, width=24, height=16, highlightthickness=1, highlightbackground="#94a3b8")
    en_canvas.pack(side="left", padx=(0, 4))
    _draw_flag(en_canvas, "en")
    en_btn = ttk.Button(flag_en_frame, text="English", width=8)
    en_btn.pack(side="left")

    flag_fr_frame = ttk.Frame(lang_bar)
    flag_fr_frame.pack(side="right", padx=6)
    fr_canvas = tk.Canvas(flag_fr_frame, width=24, height=16, highlightthickness=1, highlightbackground="#94a3b8")
    fr_canvas.pack(side="left", padx=(0, 4))
    _draw_flag(fr_canvas, "fr")
    fr_btn = ttk.Button(flag_fr_frame, text="Français", width=8)
    fr_btn.pack(side="left")

    # --- 1. Connexion, Profil Drone & Quad X (rien coché par défaut) ---
    top_frame = ttk.LabelFrame(page, text=tr("sec1"), padding=8)
    top_frame.pack(fill="x", pady=4)

    port_row = ttk.Frame(top_frame)
    port_row.pack(fill="x", pady=(0, 6))
    port_var = tk.StringVar()
    port_combo = ttk.Combobox(port_row, textvariable=port_var, state="readonly", width=46)
    port_combo.pack(side="left", padx=(0, 6))

    def refresh_ports() -> None:
        new_ports = list_available_ports()
        vals = [f"{d} — {desc}" for d, desc in new_ports]
        port_combo["values"] = vals
        if vals:
            port_combo.current(0)
        else:
            port_var.set("")

    refresh_btn = ttk.Button(port_row, text=tr("refresh_usb"), command=refresh_ports)
    refresh_btn.pack(side="left", padx=4)
    root.after(40, refresh_ports)

    profile_lbl = ttk.Label(port_row, text=tr("profile_lbl"))
    profile_lbl.pack(side="left", padx=(14, 4))
    profile_var = tk.StringVar()
    profile_keys = list(DRONE_PROFILES.keys())
    profile_combo = ttk.Combobox(port_row, textvariable=profile_var, state="readonly", width=36)
    profile_combo.pack(side="left")

    def get_selected_profile() -> DroneProfile:
        idx = profile_combo.current()
        if 0 <= idx < len(profile_keys):
            return DRONE_PROFILES[profile_keys[idx]]
        return DRONE_PROFILES["whoop_1s"]

    quad_row = ttk.Frame(top_frame)
    quad_row.pack(fill="x")

    motor_vars: Dict[int, tk.BooleanVar] = {m: tk.BooleanVar(value=False) for m in (1, 2, 3, 4)}

    grid_box = ttk.Frame(quad_row)
    grid_box.pack(side="left", padx=(0, 18))

    m4_chk = ttk.Checkbutton(grid_box, variable=motor_vars[4])
    m4_chk.grid(row=0, column=0, padx=8, pady=2, sticky="w")
    front_lbl = ttk.Label(grid_box, text=tr("front"), font=("Segoe UI", 8, "bold"))
    front_lbl.grid(row=0, column=1, padx=6)
    m2_chk = ttk.Checkbutton(grid_box, variable=motor_vars[2])
    m2_chk.grid(row=0, column=2, padx=8, pady=2, sticky="w")

    m3_chk = ttk.Checkbutton(grid_box, variable=motor_vars[3])
    m3_chk.grid(row=1, column=0, padx=8, pady=2, sticky="w")
    ttk.Label(grid_box, text="[FC]", font=("Segoe UI", 8)).grid(row=1, column=1, padx=6)
    m1_chk = ttk.Checkbutton(grid_box, variable=motor_vars[1])
    m1_chk.grid(row=1, column=2, padx=8, pady=2, sticky="w")

    quick_box = ttk.Frame(quad_row)
    quick_box.pack(side="left", fill="y")
    all_btn = ttk.Button(quick_box, text=tr("all_motors"), command=lambda: [v.set(True) for v in motor_vars.values()])
    all_btn.pack(side="left", padx=3)
    clear_btn = ttk.Button(quick_box, text=tr("clear_motors"), command=lambda: [v.set(False) for v in motor_vars.values()])
    clear_btn.pack(side="left", padx=3)
    auto_btn = tk.Button(quick_box, text=tr("auto_detect"), bg="#2563eb", fg="white", font=("Segoe UI", 9, "bold"))
    auto_btn.pack(side="left", padx=6)

    # --- 2. Checklist ---
    chk_frame = ttk.LabelFrame(page, text=tr("sec2"), padding=8)
    chk_frame.pack(fill="x", pady=4)

    chk_vars = [tk.BooleanVar(value=False) for _ in range(4)]
    chk_widgets = [ttk.Checkbutton(chk_frame, variable=chk_vars[i]) for i in range(4)]
    for w in chk_widgets:
        w.pack(anchor="w")

    confirm_row = ttk.Frame(chk_frame)
    confirm_row.pack(fill="x", pady=(5, 0))
    confirm_lbl = ttk.Label(confirm_row, text=tr("confirm_lbl"))
    confirm_lbl.pack(side="left")
    oui_var = tk.StringVar()
    ttk.Entry(confirm_row, textvariable=oui_var, width=10).pack(side="left", padx=8)

    # --- 3. Boutons ---
    btn_frame = ttk.Frame(page, padding=4)
    btn_frame.pack(fill="x")

    # --- 4. Télémétrie & Graphe temps réel ---
    live_frame = ttk.LabelFrame(page, text=tr("live_title"), padding=8)
    live_frame.pack(fill="x", pady=4)
    prog_bar = ttk.Progressbar(live_frame, mode="determinate", maximum=100)
    prog_bar.pack(fill="x", pady=(0, 5))

    status_var = tk.StringVar(value=tr("ready"))
    vbat_var = tk.StringVar(value="Vbat: -- V")
    curr_var = tk.StringVar(value="Curr: -- A")
    vib_var = tk.StringVar(value="Vib: -- LSB")
    rpm_var = tk.StringVar(value="RPM: --")
    temp_var = tk.StringVar(value="ESC: N/D")

    info_row = ttk.Frame(live_frame)
    info_row.pack(fill="x", pady=(0, 4))
    ttk.Label(info_row, textvariable=status_var, width=30).pack(side="left")
    ttk.Label(info_row, textvariable=vbat_var, width=14).pack(side="left")
    ttk.Label(info_row, textvariable=curr_var, width=14).pack(side="left")
    ttk.Label(info_row, textvariable=vib_var, width=15).pack(side="left")
    ttk.Label(info_row, textvariable=rpm_var, width=14).pack(side="left")
    ttk.Label(info_row, textvariable=temp_var, width=16).pack(side="left")

    chart_canvas = tk.Canvas(live_frame, height=130, bg="#0f172a", highlightthickness=1, highlightbackground="#334155")
    chart_canvas.pack(fill="x")

    def draw_live_chart() -> None:
        chart_canvas.delete("all")
        w = max(chart_canvas.winfo_width(), 500)
        h = 130
        for y in (26, 52, 78, 104):
            chart_canvas.create_line(0, y, w, y, fill="#1e293b")
        vib_lbl = "Vibration RMS (LSB) [Cyan]"
        cur_lbl = "Current (A) [Amber]" if current_lang["code"] == "en" else "Courant (A) [Ambre]"
        chart_canvas.create_text(8, 12, text=vib_lbl, anchor="w", fill="#38bdf8", font=("Segoe UI", 8, "bold"))
        chart_canvas.create_text(210, 12, text=cur_lbl, anchor="w", fill="#f59e0b", font=("Segoe UI", 8, "bold"))

        if len(vib_history) >= 2:
            max_v = max(max(vib_history), 60.0)
            pts = []
            step_x = w / 119.0
            for idx, val in enumerate(vib_history[-120:]):
                pts.extend((idx * step_x, h - 10 - (val / max_v) * (h - 28)))
            chart_canvas.create_line(*pts, fill="#38bdf8", width=2)

        if len(curr_history) >= 2:
            max_c = max(max(curr_history), 2.0)
            pts_c = []
            step_x = w / 119.0
            for idx, val in enumerate(curr_history[-120:]):
                pts_c.extend((idx * step_x, h - 10 - (val / max_c) * (h - 28)))
            chart_canvas.create_line(*pts_c, fill="#f59e0b", width=2)

    # --- 5. Onglets ---
    notebook = ttk.Notebook(page)
    notebook.pack(fill="both", expand=True, pady=6)

    interactive_tab = ttk.Frame(notebook, padding=8)
    logs_tab = ttk.Frame(notebook, padding=4)
    notebook.add(interactive_tab, text=tr("tab_report"))
    notebook.add(logs_tab, text=tr("tab_logs"))

    log_box = scrolledtext.ScrolledText(logs_tab, height=18, font=("Consolas", 9), wrap="none")
    log_box.pack(fill="both", expand=True)

    cards_container = ttk.Frame(interactive_tab)
    cards_container.pack(fill="both", expand=True)
    ttk.Label(cards_container, text=tr("placeholder"), foreground="#64748b").pack(anchor="w", pady=10, padx=6)

    def _validate_preconditions() -> Optional[str]:
        if not all(v.get() for v in chk_vars) or oui_var.get().strip() not in ("OUI", "YES"):
            messagebox.showwarning(
                "Sécurité" if current_lang["code"] == "fr" else "Safety",
                "Cochez les 4 cases et tapez OUI (ou YES) en majuscules."
                if current_lang["code"] == "fr"
                else "Check all 4 boxes and type YES (or OUI) in uppercase.",
            )
            return None
        if not port_var.get():
            messagebox.showerror("Port", "Aucun port série détecté." if current_lang["code"] == "fr" else "No serial port found.")
            return None
        return port_var.get().split(" — ")[0].strip()

    def emergency_stop_gui(_event=None) -> None:
        stop_event.set()
        if active_client["client"] is not None:
            active_client["client"].emergency_stop()
        enqueue_log("[ARRÊT D'URGENCE] STOP!")

    def open_html_report() -> None:
        import webbrowser
        p = last_html_path["path"]
        if p and p.exists():
            webbrowser.open(p.resolve().as_uri())

    def beep_motor_action(motor_idx: int) -> None:
        selected_port = _validate_preconditions()
        if not selected_port or active_client["client"] is not None:
            return

        def worker() -> None:
            client = SafeMSPClient(selected_port)
            active_client["client"] = client
            try:
                client.connect()
                enqueue_log(f"[Identification] Bip/Pulse M{motor_idx}...")
                pulse_identify_motor(client, motor_idx)
            except Exception as exc:
                enqueue_log(f"[Identification] Erreur M{motor_idx} : {exc}")
            finally:
                client.emergency_stop()
                client.close()
                active_client["client"] = None

        threading.Thread(target=worker, daemon=True).start()

    def render_interactive_cards(results: List[MotorTestResult]) -> None:
        for child in cards_container.winfo_children():
            child.destroy()

        lang = current_lang["code"]
        pos_map = MOTOR_POSITIONS_I18N[lang]
        prof = get_selected_profile()
        prof_name = prof.name_fr if lang == "fr" else prof.name_en

        banner = tk.Label(
            cards_container,
            text=tr("runs_banner").format(n=len(session_runs), prof=prof_name),
            bg="#0f172a",
            fg="#38bdf8",
            font=("Segoe UI", 10, "bold"),
            pady=6,
            padx=10,
            anchor="w",
        )
        banner.pack(fill="x", pady=(0, 8))

        comp_canvas = tk.Canvas(
            cards_container,
            height=max(80, 44 * len(results) + 28),
            bg="#0f172a",
            highlightthickness=1,
            highlightbackground="#334155",
        )
        comp_canvas.pack(fill="x", pady=(0, 10))
        max_v = max([max(r.stage_low.rms_total, r.stage_mid.rms_total) for r in results] + [60.0])
        cmp_title = (
            f"Vibration Comparison: {prof.low_throttle} (Blue) vs {prof.mid_throttle} (Green/Amber/Red)"
            if lang == "en"
            else f"Comparatif Vibrations : {prof.low_throttle} (Bleu) vs {prof.mid_throttle} (Vert/Orange/Rouge)"
        )
        comp_canvas.create_text(10, 12, text=cmp_title, anchor="w", fill="#cbd5e1", font=("Segoe UI", 8, "bold"))

        for i, r in enumerate(results):
            y0 = 30 + i * 42
            pos = pos_map.get(r.motor_index, "")
            bar_col = "#22c55e" if r.verdict == tr("healthy") else ("#f59e0b" if r.verdict == tr("watch") else "#ef4444")
            comp_canvas.create_text(10, y0 + 14, text=f"M{r.motor_index} ({pos})", anchor="w", fill="#e2e8f0", font=("Segoe UI", 9, "bold"))
            w1 = int((r.stage_low.rms_total / max_v) * 420)
            w2 = int((r.stage_mid.rms_total / max_v) * 420)
            comp_canvas.create_rectangle(170, y0 + 2, 170 + max(4, w1), y0 + 12, fill="#38bdf8", outline="")
            comp_canvas.create_text(176 + max(4, w1), y0 + 7, text=f"{r.stage_low.throttle}: {r.stage_low.rms_total:.1f}", anchor="w", fill="#94a3b8", font=("Segoe UI", 8))
            comp_canvas.create_rectangle(170, y0 + 16, 170 + max(4, w2), y0 + 28, fill=bar_col, outline="")
            comp_canvas.create_text(176 + max(4, w2), y0 + 22, text=f"{r.stage_mid.throttle}: {r.stage_mid.rms_total:.1f} LSB ({r.health_score}/100)", anchor="w", fill=bar_col, font=("Segoe UI", 8, "bold"))

        for r in results:
            pos = pos_map.get(r.motor_index, "")
            s2 = r.stage_mid
            color = "#15803d" if r.verdict == tr("healthy") else ("#b45309" if r.verdict == tr("watch") else "#b91c1c")

            card = ttk.LabelFrame(
                cards_container,
                text=f"M{r.motor_index} — {pos} ({r.cells_detected}S)  |  Score {r.health_score}/100  |  {r.verdict}",
                padding=8,
            )
            card.pack(fill="x", pady=5)

            top_c = ttk.Frame(card)
            top_c.pack(fill="x")

            rpm_s = f"{s2.rpm_mean:.0f}" if s2.rpm_mean is not None else "N/D"
            eff_s = f"{s2.efficiency_rpm_per_watt:.0f} RPM/W" if s2.efficiency_rpm_per_watt is not None else "N/D"
            temp_s = f"{s2.esc_temp_max_c:.0f}°C" if s2.esc_temp_max_c is not None else "N/D"
            dshot_s = f"{s2.dshot_err_pct:.2f}%" if s2.dshot_err_pct is not None else "N/D"
            summary_txt = (
                f"Vib {s2.throttle}: {s2.rms_total:.1f} LSB ({r.rel_vib_diff_pct:+.0f}%) | "
                f"RPM: {rpm_s} ({eff_s}) | DShot: {dshot_s} | {s2.current_mean_a:.2f} A | ESC: {temp_s}"
            )
            tk.Label(top_c, text=summary_txt, fg=color, font=("Segoe UI", 9, "bold")).pack(side="left")

            tk.Button(
                top_c,
                text=tr("beep_btn").format(m=r.motor_index),
                bg="#0284c7",
                fg="white",
                font=("Segoe UI", 9, "bold"),
                command=lambda idx=r.motor_index: beep_motor_action(idx),
            ).pack(side="right", padx=4)

            if not r.diagnostics:
                ttk.Label(card, text=f"• {tr('no_anomaly')}", foreground="#15803d").pack(anchor="w", pady=(4, 0))
            else:
                for d in r.diagnostics:
                    ttk.Label(
                        card,
                        text=f"• [{d.gravite}] {d.symptome}\n   ↳ {d.causes_probables}\n   ↳ {d.action_recommandee}",
                        wraplength=960,
                        justify="left",
                    ).pack(anchor="w", pady=(3, 0))

        notebook.select(interactive_tab)

    def run_autodetect() -> None:
        selected_port = _validate_preconditions()
        if not selected_port:
            return
        stop_event.clear()
        auto_btn.config(state="disabled")
        start_btn.config(state="disabled")
        enqueue_log("\n[Auto-Détection] ...")

        def worker() -> None:
            client = SafeMSPClient(selected_port)
            active_client["client"] = client
            try:
                client.connect()
                if client.get_fc_variant() != "BTFL":
                    enqueue_log("ERREUR : Non Betaflight.")
                    return
                found = detect_connected_motors(client, log_fn=enqueue_log, stop_event=stop_event, lang=current_lang["code"])

                def apply_found() -> None:
                    for m in (1, 2, 3, 4):
                        motor_vars[m].set(m in found)
                    enqueue_log(f"[Auto-Détection] -> {found}")

                root.after(0, apply_found)
            except Exception as exc:
                enqueue_log(f"[Auto-Détection] {exc}")
            finally:
                client.emergency_stop()
                client.close()
                active_client["client"] = None
                root.after(0, lambda: (auto_btn.config(state="normal"), start_btn.config(state="normal")))

        threading.Thread(target=worker, daemon=True).start()

    auto_btn.config(command=run_autodetect)

    def reset_session() -> None:
        session_runs.clear()
        last_aggregated["res"] = None
        vib_history.clear()
        curr_history.clear()
        draw_live_chart()
        log_box.delete("1.0", "end")
        for child in cards_container.winfo_children():
            child.destroy()
        ttk.Label(cards_container, text=tr("placeholder"), foreground="#64748b").pack(anchor="w", pady=10, padx=6)
        rerun_btn.config(state="disabled")
        report_btn.config(state="disabled")
        status_var.set(tr("ready"))
        prog_bar["value"] = 0

    def start_test_thread(append_run: bool = False) -> None:
        selected_port = _validate_preconditions()
        if not selected_port:
            return
        motors = [m for m in (1, 2, 3, 4) if motor_vars[m].get()]
        if not motors:
            messagebox.showerror("Moteurs", "Sélectionnez au moins un moteur (ou cliquez sur Auto-détecter)." if current_lang["code"] == "fr" else "Select at least one motor.")
            return

        if not append_run:
            session_runs.clear()
            log_box.delete("1.0", "end")

        prof = get_selected_profile()
        stop_event.clear()
        vib_history.clear()
        curr_history.clear()
        draw_live_chart()
        start_btn.config(state="disabled")
        rerun_btn.config(state="disabled")
        auto_btn.config(state="disabled")
        report_btn.config(state="disabled")

        def worker() -> None:
            client = SafeMSPClient(selected_port)
            active_client["client"] = client
            lang = current_lang["code"]
            try:
                client.connect()
                variant = client.get_fc_variant()
                if variant != "BTFL":
                    enqueue_log(f"ERREUR : '{variant}' != BTFL.")
                    return
                api = client.get_api_version()
                enqueue_log(f"\n=== Passe #{len(session_runs) + 1} — {prof.name_fr} — Betaflight API {api[1]}.{api[2]} ===")
                runner = MotorTestRunner(
                    client, motors, profile=prof, log_fn=enqueue_log, progress_fn=enqueue_prog, stop_event=stop_event, lang=lang
                )
                run_results = runner.run_all()
                session_runs.append(run_results)
                agg = aggregate_session_runs(session_runs, profile=prof, lang=lang)
                last_aggregated["res"] = agg

                enqueue_log("\n" + format_comparison_table(agg, lang=lang))
                enqueue_log("\n" + format_synthesis(agg, lang=lang))
                csv_path = export_results_csv(agg, lang=lang)
                html_path = export_results_html(agg, lang=lang)
                last_html_path["path"] = html_path
                enqueue_log(f"\nCSV  : {csv_path.resolve()}")
                enqueue_log(f"HTML : {html_path.resolve()}")
                root.after(0, lambda: (render_interactive_cards(agg), report_btn.config(state="normal"), rerun_btn.config(state="normal")))
            except Exception as exc:
                enqueue_log(f"\n[STOP] {exc}")
            finally:
                client.emergency_stop()
                client.close()
                active_client["client"] = None
                root.after(0, lambda: (start_btn.config(state="normal"), auto_btn.config(state="normal")))

        threading.Thread(target=worker, daemon=True).start()

    start_btn = tk.Button(btn_frame, text=tr("start_btn"), bg="#1e7e34", fg="white", font=("Segoe UI", 10, "bold"), command=lambda: start_test_thread(False), height=2)
    start_btn.pack(side="left", expand=True, fill="x", padx=(0, 4))

    rerun_btn = tk.Button(btn_frame, text=tr("rerun_btn"), bg="#0f766e", fg="white", font=("Segoe UI", 9, "bold"), command=lambda: start_test_thread(True), state="disabled", height=2)
    rerun_btn.pack(side="left", padx=(0, 4))

    new_btn = tk.Button(btn_frame, text=tr("new_btn"), bg="#475569", fg="white", font=("Segoe UI", 9, "bold"), command=reset_session, height=2)
    new_btn.pack(side="left", padx=(0, 4))

    report_btn = tk.Button(btn_frame, text=tr("open_html"), bg="#0284c7", fg="white", font=("Segoe UI", 9, "bold"), command=open_html_report, state="disabled", height=2)
    report_btn.pack(side="left", padx=(0, 4))

    stop_btn = tk.Button(btn_frame, text=tr("stop_btn"), bg="#c82333", fg="white", font=("Segoe UI", 10, "bold"), command=emergency_stop_gui, height=2)
    stop_btn.pack(side="right")

    def apply_language(code: str) -> None:
        current_lang["code"] = code
        pos_map = MOTOR_POSITIONS_I18N[code]
        root.title(tr("title"))
        top_frame.config(text=tr("sec1"))
        refresh_btn.config(text=tr("refresh_usb"))
        profile_lbl.config(text=tr("profile_lbl"))
        cur_idx = profile_combo.current()
        profile_combo["values"] = [
            DRONE_PROFILES[k].name_fr if code == "fr" else DRONE_PROFILES[k].name_en
            for k in profile_keys
        ]
        profile_combo.current(cur_idx if cur_idx >= 0 else 0)
        front_lbl.config(text=tr("front"))
        m4_chk.config(text=f"M4 — {pos_map[4]}")
        m2_chk.config(text=f"M2 — {pos_map[2]}")
        m3_chk.config(text=f"M3 — {pos_map[3]}")
        m1_chk.config(text=f"M1 — {pos_map[1]}")
        all_btn.config(text=tr("all_motors"))
        clear_btn.config(text=tr("clear_motors"))
        auto_btn.config(text=tr("auto_detect"))
        chk_frame.config(text=tr("sec2"))
        for i in range(4):
            chk_widgets[i].config(text=tr(f"chk{i+1}"))
        confirm_lbl.config(text=tr("confirm_lbl"))
        start_btn.config(text=tr("start_btn"))
        rerun_btn.config(text=tr("rerun_btn"))
        new_btn.config(text=tr("new_btn"))
        report_btn.config(text=tr("open_html"))
        stop_btn.config(text=tr("stop_btn"))
        live_frame.config(text=tr("live_title"))
        notebook.tab(interactive_tab, text=tr("tab_report"))
        notebook.tab(logs_tab, text=tr("tab_logs"))
        if last_aggregated["res"]:
            evaluate_motor_health(last_aggregated["res"], profile=get_selected_profile(), lang=code)
            render_interactive_cards(last_aggregated["res"])

    fr_btn.config(command=lambda: apply_language("fr"))
    en_btn.config(command=lambda: apply_language("en"))
    apply_language(initial_lang)

    def poll_queues() -> None:
        while True:
            try:
                msg = log_q.get_nowait()
            except queue.Empty:
                break
            log_box.insert("end", msg + "\n")
            log_box.see("end")

        chart_dirty = False
        while True:
            try:
                pct, st, vb, cu, vi, tc, rpm = prog_q.get_nowait()
            except queue.Empty:
                break
            prog_bar["value"] = pct
            status_var.set(st)
            if vb is not None:
                vbat_var.set(f"Vbat: {vb:.2f} V")
            if cu is not None:
                curr_var.set(f"Curr: {cu:.2f} A")
                curr_history.append(cu)
                if len(curr_history) > 120:
                    curr_history.pop(0)
                chart_dirty = True
            if vi is not None:
                vib_var.set(f"Vib: {vi:.1f} LSB")
                vib_history.append(vi)
                if len(vib_history) > 120:
                    vib_history.pop(0)
                chart_dirty = True
            if rpm is not None:
                rpm_var.set(f"RPM: {rpm}")
            if tc is not None:
                temp_var.set(f"ESC: {tc:.0f} °C")

        if chart_dirty:
            draw_live_chart()

        root.after(60, poll_queues)

    root.bind("<space>", emergency_stop_gui)
    root.bind("<Escape>", emergency_stop_gui)
    root.protocol("WM_DELETE_WINDOW", lambda: (emergency_stop_gui(), root.destroy()))
    root.after(60, poll_queues)
    root.mainloop()
    return 0


# =============================================================================
# POINT D'ENTRÉE
# =============================================================================

def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnostic moteur universel et sécurisé pour drones Betaflight (MSP v1)."
    )
    parser.add_argument("--gui", action="store_true", help="Lance l'interface graphique.")
    parser.add_argument("--cli", action="store_true", help="Lance le mode terminal (CLI).")
    parser.add_argument("--lang", choices=["fr", "en"], default="fr", help="Langue (fr/en).")
    parser.add_argument(
        "--profile",
        choices=list(DRONE_PROFILES.keys()),
        default="whoop_1s",
        help="Profil drone (whoop_1s, toothpick_2_3s, freestyle_4_6s).",
    )
    args = parser.parse_args()

    is_frozen = getattr(sys, "frozen", False)
    if args.cli:
        return run_cli(lang=args.lang, profile_key=args.profile)
    if args.gui or is_frozen:
        return run_gui(initial_lang=args.lang)
    return run_cli(lang=args.lang, profile_key=args.profile)


if __name__ == "__main__":
    sys.exit(main())
