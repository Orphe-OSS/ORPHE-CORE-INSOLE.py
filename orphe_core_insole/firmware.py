"""ファームウェア情報（GET_FW_NAME キャラクタリスティック）"""

from __future__ import annotations

import re
from dataclasses import dataclass
from datetime import date
from typing import Literal

FIRMWARE_NAME_BYTE_LENGTH = 23
BUILD_ID_LENGTH = 15

# FIFO（ところてん）に対応した FW の最初のリリース日
CORE_FIFO_MIN_RELEASE_DATE = 20260125
INSOLE_FIFO_MIN_RELEASE_DATE = 20260510


@dataclass(frozen=True)
class FirmwareInfo:
    """
    ファームウェア情報

    Attributes:
        build_id: ビルド識別子（機種・用途を表す文字列）
        major, minor, patch: バージョン
        release_date: リリース日の YYYYMMDD（大小比較で前後が分かる）
        name: 表示用のビルド名
    """

    build_id: str
    major: int
    minor: int
    patch: int
    release_date: int

    @property
    def released_at(self) -> date:
        return date(self.release_date // 10000, self.release_date // 100 % 100, self.release_date % 100)

    @property
    def name(self) -> str:
        return f"{self.build_id}-{self.major}-{self.minor:04d}-{self.release_date}-{self.patch:02d}"


def decode_firmware_info(data: bytes | bytearray) -> FirmwareInfo | None:
    """
    GET_FW_NAME の値をデコードする

    前半 15 バイトがビルド識別子の ASCII、後半がバージョンとリリース日。
    長さが足りない・日付が不正（未書き込みや別の形式）なら None。
    """
    if len(data) < FIRMWARE_NAME_BYTE_LENGTH:
        return None
    year = int.from_bytes(data[18:20], 'big')
    month, day = data[20], data[21]
    if not (2000 <= year <= 2199 and 1 <= month <= 12 and 1 <= day <= 31):
        return None
    build_id = ''
    for code in data[:BUILD_ID_LENGTH]:
        if code < 0x20 or code > 0x7E:
            break
        build_id += chr(code)
    return FirmwareInfo(build_id, data[15], int.from_bytes(data[16:18], 'big'), data[22],
                        year * 10000 + month * 100 + day)


def supports_fifo(kind: str, firmware: FirmwareInfo | None) -> bool | None:
    """FIFO に対応した FW か。FW 情報が取れていなければ None（分からない）"""
    if firmware is None:
        return None
    minimum = CORE_FIFO_MIN_RELEASE_DATE if kind == 'core' else INSOLE_FIFO_MIN_RELEASE_DATE
    return firmware.release_date >= minimum


# INSOLE の個体別圧力校正係数を読み出せる FW の最初のリリース日
INSOLE_PRESSURE_CALIBRATION_MIN_RELEASE_DATE = 20260428


def supports_pressure_calibration(firmware: FirmwareInfo | None) -> bool:
    """INSOLE の校正係数を読み出せる FW か（FW 情報が無ければ False）"""
    return firmware is not None and firmware.release_date >= INSOLE_PRESSURE_CALIBRATION_MIN_RELEASE_DATE


# INSOLE が STEP_ANALYSIS を Step 検出時だけ送る FW の最初のリリース日。
# これ以降の FW は 1 歩ぶんを 1 つのパケット（ヘッダ 59）にまとめて送り、静止中は通知しない
INSOLE_STEP_ANALYSIS_STEP_ONLY_MIN_RELEASE_DATE = 20260924


def sends_step_analysis_only_on_steps(kind: str, firmware: FirmwareInfo | None) -> bool:
    """STEP_ANALYSIS を Step 検出時だけ送る FW か（INSOLE のみ。CORE・FW 情報が無いときは False）"""
    return (kind == 'insole' and firmware is not None
            and firmware.release_date >= INSOLE_STEP_ANALYSIS_STEP_ONLY_MIN_RELEASE_DATE)


# ── 取得モード ─────────────────────────────────────────────────────
# JS SDK の CORE_MODES / INSOLE_MODES と同じ。FW のリリース日で使えるモードを絞る


@dataclass(frozen=True)
class DeviceMode:
    """
    デバイスの取得モード

    Attributes:
        id: モードの ID（STREAMING_4 / STEP_ANALYSIS / FIFO など）
        label: 表示用のラベル
        min_release_date: 使うのに必要な最小の FW リリース日（YYYYMMDD）。0 は FW を問わない
    """

    id: str
    label: str
    min_release_date: int = 0


@dataclass(frozen=True)
class InsoleStreamingMode:
    """
    INSOLE の SENSOR_VALUES のリアルタイム配信モード

    Attributes:
        mode: streaming mode の番号（set_data_streaming_mode() に渡す値）
        header: 届くパケットのヘッダ
        sample_hz: センサーのサンプリング周波数[Hz]
        packet_hz: BLE パケットの送出周波数[Hz]
        quat / gyro / acc / pressure: そのモードで届くか
        label: 表示用のラベル
    """

    mode: int
    header: int
    sample_hz: int
    packet_hz: int
    quat: bool
    gyro: bool
    acc: bool
    pressure: bool
    label: str


INSOLE_STREAMING_MODES: dict[int, InsoleStreamingMode] = {
    1: InsoleStreamingMode(1, 50, 200, 50, True, True, True, False, 'Orientation 200 Hz'),
    3: InsoleStreamingMode(3, 55, 200, 50, False, True, True, True, 'Pressure + IMU 200 Hz'),
    4: InsoleStreamingMode(4, 56, 100, 50, True, True, True, True, 'Full sensor 100 Hz'),
}

CORE_MODES: tuple[DeviceMode, ...] = (
    DeviceMode('STEP_ANALYSIS_AND_SENSOR_VALUES', 'Step analysis + sensor values'),
    DeviceMode('STEP_ANALYSIS', 'Step analysis'),
    DeviceMode('SENSOR_VALUES', 'Sensor values'),
    DeviceMode('FIFO', 'Lossless FIFO recording', CORE_FIFO_MIN_RELEASE_DATE),
)

INSOLE_MODES: tuple[DeviceMode, ...] = (
    DeviceMode('STREAMING_4', INSOLE_STREAMING_MODES[4].label),
    DeviceMode('STREAMING_3', INSOLE_STREAMING_MODES[3].label),
    DeviceMode('STREAMING_1', INSOLE_STREAMING_MODES[1].label),
    DeviceMode('STEP_ANALYSIS', 'Gait analysis'),
    DeviceMode('FIFO', 'Lossless FIFO recording', INSOLE_FIFO_MIN_RELEASE_DATE),
)

_STREAMING_MODE_ID = re.compile(r'^STREAMING_(\d+)$')


def insole_streaming_mode_of(mode_id: str) -> int | None:
    """STREAMING_* のモード ID → streaming mode の番号。それ以外は None"""
    matched = _STREAMING_MODE_ID.match(mode_id)
    if matched is None:
        return None
    mode = int(matched.group(1))
    return mode if mode in INSOLE_STREAMING_MODES else None


def available_modes(kind: str, firmware: FirmwareInfo | None) -> tuple[DeviceMode, ...]:
    """
    デバイスで使える取得モード

    FW 情報が無ければ絞らずに全部返す（JS SDK の availableModes と同じ）。種別が決まっていなければ空。
    """
    modes = CORE_MODES if kind == 'core' else INSOLE_MODES if kind == 'insole' else ()
    if firmware is None:
        return modes
    return tuple(mode for mode in modes if firmware.release_date >= mode.min_release_date)


# ── INSOLE のハードウェア版（圧力センサーの配置） ─────────────────────
# INSL1.0: 旧配置（④ 中足部中央・⑤ 中足部外側）
# INSL1.1: 新配置（④ 小趾球・⑤ 外側土踏まず）
InsoleHardwareRevision = Literal['INSL1.0', 'INSL1.1']

# INSOLE の FW を表す buildId の目印
INSOLE_BUILD_ID_MARKER = 'INSL'

# INSL1.1 とみなす最初の FW バージョン（major, minor）。major が同じで minor がこれ以上なら INSL1.1（INSL-1-0001 以降）
INSL1_1_FIRMWARE_VERSION: tuple[int, int] = (1, 1)

# バージョンだけでは INSL1.0 に見えるが、INSL1.1 として扱う FW（major, minor, release_date, patch）。
# O-L4R5-35xx-BC-INSL-1-0000-20260622-01
INSL1_1_FIRMWARE_EXCEPTIONS: tuple[tuple[int, int, int, int], ...] = ((1, 0, 20260622, 1),)


def insole_hardware_revision(firmware: FirmwareInfo | None) -> InsoleHardwareRevision:
    """
    FW 情報から INSOLE のハードウェア版（圧力センサーの配置）を判定する

    `INSL-1-0001` 以降（major 1・minor 1 以上）と例外の 1 件（`INSL-1-0000-20260622-01`）が INSL1.1、それ以外と FW 不明は INSL1.0。
    """
    if firmware is None or INSOLE_BUILD_ID_MARKER not in firmware.build_id.replace('-', ''):
        return 'INSL1.0'
    if firmware.major == INSL1_1_FIRMWARE_VERSION[0] and firmware.minor >= INSL1_1_FIRMWARE_VERSION[1]:
        return 'INSL1.1'
    key = (firmware.major, firmware.minor, firmware.release_date, firmware.patch)
    return 'INSL1.1' if key in INSL1_1_FIRMWARE_EXCEPTIONS else 'INSL1.0'


_FIRMWARE_DATE_PATTERN = re.compile(r'^(\d{4})(\d{2})(\d{2})$')


def encode_firmware_name(name: str) -> bytes:
    """
    FW 名（`<buildId>-<major>-<minor>-<YYYYMMDD>-<patch>`）から GET_FW_NAME の値を作る

    buildId 部のハイフンは除く（`O-L4R5-35xx-BC-INSL-1-0001-20261005-01` と
    `OL4R535xxBCINSL-1-0001-20261005-01` は同じ）。テストや擬似デバイスで使う。

    Raises:
        ValueError: 形式が違う・buildId が 15 文字を超える・日付が不正な場合
    """
    parts = name.strip().split('-')
    if len(parts) < 5:
        raise ValueError(f"Invalid firmware name: {name}")
    major_text, minor_text, date_text, patch_text = parts[-4:]
    build_id = ''.join(parts[:-4])
    date_match = _FIRMWARE_DATE_PATTERN.match(date_text)
    if (not build_id or len(build_id) > BUILD_ID_LENGTH
            or any(not 0x20 <= ord(c) <= 0x7E for c in build_id)
            or not (major_text.isdigit() and minor_text.isdigit() and patch_text.isdigit())
            or date_match is None):
        raise ValueError(f"Invalid firmware name: {name}")
    major, minor, patch = int(major_text), int(minor_text), int(patch_text)
    if major > 0xFF or patch > 0xFF or minor > 0xFFFF:
        raise ValueError(f"Invalid firmware name: {name}")
    year, month, day = (int(g) for g in date_match.groups())
    data = (build_id.encode('ascii').ljust(BUILD_ID_LENGTH, b'\0') + bytes([major]) + minor.to_bytes(2, 'big')
            + year.to_bytes(2, 'big') + bytes([month, day, patch]))
    if decode_firmware_info(data) is None:
        raise ValueError(f"Invalid firmware name (date): {name}")
    return data
