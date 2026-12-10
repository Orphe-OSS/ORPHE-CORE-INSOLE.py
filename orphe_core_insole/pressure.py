"""
ORPHE INSOLE の個体別圧力校正係数

対応 FW は製造時に測った 6ch ぶんの校正係数を持っている。DEVICE_INFORMATION に [0x10, 0x00, ch] を書くと、
SENSOR_VALUES の notify（ヘッダ 0x39）で 1ch ずつ返る。FW は圧力を含む streaming mode（3 / 4）のときだけ応答する。
ここは応答の解釈と ADC 値 → 圧力[N] の換算だけを持つ。取得の手順は OrpheCoreInsole.read_pressure_calibrations()。
"""

from __future__ import annotations

import math
import struct
from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Literal

from .firmware import InsoleHardwareRevision

PRESSURE_SENSOR_COUNT = 6
PRESSURE_CALIBRATION_NOTIFY_HEADER = 0x39
# ヘッダ + ch + func + double × 5
PRESSURE_CALIBRATION_PAYLOAD_LENGTH = 1 + 1 + 1 + 8 * 5
COEFFICIENT_COUNT = 5

REQUEST_COMMAND = 0x10
REQUEST_ACTION = 0x00


@dataclass(frozen=True)
class PressureCalibration:
    """
    1ch ぶんの校正係数

    Attributes:
        func: 換算式の種類。0: c1·exp(c2·x) + c3、1: c1·x⁴ + c2·x³ + c3·x² + c4·x + c5
        coefficients: 係数 (c1, c2, c3, c4, c5)
    """

    func: int
    coefficients: tuple[float, ...]

    @property
    def is_placeholder(self) -> bool:
        """FW に校正値が書かれていないときに返る値（func 0・係数がすべて 1.0）"""
        return (self.func == 0 and len(self.coefficients) == COEFFICIENT_COUNT
                and all(c == 1 for c in self.coefficients))


def encode_pressure_calibration_request(sensor_index: int) -> bytes:
    """1ch ぶんの校正係数を要求するコマンド（DEVICE_INFORMATION に書く）"""
    if not 0 <= sensor_index < PRESSURE_SENSOR_COUNT:
        raise ValueError(f"sensor_index must be 0..{PRESSURE_SENSOR_COUNT - 1}: {sensor_index}")
    return bytes([REQUEST_COMMAND, REQUEST_ACTION, sensor_index])


def is_pressure_calibration_packet(data: bytes | bytearray) -> bool:
    return len(data) > 0 and data[0] == PRESSURE_CALIBRATION_NOTIFY_HEADER


def decode_pressure_calibration(data: bytes | bytearray) -> tuple[int, PressureCalibration] | None:
    """校正係数の notify → (ch, 係数)。ヘッダ違い・長さ不足は None"""
    if not is_pressure_calibration_packet(data) or len(data) < PRESSURE_CALIBRATION_PAYLOAD_LENGTH:
        return None
    coefficients = struct.unpack('>5d', bytes(data[3:3 + 8 * COEFFICIENT_COUNT]))
    return data[1], PressureCalibration(data[2], coefficients)


def _evaluate_pressure_calibration(calibration: PressureCalibration, adc_raw: float) -> float:
    """校正係数の式をそのまま評価する（クランプなし）。係数不足・未知の func・オーバーフローは NaN"""
    c = calibration.coefficients
    if calibration.func == 0:
        if len(c) < 3:
            return math.nan
        try:
            return c[0] * math.exp(c[1] * adc_raw) + c[2]
        except OverflowError:
            return math.nan
    if calibration.func == 1:
        if len(c) < 5:
            return math.nan
        x2 = adc_raw * adc_raw
        x3 = x2 * adc_raw
        x4 = x3 * adc_raw
        return c[0] * x4 + c[1] * x3 + c[2] * x2 + c[3] * adc_raw + c[4]
    return math.nan


def apply_pressure_calibration(calibration: PressureCalibration, adc_raw: float) -> float:
    """校正係数で ADC 値を圧力[N] にする。負・NaN・無限大・未知の func は 0"""
    y = _evaluate_pressure_calibration(calibration, adc_raw)
    if not math.isfinite(y) or y < 0:
        return 0.0
    return y


# 個体別係数が無いときに使う既定式（全 ch 共通）。orphe_insole_demo_app と JS SDK v0.4.0 と同じで、
# ADC 生値 x をそのまま y = 2.77942·exp(0.00235·x) + 4.14411 に通す（mV には直さない）
DEFAULT_PRESSURE_CALIBRATION = PressureCalibration(0, (2.77942, 0.00235, 4.14411, 0.0, 0.0))
# 既定式のノイズフロア（ADC 生値）。これ以下は踏んでいないとして 0
DEFAULT_PRESSURE_THRESHOLD_RAW = 240


def default_pressure_to_newton(adc_raw: float, sensor_index: int | None = None) -> float:
    """
    既定式で ADC 生値を圧力[N] にする

    DEFAULT_PRESSURE_THRESHOLD_RAW 以下・負・非有限は 0。sensor_index を渡したときは 0..5 の範囲外も 0。
    """
    if sensor_index is not None and not 0 <= sensor_index < PRESSURE_SENSOR_COUNT:
        return 0.0
    if not adc_raw > DEFAULT_PRESSURE_THRESHOLD_RAW:
        return 0.0
    return apply_pressure_calibration(DEFAULT_PRESSURE_CALIBRATION, adc_raw)


# 旧 FW 向けだった固定式。ADC 値を mV にしてから指数式に通す（既定式とは c2 と入力の単位が違う）
LEGACY_C1 = 2.77942
LEGACY_C2 = 2.08348e-3
LEGACY_C3 = 4.14411
LEGACY_THRESHOLD_MV = 240  # これ以下は踏んでいないとして 0
ADC_REFERENCE_VOLT = 3.3
ADC_FULL_SCALE = 4096


def legacy_pressure_to_newton(adc_raw: float) -> float:
    """
    旧来の固定式: mV = adc × 3.3 / 4096 × 1000、240mV 以下は 0、それ以上は c1·exp(c2·mV) + c3

    非推奨。SDK 内では使っていない。既定の換算は default_pressure_to_newton()。
    """
    mv = (adc_raw * ADC_REFERENCE_VOLT / ADC_FULL_SCALE) * 1000
    if mv <= LEGACY_THRESHOLD_MV:
        return 0.0
    y = LEGACY_C1 * math.exp(LEGACY_C2 * mv) + LEGACY_C3
    return 0.0 if y < 0 else y


def pressure_to_newton(adc_raw: float, calibration: PressureCalibration | None,
                       sensor_index: int | None = None) -> float:
    """
    ADC 値を圧力[N] にする

    個体別係数があればそれを使う。None・未書き込み（placeholder）・換算結果が非有限のときは既定式。負は 0。
    """
    if calibration is not None and not calibration.is_placeholder:
        y = _evaluate_pressure_calibration(calibration, adc_raw)
        if math.isfinite(y):
            return 0.0 if y < 0 else y
    return default_pressure_to_newton(adc_raw, sensor_index)


# ── 圧力センサーの配置 ────────────────────────────────────────────
# ハードウェア版（firmware.insole_hardware_revision() で判定）ごとに ch4・ch5 の位置が違う。
#   INSL1.0: ④ 中足部中央・⑤ 中足部外側
#   INSL1.1: ④ 小趾球（外側中足部）・⑤ 外側土踏まず
# 座標は JS SDK（ORPHE-CORE-INSOLE.js の insole-utils）と同じ値。


@dataclass(frozen=True)
class PressureSensorPoint:
    """
    圧力センサー 1 点の足ローカル座標（右足基準）

    Attributes:
        x: 内外方向（+ が ch1 側 = 右足の内側）。足長を約 1 とする無次元
        y: 前後方向（+ がつま先側）。足長の中央が 0
        label: P0〜P5（ch1〜6）
    """

    x: float
    y: float
    label: str


@dataclass(frozen=True)
class PressureSensorLabel:
    """
    圧力センサー 1 点の呼び名

    Attributes:
        key: 英語の識別名（Dart SDK のフィールド名と同じ部位名）
        ja: 日本語の部位名
        en: 英語の部位名
    """

    key: str
    ja: str
    en: str


# INSL1.0 のインソール画像上のマーカー座標（0..1 の画像比率・実機採寸値）
SENSOR_LAYOUT_IMAGE_INSL1_0: tuple[PressureSensorPoint, ...] = (
    PressureSensorPoint(0.7596, 0.1680, 'P0'),
    PressureSensorPoint(0.7513, 0.3320, 'P1'),
    PressureSensorPoint(0.4024, 0.2210, 'P2'),
    PressureSensorPoint(0.5245, 0.3483, 'P3'),
    PressureSensorPoint(0.2884, 0.3681, 'P4'),
    PressureSensorPoint(0.5552, 0.8206, 'P5'),
)

# 画像比率 → 足ローカル座標の変換係数
_FOOT_LOCAL_X_RANGE = 0.58
_FOOT_LOCAL_Y_RANGE = 0.9

# INSL1.1 のインソール画像上のマーカー座標（0..1 の画像比率。左足の写真基準で x=1 が内側、y=0 がつま先側）。
# ch1・2・3・6 は実機採寸値。ch4・ch5 は INSL1.1 の配置表（23.5–24.5cm、mm）の値を、ch1・2・3・6 の mm 値と
# 写真上の位置から求めたアフィン変換（最小二乗、残差 < 0.007）で写真上に写した値
SENSOR_LAYOUT_IMAGE_INSL1_1: tuple[PressureSensorPoint, ...] = (
    PressureSensorPoint(0.7596, 0.1680, 'P0'),
    PressureSensorPoint(0.7513, 0.3320, 'P1'),
    PressureSensorPoint(0.4024, 0.2210, 'P2'),
    PressureSensorPoint(0.2757, 0.3816, 'P3'),
    PressureSensorPoint(0.3347, 0.5985, 'P4'),
    PressureSensorPoint(0.5552, 0.8206, 'P5'),
)


def _to_foot_local_layout(image: Sequence[PressureSensorPoint]) -> tuple[PressureSensorPoint, ...]:
    """画像比率の座標を足ローカル座標（右足基準）にする"""
    return tuple(
        PressureSensorPoint((p.x - 0.5) * _FOOT_LOCAL_X_RANGE, (0.5 - p.y) * _FOOT_LOCAL_Y_RANGE, p.label)
        for p in image
    )


# INSL1.0（旧配置）の足ローカル座標（右足基準）
SENSOR_LAYOUT_INSL1_0: tuple[PressureSensorPoint, ...] = _to_foot_local_layout(SENSOR_LAYOUT_IMAGE_INSL1_0)

# INSL1.1（新配置）の足ローカル座標（右足基準）
SENSOR_LAYOUT_INSL1_1: tuple[PressureSensorPoint, ...] = _to_foot_local_layout(SENSOR_LAYOUT_IMAGE_INSL1_1)

# 既定の配置（INSL1.0。FW 不明のときの判定と同じ。右足基準）。
# INSL1.1 の個体には SENSOR_LAYOUT_INSL1_1（または sensor_layout_for()）を使う
SENSOR_LAYOUT = SENSOR_LAYOUT_INSL1_0

# INSL1.0（旧配置）の ch1〜6 の呼び名
PRESSURE_SENSOR_LABELS_INSL1_0: tuple[PressureSensorLabel, ...] = (
    PressureSensorLabel('toeInside', 'つま先内側', 'Toe (medial)'),
    PressureSensorLabel('midInside', '母趾球', 'Ball (medial)'),
    PressureSensorLabel('toeOutside', 'つま先外側', 'Toe (lateral)'),
    PressureSensorLabel('center', '中足部中央', 'Midfoot (center)'),
    PressureSensorLabel('midOutside', '中足部外側', 'Midfoot (lateral)'),
    PressureSensorLabel('heel', '踵', 'Heel'),
)

# INSL1.1（新配置）の ch1〜6 の呼び名
PRESSURE_SENSOR_LABELS_INSL1_1: tuple[PressureSensorLabel, ...] = (
    PressureSensorLabel('toeInside', 'つま先内側', 'Toe (medial)'),
    PressureSensorLabel('midInside', '母趾球', 'Ball (medial)'),
    PressureSensorLabel('toeOutside', 'つま先外側', 'Toe (lateral)'),
    PressureSensorLabel('midOutside', '小趾球', 'Ball (lateral)'),
    PressureSensorLabel('archOutside', '土踏まず外側', 'Arch (lateral)'),
    PressureSensorLabel('heel', '踵', 'Heel'),
)


def sensor_layout_for(revision: InsoleHardwareRevision) -> tuple[PressureSensorPoint, ...]:
    """ハードウェア版に合ったセンサー座標（右足基準）を返す"""
    return SENSOR_LAYOUT_INSL1_0 if revision == 'INSL1.0' else SENSOR_LAYOUT_INSL1_1


def sensor_layout_image_for(revision: InsoleHardwareRevision) -> tuple[PressureSensorPoint, ...]:
    """ハードウェア版に合ったインソール画像上のマーカー座標（左足の写真基準）。右足の写真には x を 1 - x にして使う"""
    return SENSOR_LAYOUT_IMAGE_INSL1_0 if revision == 'INSL1.0' else SENSOR_LAYOUT_IMAGE_INSL1_1


def pressure_sensor_labels_for(revision: InsoleHardwareRevision) -> tuple[PressureSensorLabel, ...]:
    """ハードウェア版に合った ch1〜6 の呼び名を返す"""
    return PRESSURE_SENSOR_LABELS_INSL1_0 if revision == 'INSL1.0' else PRESSURE_SENSOR_LABELS_INSL1_1


def mirror_for_side(layout: Sequence[PressureSensorPoint],
                    side: Literal['left', 'right']) -> tuple[PressureSensorPoint, ...]:
    """配置は右足基準なので、左足なら x を反転した新しいタプルを返す（元の値は変えない）"""
    if side == 'left':
        return tuple(replace(p, x=-p.x) for p in layout)
    return tuple(layout)


# ── 圧力の検証と圧力中心（CoP） ──────────────────────────────────
# JS SDK（insole-utils の validatePress / computeCoP）と同じ判定

PRESSURE_SATURATION_VALUE = 65535  # uint16 の上限

PressureFlag = Literal['BAD_LENGTH', 'NOT_FINITE', 'NEGATIVE', 'SATURATED_CH']
CoPFlag = Literal['BAD_LENGTH', 'NOT_FINITE', 'NEGATIVE', 'SATURATED_CH', 'BAD_LAYOUT', 'LOAD_BELOW_THRESHOLD']


@dataclass(frozen=True)
class PressureValidation:
    """
    validate_pressure() の結果

    Attributes:
        ok: flags が空なら True
        values: 6ch に整えた値（欠け・非有限・負は 0、飽和は上限値）
        flags: 見つかった問題（BAD_LENGTH / NOT_FINITE / NEGATIVE / SATURATED_CH）
        saturated: 飽和していた ch
    """

    ok: bool
    values: tuple[float, ...]
    flags: tuple[PressureFlag, ...]
    saturated: tuple[int, ...]


def validate_pressure(values: Sequence[float] | None,
                      saturation_value: float = PRESSURE_SATURATION_VALUE) -> PressureValidation:
    """
    圧力 1 フレームを検証する（元の値は変えない）

    BAD_LENGTH: 6ch に足りない（0 で埋める） / NOT_FINITE: NaN・無限大・数値でない（0 にする） /
    NEGATIVE: 負（0 にする） / SATURATED_CH: 飽和値（既定 65535）に張り付いた ch がある
    """
    flags: list[PressureFlag] = []
    saturated: list[int] = []
    source = list(values) if values is not None else []
    if len(source) < PRESSURE_SENSOR_COUNT:
        flags.append('BAD_LENGTH')
    sanitized: list[float] = []
    for i in range(PRESSURE_SENSOR_COUNT):
        try:
            value = float(source[i])
        except (IndexError, TypeError, ValueError):
            value = math.nan
        if not math.isfinite(value):
            # 長さ不足で欠けたぶんは BAD_LENGTH にまとめる
            if i < len(source):
                flags.append('NOT_FINITE')
            sanitized.append(0.0)
        elif value < 0:
            flags.append('NEGATIVE')
            sanitized.append(0.0)
        elif value >= saturation_value:
            saturated.append(i)
            sanitized.append(float(saturation_value))
        else:
            sanitized.append(value)
    if saturated:
        flags.append('SATURATED_CH')
    unique_flags = tuple(dict.fromkeys(flags))
    return PressureValidation(not unique_flags, tuple(sanitized), unique_flags, tuple(saturated))


@dataclass(frozen=True)
class CenterOfPressure:
    """
    compute_cop() の結果

    Attributes:
        x, y: 圧力中心（layout と同じ座標系）。is_valid が False なら 0
        load: 合計荷重（入力と同じ単位）
        is_valid: 使ってよい値か
        flags: 見つかった問題（validate_pressure() の flags + BAD_LAYOUT / LOAD_BELOW_THRESHOLD）
    """

    x: float
    y: float
    load: float
    is_valid: bool
    flags: tuple[CoPFlag, ...]


def compute_cop(values: Sequence[float] | None, layout: Sequence[PressureSensorPoint] | None = None,
                min_load: float = 1) -> CenterOfPressure:
    """
    圧力中心（CoP）を計算する

    Args:
        values: 6ch の圧力（ADC 値でも N でもよい）
        layout: センサー座標。既定は SENSOR_LAYOUT（INSL1.0・右足基準）。INSL1.1 の個体は
            device.sensor_layout か SENSOR_LAYOUT_INSL1_1、左足は mirror_for_side(layout, 'left') を渡す
        min_load: 合計荷重がこれ未満なら is_valid を False にする
    """
    sensors = SENSOR_LAYOUT if layout is None else layout
    if min_load < 0:
        min_load = 1
    validated = validate_pressure(values)
    flags: tuple[CoPFlag, ...] = validated.flags
    if len(sensors) < PRESSURE_SENSOR_COUNT:
        return CenterOfPressure(0.0, 0.0, 0.0, False, (*flags, 'BAD_LAYOUT'))
    load = 0.0
    for value in validated.values:
        load += value
    if load < min_load:
        return CenterOfPressure(0.0, 0.0, load, False, (*flags, 'LOAD_BELOW_THRESHOLD'))
    cop_x = 0.0
    cop_y = 0.0
    for i, value in enumerate(validated.values):
        weight = value / load
        cop_x += sensors[i].x * weight
        cop_y += sensors[i].y * weight
    return CenterOfPressure(cop_x, cop_y, load, validated.ok, flags)
