"""
公開版 ORPHE-CORE.py / ORPHE-INSOLE.py との一致確認

公開版のリポジトリを隣に置いたとき（または ORPHE_LEGACY_DIR で場所を指定したとき）だけ動く。
    ORPHE_LEGACY_DIR/ORPHE-CORE.py/orphe_core.py
    ORPHE_LEGACY_DIR/ORPHE-INSOLE.py/orphe_insole.py

ランダムなパケットとコマンドを両方に通し、コールバックに渡る値・書き込むバイト列・
標準出力が一致することを確かめる。

- 公開版のリポジトリが git の作業コピーなら、作業中の変更ではなくコミット済み（HEAD）の公開版と比べる。
- INSOLE の converted_gyro だけは意図して違う。この SDK は JS SDK・FIFO と同じデータシートの感度
  （0.000035 dps/LSB・レンジ）で換算し、公開版の raw / 32768 × レンジより 1.14688 倍大きい。
  公開版の値にこの係数を掛けて比べる。
- INSOLE の quat も意図して違う。FW は符号付き Q14（1.0 = 16384）で送るが、公開版は raw / 32768 で読むので
  半分の値になる。公開版の値を 2 倍して比べる。
"""

from __future__ import annotations

import copy
import importlib.util
import os
import random
import subprocess
import sys
import types
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from typing import Any
from unittest import mock

from helpers import CORE_DEVICE_INFORMATION, INSOLE_DEVICE_INFORMATION, FakeClient

from orphe_core_insole.compat import orphe_core as compat_core
from orphe_core_insole.compat import orphe_insole as compat_insole
from orphe_core_insole.profiles.insole import GYRO_SENSITIVITY_SCALE, QUAT_SCALE

LEGACY_DIR = Path(os.environ.get('ORPHE_LEGACY_DIR', Path(__file__).resolve().parents[2]))


def _committed_source(repo_dir: Path, filename: str) -> str | None:
    """git の作業コピーならコミット済み（HEAD）の内容。git でなければ None"""
    if not (repo_dir / '.git').exists():
        return None
    try:
        return subprocess.run(['git', '-C', str(repo_dir), 'show', f'HEAD:{filename}'],
                              capture_output=True, text=True, check=True, timeout=30).stdout
    except (OSError, subprocess.SubprocessError):
        return None


def load_legacy(repo: str, module: str) -> types.ModuleType | None:
    path = LEGACY_DIR / repo / f'{module}.py'
    if not path.exists():
        return None
    if 'bleak' not in sys.modules and importlib.util.find_spec('bleak') is None:
        stub = types.ModuleType('bleak')
        stub.BleakClient = object
        stub.BleakScanner = object
        sys.modules['bleak'] = stub
    source = _committed_source(LEGACY_DIR / repo, f'{module}.py')
    if source is None:
        source = path.read_text(encoding='utf-8')
    legacy = types.ModuleType(f'legacy_{module}')
    legacy.__file__ = str(path)
    exec(compile(source, str(path), 'exec'), legacy.__dict__)  # noqa: S102 (比較用に公開版を読み込む)
    return legacy


LEGACY_CORE = load_legacy('ORPHE-CORE.py', 'orphe_core')
LEGACY_INSOLE = load_legacy('ORPHE-INSOLE.py', 'orphe_insole')

CALLBACKS = (
    'got_acc_callback', 'got_converted_acc_callback', 'got_gyro_callback',
    'got_converted_gyro_callback', 'got_pressure_callback', 'got_quat_callback',
    'got_gait_callback', 'got_stride_callback', 'got_pronation_callback',
    'got_quat_distance_callback', 'lost_data_callback',
)


def snapshot(value: Any) -> Any:
    """比較用に値を repr できる形にする（NaN も一致とみなすため repr で比べる）"""
    if isinstance(value, (bytes, bytearray)):
        return bytes(value)
    if hasattr(value, '__dict__') and not isinstance(value, type):
        return (type(value).__name__,
                tuple(sorted((k, repr(snapshot(v))) for k, v in vars(value).items()
                             if k not in ('owner',))))
    return value


def _gyro_value(value: float, scale: float) -> float:
    """角速度[dps] を係数倍して有効 12 桁に丸める（掛け算の順序による最下位ビットの違いを吸収する）"""
    return float(f'{value * scale:.12g}')


def _scale_axes(target: Any, axes: tuple[str, ...], scale: float) -> None:
    for axis in axes:
        if isinstance(getattr(target, axis, None), float):
            setattr(target, axis, _gyro_value(getattr(target, axis), scale))


# 公開版の quat にかける係数（raw / 32768 → raw / 16384）
LEGACY_QUAT_SCALE = 32768 / QUAT_SCALE


def normalize_converted_gyro(value: Any, scale: float | None) -> None:
    """INSOLE の converted_gyro（または converted_gyro を持つオブジェクト）を比べられる形にそろえる"""
    if scale is None:
        return
    _scale_axes(getattr(value, 'converted_gyro', value), ('x', 'y', 'z'), scale)


def normalize_quat(value: Any, scale: float | None) -> None:
    """INSOLE の quat（または quat を持つオブジェクト）を比べられる形にそろえる"""
    if scale is None:
        return
    _scale_axes(getattr(value, 'quat', value), ('w', 'x', 'y', 'z'), scale)


class Owner:
    """公開版の SensorValuesData / StepAnalysisData に渡すオーナー役"""

    def __init__(self, step_count: Any, gyro_scale: float | None = None,
                 quat_scale: float | None = None) -> None:
        self.events: list[tuple[str, Any]] = []
        self.step_count = step_count
        # converted_gyro にかける係数（None なら そろえない）
        self.gyro_scale = gyro_scale
        # quat にかける係数（None なら そろえない）
        self.quat_scale = quat_scale
        for name in CALLBACKS:
            setattr(self, name, self._recorder(name))

    def _recorder(self, name: str):
        def record(*args: Any) -> None:
            # 渡された値は呼び出し元が持ち続けるので、そろえるのは複製に対して行う
            args = tuple(copy.deepcopy(a) for a in args)
            for arg in args:
                if name == 'got_converted_gyro_callback':
                    normalize_converted_gyro(arg, self.gyro_scale)
                if name == 'got_quat_callback':
                    normalize_quat(arg, self.quat_scale)
            self.events.append((name, repr([snapshot(a) for a in args])))
        return record


def random_sensor_packet(rng: random.Random, header: int) -> bytearray:
    data = bytearray(rng.randrange(256) for _ in range(104))
    data[0] = header
    ms = rng.randrange(1000)
    data[3:8] = bytes([rng.randrange(24), rng.randrange(60), rng.randrange(60), ms >> 8, ms & 0xFF])
    return data


def random_step_packet(rng: random.Random) -> bytearray:
    data = bytearray(rng.randrange(256) for _ in range(20))
    data[1] = rng.randrange(7)
    data[2:4] = rng.randrange(6).to_bytes(2, 'big')
    return data


class ParityMixin:
    legacy: types.ModuleType | None
    compat: types.ModuleType
    headers: tuple[int, ...]
    device_information: bytes
    # 公開版の converted_gyro にかける係数（None なら同じ値のはず）
    legacy_gyro_scale: float | None = None
    # 公開版の quat にかける係数（None なら同じ値のはず）
    legacy_quat_scale: float | None = None

    @property
    def compat_gyro_scale(self) -> float | None:
        return None if self.legacy_gyro_scale is None else 1.0

    @property
    def compat_quat_scale(self) -> float | None:
        return None if self.legacy_quat_scale is None else 1.0

    def setUp(self) -> None:
        if self.legacy is None:
            self.skipTest(f'公開版が見つからない（{LEGACY_DIR}）')

    def test_sensor_values(self) -> None:
        rng = random.Random(1)
        for _ in range(3000):
            data = random_sensor_packet(rng, rng.choice(self.headers))
            sensor_range = self.legacy.Range()
            sensor_range.acc, sensor_range.gyro = rng.randrange(4), rng.randrange(4)
            expected = Owner(None, self.legacy_gyro_scale, self.legacy_quat_scale)
            actual = Owner(None, self.compat_gyro_scale, self.compat_quat_scale)
            legacy_values = self.legacy.SensorValuesData(expected, data, sensor_range)
            compat_values = self.compat.SensorValuesData(actual, data, sensor_range)
            normalize_converted_gyro(legacy_values, self.legacy_gyro_scale)
            normalize_converted_gyro(compat_values, self.compat_gyro_scale)
            normalize_quat(legacy_values, self.legacy_quat_scale)
            normalize_quat(compat_values, self.compat_quat_scale)
            self.assertEqual(actual.events, expected.events, f'header {data[0]}')
            self.assertEqual(snapshot(compat_values)[1], snapshot(legacy_values)[1])

    def test_step_analysis(self) -> None:
        rng = random.Random(2)
        expected, actual = Owner(self.legacy.StepCount()), Owner(self.compat.StepCount())
        for _ in range(3000):
            data = random_step_packet(rng)
            legacy_values = self.legacy.StepAnalysisData(expected, data)
            compat_values = self.compat.StepAnalysisData(actual, data)
            self.assertEqual(actual.events, expected.events)
            self.assertEqual(snapshot(compat_values)[1], snapshot(legacy_values)[1])
            self.assertEqual(vars(actual.step_count), vars(expected.step_count))

    def _pair(self) -> tuple[Any, Any]:
        legacy = self.legacy.Orphe()
        legacy.client = FakeClient(device_information=self.device_information)
        legacy.client.is_connected = True
        compat = self.compat.Orphe(verbose=False)
        compat.client = FakeClient(device_information=self.device_information)
        compat.client.is_connected = True
        compat.profile.write_wait_sec = 0
        return legacy, compat

    async def _run(self, orphe: Any, script: list[tuple[str, tuple[Any, ...]]]) -> str:
        out = StringIO()
        with redirect_stdout(out), mock.patch.object(self.legacy, 'WRITE_WAIT_INTERVAL_SEC', 0):
            for name, args in script:
                await getattr(orphe, name)(*args)
        return out.getvalue()

    async def _assert_same_commands(self, script: list[tuple[str, tuple[Any, ...]]]) -> None:
        legacy, compat = self._pair()
        self.assertEqual(await self._run(compat, script), await self._run(legacy, script))
        self.assertEqual(compat.client.writes, legacy.client.writes)

    async def test_notifications(self) -> None:
        rng = random.Random(3)
        legacy, compat = self._pair()
        recorders = []
        for orphe, gyro_scale, quat_scale in (
                (legacy, self.legacy_gyro_scale, self.legacy_quat_scale),
                (compat, self.compat_gyro_scale, self.compat_quat_scale)):
            owner = Owner(None, gyro_scale, quat_scale)
            recorders.append(owner)
            for name in CALLBACKS:
                setter = f'set_{name}'
                if hasattr(orphe, setter):
                    getattr(orphe, setter)(getattr(owner, name))
            await self._run(orphe, [('start_sensor_values_notification', ()),
                                    ('start_step_analysis_notification', ())])

        serial = 0
        for _ in range(500):
            data = random_sensor_packet(rng, rng.choice(self.headers))
            serial = (serial + rng.choice((1, 1, 1, 2, 5))) % 65536
            data[1:3] = serial.to_bytes(2, 'big')
            step = random_step_packet(rng)
            for orphe in (legacy, compat):
                await orphe.sensor_values_notification_handler(None, data)
                await orphe.step_analysis_notification_handler(None, step)
        self.assertEqual(recorders[1].events, recorders[0].events)
        self.assertEqual(compat.serial_number_prev, legacy.serial_number_prev)


@unittest.skipIf(LEGACY_CORE is None, '公開版 ORPHE-CORE.py が見つからない')
class TestCoreParity(ParityMixin, unittest.IsolatedAsyncioTestCase):
    legacy = LEGACY_CORE
    compat = compat_core
    headers = (40, 50, 55, 56, 0)
    device_information = CORE_DEVICE_INFORMATION

    async def test_commands(self) -> None:
        await self._assert_same_commands([
            ('print_device_information', ()),
            ('set_led', (1, 2)),
            ('set_led', (2, 0)),
            ('set_led', (1, 7)),
            ('set_led_brightness', (128,)),
            ('set_led_brightness', (300,)),
            ('set_lr', (0,)),
            ('set_lr', (3,)),
            ('set_acc_range', (8,)),
            ('set_acc_range', (3,)),
            ('set_gyro_range', (1000,)),
            ('set_gyro_range', (1,)),
            ('write_device_information', (bytearray([1] * 20),)),
        ])


@unittest.skipIf(LEGACY_INSOLE is None, '公開版 ORPHE-INSOLE.py が見つからない')
class TestInsoleParity(ParityMixin, unittest.IsolatedAsyncioTestCase):
    legacy = LEGACY_INSOLE
    compat = compat_insole
    headers = (40, 50, 55, 56, 0)
    device_information = INSOLE_DEVICE_INFORMATION
    legacy_gyro_scale = GYRO_SENSITIVITY_SCALE
    legacy_quat_scale = LEGACY_QUAT_SCALE

    async def test_commands(self) -> None:
        await self._assert_same_commands([
            ('print_device_information', ()),
            ('set_mount_position', (2,)),
            ('set_mount_position', (5,)),
            ('set_acc_range', (16,)),
            ('set_acc_range', (5,)),
            ('set_gyro_range', (500,)),
            ('set_data_streaming_mode', (3,)),
            ('set_data_streaming_mode', (2,)),
            ('set_data_streaming_mode', ()),
        ])

    async def test_checksum_helpers(self) -> None:
        legacy, compat = self._pair()
        data = bytes(range(40, 60))
        self.assertEqual(await compat.getChecksum(data), await legacy.getChecksum(data))
        for value in (0, 7, 255, 4095):
            self.assertEqual(await compat.right_dec2hex(value), await legacy.right_dec2hex(value))


if __name__ == '__main__':
    unittest.main()
