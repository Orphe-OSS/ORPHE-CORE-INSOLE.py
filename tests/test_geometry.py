"""クォータニオンの変換・正規化、圧力中心（CoP）、取得モード"""

from __future__ import annotations

import json
import math
import os
import random
import shutil
import subprocess
import unittest
from pathlib import Path

from orphe_core_insole import (
    SENSOR_LAYOUT,
    SENSOR_LAYOUT_INSL1_1,
    Quaternion,
    available_modes,
    compute_cop,
    insole_streaming_mode_of,
    mirror_for_side,
    normalize_quaternion_core_style,
    normalize_quaternion_insole_style,
    quat_to_euler,
    validate_pressure,
)
from orphe_core_insole.firmware import decode_firmware_info, encode_firmware_name

JS_DIR = Path(os.environ.get('ORPHE_CORE_INSOLE_JS_DIR', Path(__file__).resolve().parents[2] / 'ORPHE-CORE-INSOLE.js'))
NODE = shutil.which('node')


class TestQuaternion(unittest.TestCase):

    def test_identity_and_gimbal_lock(self):
        euler = quat_to_euler(Quaternion(1, 0, 0, 0))
        self.assertEqual((euler.roll, euler.pitch, euler.yaw), (0.0, 0.0, 0.0))
        half = math.sqrt(0.5)
        self.assertEqual(quat_to_euler(Quaternion(half, 0, half, 0)).pitch, math.pi / 2)
        self.assertEqual(quat_to_euler(Quaternion(half, 0, -half, 0)).pitch, -math.pi / 2)

    def test_normalize(self):
        self.assertEqual(normalize_quaternion_core_style(Quaternion(2, 0, 0, 0)), Quaternion(1, 0, 0, 0))
        self.assertEqual(normalize_quaternion_core_style(Quaternion(0, 0, 0, 1e-17)), Quaternion(0, 0, 0, 0))
        self.assertEqual(normalize_quaternion_insole_style(Quaternion(0, 0, 3, 4)), Quaternion(0, 0, 0.6, 0.8))
        self.assertEqual(normalize_quaternion_insole_style(Quaternion(math.inf, 0, 0, 0)), Quaternion(0, 0, 0, 0))


class TestCenterOfPressure(unittest.TestCase):

    def test_weighted_center(self):
        cop = compute_cop([100, 0, 0, 0, 0, 100])
        self.assertTrue(cop.is_valid)
        self.assertAlmostEqual(cop.x, (SENSOR_LAYOUT[0].x + SENSOR_LAYOUT[5].x) / 2)
        self.assertAlmostEqual(cop.y, (SENSOR_LAYOUT[0].y + SENSOR_LAYOUT[5].y) / 2)
        self.assertEqual(cop.load, 200)
        left = compute_cop([100, 0, 0, 0, 0, 100], mirror_for_side(SENSOR_LAYOUT, 'left'))
        self.assertAlmostEqual(left.x, -cop.x)
        self.assertNotEqual(compute_cop([0, 0, 0, 100, 0, 0], SENSOR_LAYOUT_INSL1_1).x,
                            compute_cop([0, 0, 0, 100, 0, 0]).x)

    def test_invalid_input(self):
        self.assertEqual(compute_cop([0] * 6).flags, ('LOAD_BELOW_THRESHOLD',))
        self.assertEqual(compute_cop([1] * 6, SENSOR_LAYOUT[:5]).flags, ('BAD_LAYOUT',))
        cop = compute_cop([10, -1, 0, 0, 0, 0])
        self.assertFalse(cop.is_valid)
        self.assertEqual(cop.flags, ('NEGATIVE',))
        self.assertEqual(validate_pressure(None).flags, ('BAD_LENGTH',))
        validation = validate_pressure([65535, 1, 2, 'x', 3, 4])
        self.assertEqual((validation.flags, validation.saturated), (('NOT_FINITE', 'SATURATED_CH'), (0,)))


class TestModes(unittest.TestCase):

    def firmware(self, release_date: int):
        return decode_firmware_info(encode_firmware_name(f'OL4R535xxBCINSL-1-0001-{release_date}-01'))

    def test_fifo_is_hidden_on_old_firmware(self):
        self.assertIn('FIFO', [m.id for m in available_modes('insole', self.firmware(20260510))])
        self.assertNotIn('FIFO', [m.id for m in available_modes('insole', self.firmware(20260509))])
        self.assertIn('FIFO', [m.id for m in available_modes('core', self.firmware(20260125))])
        self.assertIn('FIFO', [m.id for m in available_modes('core', None)])  # FW 不明なら絞らない
        self.assertEqual(available_modes('auto', None), ())

    def test_streaming_mode_of(self):
        self.assertEqual(insole_streaming_mode_of('STREAMING_3'), 3)
        self.assertIsNone(insole_streaming_mode_of('STREAMING_2'))
        self.assertIsNone(insole_streaming_mode_of('FIFO'))


JS_SCRIPT = r"""
import { readFileSync } from 'node:fs';
const dir = process.argv[1];
const geometry = await import(dir + '/src/protocol/geometry.ts');
const utils = await import(dir + '/src/insole-utils.ts');
const input = JSON.parse(readFileSync(0, 'utf8'));
const pick = (q) => [q.w, q.x, q.y, q.z];
process.stdout.write(JSON.stringify({
  euler: input.quats.map(([w, x, y, z]) => {
    const e = geometry.quatToEuler({ w, x, y, z });
    return [e.roll, e.pitch, e.yaw];
  }),
  core: input.quats.map(([w, x, y, z]) => pick(geometry.normalizeQuaternionCoreStyle({ w, x, y, z }))),
  insole: input.quats.map(([w, x, y, z]) => pick(geometry.normalizeQuaternionInsoleStyle({ w, x, y, z }))),
  cop: input.press.map((values) => {
    const a = utils.computeCoP(values);
    const b = utils.computeCoP(values, utils.SENSOR_LAYOUT_INSL1_1);
    return [[a.x, a.y, a.load, a.isValid, a.flags], [b.x, b.y, b.load, b.isValid, b.flags]];
  }),
}));
"""


@unittest.skipUnless(NODE and (JS_DIR / 'src/protocol/geometry.ts').exists(), 'JS 版か node が見つからない')
class TestGeometryJsParity(unittest.TestCase):

    def test_same_as_js(self):
        rng = random.Random(11)
        quats = [[rng.uniform(-1, 1) for _ in range(4)] for _ in range(300)]
        quats += [[1, 0, 0, 0], [0, 0, 0, 0], [math.sqrt(0.5), 0, math.sqrt(0.5), 0]]
        press = [[rng.choice((0, rng.randrange(4096), -1, 65535)) for _ in range(6)] for _ in range(300)]
        payload = json.dumps({'quats': quats, 'press': press})
        result = subprocess.run(
            [NODE, '--experimental-strip-types', '--no-warnings', '--input-type=module', '-e', JS_SCRIPT,
             str(JS_DIR)], input=payload, capture_output=True, text=True, check=True, timeout=60)
        js = json.loads(result.stdout)

        def euler(q):
            e = quat_to_euler(Quaternion(*q))
            return [e.roll, e.pitch, e.yaw]

        # 三角関数・hypot の最下位ビットは Python と V8 で違いうるので、相対 1e-12 で比べる
        def close(a, b):
            return all(math.isclose(x, y, rel_tol=1e-12, abs_tol=1e-15) for x, y in zip(a, b, strict=True))

        for q, js_euler, js_core, js_insole in zip(quats, js['euler'], js['core'], js['insole'], strict=True):
            self.assertTrue(close(euler(q), js_euler), (q, js_euler))
            core = normalize_quaternion_core_style(Quaternion(*q))
            self.assertEqual([core.w, core.x, core.y, core.z], js_core)  # sqrt と掛け算は丸めまで同じ
            insole = normalize_quaternion_insole_style(Quaternion(*q))
            self.assertTrue(close([insole.w, insole.x, insole.y, insole.z], js_insole))

        for values, (js_default, js_insl1_1) in zip(press, js['cop'], strict=True):
            for layout, expected in ((None, js_default), (SENSOR_LAYOUT_INSL1_1, js_insl1_1)):
                cop = compute_cop(values, layout)
                self.assertTrue(close([cop.x, cop.y, cop.load], expected[:3]), (values, expected))
                self.assertEqual((cop.is_valid, list(cop.flags)), (expected[3], expected[4]))


if __name__ == '__main__':
    unittest.main()
