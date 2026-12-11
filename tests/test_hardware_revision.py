"""INSOLE のハードウェア版（INSL1.0 / INSL1.1）の判定と圧力センサーの配置"""

import unittest

from test_device import connected

from orphe_core_insole import (
    PRESSURE_SENSOR_LABELS_INSL1_0,
    PRESSURE_SENSOR_LABELS_INSL1_1,
    SENSOR_LAYOUT,
    SENSOR_LAYOUT_INSL1_0,
    SENSOR_LAYOUT_INSL1_1,
    core_profile,
    insole_hardware_revision,
    mirror_for_side,
    pressure_sensor_labels_for,
    sensor_layout_for,
    sensor_layout_image_for,
)
from orphe_core_insole.firmware import decode_firmware_info, encode_firmware_name
from orphe_core_insole.pressure import SENSOR_LAYOUT_IMAGE_INSL1_0, SENSOR_LAYOUT_IMAGE_INSL1_1
from orphe_core_insole.uuids import CHARACTERISTIC_FIRMWARE_NAME_UUID


def revision_of(name: str) -> str:
    return insole_hardware_revision(decode_firmware_info(encode_firmware_name(name)))


class TestInsoleHardwareRevision(unittest.TestCase):

    def test_insl_1_0001_is_insl1_1(self):
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0001-20261005-01'), 'INSL1.1')
        self.assertEqual(revision_of('OL4R535xxBCINSL-1-0001-20260101-03'), 'INSL1.1')

    def test_exception_firmware_is_insl1_1(self):
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0000-20260622-01'), 'INSL1.1')

    def test_other_1_0000_builds_are_insl1_0(self):
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0000-20260623-01'), 'INSL1.0')
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0000-20260622-02'), 'INSL1.0')

    def test_later_minor_versions_are_insl1_1(self):
        # JS SDK と同じく major 1・minor 1 以上は INSL1.1
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0002-20261201-01'), 'INSL1.1')
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-1-0010-20261201-01'), 'INSL1.1')

    def test_other_major_versions_are_insl1_0(self):
        self.assertEqual(revision_of('O-L4R5-35xx-BC-INSL-2-0001-20261201-01'), 'INSL1.0')

    def test_non_insole_build_and_unknown_are_insl1_0(self):
        self.assertEqual(revision_of('O-L4R5-35xx-BC-TTRT-1-0001-20261005-01'), 'INSL1.0')
        self.assertEqual(insole_hardware_revision(None), 'INSL1.0')


class TestEncodeFirmwareName(unittest.TestCase):

    def test_round_trip(self):
        info = decode_firmware_info(encode_firmware_name('O-L4R5-35xx-BC-INSL-1-0001-20261005-01'))
        assert info is not None
        self.assertEqual(info.build_id, 'OL4R535xxBCINSL')
        self.assertEqual((info.major, info.minor, info.release_date, info.patch), (1, 1, 20261005, 1))
        self.assertEqual(info.name, 'OL4R535xxBCINSL-1-0001-20261005-01')

    def test_invalid_names_raise(self):
        for name in ('', 'INSL-1-0001', 'INSL-1-0001-2026105-01', 'INSL-x-0001-20261005-01',
                     'ABCDEFGHIJKLMNOP-1-0001-20261005-01', 'INSL-1-0001-20261305-01', 'INSL-256-0001-20261005-01'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                encode_firmware_name(name)


class TestSensorLayout(unittest.TestCase):

    def test_insl1_0_matches_js_golden_values(self):
        self.assertEqual([(p.x, p.y) for p in SENSOR_LAYOUT_IMAGE_INSL1_0],
                         [(0.7596, 0.1680), (0.7513, 0.3320), (0.4024, 0.2210),
                          (0.5245, 0.3483), (0.2884, 0.3681), (0.5552, 0.8206)])
        self.assertAlmostEqual(SENSOR_LAYOUT_INSL1_0[0].x, (0.7596 - 0.5) * 0.58, places=12)
        self.assertAlmostEqual(SENSOR_LAYOUT_INSL1_0[0].y, (0.5 - 0.1680) * 0.9, places=12)

    def test_insl1_1_matches_js_golden_values(self):
        # JS SDK（insole-utils の SENSOR_LAYOUT_IMAGE_INSL1_1）と同じ画像座標。ch4・ch5 だけ INSL1.0 と違う
        self.assertEqual([(p.x, p.y) for p in SENSOR_LAYOUT_IMAGE_INSL1_1],
                         [(0.7596, 0.1680), (0.7513, 0.3320), (0.4024, 0.2210),
                          (0.2757, 0.3816), (0.3347, 0.5985), (0.5552, 0.8206)])
        for point, image in zip(SENSOR_LAYOUT_INSL1_1, SENSOR_LAYOUT_IMAGE_INSL1_1):
            self.assertAlmostEqual(point.x, (image.x - 0.5) * 0.58, places=12)
            self.assertAlmostEqual(point.y, (0.5 - image.y) * 0.9, places=12)
        self.assertEqual([p.label for p in SENSOR_LAYOUT_INSL1_1], ['P0', 'P1', 'P2', 'P3', 'P4', 'P5'])
        changed = [i for i, (a, b) in enumerate(zip(SENSOR_LAYOUT_INSL1_0, SENSOR_LAYOUT_INSL1_1)) if a != b]
        self.assertEqual(changed, [3, 4])

    def test_default_layout_is_insl1_0(self):
        self.assertIs(SENSOR_LAYOUT, SENSOR_LAYOUT_INSL1_0)
        self.assertIs(sensor_layout_for('INSL1.0'), SENSOR_LAYOUT_INSL1_0)
        self.assertIs(sensor_layout_for('INSL1.1'), SENSOR_LAYOUT_INSL1_1)
        self.assertIs(sensor_layout_image_for('INSL1.0'), SENSOR_LAYOUT_IMAGE_INSL1_0)
        self.assertIs(sensor_layout_image_for('INSL1.1'), SENSOR_LAYOUT_IMAGE_INSL1_1)

    def test_labels_differ_only_at_ch4_and_ch5(self):
        self.assertEqual([label.key for label in pressure_sensor_labels_for('INSL1.0')],
                         ['toeInside', 'midInside', 'toeOutside', 'center', 'midOutside', 'heel'])
        self.assertEqual([label.key for label in pressure_sensor_labels_for('INSL1.1')],
                         ['toeInside', 'midInside', 'toeOutside', 'midOutside', 'archOutside', 'heel'])
        changed = [i for i, (a, b) in enumerate(zip(PRESSURE_SENSOR_LABELS_INSL1_0, PRESSURE_SENSOR_LABELS_INSL1_1))
                   if a != b]
        self.assertEqual(changed, [3, 4])

    def test_mirror_for_side(self):
        left = mirror_for_side(SENSOR_LAYOUT, 'left')
        self.assertEqual([p.x for p in left], [-p.x for p in SENSOR_LAYOUT])
        self.assertEqual([p.y for p in left], [p.y for p in SENSOR_LAYOUT])
        self.assertEqual(mirror_for_side(SENSOR_LAYOUT, 'right'), SENSOR_LAYOUT)


class TestDeviceHardwareRevision(unittest.IsolatedAsyncioTestCase):

    @staticmethod
    def serve_firmware(client, name: str | None) -> None:
        original = client.read_gatt_char

        async def read_gatt_char(uuid):
            if uuid == CHARACTERISTIC_FIRMWARE_NAME_UUID:
                if name is None:
                    raise RuntimeError("characteristic not found")
                return bytearray(encode_firmware_name(name))
            return await original(uuid)

        client.read_gatt_char = read_gatt_char

    async def test_none_before_reading_firmware(self):
        device, _client = await connected()
        self.assertIsNone(device.hardware_revision)
        self.assertIsNone(device.sensor_layout)
        self.assertIsNone(device.pressure_sensor_labels)

    async def test_insole_insl1_1(self):
        device, client = await connected()
        self.serve_firmware(client, 'O-L4R5-35xx-BC-INSL-1-0001-20261005-01')
        await device.read_firmware_info()
        self.assertEqual(device.hardware_revision, 'INSL1.1')
        self.assertIs(device.sensor_layout, SENSOR_LAYOUT_INSL1_1)
        self.assertIs(device.pressure_sensor_labels, PRESSURE_SENSOR_LABELS_INSL1_1)

    async def test_insole_without_firmware_name_is_insl1_0(self):
        device, client = await connected()
        self.serve_firmware(client, None)
        await device.read_firmware_info()
        self.assertEqual(device.hardware_revision, 'INSL1.0')
        self.assertIs(device.sensor_layout, SENSOR_LAYOUT_INSL1_0)

    async def test_core_stays_none(self):
        device, client = await connected(core_profile())
        self.serve_firmware(client, 'O-L4R5-35xx-BC-INSL-1-0001-20261005-01')
        await device.read_firmware_info()
        self.assertIsNone(device.hardware_revision)
        self.assertIsNone(device.sensor_layout)


if __name__ == '__main__':
    unittest.main()
