"""アドバタイズ（INSOLE の manufacturer data・ORPHE の service UUID）でのデバイス判別"""

import unittest

from helpers import fake_discover

from orphe_core_insole import OrpheCoreInsole, core_profile, detect_device_kind, insole_profile
from orphe_core_insole.advertisement import (
    InsoleAdvertisement,
    advertises_orphe_service,
    decode_insole_advertisement,
)
from orphe_core_insole.uuids import SERVICE_ORPHE_INFORMATION_UUID


def insole_manufacturer_data(battery=3, model_type=2, mounting=1, har=5, version=(1, 2, 3)) -> dict[int, bytes]:
    data = bytearray(18)
    data[5], data[6], data[7], data[14] = model_type, mounting, har, battery
    data[15:18] = bytes(version)
    return {0x0000: bytes(data)}


class TestDecode(unittest.TestCase):

    def test_insole_status(self):
        self.assertEqual(decode_insole_advertisement(insole_manufacturer_data()),
                         InsoleAdvertisement(battery=3, model_type=2, mounting_position=1,
                                             human_activity_recognition=5, version='1.2.3'))

    def test_not_insole_data(self):
        self.assertIsNone(decode_insole_advertisement(None))
        self.assertIsNone(decode_insole_advertisement({}))
        self.assertIsNone(decode_insole_advertisement({0x0000: bytes(17)}))  # 短い
        self.assertIsNone(decode_insole_advertisement({0x004C: bytes(18)}))  # 別の会社 ID

    def test_service_uuid(self):
        self.assertTrue(advertises_orphe_service([SERVICE_ORPHE_INFORMATION_UUID.upper()]))
        self.assertFalse(advertises_orphe_service(['0000180a-0000-1000-8000-00805f9b34fb']))
        self.assertFalse(advertises_orphe_service(None))

    def test_kind_from_name_prefix(self):
        # JS SDK と同じく INS で始まる名前だけが INSOLE
        self.assertEqual(detect_device_kind('INS-L'), 'insole')
        self.assertEqual(detect_device_kind('MY-INSOLE'), 'core')
        self.assertEqual(detect_device_kind(None), 'core')


DEVICES = (
    ("INS-L", "AA", insole_manufacturer_data(battery=2)),
    ("ORPHE", "BB", None, [SERVICE_ORPHE_INFORMATION_UUID]),  # 名前が CR- でない CORE
    ("Keyboard", "CC"),
    ("MY-INSOLE", "DD"),
)


class TestScan(unittest.IsolatedAsyncioTestCase):

    async def test_scan_uses_service_uuid_and_advertisement(self):
        device = OrpheCoreInsole(verbose=False, discover=fake_discover(*DEVICES))
        results = await device.scan()
        self.assertEqual([(r.address, r.kind) for r in results], [("AA", 'insole'), ("BB", 'core')])
        self.assertEqual(results[0].advertisement.battery, 2)
        self.assertIsNone(results[1].advertisement)
        everything = await device.scan(all_devices=True)
        self.assertEqual([r.kind for r in everything], ['insole', 'core', None, None])

    async def test_profile_filters_by_kind(self):
        core = OrpheCoreInsole(core_profile(), verbose=False, discover=fake_discover(*DEVICES))
        self.assertEqual([r.address for r in await core.scan()], ["BB"])
        insole = OrpheCoreInsole(insole_profile(), verbose=False, discover=fake_discover(*DEVICES))
        self.assertEqual([r.address for r in await insole.scan()], ["AA"])


if __name__ == "__main__":
    unittest.main()
