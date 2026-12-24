"""compat の Orphe に足した、JS SDK の compat（Orphe / OrpheInsole）にある機能"""

import unittest

from helpers import SimulatedClient, fake_discover
from test_advertisement import insole_manufacturer_data

from orphe_core_insole.compat import orphe_core, orphe_insole


async def connect(module, devices, kind, **client_options):
    clients = []

    def factory(ble_device):
        client = SimulatedClient(ble_device, kind, **client_options)
        clients.append(client)
        return client

    orphe = module.Orphe(discover=fake_discover(*devices), client_factory=factory, verbose=False)
    orphe.profile.write_wait_sec = 0
    assert await orphe.connect()
    orphe.profile.write_wait_sec = 0
    clients[0].writes.clear()
    return orphe, clients[0]


class TestInsoleCompat(unittest.IsolatedAsyncioTestCase):

    async def test_firmware_version_prefers_advertisement(self):
        orphe, _ = await connect(orphe_insole, [("INS-L", "AA", insole_manufacturer_data(version=(2, 0, 7)))],
                                 'insole')
        self.assertEqual(orphe.advertisement.version, '2.0.7')
        self.assertEqual(await orphe.get_firmware_version(), '2.0.7')

    async def test_firmware_version_from_firmware_name(self):
        orphe, _ = await connect(orphe_insole, [("INS-L", "AA")], 'insole', release_date=20260601)
        self.assertEqual(await orphe.get_firmware_version(), 'INS-TEST-1-0003-20260601-07')

    async def test_pressure_calibration_never_raises(self):
        orphe, client = await connect(orphe_insole, [("INS-L", "AA")], 'insole', release_date=20260428,
                                      calibrations=None)
        self.assertIsNone(await orphe.get_pressure_calibration(timeout_sec=0.02))
        self.assertIsNone(orphe.pressure_calibration)


class TestCoreCompat(unittest.IsolatedAsyncioTestCase):

    async def test_reset_motion_sensor_attitude(self):
        orphe, client = await connect(orphe_core, [("CR-3", "AA")], 'core')
        await orphe.reset_motion_sensor_attitude()
        self.assertEqual(client.writes[-1][1], b"\x03")

    async def test_settings_keep_legacy_bytes(self):
        # compat は ORPHE-CORE.py と同じく、読み直した取付位置をそのまま書く（0xFF にしない）
        orphe, client = await connect(orphe_core, [("CR-3", "AA")], 'core')
        await orphe.set_led_brightness(10)
        self.assertEqual(client.writes[-1][1][:3], bytes([1, client.state[1], 10]))

    async def test_first_packet_reports_gap_from_zero(self):
        # compat は公開版と同じく、直前のシリアル番号の初期値 0 と比べる
        from helpers import build_packet_50
        orphe, _ = await connect(orphe_core, [("CR-3", "AA")], 'core')
        lost = []
        orphe.set_lost_data_callback(lambda prev, cur: lost.append((prev, cur)))
        await orphe.start_sensor_values_notification()
        orphe.handle_sensor_values(build_packet_50(quat=(0, 0, 0, 0), gyro=(0, 0, 0), acc=(0, 0, 0), serial=10))
        await orphe.stop_sensor_values_notification()
        self.assertEqual(lost, [(0, 10)])


if __name__ == "__main__":
    unittest.main()
