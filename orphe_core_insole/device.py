"""
OrpheCoreInsole — ORPHE CORE / ORPHE INSOLE 共通の BLE 通信（bleak）

スキャン・接続・切断監視・device information の読み書き・notify の購読と、
コールバックへの配送を受け持つ。デバイスごとの差分は profiles/ に閉じている。

    device = OrpheCoreInsole()                 # CORE / INSOLE を名前で自動判別
    device.on('converted_acc', lambda acc: acc.print())
    if await device.connect():
        await device.start_sensor_values_notification()
"""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from datetime import datetime
from typing import Any, Protocol

from .advertisement import (
    InsoleAdvertisement,
    advertisement_fields,
    advertises_orphe_service,
    advertises_other_device,
    decode_insole_advertisement,
)
from .data import PressureData, StepCount
from .firmware import (
    DeviceMode,
    FirmwareInfo,
    InsoleHardwareRevision,
    available_modes,
    decode_firmware_info,
    insole_hardware_revision,
    supports_pressure_calibration,
)
from .gait.packet import GAIT_MERGED_PACKET_HEADER
from .packets import parse_step_analysis
from .pressure import (
    PRESSURE_SENSOR_COUNT,
    PressureCalibration,
    PressureSensorLabel,
    PressureSensorPoint,
    decode_pressure_calibration,
    encode_pressure_calibration_request,
    is_pressure_calibration_packet,
    pressure_sensor_labels_for,
    pressure_to_newton,
    sensor_layout_for,
)
from .profiles import core as core_protocol
from .profiles import insole as insole_protocol
from .profiles.auto import AutoProfile, detect_device_kind
from .profiles.base import DeviceInformation, DeviceProfile, acc_range_index, gyro_range_index
from .time_sync import (
    DEFAULT_TIME_SYNC_SAMPLES,
    DeviceDateTime,
    SyncTimeResult,
    encode_date_time,
    read_date_time,
    sync_device_time,
)
from .uuids import (
    CHARACTERISTIC_DATE_TIME_UUID,
    CHARACTERISTIC_DEVICE_INFORMATION_UUID,
    CHARACTERISTIC_FIRMWARE_NAME_UUID,
    CHARACTERISTIC_SENSOR_VALUES_UUID,
    CHARACTERISTIC_STEP_ANALYSIS_UUID,
)

logger = logging.getLogger(__name__)

# on() で購読できるイベント
SENSOR_EVENTS = ('acc', 'converted_acc', 'gyro', 'converted_gyro', 'pressure', 'converted_pressure', 'quat')
STEP_ANALYSIS_EVENTS = ('gait', 'stride', 'pronation', 'quat_distance')
EVENTS = SENSOR_EVENTS + ('sensor_values',) + STEP_ANALYSIS_EVENTS + ('lost_data', 'disconnect')

# スキャン時間[s]（bleak の既定値と同じ）
DEFAULT_SCAN_TIMEOUT_SEC = 5.0
# connect() で BLE の接続が途中で切れたときに接続し直す回数
DEFAULT_CONNECT_RETRIES = 2
# 切断を監視する間隔[s]
MONITOR_INTERVAL_SEC = 1.0
# 書き込み直後の DEVICE_INFORMATION は、書いたコマンドをそのまま返すことがある（CORE FW 20250508 で確認）。
# そのときに読み直す回数と間隔[s]
ECHO_READ_RETRIES = 10
ECHO_READ_INTERVAL_SEC = 0.1
# これより短いコマンドは偶然 device information の先頭と一致しうるので、エコーとみなさない
MIN_ECHO_COMMAND_LENGTH = 3


class UnsupportedOperationError(RuntimeError):
    """接続中のデバイスでは使えない操作（INSOLE に LED を設定するなど）"""


class DeviceInformationEchoError(RuntimeError):
    """読み直しても、device information が直前に書いたコマンドをそのまま返す"""


class BleClient(Protocol):
    """OrpheCoreInsole が使う BleakClient の機能"""

    @property
    def is_connected(self) -> bool: ...

    async def connect(self) -> Any: ...

    async def disconnect(self) -> Any: ...

    async def read_gatt_char(self, char_specifier: str) -> bytearray: ...

    async def write_gatt_char(self, char_specifier: str, data: bytes | bytearray) -> None: ...

    async def start_notify(self, char_specifier: str, callback: Callable[..., Any]) -> None: ...

    async def stop_notify(self, char_specifier: str) -> None: ...


# address -> (BLEDevice, AdvertisementData)
Discover = Callable[[float], Awaitable[dict[str, tuple[Any, Any]]]]
ClientFactory = Callable[[Any], BleClient]


async def _bleak_discover(timeout: float) -> dict[str, tuple[Any, Any]]:
    from bleak import BleakScanner
    return await BleakScanner.discover(timeout=timeout, return_adv=True)


def _connection_errors() -> tuple[type[BaseException], ...]:
    """接続し直せば通ることがある BLE の失敗（サービス探索中の切断・タイムアウト）"""
    errors: tuple[type[BaseException], ...] = (asyncio.TimeoutError, TimeoutError)
    try:
        from bleak.exc import BleakError
    except ImportError:  # pragma: no cover (bleak は必須の依存)
        return errors
    return errors + (BleakError,)


def _bleak_client(device: Any) -> BleClient:
    from bleak import BleakClient
    return BleakClient(device)


@dataclass
class ScanResult:
    """
    スキャンで見つかったデバイス

    Attributes:
        name: デバイス名
        address: アドレス（macOS では UUID）。connect() に渡せる
        rssi: 受信強度
        kind: 'core' / 'insole'。ORPHE のデバイスでなければ None
        device: bleak の BLEDevice
        advertisement: INSOLE のアドバタイズから読んだ状態（バッテリー・取付位置・FW 版）。無ければ None
    """

    name: str | None
    address: str
    rssi: int | None
    kind: str | None
    device: Any
    advertisement: InsoleAdvertisement | None = None


def advertised_device_kind(name: str | None, adv: Any) -> str | None:
    """
    スキャン結果が ORPHE のどちらのデバイスか。ORPHE のデバイスでなければ None

    名前が INS で始まれば INSOLE、CR- を含めば CORE。名前で決まらなくても ORPHE の service UUID を
    アドバタイズしていれば CORE とみなす（JS SDK の選択ダイアログと同じ扱い）。
    名前が INS で始まっても、ORPHE 以外の service UUID だけを載せて INSOLE の manufacturer data が
    無ければ、同じ名前の別のデバイスとみなして None を返す。
    """
    manufacturer_data, service_uuids = advertisement_fields(adv)
    if name is not None and name.startswith('INS'):
        return None if advertises_other_device(manufacturer_data, service_uuids) else 'insole'
    if name is not None and 'CR-' in name:
        return 'core'
    if advertises_orphe_service(service_uuids):
        return detect_device_kind(name)
    return None


class OrpheCoreInsole:
    """
    ORPHE CORE / ORPHE INSOLE の BLE 通信を行うクラス

    Args:
        profile: core_profile() / insole_profile()。省略すると auto_profile() で、
            接続したデバイスの名前で判別する
        verbose: スキャンや接続の経過を標準出力に表示する
        discover: スキャン関数（テスト用。既定は bleak の BleakScanner.discover）
        client_factory: BLEDevice から BleakClient を作る関数（テスト用）
        time_sync_samples: connect() でデバイスの時計を合わせるときに往復時間を測る回数。0 なら合わせない
    """

    # start_sensor_values_notification() でシリアル番号の比較をやり直す（最初のパケットを欠損とみなさない）。
    # compat の Orphe は公開版どおり 0 から比べるので False にする
    RESET_SERIAL_NUMBER_ON_START = True

    def __init__(
        self,
        profile: DeviceProfile | AutoProfile | None = None,
        *,
        verbose: bool = True,
        discover: Discover | None = None,
        client_factory: ClientFactory | None = None,
        monitor_interval_sec: float = MONITOR_INTERVAL_SEC,
        time_sync_samples: int = DEFAULT_TIME_SYNC_SAMPLES,
    ) -> None:
        self._requested_profile: DeviceProfile | AutoProfile = profile or AutoProfile()
        self.profile: DeviceProfile | AutoProfile = self._requested_profile
        self.verbose = verbose
        self.client: BleClient | None = None
        # 接続したデバイスの名前とアドレス
        self.name: str | None = None
        self.address: str | None = None
        # 接続したときの INSOLE のアドバタイズ（バッテリー・取付位置・FW 版）。CORE・無ければ None
        self.advertisement: InsoleAdvertisement | None = None
        self.device_information: Any = None
        # 直前のシリアル番号。通知を始めてから最初のパケットまでは比べる相手がいないので None
        self.serial_number_prev: int | None = None if self.RESET_SERIAL_NUMBER_ON_START else 0
        # 直前に DEVICE_INFORMATION へ書いたコマンド（読んだ値がそのエコーかを見分ける）
        self._last_command: bytes | None = None
        self.step_count = StepCount()
        self._listeners: dict[str, list[Callable[..., Any]]] = {event: [] for event in EVENTS}
        self._discover = discover or _bleak_discover
        self._client_factory = client_factory or _bleak_client
        self._monitor_interval_sec = monitor_interval_sec
        self.time_sync_samples = time_sync_samples
        # connect() で時計を合わせた結果
        self.time_sync: SyncTimeResult | None = None
        self._monitor_task: asyncio.Task[None] | None = None
        # INSOLE の streaming mode（このクラスで最後に設定した値。FIFO の復帰先に使う）
        self.streaming_mode: int | None = None
        # read_firmware_info() で読んだファームウェア情報
        self.firmware: FirmwareInfo | None = None
        # INSOLE のハードウェア版（圧力センサーの配置）。read_firmware_info() で FW から決まる。
        # 読む前と CORE では None。FW が読めない古い個体は 'INSL1.0'
        self.hardware_revision: InsoleHardwareRevision | None = None
        # SENSOR_VALUES の notify を購読しているか
        self.sensor_values_notifying = False
        # notify を横取りする関数（キャラクタリスティックの UUID → 関数。FIFO 収録・歩行解析で使う）
        self._notify_sinks: dict[str, Callable[[bytes], None]] = {}
        # INSOLE の個体別圧力校正係数（index = ch 0..5。係数が無い ch は None）。読んでいなければ None
        self.pressure_calibrations: list[PressureCalibration | None] | None = None
        # 校正係数の応答待ち（ch → Future）
        self._pending_calibrations: dict[int, asyncio.Future[PressureCalibration]] = {}
        # 校正係数を読む間だけ、センサー値のイベントを止める
        self._mute_sensor_events = False
        # 読み取り中の校正係数（同時に呼ばれたら共有する）
        self._calibration_task: asyncio.Future[list[PressureCalibration | None] | None] | None = None
        # connect() のたびに増える。古い接続で読んだ校正係数を捨てるのに使う
        self._connection_generation = 0

    # ── イベント ──────────────────────────────────────────────

    @property
    def kind(self) -> str:
        """'core' / 'insole'。自動判別で接続前なら 'auto'"""
        return self.profile.kind

    @property
    def available_modes(self) -> tuple[DeviceMode, ...]:
        """
        このデバイスで使える取得モード（STREAMING_* / STEP_ANALYSIS / FIFO など）

        read_firmware_info() で読んだ FW のリリース日で絞る。FW を読んでいなければ絞らない。接続前は空。
        """
        return available_modes(self.kind, self.firmware)

    def on(self, event: str, callback: Callable[..., Any]) -> Callable[[], None]:
        """
        イベントを購読する。戻り値を呼ぶと購読をやめる

        センサー値: acc, converted_acc, gyro, converted_gyro, quat, pressure（INSOLE、ADC 値）,
            converted_pressure（INSOLE、[N]。read_pressure_calibrations() で読んだ係数を使う）
        パケット単位: sensor_values（SensorValuesPacket。そのパケットのサンプルを通知したあと）
        歩行解析: gait, stride, pronation, quat_distance
        その他: lost_data（引数は直前と今回のシリアル番号）, disconnect（引数なし）
        """
        if event not in self._listeners:
            raise ValueError(f"unknown event: {event!r} (choose from {', '.join(EVENTS)})")
        self._listeners[event].append(callback)
        return lambda: self.off(event, callback)

    def off(self, event: str, callback: Callable[..., Any]) -> None:
        listeners = self._listeners.get(event, [])
        if callback in listeners:
            listeners.remove(callback)

    def _emit(self, event: str, *args: Any) -> None:
        for callback in list(self._listeners[event]):
            callback(*args)

    def _log(self, message: str) -> None:
        if self.verbose:
            print(message)

    # ── 接続 ──────────────────────────────────────────────────

    async def scan(self, timeout: float = DEFAULT_SCAN_TIMEOUT_SEC,
                   all_devices: bool = False) -> list[ScanResult]:
        """
        周りの BLE デバイスをスキャンする

        Args:
            timeout: スキャン時間[s]
            all_devices: True なら ORPHE 以外のデバイスも返す
        """
        results = []
        for device, adv in (await self._discover(timeout)).values():
            kind = advertised_device_kind(device.name, adv)
            if not all_devices and not self._is_target(device.name, kind):
                continue
            manufacturer_data, _ = advertisement_fields(adv)
            advertisement = decode_insole_advertisement(manufacturer_data) if kind == 'insole' else None
            results.append(ScanResult(device.name, device.address, getattr(adv, 'rssi', None), kind, device,
                                      advertisement))
        return results

    def _is_target(self, name: str | None, kind: str | None) -> bool:
        """スキャン結果が、接続しようとしているプロファイルに合うか（名前か、ORPHE の service UUID で判定した種別）"""
        if kind is None:
            # ORPHE のデバイスでない（名前が合っても、アドバタイズから別のデバイスとわかったものを含む）
            return False
        if self._requested_profile.matches_name(name):
            return True
        requested = self._requested_profile.kind
        return requested == 'auto' or requested == kind

    async def connect(self, address: str | None = None,
                      timeout: float = DEFAULT_SCAN_TIMEOUT_SEC,
                      retries: int = DEFAULT_CONNECT_RETRIES) -> bool:
        """
        スキャンしてデバイスに接続する

        Args:
            address: 接続するデバイスのアドレス。省略するとプロファイルに合う最初に見つかったデバイスに接続する
                （CORE は CR-* か ORPHE の service UUID をアドバタイズするデバイス、INSOLE は INS*）
            timeout: スキャン時間[s]
            retries: 接続の途中で切れたとき（サービス探索中の切断・タイムアウト）に接続し直す回数
        Returns:
            接続できたら True。見つからない・接続し直しても切れるときは False
        """
        self._log(f"Scanning for {self._requested_profile.label} BLE device...[address specified: {address}]")
        target = None
        target_adv = None
        for device, adv in (await self._discover(timeout)).values():
            if address is not None:
                if device.address == address:
                    target, target_adv = device, adv
                    break
            elif self._is_target(device.name, advertised_device_kind(device.name, adv)):
                target, target_adv = device, adv
                break

        if target is None:
            self._log("Target device not found.")
            return False
        self._log(f"Found target device: {target.name}(name), {target.address}(address)")

        if isinstance(self._requested_profile, AutoProfile):
            self.profile = self._requested_profile.resolve(target.name)

        self.name = target.name
        self.address = target.address
        manufacturer_data, _ = advertisement_fields(target_adv)
        self.advertisement = (decode_insole_advertisement(manufacturer_data)
                              if self.profile.kind == 'insole' else None)
        self._connection_generation += 1
        self.pressure_calibrations = None
        self._last_command = None
        errors = _connection_errors()
        for attempt in range(retries + 1):
            self.client = self._client_factory(target)
            try:
                if await self._connect_client(self.client):
                    self._monitor_task = asyncio.create_task(self.monitor_connection(self.client))
                    return True
                self._log("Failed to connect to the device")
            except errors as error:
                self._log(f"Connection lost while connecting ({type(error).__name__}: {error})")
            await self._disconnect_quietly(self.client)
            if attempt < retries:
                self._log(f"Retrying to connect... ({attempt + 1}/{retries})")
        return False

    async def _connect_client(self, client: BleClient) -> bool:
        """接続して時刻を合わせる。接続できなければ False。時刻合わせで失敗したら切断して例外を投げ直す"""
        await client.connect()
        if not client.is_connected:
            return False
        self._log(f"Connected to the device ({self.profile.label})")
        if self.time_sync_samples > 0:
            try:
                self.time_sync = await self.sync_device_time(self.time_sync_samples)
            except BaseException:
                await self._disconnect_quietly(client)
                raise
        return True

    @staticmethod
    async def _disconnect_quietly(client: BleClient) -> None:
        try:
            await client.disconnect()
        except Exception:  # noqa: BLE001 (すでに切れているときの失敗は無視する)
            pass

    async def monitor_connection(self, client: BleClient) -> None:
        """接続状態を定期的に確認し、切れたら disconnect イベントを出す"""
        while True:
            await asyncio.sleep(self._monitor_interval_sec)
            if not client.is_connected:
                self._emit('disconnect')
                break

    def is_connected(self) -> bool:
        if self.client is None:
            return False
        return self.client.is_connected

    async def disconnect(self) -> None:
        await self._require_client().disconnect()

    def _require_client(self) -> BleClient:
        if self.client is None:
            raise RuntimeError("Not connected. Call connect() first.")
        return self.client

    def _require_kind(self, kind: str, operation: str) -> None:
        if self.profile.kind != kind:
            raise UnsupportedOperationError(
                f"{operation}() is only available for ORPHE {kind.upper()} (connected: {self.profile.kind})")

    def _resolved_profile(self) -> DeviceProfile:
        profile = self.profile
        if isinstance(profile, AutoProfile):
            raise RuntimeError("Device kind is not determined yet. Call connect() first.")  # noqa: TRY004
        return profile

    # ── device information ───────────────────────────────────

    async def read_device_information(self) -> Any:
        """
        device information を読む。読んだ値は self.device_information にも保存する

        書き込み直後は、デバイスが書いたコマンドをそのまま返すことがある。その値を設定とみなして
        書き戻すと設定が壊れるので、エコーでなくなるまで読み直す。

        Returns:
            CoreDeviceInformation / InsoleDeviceInformation
        Raises:
            DeviceInformationEchoError: 読み直しても書いたコマンドしか返らないとき
        """
        client = self._require_client()
        data = await client.read_gatt_char(CHARACTERISTIC_DEVICE_INFORMATION_UUID)
        for _ in range(ECHO_READ_RETRIES):
            if not self._is_command_echo(data):
                break
            await asyncio.sleep(ECHO_READ_INTERVAL_SEC)
            data = await client.read_gatt_char(CHARACTERISTIC_DEVICE_INFORMATION_UUID)
        else:
            if self._is_command_echo(data):
                raise DeviceInformationEchoError(
                    "Device information still returns the last written command. Try again later.")
        self._last_command = None
        self.device_information = self._resolved_profile().parse_device_information(data)
        return self.device_information

    def _is_command_echo(self, data: bytes | bytearray) -> bool:
        """読んだ device information が、直前に書いたコマンドのエコーか"""
        command = self._last_command
        return (command is not None and len(command) >= MIN_ECHO_COMMAND_LENGTH
                and bytes(data[:len(command)]) == command)

    async def print_device_information(self) -> None:
        """device information を読んで標準出力に表示する（デバッグ用）"""
        di = await self.read_device_information()
        for line in self._resolved_profile().describe_device_information(di):
            print(line)

    async def write_device_information(self, data: bytes | bytearray | None = None) -> None:
        """
        device information に書き込む

        書き込み直後に読み直すと正しい値が返らないため、プロファイルの write_wait_sec だけ待つ。

        Args:
            data: 書き込むバイト列。省略すると self.device_information の内容を書き込む
        """
        if data is None:
            if self.device_information is None:
                raise RuntimeError("Device information is not set, Please read device information first.")
            data = self._resolved_profile().build_range_write(self.device_information)
        await self._write(data)

    async def _write(self, data: bytes | bytearray) -> None:
        await self.write_command(data)
        await asyncio.sleep(self._resolved_profile().write_wait_sec)

    async def write_command(self, data: bytes | bytearray) -> None:
        """DEVICE_INFORMATION にコマンドを書き込む（待ちなし。FIFO のコマンドに使う）"""
        await self._require_client().write_gatt_char(CHARACTERISTIC_DEVICE_INFORMATION_UUID, data)
        self._last_command = bytes(data)

    def max_write_size(self) -> int | None:
        """
        DEVICE_INFORMATION に 1 回で書き込める長さ[byte]。bleak が分からなければ None

        DEVICE_INFORMATION は応答なし書き込みなので、MTU - 3 を超える書き込みは届かない（macOS は黙って捨てる）。
        """
        services = getattr(self.client, 'services', None)
        if services is None:
            return None
        try:
            characteristic = services.get_characteristic(CHARACTERISTIC_DEVICE_INFORMATION_UUID)
            return int(characteristic.max_write_without_response_size) if characteristic else None
        except Exception:  # noqa: BLE001 (bleak の版やバックエンドによって取れない)
            return None

    async def read_firmware_info(self) -> FirmwareInfo | None:
        """
        ファームウェア情報を読む。読んだ値は self.firmware にも保存する

        INSOLE では FW からハードウェア版（圧力センサーの配置）も判定し、self.hardware_revision に入れる。
        connect() は FW を読まないので、配置を使うときはこれを先に呼ぶ。

        Returns:
            FirmwareInfo。キャラクタリスティックが無い・形式が違う FW では None
        """
        client = self._require_client()
        try:
            data = await client.read_gatt_char(CHARACTERISTIC_FIRMWARE_NAME_UUID)
        except Exception:  # noqa: BLE001 (古い FW にはキャラクタリスティックが無い)
            data = b''
        self.firmware = decode_firmware_info(data)
        if self.kind == 'insole':
            self.hardware_revision = insole_hardware_revision(self.firmware)
            self._log(f"圧力配置: {self.hardware_revision}（FW {self.firmware.name if self.firmware else '不明'}）")
        return self.firmware

    @property
    def sensor_layout(self) -> tuple[PressureSensorPoint, ...] | None:
        """hardware_revision に合った圧力センサーの座標（右足基準）。read_firmware_info() 前と CORE では None"""
        return sensor_layout_for(self.hardware_revision) if self.hardware_revision else None

    @property
    def pressure_sensor_labels(self) -> tuple[PressureSensorLabel, ...] | None:
        """hardware_revision に合った ch1〜6 の呼び名。read_firmware_info() 前と CORE では None"""
        return pressure_sensor_labels_for(self.hardware_revision) if self.hardware_revision else None

    # ── 時刻 ─────────────────────────────────────────────────

    async def read_date_time(self) -> DeviceDateTime:
        """デバイスの時刻を読む（往復時間も返す）"""
        client = self._require_client()
        return await read_date_time(lambda: client.read_gatt_char(CHARACTERISTIC_DATE_TIME_UUID))

    async def write_date_time(self, date: datetime) -> None:
        """デバイスの時刻を書き込む"""
        await self._require_client().write_gatt_char(CHARACTERISTIC_DATE_TIME_UUID, encode_date_time(date))

    async def sync_device_time(self, samples: int = DEFAULT_TIME_SYNC_SAMPLES) -> SyncTimeResult:
        """
        デバイスの時計を PC の時刻に合わせる（connect() でも行う）

        時刻を samples 回読んで往復時間を測り、「PC 時刻 + 平均往復時間/2」を書き込む。
        """
        client = self._require_client()
        return await sync_device_time(
            lambda: client.read_gatt_char(CHARACTERISTIC_DATE_TIME_UUID),
            lambda data: client.write_gatt_char(CHARACTERISTIC_DATE_TIME_UUID, data),
            samples,
        )

    async def set_acc_range(self, acc_range: int) -> None:
        """加速度レンジを 2, 4, 8, 16[G] のいずれかに設定する"""
        index = acc_range_index(acc_range)
        di: DeviceInformation = await self.read_device_information()
        di.range.acc = index
        await self.write_device_information()

    async def set_gyro_range(self, gyro_range: int) -> None:
        """ジャイロレンジを 250, 500, 1000, 2000[deg/s] のいずれかに設定する"""
        index = gyro_range_index(gyro_range)
        di: DeviceInformation = await self.read_device_information()
        di.range.gyro = index
        await self.write_device_information()

    # ── CORE だけのコマンド ───────────────────────────────────

    async def set_led(self, is_on: int, pattern: int) -> None:
        """
        LED を点灯・消灯する（CORE）

        Args:
            is_on: 0 or 1
            pattern: 0-4
        """
        self._require_kind('core', 'set_led')
        await self._write(core_protocol.build_led_write(is_on, pattern))

    async def set_led_brightness(self, brightness: int) -> None:
        """
        LED の明るさを 0-255 で設定する（CORE）

        ほかの設定は読み直した値のまま書き込む。取付位置は 0xFF（FW 側の現在値を変えない）で送る。
        """
        self._require_kind('core', 'set_led_brightness')
        core_protocol.validate_led_brightness(brightness)
        di = await self.read_device_information()
        profile = self._resolved_profile()
        assert isinstance(profile, core_protocol.CoreProfile)
        await self._write(profile.build_led_brightness_write(di, brightness))

    async def set_lr(self, lr: int) -> None:
        """左右を 0 or 1 で設定する（CORE）。足背の取付も指定するなら set_mount_position()"""
        self._require_kind('core', 'set_lr')
        core_protocol.validate_lr(lr)
        di = await self.read_device_information()
        await self._write(core_protocol.build_device_information_write(di, lr=lr))

    async def reset_attitude(self) -> None:
        """姿勢（クォータニオンの計算）をリセットする（CORE）"""
        self._require_kind('core', 'reset_attitude')
        await self._write(core_protocol.build_reset_attitude_write())

    async def reset_analysis_logs(self) -> None:
        """デバイスの解析ログ（歩数など）をリセットする。手元の歩数（self.step_count）も 0 に戻す"""
        self._resolved_profile()
        self.step_count = StepCount()
        await self._write(core_protocol.build_reset_analysis_logs_write())

    # ── INSOLE だけのコマンド ─────────────────────────────────

    async def set_mount_position(self, mount_position: int) -> None:
        """
        取付位置を設定する

        Args:
            mount_position: 0..3。bit0 が左右（0 = 左 / 1 = 右）、bit1 が足底 / 足背
                （INSOLE: 0=足底・左、1=足底・右、2=足背・左、3=足背・右）
        """
        if self.profile.kind == 'core':
            core_protocol.validate_mount_position(mount_position)
            di = await self.read_device_information()
            await self._write(core_protocol.build_device_information_write(di, lr=mount_position))
            return
        self._require_kind('insole', 'set_mount_position')
        insole_protocol.validate_mount_position(mount_position)
        di = await self.read_device_information()
        di.mount_position = mount_position
        await self.write_device_information()

    async def set_data_streaming_mode(self, mode: int = 4) -> None:
        """
        データストリーミングモードを設定する（INSOLE）

        Args:
            mode: 1（quat・gyro・acc 200Hz）、3（gyro・acc・圧力 200Hz）、
                4（quat・gyro・acc・圧力 100Hz）
        """
        self._require_kind('insole', 'set_data_streaming_mode')
        await self._write(insole_protocol.build_streaming_mode_write(mode))
        self.streaming_mode = mode

    # ── notify ────────────────────────────────────────────────

    async def start_sensor_values_notification(self) -> None:
        """センサー値の通知を開始する。換算にレンジが要るので先に device information を読む"""
        await self.read_device_information()
        if self.RESET_SERIAL_NUMBER_ON_START:
            self.serial_number_prev = None
        await self._require_client().start_notify(
            CHARACTERISTIC_SENSOR_VALUES_UUID, self.sensor_values_notification_handler)
        self.sensor_values_notifying = True

    async def stop_sensor_values_notification(self) -> None:
        await self._require_client().stop_notify(CHARACTERISTIC_SENSOR_VALUES_UUID)
        self.sensor_values_notifying = False

    def set_notify_sink(self, sink: Callable[[bytes], None],
                        uuid: str = CHARACTERISTIC_SENSOR_VALUES_UUID) -> Callable[[], None]:
        """
        notify を横取りする。横取り中はそのキャラクタリスティックのイベント（acc や gait など）を出さない

        Args:
            sink: notify の値を受け取る関数
            uuid: 横取りするキャラクタリスティック（既定は SENSOR_VALUES。STEP_ANALYSIS も指定できる）
        Returns:
            横取りをやめる関数
        Raises:
            RuntimeError: ほかの処理が横取り中
        """
        if uuid in self._notify_sinks:
            raise RuntimeError(f"notify of {uuid} is already taken by another consumer")
        self._notify_sinks[uuid] = sink

        def remove() -> None:
            if self._notify_sinks.get(uuid) is sink:
                del self._notify_sinks[uuid]

        return remove

    async def start_step_analysis_notification(self) -> None:
        """歩行解析（STEP_ANALYSIS）の通知を開始する"""
        await self._require_client().start_notify(
            CHARACTERISTIC_STEP_ANALYSIS_UUID, self.step_analysis_notification_handler)

    async def stop_step_analysis_notification(self) -> None:
        await self._require_client().stop_notify(CHARACTERISTIC_STEP_ANALYSIS_UUID)

    async def sensor_values_notification_handler(self, sender: Any, data: bytearray) -> None:
        if is_pressure_calibration_packet(data):
            self._receive_pressure_calibration(data)
            return
        sink = self._notify_sinks.get(CHARACTERISTIC_SENSOR_VALUES_UUID)
        if sink is not None:
            sink(bytes(data))
            return
        self.handle_sensor_values(data)

    async def step_analysis_notification_handler(self, sender: Any, data: bytearray) -> None:
        sink = self._notify_sinks.get(CHARACTERISTIC_STEP_ANALYSIS_UUID)
        if sink is not None:
            sink(bytes(data))
            return
        self.handle_step_analysis(data)

    def handle_sensor_values(self, data: bytes | bytearray) -> None:
        """
        SENSOR_VALUES パケットを 1 つ処理する

        サンプルごとに acc, converted_acc, gyro, converted_gyro, pressure, quat の順で通知し、
        パケット全体を sensor_values で通知する。最後にシリアル番号が飛んでいれば lost_data を通知する。
        """
        if not self.is_connected() or isinstance(self.profile, AutoProfile) or self._mute_sensor_events:
            return
        packet = self.profile.parse_sensor_values(data, self.device_information.range)
        if packet is None:
            return

        for frame in packet.frames:
            self._emit('acc', frame.acc)
            self._emit('converted_acc', frame.converted_acc)
            self._emit('gyro', frame.gyro)
            self._emit('converted_gyro', frame.converted_gyro)
            if frame.pressure is not None:
                self._emit('pressure', frame.pressure)
                if self._listeners['converted_pressure']:
                    self._emit('converted_pressure', self.convert_pressure(frame.pressure))
            if frame.quat is not None:
                self._emit('quat', frame.quat)
        self._emit('sensor_values', packet)

        if packet.header in self.profile.lost_data_headers and packet.serial_number is not None:
            # serial は u16 なので、65535 → 0 の周回をまたいでも差を 65536 を法として測る。
            # 通知を始めて最初のパケットは比べる相手がいないので欠損とみなさない
            prev = self.serial_number_prev
            if prev is not None and (packet.serial_number - prev) % 65536 > 1:
                self._emit('lost_data', prev, packet.serial_number)
            self.serial_number_prev = packet.serial_number

    # ── 圧力の校正係数（INSOLE） ─────────────────────────────

    async def read_pressure_calibrations(self, timeout_sec: float = 1.0,
                                         retries: int = 3) -> list[PressureCalibration | None] | None:
        """
        INSOLE の個体別圧力校正係数を 6ch ぶん読み、self.pressure_calibrations に保存する（INSOLE）

        FW が圧力を含む streaming mode（3 / 4）のときだけ応答するので、それ以外なら読む間だけ 4 にする。
        応答が無い ch と、FW に値が書かれていない ch は None（その ch は既定式で換算する）。
        読み終わるまで self.pressure_calibrations は前の値のまま。同時に呼ぶと 1 回の読み取りを共有する。
        INSOLE 以外で呼んだとき以外は例外を出さない。

        Returns:
            ch ごとの係数。FW が非対応（リリース日 20260428 より前）・FW 情報が読めない・
            1ch も応答が無い・途中で失敗したときは None
        """
        self._require_kind('insole', 'read_pressure_calibrations')
        if self._calibration_task is None or self._calibration_task.done():
            self._calibration_task = asyncio.ensure_future(
                self._refetch_pressure_calibrations(timeout_sec, retries))
        return await asyncio.shield(self._calibration_task)

    async def _refetch_pressure_calibrations(self, timeout_sec: float,
                                             retries: int) -> list[PressureCalibration | None] | None:
        generation = self._connection_generation
        try:
            calibrations = await self._fetch_pressure_calibrations(timeout_sec, retries)
        except Exception as exc:  # noqa: BLE001 — 取れなければ既定式で換算する
            logger.warning("圧力校正: 取得に失敗しました。既定式で換算します: %s", exc)
            calibrations = None
        # 取得中に接続し直した（別の接続になった）なら、古い結果で上書きしない
        if generation != self._connection_generation:
            return self.pressure_calibrations
        self.pressure_calibrations = calibrations
        return calibrations

    async def _fetch_pressure_calibrations(self, timeout_sec: float,
                                           retries: int) -> list[PressureCalibration | None] | None:
        if not self.is_connected():
            logger.info("圧力校正: 未接続のため読みません。既定式で換算します")
            return None
        firmware = self.firmware or await self.read_firmware_info()
        if not supports_pressure_calibration(firmware):
            return None

        previous_mode = self.streaming_mode
        if previous_mode not in (3, 4):
            await self.set_data_streaming_mode(4)
        started_notify = not self.sensor_values_notifying
        if started_notify:
            self._mute_sensor_events = True
            await self.start_sensor_values_notification()
        try:
            calibrations: list[PressureCalibration | None] = []
            calibrated = placeholder = missing = 0
            for sensor_index in range(PRESSURE_SENSOR_COUNT):
                received = None
                for _ in range(retries):
                    received = await self._request_pressure_calibration(sensor_index, timeout_sec)
                    if received is not None:
                        break
                if received is None:
                    missing += 1
                    logger.info("圧力校正 ch%d: 応答なし（%d 回）。既定式で換算", sensor_index, retries)
                    calibrations.append(None)
                elif received.is_placeholder:
                    placeholder += 1
                    logger.info("圧力校正 ch%d: 未書込（func 0・係数すべて 1.0）。既定式で換算", sensor_index)
                    calibrations.append(None)
                else:
                    calibrated += 1
                    logger.info("圧力校正 ch%d: 個体別係数 %s", sensor_index, received)
                    calibrations.append(received)
            logger.info("圧力校正: 個体別係数 %dch / 未書込 %dch / 応答なし %dch", calibrated, placeholder, missing)
        finally:
            if started_notify:
                await self.stop_sensor_values_notification()
                self._mute_sensor_events = False
            if previous_mode is not None and previous_mode not in (3, 4):
                await self.set_data_streaming_mode(previous_mode)
        # 1ch も応答がなければ非対応・切断とみなす
        return None if missing == PRESSURE_SENSOR_COUNT else calibrations

    async def _request_pressure_calibration(self, sensor_index: int, timeout_sec: float) -> PressureCalibration | None:
        future: asyncio.Future[PressureCalibration] = asyncio.get_running_loop().create_future()
        self._pending_calibrations[sensor_index] = future
        try:
            await self.write_command(encode_pressure_calibration_request(sensor_index))
            return await asyncio.wait_for(future, timeout_sec)
        except asyncio.TimeoutError:
            return None
        except Exception as exc:  # noqa: BLE001 — 書けなかった ch は無応答と同じ扱い
            logger.debug("圧力校正 ch%d: 要求を書けませんでした: %s", sensor_index, exc)
            return None
        finally:
            if self._pending_calibrations.get(sensor_index) is future:
                del self._pending_calibrations[sensor_index]

    def _receive_pressure_calibration(self, data: bytes | bytearray) -> None:
        decoded = decode_pressure_calibration(data)
        if decoded is None:
            return
        sensor_index, calibration = decoded
        future = self._pending_calibrations.get(sensor_index)
        if future is not None and not future.done():
            future.set_result(calibration)

    def convert_pressure(self, pressure: PressureData) -> PressureData:
        """
        圧力の ADC 値を [N] にした PressureData を返す

        read_pressure_calibrations() で読んだ係数がある ch はそれを使い、無い ch は全 ch 共通の既定式
        （ADC 生値 x で 2.77942·exp(0.00235·x) + 4.14411、x ≤ 240 は 0）で換算する。
        """
        calibrations = self.pressure_calibrations
        converted = PressureData()
        converted.values = [pressure_to_newton(raw, calibrations[i] if calibrations else None, i)
                            for i, raw in enumerate(pressure.values)]
        converted.timestamp = pressure.timestamp
        converted.serial_number = pressure.serial_number
        converted.packet_number = pressure.packet_number
        return converted

    def handle_step_analysis(self, data: bytes | bytearray) -> None:
        """
        STEP_ANALYSIS パケットを 1 つ処理する

        INSOLE の FW 20260924 以降が送る 1 歩ぶんをまとめたパケット（先頭 59）はサブヘッダを持たず、
        gait / stride / pronation イベントの形にならないので無視する（InsoleGait で受け取る）。
        """
        if self.kind == 'insole' and len(data) > 0 and data[0] == GAIT_MERGED_PACKET_HEADER:
            return
        result = parse_step_analysis(data, self.step_count)
        if result is not None:
            self._emit(*result)
