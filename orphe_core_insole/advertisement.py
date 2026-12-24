"""
ORPHE INSOLE のアドバタイズ（manufacturer data 0x0000）と、ORPHE の service UUID の判定

INSOLE はアドバタイズにバッテリー・取付位置・FW 版を載せているので、接続しなくても状態がわかる。
CORE は名前が CR-* でなくても ORPHE の service UUID を載せていれば ORPHE のデバイスとして見つけられる。
並びは JS SDK（ORPHE-CORE-INSOLE.js の protocol/advertisement）と同じ。
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from .uuids import SERVICE_ORPHE_INFORMATION_UUID

# INSOLE が状態を載せる manufacturer data の会社 ID
INSOLE_MANUFACTURER_ID = 0x0000
# 状態を読むのに必要な長さ
INSOLE_ADVERTISEMENT_MIN_LENGTH = 18


@dataclass(frozen=True)
class InsoleAdvertisement:
    """
    INSOLE のアドバタイズから読んだ状態

    Attributes:
        battery: バッテリー残量
        model_type: モデル種別
        mounting_position: 取付位置（bit0: 0 = 左 / 1 = 右）
        human_activity_recognition: 行動認識の結果
        version: FW バージョン（'major.minor.patch'）
    """

    battery: int
    model_type: int
    mounting_position: int
    human_activity_recognition: int
    version: str


def decode_insole_advertisement(manufacturer_data: Mapping[int, bytes | bytearray] | None
                                ) -> InsoleAdvertisement | None:
    """manufacturer data（会社 ID → バイト列）から INSOLE の状態を読む。INSOLE のデータでなければ None"""
    if not manufacturer_data:
        return None
    data = manufacturer_data.get(INSOLE_MANUFACTURER_ID)
    if data is None or len(data) < INSOLE_ADVERTISEMENT_MIN_LENGTH:
        return None
    return InsoleAdvertisement(
        battery=data[14],
        model_type=data[5],
        mounting_position=data[6],
        human_activity_recognition=data[7],
        version=f"{data[15]}.{data[16]}.{data[17]}",
    )


def advertises_orphe_service(service_uuids: Iterable[str] | None) -> bool:
    """アドバタイズの service UUID に ORPHE の information service が含まれるか"""
    return any(str(uuid).lower() == SERVICE_ORPHE_INFORMATION_UUID for uuid in service_uuids or ())


def advertises_other_device(manufacturer_data: Mapping[int, bytes | bytearray] | None,
                            service_uuids: Iterable[str] | None) -> bool:
    """
    アドバタイズから ORPHE 以外のデバイスとわかるか

    INSOLE の manufacturer data も ORPHE の service UUID も無く、代わりに別の service UUID か
    manufacturer data を載せているときに True。名前が INS で始まる別のデバイスを INSOLE と取り違えないために使う。
    macOS ではスキャンのたびに service UUID が載ったり載らなかったりするので、どちらか一方で判断する。
    どちらも無い（アドバタイズが読めない）ときは判断できないので False。
    """
    uuids = list(service_uuids or ())
    if advertises_orphe_service(uuids) or decode_insole_advertisement(manufacturer_data) is not None:
        return False
    return bool(uuids) or bool(manufacturer_data)


def advertisement_fields(adv: Any) -> tuple[Mapping[int, bytes] | None, list[str]]:
    """bleak の AdvertisementData から (manufacturer data, service UUID) を取り出す（無ければ空）"""
    manufacturer_data = getattr(adv, 'manufacturer_data', None)
    service_uuids = list(getattr(adv, 'service_uuids', None) or [])
    return manufacturer_data, service_uuids
