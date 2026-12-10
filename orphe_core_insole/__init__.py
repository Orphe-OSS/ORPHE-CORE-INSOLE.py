"""
orphe_core_insole — ORPHE CORE / ORPHE INSOLE を Python（bleak）で扱う SDK

    from orphe_core_insole import OrpheCoreInsole

    device = OrpheCoreInsole()   # CORE / INSOLE をデバイス名で自動判別
    device.on('converted_acc', lambda acc: acc.print())
    if await device.connect():
        await device.start_sensor_values_notification()

ORPHE-CORE.py / ORPHE-INSOLE.py の既存コードは orphe_core_insole.compat から import する。
"""

from .data import (
    AccData,
    GaitData,
    GyroData,
    PressureData,
    PronationData,
    QuatData,
    QuatDistanceData,
    Range,
    StepCount,
    StrideData,
)
from .device import EVENTS, OrpheCoreInsole, ScanResult, UnsupportedOperationError
from .fifo import FifoRecorder, FifoSample, FifoTiming
from .firmware import FirmwareInfo, InsoleHardwareRevision, insole_hardware_revision
from .pressure import (
    DEFAULT_PRESSURE_CALIBRATION,
    DEFAULT_PRESSURE_THRESHOLD_RAW,
    PRESSURE_SENSOR_LABELS_INSL1_0,
    PRESSURE_SENSOR_LABELS_INSL1_1,
    SENSOR_LAYOUT,
    SENSOR_LAYOUT_INSL1_0,
    SENSOR_LAYOUT_IMAGE_INSL1_0,
    SENSOR_LAYOUT_IMAGE_INSL1_1,
    SENSOR_LAYOUT_INSL1_1,
    PressureCalibration,
    PressureSensorLabel,
    PressureSensorPoint,
    default_pressure_to_newton,
    mirror_for_side,
    pressure_sensor_labels_for,
    pressure_to_newton,
    sensor_layout_for,
    sensor_layout_image_for,
)
from .gait import GaitMotionPacket, GaitRow, GaitStepPacket, InsoleGait
from .packets import SensorFrame, SensorValuesPacket, parse_step_analysis
from .profiles import (
    ACC_RANGES,
    GYRO_RANGES,
    AutoProfile,
    CoreDeviceInformation,
    CoreProfile,
    DeviceKind,
    DeviceProfile,
    InsoleDeviceInformation,
    InsoleProfile,
    auto_profile,
    core_profile,
    detect_device_kind,
    insole_profile,
)
from .time_sync import DeviceDateTime, SyncTimeResult
from .uuids import (
    CHARACTERISTIC_DATE_TIME_UUID,
    CHARACTERISTIC_DEVICE_INFORMATION_UUID,
    CHARACTERISTIC_SENSOR_VALUES_UUID,
    CHARACTERISTIC_STEP_ANALYSIS_UUID,
    SERVICE_ORPHE_INFORMATION_UUID,
    SERVICE_OTHER_UUID,
)

__version__ = '0.1.0'

__all__ = [
    'ACC_RANGES',
    'CHARACTERISTIC_DATE_TIME_UUID',
    'CHARACTERISTIC_DEVICE_INFORMATION_UUID',
    'CHARACTERISTIC_SENSOR_VALUES_UUID',
    'CHARACTERISTIC_STEP_ANALYSIS_UUID',
    'DEFAULT_PRESSURE_CALIBRATION',
    'DEFAULT_PRESSURE_THRESHOLD_RAW',
    'EVENTS',
    'GYRO_RANGES',
    'PRESSURE_SENSOR_LABELS_INSL1_0',
    'PRESSURE_SENSOR_LABELS_INSL1_1',
    'SENSOR_LAYOUT',
    'SENSOR_LAYOUT_INSL1_0',
    'SENSOR_LAYOUT_IMAGE_INSL1_0',
    'SENSOR_LAYOUT_IMAGE_INSL1_1',
    'SENSOR_LAYOUT_INSL1_1',
    'SERVICE_ORPHE_INFORMATION_UUID',
    'SERVICE_OTHER_UUID',
    'AccData',
    'AutoProfile',
    'CoreDeviceInformation',
    'CoreProfile',
    'DeviceDateTime',
    'DeviceKind',
    'DeviceProfile',
    'FifoRecorder',
    'FifoSample',
    'FifoTiming',
    'FirmwareInfo',
    'GaitData',
    'GaitMotionPacket',
    'GaitRow',
    'GaitStepPacket',
    'GyroData',
    'InsoleDeviceInformation',
    'InsoleGait',
    'InsoleHardwareRevision',
    'InsoleProfile',
    'OrpheCoreInsole',
    'PressureCalibration',
    'PressureData',
    'PressureSensorLabel',
    'PressureSensorPoint',
    'PronationData',
    'QuatData',
    'QuatDistanceData',
    'Range',
    'ScanResult',
    'SensorFrame',
    'SensorValuesPacket',
    'StepCount',
    'StrideData',
    'SyncTimeResult',
    'UnsupportedOperationError',
    'auto_profile',
    'core_profile',
    'default_pressure_to_newton',
    'detect_device_kind',
    'insole_hardware_revision',
    'insole_profile',
    'mirror_for_side',
    'parse_step_analysis',
    'pressure_sensor_labels_for',
    'pressure_to_newton',
    'sensor_layout_for',
    'sensor_layout_image_for',
]
