"""装车 2 机械臂的只读监视设置，读取 DB200 当前坐标send 的四个 REAL。"""

import json
import os
import tempfile
from dataclasses import dataclass, replace
from ipaddress import IPv4Address
from pathlib import Path

from config import DATA_ROOT, S7_IP, S7_PORT, S7_RACK, S7_SLOT


AXIS_NAMES = ("X", "Y", "Z", "R")
SETTINGS_PATH = DATA_ROOT / "axis_monitor_settings.json"


def _int_in_range(value, low, high, field):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{field}应为 {low} 至 {high} 的整数")


@dataclass(frozen=True)
class AxisAddress:
    db: int
    offset: int
    data_type: str

    def __post_init__(self):
        _int_in_range(self.db, 1, 65535, "DB 编号")
        _int_in_range(self.offset, 0, 2097144, "字节偏移")
        if self.data_type not in ("DINT", "REAL", "LREAL"):
            raise ValueError("轴数据类型应为 DINT、REAL 或 LREAL")


@dataclass(frozen=True)
class AxisSettings:
    host: str
    port: int
    rack: int
    slot: int
    interval_ms: int
    axes: tuple[AxisAddress, ...]

    def __post_init__(self):
        if not isinstance(self.host, str):
            raise ValueError("PLC 地址应为 IPv4 地址")
        try:
            IPv4Address(self.host)
        except ValueError as exc:
            raise ValueError("PLC 地址应为有效的 IPv4 地址") from exc
        _int_in_range(self.port, 1, 65535, "端口")
        _int_in_range(self.rack, 0, 7, "机架号")
        _int_in_range(self.slot, 0, 31, "槽号")
        _int_in_range(self.interval_ms, 100, 60000, "刷新间隔（毫秒）")
        if (not isinstance(self.axes, tuple) or len(self.axes) != 4
                or not all(isinstance(item, AxisAddress) for item in self.axes)):
            raise ValueError("必须配置 X、Y、Z、R 四个轴的读取地址")


def default_axis_settings() -> AxisSettings:
    return AxisSettings(
        "10.11.207.100", 102, 0, 1, 200,
        tuple(AxisAddress(200, offset, "REAL") for offset in (320, 324, 328, 332)),
    )


def load_axis_settings(path: Path = SETTINGS_PATH) -> AxisSettings:
    try:
        text = path.read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        return replace(default_axis_settings(), host=S7_IP, port=int(S7_PORT),
                       rack=int(S7_RACK), slot=int(S7_SLOT))
    try:
        data = json.loads(text)
        items = [data["axes"][axis] for axis in AXIS_NAMES]
        axes = tuple(AxisAddress(item["db"], item["offset"], item["type"]) for item in items)
        settings = AxisSettings(data["ip"], data["port"], data["rack"], data["slot"], data["interval_ms"], axes)
        # Old settings files omitted a version. Upgrade only the original four-axis
        # mapping on the field PLC; an explicitly saved mapping remains authoritative.
        if "version" not in data and settings.host == "10.11.207.100":
            for kind in ("DINT", "REAL"):
                if axes == tuple(AxisAddress(18, offset, kind) for offset in (8, 12, 16, 20)):
                    return replace(settings, axes=default_axis_settings().axes)
        return settings
    except (ValueError, KeyError, TypeError) as exc:
        raise ValueError(f"轴坐标配置文件 {path.name} 无效（{exc}）") from exc


def save_axis_settings(settings: AxisSettings, path: Path = SETTINGS_PATH) -> None:
    data = {
        "version": 2,
        "ip": settings.host, "port": settings.port, "rack": settings.rack, "slot": settings.slot,
        "interval_ms": settings.interval_ms,
        "axes": {name: {"db": axis.db, "offset": axis.offset, "type": axis.data_type}
                 for name, axis in zip(AXIS_NAMES, settings.axes)},
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile("w", dir=path.parent, encoding="utf-8", delete=False) as stream:
            temp_path = Path(stream.name)
            json.dump(data, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        os.replace(temp_path, path)
    finally:
        if temp_path is not None:
            temp_path.unlink(missing_ok=True)
