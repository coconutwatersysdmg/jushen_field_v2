"""DB200_东华大学 V2 的 TIA 符号、数据类型与字节.位偏移。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable


DB_NAME = "DB200_东华大学"


@dataclass(frozen=True)
class Field:
    name: str
    plc_type: str
    offset: str


def _flags(start_byte: int, *named_bits: str) -> tuple[Field, ...]:
    names = (*named_bits, *(f"Bool{i}" for i in range(len(named_bits), 16)))
    return tuple(
        Field(name, "Bool", f"{start_byte + i // 8}.{i % 8}")
        for i, name in enumerate(names)
    )


def _words(names: Iterable[str], plc_type: str, start_byte: int) -> tuple[Field, ...]:
    width = {"Int": 2, "DInt": 4, "Real": 4}[plc_type]
    return tuple(
        Field(name, plc_type, f"{start_byte + i * width}.0")
        for i, name in enumerate(names)
    )


def _reserved_ints(start_byte: int, count: int) -> tuple[Field, ...]:
    return _words((f"Int{i}" for i in range(count)), "Int", start_byte)


def _rev(start_byte: int) -> tuple[Field, ...]:
    return _flags(start_byte, "处理完毕标志") + _reserved_ints(start_byte + 2, 4)


POSE_FIELDS = tuple(f"{prefix}{axis}" for prefix in ("拍照位坐标", "拍照结果坐标") for axis in "XYZR")
RADAR_GEOMETRY_FIELDS = (
    "长度", "宽度", "高度", "偏转角度",
    "前车板长度", "前车板宽度", "前车板高度",
    "后车板长度", "后车板宽度", "后车板高度",
    *(f"坐标{axis}{i}" for i in range(1, 9) for axis in "XYZ"),
)
_RADAR_DINT_NAMES = (*RADAR_GEOMETRY_FIELDS, "人工补偿AxE1", "人工补偿AxE2", "人工补偿Ay")

# Preserve the raw columns of existing DB200 archives. The field installation
# assigned names to these previously reserved members without moving them.
RADAR_SEND = "雷达数据send"
RADAR_PHOTO_FLAG = "Bool8"      # DB200.DBX151.0
VEHICLE_END_FLAG = "Bool9"      # DB200.DBX151.1
RADAR_SERIAL_WORD = "Int0"      # DB200.DBW304, signed Int
RADAR_SYMBOL_ALIASES = {
    RADAR_PHOTO_FLAG: ("雷达拍照完成标志", "雷达拍照完毕标志"),
    VEHICLE_END_FLAG: ("整车完毕标志", "整车完成标志", "整车结束标志"),
    RADAR_SERIAL_WORD: ("雷达流水号",),
}

# 顺序对应 TIA 输出的四页 DB 布局，各结构内名称独立。
AREAS: dict[str, tuple[Field, ...]] = {
    "视觉引导叉取send": (
        *_flags(0, "开始处理标志"),
        *_words(POSE_FIELDS, "Real", 2),
        *_reserved_ints(34, 3),
    ),
    "视觉引导叉取rev": _rev(40),
    "视觉垂直度send": (
        *_flags(50, "开始处理标志"),
        *_words(("中心点_偏转0", "中心点_偏转1"), "Real", 52),
        *_reserved_ints(60, 15),
    ),
    "视觉垂直度rev": _rev(90),
    "视觉角点send": (
        *_flags(100, "开始处理标志"),
        Field("拍照位", "Int", "102.0"),
        *_words(POSE_FIELDS, "Real", 104),
        *_reserved_ints(136, 2),
    ),
    "视觉角点rev": _rev(140),
    "雷达数据send": (
        *_flags(150, "开始处理标志", "高低板车标志"),
        *_words(("有无垫木", "有前挡板"), "Int", 152),
        *_words(_RADAR_DINT_NAMES, "DInt", 156),
        *_reserved_ints(304, 3),
    ),
    "雷达数据rev": _rev(310),
}

TABLE_BY_AREA = {
    "视觉引导叉取send": "plc_db200_fork_send",
    "视觉引导叉取rev": "plc_db200_fork_rev",
    "视觉垂直度send": "plc_db200_verticality_send",
    "视觉垂直度rev": "plc_db200_verticality_rev",
    "视觉角点send": "plc_db200_corner_send",
    "视觉角点rev": "plc_db200_corner_rev",
    "雷达数据send": "plc_db200_radar_send",
    "雷达数据rev": "plc_db200_radar_rev",
}
