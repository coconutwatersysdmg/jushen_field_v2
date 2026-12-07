"""Shared placement convention: front to rear, right before left, upright images."""


def pallet_number(value):
    if isinstance(value,bool):return None
    try:
        number=int(value)
        return number if number>0 and float(value)==number else None
    except (TypeError,ValueError,OverflowError):return None


def pallet_slot(number):
    number=pallet_number(number)
    if number is None:raise ValueError('托盘编号必须为正整数')
    return (number-1)//2,1 if number%2 else 0


def pallet_position(number):
    row,column=pallet_slot(number)
    return f"第 {row+1} 排 · {'右侧' if column else '左侧'}"


def monitoring_edge(number):
    """Edge facing the adjacent pallet, expressed in already-upright image pixels."""
    _,column=pallet_slot(number)
    return 'left' if column else 'right'
