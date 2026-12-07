"""复用组会8 measurement.py 的货物配对与左右偏差规则，保持阈值与符号。"""

def pair_objects(items):
    goods = [i for i, item in enumerate(items) if item['class'] == 0]
    pallets = sorted([i for i, item in enumerate(items) if item['class'] == 2],
                     key=lambda i: items[i]['box'][1])
    pairs = []
    used = set()
    for pallet_index in pallets:
        pallet = items[pallet_index]['box']
        candidates = []
        for goods_index in goods:
            cargo = items[goods_index]['box']
            cargo_height = cargo[3] - cargo[1]
            pallet_height = pallet[3] - pallet[1]
            intersection = max(0, min(cargo[2], pallet[2]) - max(cargo[0], pallet[0]))
            fraction = intersection / max(1, min(cargo[2]-cargo[0], pallet[2]-pallet[0]))
            gap = pallet[1] - cargo[3]
            if ((cargo[1]+cargo[3])/2 >= (pallet[1]+pallet[3])/2
                    or fraction < .5 or abs(gap) > max(.18*cargo_height, pallet_height*1.2)):
                continue
            cost = abs(gap)/max(cargo_height, 1) + .1*(1-fraction)
            candidates.append((cost, goods_index))
        candidates.sort()
        if not candidates:
            pairs.append(dict(pallet=pallet_index, goods=None, reason='未找到该子托盘正上方且相邻的货物'))
            continue
        if len(candidates) > 1 and candidates[1][0]-candidates[0][0] < .03:
            pairs.append(dict(pallet=pallet_index, goods=None, reason='多个上方货物均可对应，配对有歧义'))
            continue
        goods_index = candidates[0][1]
        if goods_index in used:
            pairs.append(dict(pallet=pallet_index, goods=None, reason='同一货物被多个子托盘争用'))
            continue
        used.add(goods_index)
        pairs.append(dict(pallet=pallet_index, goods=goods_index, reason=None))
    return pairs

def coord(items, pair):
    pallet = items[pair['pallet']]['box']
    cargo = items[pair['goods']]['box']
    return dict(pallet_left_x=pallet[0], goods_left_x=cargo[0],
                pallet_right_x=pallet[2], goods_right_x=cargo[2],
                left_offset_px=pallet[0]-cargo[0],
                right_offset_px=cargo[2]-pallet[2])
