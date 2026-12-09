"""Read-only OPC UA transport for the DB200 TIA layout."""

from __future__ import annotations

import math
from collections import defaultdict, deque

from asyncua import ua

from services.db200_layout import AREAS, DB_NAME, RADAR_SEND, RADAR_SYMBOL_ALIASES


_BROWSE_CLASSES = ua.NodeClass.Object | ua.NodeClass.Variable
_ROOT_HINT = "请用 JUSHEN_OPCUA_ROOT_NODEID 指定 DB200 根节点"
_UNAVAILABLE_NODE = (
    ua.uaerrors.BadUserAccessDenied, ua.uaerrors.BadNotReadable,
    ua.uaerrors.BadNodeIdUnknown, ua.uaerrors.BadNodeIdInvalid,
)
_AREA_READ_ERRORS = _UNAVAILABLE_NODE + (
    ValueError, ua.uaerrors.BadAttributeIdInvalid, ua.uaerrors.BadOutOfService,
    ua.uaerrors.BadDataUnavailable, ua.uaerrors.BadNoCommunication,
    ua.uaerrors.BadWaitingForInitialData, ua.uaerrors.BadNoData,
)
_UA_TYPES = {
    "Bool": ua.VariantType.Boolean,
    "Int": ua.VariantType.Int16,
    "DInt": ua.VariantType.Int32,
    "Real": ua.VariantType.Float,
}


def _key(name):
    # TIA exports and server browse names can differ in whitespace.
    return "".join((name or "").split())


async def _children(node):
    # asyncua 1.1.8's get_children_descriptions() discards BrowseResult.StatusCode.
    # Check every page so a denied root is distinguishable from an empty DB.
    request = ua.BrowseDescription(NodeId_=node.nodeid,
                                   ReferenceTypeId=ua.NodeId(ua.ObjectIds.HierarchicalReferences),
                                   NodeClassMask=_BROWSE_CLASSES,
                                   ResultMask=ua.BrowseResultMask.NodeClass | ua.BrowseResultMask.BrowseName)
    params = ua.BrowseParameters(NodesToBrowse=[request])
    params.View.Timestamp = ua.get_win_epoch()
    pages = await node.session.browse(params)
    refs = []
    while True:
        if len(pages) != 1:
            raise ValueError("OPC UA 浏览响应缺少节点结果")
        page = pages[0]
        page.StatusCode.check()
        refs.extend(ref for ref in page.References if not getattr(ref.NodeId, "ServerIndex", 0))
        if not page.ContinuationPoint:
            return refs
        pages = await node.session.browse_next(ua.BrowseNextParameters(
            ReleaseContinuationPoints=False, ContinuationPoints=[page.ContinuationPoint]
        ))


async def _find_root(client):
    queue = deque([(client.nodes.objects, 0, "")])
    seen = set()
    matches = set()
    while queue:
        node, depth, name = queue.popleft()
        if node.nodeid in seen:
            continue
        if len(seen) >= 180 or depth > 7:
            raise ValueError(f"DB200 自动浏览达到范围上限，{_ROOT_HINT}")
        seen.add(node.nodeid)
        try:
            children = await _children(node)
        except _UNAVAILABLE_NODE:
            if depth == 0:
                raise
            continue
        for ref in children:
            child_name = _key(ref.BrowseName.Name)
            if child_name == _key(DB_NAME):
                matches.add(ref.NodeId)
                if len(matches) > 1:
                    raise ValueError(f"发现多个同名 {DB_NAME}，{_ROOT_HINT}")
            elif (name != "DataBlocksGlobal" and ref.NodeClass == ua.NodeClass.Object
                  and ref.NodeId.NamespaceIndex != 0):
                # Global DB siblings cannot contain another global DB. Standard
                # server diagnostics and type trees do not contain PLC symbols.
                queue.append((client.get_node(ref.NodeId), depth + 1, child_name))
    if not matches:
        raise ValueError(f"未找到 {DB_NAME}，请检查 OPC UA 符号发布，{_ROOT_HINT}")
    return client.get_node(matches.pop())


async def _named_children(client, parent, names, *, variables_only=False, aliases=None):
    by_name = defaultdict(set)
    for ref in await _children(parent):
        if not variables_only or ref.NodeClass == ua.NodeClass.Variable:
            by_name[_key(ref.BrowseName.Name)].add(ref.NodeId)
    # A duplicated BrowseName across namespaces must not select a random field.
    members = {}
    for name in names:
        ids = set(by_name.get(_key(name), ()))
        for alias in (aliases or {}).get(name, ()):
            ids.update(by_name.get(_key(alias), ()))
        if len(ids) == 1:
            members[name] = client.get_node(next(iter(ids)))
    return members


async def resolve_nodes(client, root_id: str = "") -> dict:
    """Resolve hierarchical symbols freshly each session. Missing/ambiguous members stay absent."""
    root = client.get_node(root_id) if root_id else await _find_root(client)
    branches = await _named_children(client, root, AREAS)
    nodes = {}
    for area, parent in branches.items():
        try:
            nodes[area] = await _named_children(
                client, parent, (field.name for field in AREAS[area]), variables_only=True,
                aliases=RADAR_SYMBOL_ALIASES if area == RADAR_SEND else None,
            )
        except _UNAVAILABLE_NODE:
            # An inaccessible rev area must not prevent independent send areas.
            continue
    return nodes


async def _read_batch(client, items):
    try:
        values = await client.read_attributes(items)
    except (ua.uaerrors.BadTooManyOperations, ua.uaerrors.BadResponseTooLarge):
        if len(items) == 1:
            raise
        half = len(items) // 2
        first = await _read_batch(client, items[:half])
        second = await _read_batch(client, items[half:])
        return first + second
    if len(values) != len(items):
        raise ValueError(f"读取返回 {len(values)}/{len(items)} 个值")
    return values


def _scalar(data, plc_type):
    if data.StatusCode is None or not data.StatusCode.is_good():
        raise ValueError(data.StatusCode.name if data.StatusCode is not None else "缺少质量码")
    variant = data.Value
    if variant is None or variant.is_array or variant.VariantType != _UA_TYPES[plc_type]:
        actual = variant.VariantType.name if variant is not None else "Null"
        raise ValueError(f"需要 {plc_type} 标量，收到 {actual}")
    value = variant.Value
    if plc_type == "Bool" and type(value) is bool:
        return value
    if plc_type in ("Int", "DInt") and type(value) is int:
        bound = 32768 if plc_type == "Int" else 2147483648
        if -bound <= value < bound:
            return value
    if plc_type == "Real" and type(value) is float and math.isfinite(value):
        return value
    raise ValueError(f"{plc_type} 数值无效")


async def read_areas(client, nodes) -> tuple[dict, dict]:
    """Return complete, good-quality areas and a diagnostic for each rejected area."""
    readings, errors = {}, {}
    for area, fields in AREAS.items():
        members = nodes.get(area)
        if not members:
            errors[area] = "未找到唯一可读的结构及其成员"
            continue
        missing = [field.name for field in fields if field.name not in members]
        if missing:
            errors[area] = f"{len(missing)} 个字段缺失或重名：" + "、".join(missing[:4])
            continue
        try:
            samples = await _read_batch(client, [members[field.name] for field in fields])
            row = {}
            for field, sample in zip(fields, samples):
                try:
                    row[field.name] = _scalar(sample, field.plc_type)
                except ValueError as exc:
                    raise ValueError(f"{field.name}：{exc}") from exc
            readings[area] = row
        except _AREA_READ_ERRORS as exc:
            errors[area] = str(exc)
    return readings, errors
