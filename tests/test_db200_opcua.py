"""DB200 transport checks using a loopback OPC UA server and read-only clients."""

import unittest
from unittest.mock import AsyncMock, patch

try:
    from asyncua import Client, Server, ua
except ImportError:  # 现场统一走 S7，OPC UA 仅为可选通道，未装依赖时跳过
    Client = Server = ua = None

from services.db200_layout import AREAS, DB_NAME, RADAR_SEND, RADAR_SYMBOL_ALIASES

try:
    from services.db200_opcua import read_areas, resolve_nodes
except ImportError:
    read_areas = resolve_nodes = None


@unittest.skipUnless(ua is not None, "未安装 asyncua（当前现场走 S7，跳过可选 OPC UA 测试）")
class Db200OpcUaTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_server_resolves_symbols_and_reads_complete_areas(self):
        server = Server()
        await server.init()
        server.set_endpoint("opc.tcp://127.0.0.1:0/db200")
        server.set_security_policy([ua.SecurityPolicyType.NoSecurity])
        server.set_identity_tokens([ua.AnonymousIdentityToken])
        ns = await server.register_namespace("urn:test:plc")
        data_ns = await server.register_namespace("urn:test:db200")
        parent = server.nodes.objects
        for name in ("DeviceSet", "PLC", "DataBlocksGlobal"):
            parent = await parent.add_object(ns, name)
        block = await parent.add_object(ns, DB_NAME)
        examples = {
            "Bool": (ua.VariantType.Boolean, False), "Int": (ua.VariantType.Int16, -12),
            "DInt": (ua.VariantType.Int32, -123456), "Real": (ua.VariantType.Float, 1.25),
        }
        for name, fields in AREAS.items():
            branch = await block.add_object(data_ns, name)
            for field in fields:
                vartype, value = examples[field.plc_type]
                symbol = (RADAR_SYMBOL_ALIASES.get(field.name, (field.name,))[0]
                          if name == RADAR_SEND else field.name)
                await branch.add_variable(data_ns, f" {symbol} ", value, vartype)

        async with server:
            async with Client(f"opc.tcp://127.0.0.1:{server.bserver.port}/db200") as client:
                nodes = await resolve_nodes(client)
                readings, errors = await read_areas(client, nodes)
                self.assertEqual(errors, {})
                self.assertEqual(set(readings), set(AREAS))
                for area, fields in AREAS.items():
                    self.assertEqual(readings[area], {
                        field.name: examples[field.plc_type][1] for field in fields
                    })

                # Per-node Browse status can be bad even when the service succeeds.
                restricted = await server.nodes.objects.add_object(ns, "受限目录")
                private_rev = await block.get_child([f"{data_ns}:视觉角点rev"])
                unavailable = {restricted.nodeid, private_rev.nodeid}
                real_browse = client.uaclient.browse

                async def selective_browse(params):
                    if params.NodesToBrowse[0].NodeId in unavailable:
                        return [ua.BrowseResult(StatusCode_=ua.StatusCode(ua.StatusCodes.BadUserAccessDenied))]
                    return await real_browse(params)

                with patch.object(client.uaclient, "browse", side_effect=selective_browse):
                    accessible = await resolve_nodes(client)
                    self.assertIn("视觉角点send", accessible)
                    self.assertNotIn("视觉角点rev", accessible)
                    unavailable.add(client.nodes.objects.nodeid)
                    with self.assertRaises(ua.uaerrors.BadUserAccessDenied):
                        await resolve_nodes(client)

                second = await parent.add_object(data_ns, DB_NAME)
                with self.assertRaisesRegex(ValueError, "多个"):
                    await resolve_nodes(client)
                self.assertEqual(await resolve_nodes(client, second.nodeid.to_string()), {})

                # A second normalized name in another namespace is ambiguous.
                rev = await block.get_child([f"{data_ns}:视觉角点rev"])
                await rev.add_variable(ns, "处理完毕标志", True, ua.VariantType.Boolean)
                explicit = await resolve_nodes(client, block.nodeid.to_string())
                readings, errors = await read_areas(client, explicit)
                self.assertIn("处理完毕标志", errors["视觉角点rev"])
                self.assertIn("视觉角点send", readings)
                self.assertNotIn("视觉角点rev", readings)

    async def test_quality_type_and_server_operation_limits(self):
        # Server lowers the maximum below one area's field count.
        areas = ["视觉角点rev", "雷达数据rev"]
        nodes = {area: {f.name: (area, f) for f in AREAS[area]} for area in areas}
        bad_area = areas[0]
        bad_field = "处理完毕标志"
        for invalid in (
            ua.DataValue(ua.Variant(False), ua.StatusCode(ua.StatusCodes.Uncertain)),
            ua.DataValue(ua.Variant(False), ua.StatusCode(ua.StatusCodes.BadNotReadable)),
            ua.DataValue(ua.Variant(0, ua.VariantType.Int32)),
            ua.DataValue(ua.Variant([True], ua.VariantType.Boolean)),
        ):
            async def read(items):
                if len(items) > 6:
                    raise ua.uaerrors.BadTooManyOperations
                result = []
                for area, field in items:
                    if area == bad_area and field.name == bad_field:
                        sample = invalid
                    elif field.plc_type == "Bool":
                        sample = ua.DataValue(ua.Variant(False, ua.VariantType.Boolean))
                    else:
                        sample = ua.DataValue(ua.Variant(-1, ua.VariantType.Int16))
                    result.append(sample)
                return result

            client = AsyncMock()
            client.read_attributes.side_effect = read
            with self.subTest(invalid=invalid):
                readings, errors = await read_areas(client, nodes)
                self.assertEqual(list(readings), [areas[1]])
                self.assertIn(bad_field, errors[bad_area])
                self.assertEqual(readings[areas[1]]["Int0"], -1)

    async def test_area_service_failure_and_session_loss(self):
        areas = ["视觉角点rev", "雷达数据rev"]
        nodes = {area: {f.name: f for f in AREAS[area]} for area in areas}
        good = [ua.DataValue(ua.Variant(False) if f.plc_type == "Bool"
                             else ua.Variant(1, ua.VariantType.Int16)) for f in AREAS[areas[1]]]
        client = AsyncMock()
        client.read_attributes.side_effect = [ua.uaerrors.BadDataUnavailable(), good]
        readings, errors = await read_areas(client, nodes)
        self.assertIn("BadDataUnavailable", errors[areas[0]])
        self.assertEqual(list(readings), [areas[1]])

        client.read_attributes.side_effect = ua.uaerrors.BadSessionClosed()
        with self.assertRaises(ua.uaerrors.BadSessionClosed):
            await read_areas(client, nodes)
