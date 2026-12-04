import unittest
from types import SimpleNamespace

from src.router3d.drc.bitmap import Bitmap, bitmapNode


class TestBitmap(unittest.TestCase):
    def test_Bitmap(self):
        die_size = ((0, 0), (100, 100))
        bitmap_test = Bitmap(die_size=die_size)
        self.assertEqual(bitmap_test.layers, 2)
        self.assertEqual(bitmap_test.bitMap.shape[2], 2)

    def test_initMap_marks_blockage(self):
        bitmap = Bitmap(die_size=((0, 0), (10, 10)), layers=3)
        blockage = SimpleNamespace(bbox=(3, 3, 5, 5), instanceName="block-1")
        
        bitmap.initMap([blockage])

        self.assertEqual(bitmap[2, 2].type, "blk")
        self.assertEqual(bitmap[6, 6].blkID, "block-1")
        for layer in range(bitmap.layers):
            self.assertEqual(bitmap[2, 2, layer].type, "blk")
        self.assertEqual(bitmap[1, 1].type, "empty")

    def test_initPorts_marks_and_records_port_grids(self):
        bitmap = Bitmap(die_size=((0, 0), (20, 20)))
        port1 = SimpleNamespace(
            port=SimpleNamespace(orientation=0.0, center=(5, 5)),
            port_grids=[],
        )
        port2 = SimpleNamespace(
            port=SimpleNamespace(orientation=180.0, center=(12, 12)),
            port_grids=[],
        )
        net = SimpleNamespace(NetPort1=port1, NetPort2=port2)

        bitmap.initPorts({"net-1": net}, port_length=3)

        self.assertEqual(port1.port_grids, [(5, 5), (6, 5), (7, 5)])
        self.assertEqual(port2.port_grids, [(12, 12), (11, 12), (10, 12)])
        for x, y in port1.port_grids + port2.port_grids:
            self.assertEqual(bitmap[x, y].type, "port")

    def test_getitem_reads_default_and_explicit_layers(self):
        bitmap = Bitmap(die_size=((0, 0), (5, 5)), layers=2)

        self.assertEqual(bitmap[1, 2].type, "empty")
        self.assertEqual(bitmap[1, 2, 1].type, "empty")

    def test_setitem_writes_default_layer(self):
        bitmap = Bitmap(die_size=((0, 0), (5, 5)))
        value = object()

        bitmap[1, 2] = value

        self.assertIs(bitmap[1, 2], value)

    def test_setitem_writes_explicit_layer(self):
        bitmap = Bitmap(die_size=((0, 0), (5, 5)), layers=2)
        value = object()

        bitmap[1, 2, 1] = value

        self.assertIs(bitmap[1, 2, 1], value)

    def test_bitMap_returns_self_and_exposes_shape(self):
        bitmap = Bitmap(die_size=((0, 0), (5, 5)), layers=2)

        self.assertIs(bitmap.bitMap, bitmap)
        self.assertEqual(bitmap.bitMap.shape, (5, 5, 2))

    def test_chained_2d_indexing_defaults_to_layer_zero(self):
        bitmap = Bitmap(die_size=((0, 0), (5, 5)), layers=2)

        bitmap.bitMap[1][2].update("blk", "inst-0")

        self.assertEqual(bitmap[1, 2, 0].type, "blk")
        self.assertEqual(bitmap[1, 2, 0].blkID, "inst-0")
        self.assertEqual(bitmap[1, 2, 1].type, "empty")

        replacement = bitmapNode()
        bitmap.bitMap[3][4] = replacement
        self.assertIs(bitmap[3, 4, 0], replacement)
        self.assertIsNot(bitmap[3, 4, 1], replacement)

    def test_update_changes_node_type_and_tracks_waveguides(self):
        node = bitmapNode()

        node.update("waveguide", id="net-1", wgtype=90)

        self.assertEqual(node.type, 90)
        self.assertEqual(node.netID, ["net-1"])
        self.assertEqual(node._wgtype, {"net-1": 90})
        self.assertEqual(node.length, 1)

        node.update("waveguide", id="net-2", wgtype=180)

        self.assertEqual(node.type, "compound")
        self.assertEqual(node.netID, ["net-1", "net-2"])
        self.assertEqual(node._wgtype, {"net-1": 90, "net-2": 180})
        self.assertEqual(node.length, 2)

        node.update("empty")

        self.assertEqual(node.type, "empty")
        self.assertEqual(node.netID, [])
        self.assertEqual(node._wgtype, {})
        self.assertEqual(node.length, 0)


if __name__ == '__main__':
    unittest.main()