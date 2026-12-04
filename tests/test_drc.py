import math
import unittest
from types import SimpleNamespace

from src.router3d.drc.drcmanager import DrcManager


def make_manager(blockages=None, layers=None):
    die_area = ((0, 0), (20, 10))
    cirdb = SimpleNamespace(
        schematic=SimpleNamespace(
            settings=SimpleNamespace(die_area=die_area)
        ),
        initBlk=blockages or {},
        dbNets={},
    )
    dr_config = SimpleNamespace(grid_resolution=2, bend_radius=5)
    if layers is not None:
        dr_config.layers = layers
    config = SimpleNamespace(dr=dr_config)
    return DrcManager(cirdb, config)


class TestDrcManager(unittest.TestCase):
    def test_initializes_bitmap_from_die_area_and_config(self):
        manager = make_manager()

        self.assertEqual((manager.width, manager.height), (10, 5))
        self.assertEqual(manager.radius, 3)
        self.assertEqual(manager.port_length, 8)
        self.assertEqual(manager.bitMap_width, 10)
        self.assertEqual(manager.bitMap_height, 5)
        self.assertIs(manager.bitMap, manager._bitmap)

    def test_initDRC_marks_database_blockages(self):
        blockage = SimpleNamespace(bbox=(4, 4, 6, 6), instanceName="block-1")
        manager = make_manager({"block-1": blockage})

        manager.initDRC()

        self.assertEqual(manager.bitMap[1, 1].type, "blk")
        self.assertEqual(manager.bitMap[1, 1].blkID, "block-1")
        self.assertEqual(manager.bitMap[0, 0].type, "empty")

    def test_initBitmap_marks_database_blockages(self):
        blockage = SimpleNamespace(bbox=(4, 4, 6, 6), instanceName="block-1")
        manager = make_manager({"block-1": blockage})

        manager.initBitmap()

        self.assertEqual(manager.bitMap[1, 1].blkID, "block-1")

    def test_initPorts_spreads_a_single_connected_port(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        manager.port_length = 3
        port = SimpleNamespace(
            netName="net-1",
            orientation=0,
            center=(4, 4),
            pin_layer=[2, 0],
            port_grids=[],
        )
        net = SimpleNamespace(
            NetPort1=port,
            NetPort2=SimpleNamespace(instanceName="other", orientation=0),
            groups=[],
            reverse=False,
        )

        class Instance:
            port_0 = [object()]

            def get_ports_list(self, orientation):
                return [port] if orientation == 0 else []

        manager._cirdb.initBlk = {"instance": object()}
        manager._cirdb._inst_blks = {
            "instance": Instance(),
            "other": SimpleNamespace(port_0=[object()]),
        }
        manager._cirdb._group_Nets = {}
        manager._cirdb.dbNets = {"net-1": net}

        manager.initPorts()

        self.assertEqual(port.port_grids, [(2, 2), (3, 2), (4, 2)])
        self.assertTrue(net.reverse)
        self.assertEqual(net.groups, ["instance_0_layer1"])
        self.assertEqual(
            manager._cirdb._group_Nets["instance_0_layer1"]["nets"], {"net-1": None}
        )
        for grid in port.port_grids:
            self.assertEqual(manager.bitMap[grid[0], grid[1], 1].type, "port")
            self.assertEqual(manager.bitMap[grid[0], grid[1], 0].type, "empty")
        self.assertEqual(port.routing_layer, 1)

    def test_initBitmapPorts_marks_each_net_endpoint_on_its_routing_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        port1 = SimpleNamespace(
            port=SimpleNamespace(orientation=0, center=(0, 4)),
            pin_layer=[1, 0],
            port_grids=[],
        )
        port2 = SimpleNamespace(
            port=SimpleNamespace(orientation=180, center=(18, 4)),
            pin_layer=[2, 0],
            port_grids=[],
        )
        manager._cirdb.dbNets = {
            "net-1": SimpleNamespace(NetPort1=port1, NetPort2=port2)
        }

        manager.initBitmapPorts()

        self.assertEqual(port1.routing_layer, 0)
        self.assertEqual(port2.routing_layer, 1)
        self.assertEqual(
            port1.port_grids, [(0, 2), (1, 2), (2, 2), (3, 2), (4, 2)]
        )
        self.assertEqual(
            port2.port_grids, [(9, 2), (8, 2), (7, 2), (6, 2), (5, 2)]
        )
        for x, y in port1.port_grids:
            self.assertEqual(manager.bitMap[x, y, 0].type, "port")
            self.assertEqual(manager.bitMap[x, y, 1].type, "empty")
        for x, y in port2.port_grids:
            self.assertEqual(manager.bitMap[x, y, 1].type, "port")
            self.assertEqual(manager.bitMap[x, y, 0].type, "empty")

    def test_bitmap_allocates_for_every_configured_routing_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
                2: {"gds_layer": [4, 0]},
            }
        )

        self.assertEqual(manager.bitMap.shape[2], 3)

    def test_initPorts_separates_ports_from_different_routing_layers(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        manager.port_length = 2
        ports = [
            SimpleNamespace(
                netName="net-0",
                orientation=0,
                center=(4, 4),
                pin_layer=[1, 0],
                port_grids=[],
            ),
            SimpleNamespace(
                netName="net-1",
                orientation=0,
                center=(8, 4),
                pin_layer=[2, 0],
                port_grids=[],
            ),
        ]
        nets = {}
        instances = {}
        for index, port in enumerate(ports):
            other_name = f"other-{index}"
            nets[port.netName] = SimpleNamespace(
                NetPort1=port,
                NetPort2=SimpleNamespace(
                    instanceName=other_name, orientation=0
                ),
                groups=[],
                reverse=False,
            )
            instances[other_name] = SimpleNamespace(port_0=[object()])
        manager._cirdb.dbNets = nets
        manager._cirdb._inst_blks = {
            **instances,
            "instance": SimpleNamespace(
                get_ports_list=lambda orientation: ports if orientation == 0 else []
            ),
        }
        manager._cirdb.initBlk = {"instance": object()}
        manager._cirdb._group_Nets = {}

        manager.initPorts()

        self.assertEqual(ports[0].routing_layer, 0)
        self.assertEqual(ports[1].routing_layer, 1)
        self.assertEqual(ports[0].port_grids, [(2, 2), (3, 2)])
        self.assertEqual(ports[1].port_grids, [(4, 2), (5, 2)])
        self.assertIn("instance_0", manager._cirdb._group_Nets)
        self.assertIn("instance_0_layer1", manager._cirdb._group_Nets)
        self.assertEqual(manager.bitMap[2, 2, 0].type, "port")
        self.assertEqual(manager.bitMap[4, 2, 1].type, "port")

    def test_spread_ports_rejects_an_unmapped_pin_layer(self):
        manager = make_manager()
        port = SimpleNamespace(pin_layer=[3, 0])

        with self.assertRaisesRegex(ValueError, "unconfigured GDS layer"):
            manager.spread_ports("instance", [port])

    def test_spread_ports_accepts_an_empty_port_list(self):
        manager = make_manager()

        manager.spread_ports("instance", [])

        self.assertEqual(manager.bitMap[1, 1].type, "empty")

    def test_updateBitmap_marks_each_waveguide_category(self):
        manager = make_manager()
        net = SimpleNamespace(rwguide=set())
        manager._cirdb.dbNets = {"net-1": net}
        rectangles = (
            [(1, 1)],
            [(2, 1)],
            [(3, 1)],
            [(4, 1)],
            [(5, 1)],
        )

        manager.updateBitmap(rectangles, "net-1")

        self.assertEqual(
            [manager.bitMap[x, 1].type for x in range(1, 6)],
            [1, 90, 180, 45, 135],
        )
        self.assertEqual(net.rwguide, {(x, 1, 0) for x in range(1, 6)})

    def test_updateBitmap_records_waveguides_on_the_requested_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        net = SimpleNamespace(rwguide=set())
        manager._cirdb.dbNets = {"net-1": net}
        rectangles = ([(3, 2)], [], [], [], [])

        manager.updateBitmap(rectangles, "net-1", routing_layer=1)

        self.assertEqual(manager.bitMap[3, 2, 0].type, "empty")
        self.assertEqual(manager.bitMap[3, 2, 1].type, 1)
        self.assertEqual(net.rwguide, {(3, 2, 1)})

    def test_updateBitmap_accepts_rectangles_grouped_by_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        net = SimpleNamespace(rwguide=set())
        manager._cirdb.dbNets = {"net-1": net}
        layer_rectangles = {
            0: ([], [(3, 2)], [], [], []),
            1: ([(3, 2)], [], [], [], []),
        }

        manager.updateBitmap(layer_rectangles, "net-1")

        self.assertEqual(manager.bitMap[3, 2, 0].type, 90)
        self.assertEqual(manager.bitMap[3, 2, 1].type, 1)
        self.assertEqual(net.rwguide, {(3, 2, 0), (3, 2, 1)})

    def test_crossing_check_converts_grid_length_to_physical_length(self):
        manager = make_manager()

        class Net:
            def crossing_check(self, other_net, straight_length):
                return other_net, straight_length

        host_net = Net()
        slave_net = object()

        self.assertEqual(
            manager.crossing_check(host_net, slave_net, 3),
            (slave_net, 6),
        )
        result = manager.crossing_check(host_net, slave_net, 3, manhattan=False)
        self.assertIs(result[0], slave_net)
        self.assertAlmostEqual(result[1], 6 * math.sqrt(2))

    def test_bViolateDRC_allows_empty_steps_and_rejects_blockages(self):
        manager = make_manager()
        step = (1, 0, 0, "straight_0")
        node = SimpleNamespace(
            pos=(1, 1, 0, 0), _crossing_budget=0, straightCount=0
        )

        self.assertEqual(
            manager.bViolateDRC(node, step, True, "net-1", False),
            (False, None),
        )

        manager.bitMap[2, 1].update("blk", "block-1")

        self.assertEqual(
            manager.bViolateDRC(node, step, True, "net-1", False),
            (True, None, "blk", {"block-1"}),
        )

    def test_bViolateDRC_orig_checks_the_next_bitmap_cell(self):
        manager = make_manager()
        step = (1, 0, 0, "straight_0")
        node = SimpleNamespace(
            pos=(1, 1, 0), _crossing_budget=0, straightCount=0
        )

        self.assertEqual(
            manager.bViolateDRC_orig(node, step, True, "net-1", False),
            (False, None),
        )

        manager.bitMap[2, 1].update("blk", "block-1")

        self.assertEqual(
            manager.bViolateDRC_orig(node, step, True, "net-1", False),
            (True, None, "blk", {"block-1"}),
        )

    def test_drc_checks_blockages_on_the_current_layer(self):
        manager = make_manager()
        manager.bitMap[2, 1, 1].update("blk", "upper-layer-block")
        step = (1, 0, 0, "straight_0")

        lower_layer_node = SimpleNamespace(
            pos=(1, 1, 0, 0), _crossing_budget=0, straightCount=0
        )
        upper_layer_node = SimpleNamespace(
            pos=(1, 1, 0, 1), _crossing_budget=0, straightCount=0
        )

        self.assertEqual(
            manager.bViolateDRC(
                lower_layer_node, step, True, "net-1", False
            ),
            (False, None),
        )
        self.assertEqual(
            manager.bViolateDRC(
                upper_layer_node, step, True, "net-1", False
            ),
            (True, None, "blk", {"upper-layer-block"}),
        )

    def test_checkSpacing_counts_obstacles_for_axis_families(self):
        cases = (
            (0, (5, 3)),
            (90, (6, 2)),
            (45, (6, 1)),
            (135, (6, 3)),
        )

        for orientation, occupied_grid in cases:
            with self.subTest(orientation=orientation):
                manager = make_manager()
                manager.bitMap[occupied_grid].update("blk", "block-1")
                neighbor = SimpleNamespace(pos=(5, 2, orientation))

                self.assertEqual(manager.checkSpacing(neighbor, 1), 1)

    def test_checkSpacing_ignores_waveguides_in_the_same_group(self):
        manager = make_manager()
        manager.bitMap[5, 3].update("waveguide", "net-1", 90)
        neighbor = SimpleNamespace(pos=(5, 2, 0))

        self.assertEqual(manager.checkSpacing(neighbor, 1, {"net-1": None}), 0)
        self.assertEqual(manager.checkSpacing(neighbor, 1), 1)

    def test_checkSpacing_only_counts_obstacles_on_the_neighbors_layer(self):
        manager = make_manager()
        manager.bitMap[5, 3, 1].update("blk", "upper-layer-block")
        lower_layer_neighbor = SimpleNamespace(pos=(5, 2, 0, 0))
        upper_layer_neighbor = SimpleNamespace(pos=(5, 2, 0, 1))

        self.assertEqual(manager.checkSpacing(lower_layer_neighbor, 1), 0)
        self.assertEqual(manager.checkSpacing(upper_layer_neighbor, 1), 1)

    def test_checkBitmap_reports_empty_and_occupied_neighborhoods(self):
        manager = make_manager()

        self.assertEqual(manager.checkBitmap((5, 2)), [False])

        occupied = manager.bitMap[6, 2]
        occupied.update("blk", "block-1")
        result = manager.checkBitmap((5, 2))

        self.assertTrue(result[0])
        self.assertIs(result[1], occupied)

    def test_checkBitmap_ori_checks_all_supported_orientations(self):
        for orientation in (0, 45, 90, 135, 180, 225, 270, 315):
            with self.subTest(orientation=orientation):
                manager = make_manager()
                manager.bitMap[5, 2].update("blk", "block-1")

                result = manager.checkBitmap_ori((5, 2, orientation))

                self.assertTrue(result[0])
                self.assertEqual(tuple(result[1:]), ("blk", "block-1"))

    def test_checkSingleNode_reports_occupancy_and_layer(self):
        manager = make_manager()

        self.assertEqual(manager.checkSingleNode((1, 1)), (False, "empty", None))

        manager.bitMap[1, 1, 0].update("waveguide", "net-1", 90)
        manager.bitMap[1, 1, 1].update("blk", "upper-block")
        manager.bitMap[2, 1, 1].update("port", "net-2")

        self.assertEqual(
            manager.checkSingleNode((1, 1, 0, 0)),
            (True, 90, "net-1"),
        )
        self.assertEqual(
            manager.checkSingleNode((1, 1, 0, 1)),
            (True, "blk", "upper-block"),
        )
        self.assertEqual(
            manager.checkSingleNode((2, 1, 0, 1)),
            (True, "port", "net-2"),
        )

    def test_checkTaperClearance_rejects_obstacles_on_either_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        self.assertTrue(
            manager.checkTaperClearance((2, 2), (6, 2), 2, (0, 1), "net-1")
        )

        for blocked_layer in (0, 1):
            with self.subTest(blocked_layer=blocked_layer):
                manager = make_manager(
                    layers={
                        0: {"gds_layer": [1, 0]},
                        1: {"gds_layer": [2, 0]},
                    }
                )
                manager.bitMap[4, 2, blocked_layer].update("blk", "block-1")

                self.assertFalse(
                    manager.checkTaperClearance(
                        (2, 2), (6, 2), 2, (0, 1), "net-1"
                    )
                )

    def test_componentDRC_ignores_its_own_blockage_and_port(self):
        rectangles = ([(2, 2)], [], [], [], [])

        blockage_manager = make_manager()
        blockage_manager.bitMap[2, 2].update("blk", "instance-1")
        self.assertFalse(
            blockage_manager.componentDRC(rectangles, "instance-1", "net-1")
        )

        port_manager = make_manager()
        port_manager.bitMap[2, 2].update("port", "net-1")
        self.assertFalse(port_manager.componentDRC(rectangles, "instance-1", "net-1"))
        self.assertTrue(port_manager.componentDRC(rectangles, "instance-1", "other-net"))

    def test_componentDRC_reports_foreign_blockage(self):
        manager = make_manager()
        manager.bitMap[2, 2].update("blk", "other-instance")

        self.assertTrue(
            manager.componentDRC(
                ([(2, 2)], [], [], [], []), "instance-1", "net-1"
            )
        )

    def test_componentDRC_checks_the_requested_layer(self):
        manager = make_manager(
            layers={
                0: {"gds_layer": [1, 0]},
                1: {"gds_layer": [2, 0]},
            }
        )
        rectangles = ([(2, 2)], [], [], [], [])
        manager.bitMap[2, 2, 1].update("blk", "other-instance")

        self.assertFalse(
            manager.componentDRC(
                rectangles, "instance-1", "net-1", routing_layer=0
            )
        )
        self.assertTrue(
            manager.componentDRC(
                rectangles, "instance-1", "net-1", routing_layer=1
            )
        )
        self.assertTrue(
            manager.componentDRC(
                {1: rectangles}, "instance-1", "net-1"
            )
        )


if __name__ == "__main__":
    unittest.main()
