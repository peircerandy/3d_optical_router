import math
import unittest
from types import SimpleNamespace

from src.router3d.drc.drcmanager import DrcManager


def make_manager(blockages=None):
    die_area = ((0, 0), (20, 10))
    cirdb = SimpleNamespace(
        schematic=SimpleNamespace(
            settings=SimpleNamespace(die_area=die_area)
        ),
        initBlk=blockages or {},
        dbNets={},
    )
    config = SimpleNamespace(
        dr=SimpleNamespace(grid_resolution=2, bend_radius=5)
    )
    return DrcManager(cirdb, config)


class TestDrcManager(unittest.TestCase):
    def test_initializes_bitmap_from_die_area_and_config(self):
        manager = make_manager()

        self.assertEqual((manager.width, manager.height), (10, 5))
        self.assertEqual(manager.radius, 3)
        self.assertEqual(manager.port_length, 8)
        self.assertEqual(manager.bitMap_width, 10)
        self.assertEqual(manager.bitMap_height, 5)

    def test_initDRC_marks_database_blockages(self):
        blockage = SimpleNamespace(bbox=(4, 4, 6, 6), instanceName="block-1")
        manager = make_manager({"block-1": blockage})

        manager.initDRC()

        self.assertEqual(manager.bitMap[1, 1].type, "blk")
        self.assertEqual(manager.bitMap[1, 1].blkID, "block-1")
        self.assertEqual(manager.bitMap[0, 0].type, "empty")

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

    def test_drc_checks_blockages_on_the_current_layer(self):
        manager = make_manager()
        manager.bitMap[2, 1, 1].update("blk", "upper-tier-block")
        step = (1, 0, 0, "straight_0")

        lower_tier_node = SimpleNamespace(
            pos=(1, 1, 0, 0), _crossing_budget=0, straightCount=0
        )
        upper_tier_node = SimpleNamespace(
            pos=(1, 1, 0, 1), _crossing_budget=0, straightCount=0
        )

        self.assertEqual(
            manager.bViolateDRC(
                lower_tier_node, step, True, "net-1", False
            ),
            (False, None),
        )
        self.assertEqual(
            manager.bViolateDRC(
                upper_tier_node, step, True, "net-1", False
            ),
            (True, None, "blk", {"upper-tier-block"}),
        )


if __name__ == "__main__":
    unittest.main()
