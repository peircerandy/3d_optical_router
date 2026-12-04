"""Focused tests for the router's 3D A* state and neighbor behavior."""

from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import gdsfactory as gf

src_path = str(Path(__file__).resolve().parents[1] / "src")
if src_path not in sys.path:
    sys.path.insert(0, src_path)

from router3d.routing.astarsearch import AstarSearch, GridAstarNode
from router3d.routing.drgridroute import DrGridRoute
from router3d.utils.route_bundle_sbend import route_bundle_sbend


def make_search():
    search = AstarSearch.__new__(AstarSearch)
    search.access_points = {(3, 4)}
    search.layers = {0: {}, 1: {}}
    search.transitions = {}
    search.nextSteps = {0: {0: []}, 1: {0: []}}
    search.endNode = GridAstarNode(pos=(3, 4, 180, 0))
    search.connect_th = 1
    search.routing_bound = ((0, 0), (10, 10))
    search.taper_steps = 2
    search.vAllNodesMap = {}
    search._bStrictDRC = True
    search._net = SimpleNamespace(netName="net-1")
    search.start_port = SimpleNamespace(orientation=0)
    search.end_port = SimpleNamespace(orientation=180)
    search._drcmgr = SimpleNamespace(checkTaperClearance=Mock(return_value=True))
    return search


class AStarSearchTests(unittest.TestCase):

    def test_grid_node_preserves_layer_and_supports_legacy_2d_position(self):
        node_3d = GridAstarNode(pos=(2, 5, 90, 1))
        node_2d = GridAstarNode(pos=(2, 5, 90))

        self.assertEqual(node_3d.pos, (2, 5, 90, 1))
        self.assertEqual(node_3d.layer, 1)
        self.assertEqual(node_2d.pos, (2, 5, 90, 0))
        self.assertEqual(node_2d.layer, 0)

    def test_connection_requires_same_layer_and_opposite_orientation(self):
        search = make_search()

        self.assertTrue(search.check_connection((3, 4, 0, 0), (8, 7, 180, 0)))
        self.assertFalse(search.check_connection((3, 4, 0, 0), (3, 4, 180, 1)))
        self.assertFalse(search.check_connection((3, 4, 0, 0), (3, 4, 90, 0)))

    def test_find_access_points_uses_each_port_routing_layer(self):
        search = AstarSearch.__new__(AstarSearch)
        search._config = SimpleNamespace(dr=SimpleNamespace(group=False))
        search._net = SimpleNamespace(
            NetPort1=SimpleNamespace(
                port_grids=[(1, 1)], orientation=0, routing_layer=1
            ),
            NetPort2=SimpleNamespace(
                port_grids=[(6, 1)], orientation=180, routing_layer=2
            ),
        )
        search.crossing_budget = 0
        search.costH = lambda start, goal: 0

        search.findAcsPts()

        self.assertEqual(search.startNode[0].layer, 1)
        self.assertEqual(search.endNode.layer, 2)

    def test_find_neighbors_adds_in_bounds_transition_to_other_layer(self):
        search = make_search()
        current = GridAstarNode(pos=(5, 5, 0, 0), neighbors={}, straight_count=2)

        search.findNeighbors(current)

        self.assertEqual(len(current.neighbors), 1)
        neighbor, move_type = next(iter(current.neighbors.items()))
        self.assertEqual(move_type, "via_3d")
        self.assertEqual(neighbor.pos, (7, 5, 0, 1))
        self.assertIn(neighbor.pos, search.vAllNodesMap)

    def test_find_neighbors_omits_transition_outside_routing_bounds(self):
        search = make_search()
        current = GridAstarNode(pos=(9, 5, 0, 0), neighbors={}, straight_count=2)

        search.findNeighbors(current)

        self.assertEqual(current.neighbors, {})

    def test_find_neighbors_skips_transition_blocked_on_either_layer(self):
        search = make_search()
        search._drcmgr.checkTaperClearance.return_value = False
        current = GridAstarNode(pos=(5, 5, 0, 0), neighbors={}, straight_count=2)

        search.findNeighbors(current)

        self.assertEqual(current.neighbors, {})
        search._drcmgr.checkTaperClearance.assert_called_once()
        args, kwargs = search._drcmgr.checkTaperClearance.call_args
        self.assertEqual(args[3], (0, 1))

    def test_hard_connection_records_route_on_its_layer(self):
        search = AstarSearch.__new__(AstarSearch)
        rectangles = ([(1, 1)], [], [], [], [])
        path = [(1, 1), (2, 1)]
        origin_path = [(1, 1, 0, 1), (2, 1, 0, 1)]
        smoothed_path = SimpleNamespace(length=Mock(return_value=2))
        segments = SimpleNamespace(tolist=lambda: [])
        search.backTrack = Mock(return_value=(path, origin_path, set()))
        search.vAllNodesMap = {}
        search.layers = {1: {"gds_layer": [7, 2], "waveguide_width": 0.8}}
        search.radius = 1
        search.resolution = 1
        search._bStrictDRC = True
        search._drcmgr = SimpleNamespace(
            resolution=1, updateBitmap=Mock()
        )
        search._net = SimpleNamespace(netName="net-1", wg_component=[])
        search._crossing_nets = set()
        search.start_port = SimpleNamespace(gf_port=object())
        search.end_port = SimpleNamespace(gf_port=object())
        search.fast_split_polygon_to_rectangles = Mock(return_value=rectangles)
        search.sets_union = Mock(return_value=rectangles)

        with (
            patch(
                "router3d.routing.astarsearch.smooth",
                return_value=(smoothed_path, segments, 0),
            ),
            patch(
                "router3d.routing.astarsearch.gf.path.extrude",
                return_value=object(),
            ) as extrude,
        ):
            self.assertTrue(search.hard_connection(object()))

        self.assertEqual(extrude.call_count, 2)
        for call in extrude.call_args_list:
            self.assertEqual(call.kwargs["layer"], (7, 2))
        search._drcmgr.updateBitmap.assert_called_once_with(
            rectangles, "net-1", routing_layer=1
        )

    def test_sbend_uses_start_port_gds_layer(self):
        component = gf.Component()
        start = gf.Port(
            name="start",
            center=(0, 0),
            width=0.8,
            orientation=0,
            layer=(7, 2),
        )
        end = gf.Port(
            name="end",
            center=(10, 2),
            width=0.8,
            orientation=180,
            layer=(7, 2),
        )

        route_bundle_sbend(component, [start], [end], sort_ports=False)

        self.assertEqual(set(component.get_polygons(by="tuple")), {(7, 2)})

    def test_short_route_passes_configured_layer_to_sbend(self):
        search = AstarSearch.__new__(AstarSearch)
        search._net = SimpleNamespace(
            distance={"Euler": 5}, wirelength=0, wg_component=[]
        )
        search.startNode = [GridAstarNode(pos=(0, 0, 0, 1))]
        search.endNode = GridAstarNode(pos=(0, 0, 180, 1))
        search.start_port = SimpleNamespace(gf_port=object())
        search.end_port = SimpleNamespace(gf_port=object())
        search.layers = {1: {"gds_layer": [7, 2], "waveguide_width": 0.8}}
        search.bend_radii = {1: 4}
        search._config = SimpleNamespace(dr=SimpleNamespace(bend_radius=5))
        search._cirdb = SimpleNamespace(layout=SimpleNamespace(add_ref=Mock()))

        with patch(
            "router3d.routing.astarsearch.route_bundle_sbend", return_value=3
        ) as route_sbend:
            self.assertTrue(search.route())

        cross_section = route_sbend.call_args.kwargs["cross_section"]
        self.assertEqual(cross_section.layer, (7, 2))
        self.assertEqual(cross_section.width, 0.8)
        self.assertEqual(search._net.wirelength, 3)

    def test_final_route_layer_uses_net_routing_layer_config(self):
        router = DrGridRoute.__new__(DrGridRoute)
        router._config = SimpleNamespace(
            dr={"layers": {1: {"gds_layer": [7, 2], "waveguide_width": 0.8}}}
        )
        net = SimpleNamespace(
            NetPort1=SimpleNamespace(routing_layer=1), width=0.5
        )

        self.assertEqual(
            router._waveguide_layer_properties(net), ((7, 2), 0.8)
        )

    def test_better_route_updates_node_cost(self):
        search = make_search()
        neighbor = GridAstarNode(pos=(1, 1, 0, 0), cost_g=5)

        self.assertTrue(search.bNeedUpdate(neighbor, 3))
        self.assertFalse(search.bNeedUpdate(neighbor, 5))
        self.assertFalse(search.bNeedUpdate(neighbor, 7))


if __name__ == "__main__":
    unittest.main()
