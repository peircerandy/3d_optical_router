# from pyutils.general import logger, TimerCtx
import gdsfactory as gf
import numpy as np
from shapely.geometry import LineString, Point

from router3d.database.schematic import CustomSchematic, Nets
from router3d.drc.drcmanager import DrcManager
from router3d.utils.general import logger
from router3d.utils.route_bundle_sbend import route_bundle_sbend
from router3d.utils.smooth import alignment, smooth

from ..queue.pqueue import AdvancedPriorityQueue


class DrGridRoute(object):
    def __init__(self, CirDB: CustomSchematic, DrcMgr: DrcManager, config):
        self._cirdb = CirDB
        self._drcmgr = DrcMgr
        self._config = config

        self.global_failedNet = set()
        self.historyMap = np.zeros(
            (self._drcmgr.bitMap_width, self._drcmgr.bitMap_height, 8), dtype=np.int32
        )
        self.orientations = {0: 0, 45: 1, 90: 2, 135: 3, 180: 4, 225: 5, 270: 6, 315: 7}
        self._ripup_times = 0  # config.dr.ripup_times

        layers_cfg = self._config.dr.get("layers", None)
        if layers_cfg and 0 in layers_cfg:
            self.prop = float(layers_cfg[0].get("loss_propagation", 1.5))
        else:
            self.prop = float(self._config.dr.get("loss_propagation", 1.5))
        self.cross = self._config.il_cross

    def solve(self) -> bool:
        bSuccess = True

        self.process_net_order()

        self._drcmgr.initDRC()
        if self._config.dr.group:
            self._drcmgr.initPorts()
        else:
            self._drcmgr.initBitmapPorts()

        # initialize net routing priority queue
        self.net_PQ = AdvancedPriorityQueue()
        self.unrouted = 0

        # To do:
        # add unrouted nets to pq

        self.addUnroutedNetsToPQ()

        bSuccess = self.solveDR()

        if bSuccess:
            """ For the last iteration with vionets
            """
            for _, value in self._cirdb._dbNets.items():
                if value.vionets == 0:
                    value.crossing_num = len(value.crossing_nets)
                else:
                    value.crossing_num = value.vionets
            for netID in self.global_failedNet:
                net = self._cirdb.dbNets[netID]
                net.crossing_num += 1

            self.post_processing()
            self.evaluation()
        else:
            self.checkFailed()
            self.evaluation()

        return bSuccess

    def process_net_order(self):
        if self._config.dr.net_order == "topo":
            dbNets = self._cirdb.dbNets

            CR = 0
            for level, nets in enumerate(self._cirdb.topology_orders):
                linestrings = {}
                for net_name in nets:
                    net = dbNets[net_name]
                    net.comp_dist = level
                    current_line = LineString([net.port1.center, net.port2.center])
                    for line_name, line in linestrings.items():
                        intersection = current_line.intersection(line)
                        if not intersection.is_empty:
                            dbNets[net_name].topology_crossing += 1
                            dbNets[line_name].topology_crossing += 1
                            CR += 1
                    linestrings[net_name] = current_line
            print(f"==============CR: {CR}=================")

    def addUnroutedNetsToPQ(self):
        for _, value in self._cirdb._dbNets.items():
            if not value.routed and not self.net_PQ.exist(value):
                self.net_PQ.put(value)

    def solveDR(self):
        # routing with ripup and reroute
        if self.runNRR(self.net_PQ, self._config.dr.maxIteration):
            logger.info(f"{self.__class__.__name__} succeed")
            return True
        else:
            logger.warning(f"{self.__class__.__name__} fail")
            return False

    def runNRR(self, net_pq, maxIteration):
        for iter in range(maxIteration):
            logger.info(
                f"{self.__class__.__name__}: Iteration: {iter + 1:4d} / {maxIteration:4d}, Unrouted nets: Todo"
            )
            if self._config.show_temp:
                self.show_templayout()

            while not net_pq.empty():
                cur_net = net_pq.get()
                if cur_net.routed:
                    continue
                if self._config.dr.group:
                    group_len = 0
                    for groupID in cur_net.groups:
                        nets = self._cirdb._group_Nets[groupID]["nets"]
                        group_len = max(group_len, len(nets))
                    for groupID in cur_net.groups:
                        local_PQ = AdvancedPriorityQueue()
                        group = self._cirdb._group_Nets[groupID]
                        nets = group["nets"]
                        for i, netName in enumerate(nets.keys()):
                            if netName not in self._cirdb._dbNets:
                                continue
                            net = self._cirdb._dbNets[netName]
                            net.routing_order = i
                            local_PQ.put(net)
                        while not local_PQ.empty():
                            local_net = local_PQ.get()
                            self.unrouted = group_len - local_net.routing_order + 1
                            if local_net.routed:
                                continue
                            bSuccess = self.routeSingleNet(
                                local_net, strictDRC=True, net_config=None, groups=nets
                            )
                            if not bSuccess:
                                bSuccess = self.routeSingleNet(
                                    local_net,
                                    strictDRC=False,
                                    net_config=None,
                                    groups=nets,
                                )
                                if not bSuccess:
                                    logger.warning(
                                        f"Net '{local_net.netName}' failed both strict and relaxed DRC routing; moving to abNets."
                                    )
                                    self._cirdb.dbNets.pop(local_net.netName)
                                    self._cirdb.abNets[local_net.netName] = local_net
                else:
                    bSuccess = self.routeSingleNet(cur_net, strictDRC=True)
                    if not bSuccess:
                        bSuccess = self.routeSingleNet(
                            cur_net, strictDRC=False
                        )  # routing with DRC relaxation
                        if not bSuccess:  # abnormal nets
                            logger.warning(
                                f"Net '{cur_net.netName}' failed both strict and relaxed DRC routing; moving to abNets."
                            )
                            self._cirdb.dbNets.pop(cur_net.netName)
                            self._cirdb.abNets[cur_net.netName] = cur_net
            if iter == maxIteration - 1 and len(self.global_failedNet) != 0:
                return False
            self.ripupfailedNets()
            self.addUnroutedNetsToPQ()
            if net_pq.empty():
                return True
        return False

    def show_templayout(self):
        self._cirdb.tempLayout = self._cirdb.layout.copy()
        for netID, net in self._cirdb.dbNets.items():
            if net.routed:
                for ref in net.wg_component:
                    self._cirdb.tempLayout.add_ref(ref)
        self._cirdb.tempLayout.show()

    def routeSingleNet(
        self, cur_net: Nets, strictDRC=True, net_config=None, groups=None
    ):
        from .astarsearch import AstarSearch

        print(
            f"route net: {cur_net.netName}, crossing_budget = {cur_net.crossing_budget}, strictDRC: {strictDRC}"
        )

        if self._config.dr.net_order == "topo":
            kernel = AstarSearch(
                self,
                self._cirdb,
                cur_net,
                self._drcmgr,
                self._config,
                bStrictDRC=strictDRC,
                net_config=net_config,
                groups=groups,
            )
            bSuccess = kernel.route()
            if bSuccess:
                self.registar_net(cur_net)
        else:
            if self._config.dr.group:
                if strictDRC:
                    kernel1 = AstarSearch(
                        self,
                        self._cirdb,
                        cur_net,
                        self._drcmgr,
                        self._config,
                        bStrictDRC=strictDRC,
                        net_config=net_config,
                        groups=groups,
                    )
                    bSuccess1 = kernel1.route()
                    if bSuccess1:
                        if (
                            cur_net.crossing_num == 0
                        ):  ## do not use crossing, may due to detour
                            self.registar_net(cur_net)
                            return True
                        # check crossing net: 1. distance and 2. failed_count
                        clear = False
                        for netID in cur_net.crossing_nets:
                            net = self._cirdb.dbNets[netID]
                            if cur_net.failed_count == 0 and net.distance["Euler"] > (
                                cur_net.distance["Euler"] + 1000
                            ):
                                clear = True
                                break
                        if clear:
                            bkp = cur_net.backup_net()
                            cur_net.clearNet(self._cirdb)
                            self.ripuplocalnets(bkp[1])
                            # cur_net.failed_count += 1
                            cur_net.crossing_budget = 10
                            cur_net.current_budget = 10
                            kernel1 = AstarSearch(
                                self,
                                self._cirdb,
                                cur_net,
                                self._drcmgr,
                                self._config,
                                bStrictDRC=strictDRC,
                                net_config=net_config,
                                groups=groups,
                            )
                            bSuccess1 = kernel1.route()
                            self.registar_net(cur_net)
                            return True
                        else:
                            # do not ripup
                            loss1 = self.eval_net(cur_net)
                            bkp = cur_net.backup_net()
                            cur_net.clearNet(self._cirdb, increase=False)
                    else:
                        return False

                    # have used crossing, route with crossing budget == 0
                    cur_net.crossing_budget = 0
                    cur_net.current_budget = 0
                    kernel2 = AstarSearch(
                        self,
                        self._cirdb,
                        cur_net,
                        self._drcmgr,
                        self._config,
                        bStrictDRC=strictDRC,
                        net_config=net_config,
                        groups=groups,
                    )
                    bSuccess2 = kernel2.route()
                    if bSuccess2:
                        # route successfully
                        loss2 = self.eval_net(cur_net)
                        if loss1 + 0.2 > loss2:
                            # do not detour, use no crossing solution
                            cur_net.crossing_budget = 10
                            cur_net.current_budget = 10
                            self.registar_net(cur_net)
                        else:
                            # too much detour, use the crossing solution
                            cur_net.clearNet(self._cirdb, increase=False)
                            cur_net.crossing_budget = 10
                            cur_net.current_budget = 10
                            kernel1 = AstarSearch(
                                self,
                                self._cirdb,
                                cur_net,
                                self._drcmgr,
                                self._config,
                                bStrictDRC=strictDRC,
                                net_config=net_config,
                                groups=groups,
                            )
                            bSuccess1 = kernel1.route()
                            self.registar_net(cur_net)
                    else:
                        # fail to route with crossing disable
                        if bkp[0] == 0:
                            # first time, ripup the crossing nets
                            self.ripuplocalnets(bkp[1])
                            cur_net.failed_count += 1
                        cur_net.clearNet(self._cirdb, increase=False)
                        cur_net.crossing_budget = 10
                        cur_net.current_budget = 10
                        kernel1 = AstarSearch(
                            self,
                            self._cirdb,
                            cur_net,
                            self._drcmgr,
                            self._config,
                            bStrictDRC=strictDRC,
                            net_config=net_config,
                            groups=groups,
                        )
                        bSuccess1 = kernel1.route()
                        cur_net.crossing_budget = 10
                        cur_net.current_budget = 10
                        self.registar_net(cur_net)

                    return True
                else:
                    kernel = AstarSearch(
                        self,
                        self._cirdb,
                        cur_net,
                        self._drcmgr,
                        self._config,
                        bStrictDRC=strictDRC,
                        net_config=net_config,
                        groups=groups,
                    )
                    bSuccess = kernel.route()
                    if bSuccess:
                        self.registar_net(cur_net)
            else:
                kernel = AstarSearch(
                    self,
                    self._cirdb,
                    cur_net,
                    self._drcmgr,
                    self._config,
                    bStrictDRC=strictDRC,
                    net_config=net_config,
                    groups=groups,
                )
                bSuccess = kernel.route()
                if bSuccess:
                    self.registar_net(cur_net)

        return bSuccess

    def ripuplocalnets(self, cur_net_crossing):
        bitmap = self._drcmgr.bitMap.bitMap
        for netID in cur_net_crossing:
            net = self._cirdb.dbNets[netID]
            for pt in net.rwguide:
                layer = pt[2] if len(pt) == 3 else 0
                bitmap[pt[0], pt[1], layer].delete(netID)
            net.clearNet(self._cirdb)
        if self._config.show_temp:
            self.show_templayout()

    def _compute_net_routing_loss(self, current_net):
        """Computes physical routing insertion loss (dB) using per-layer propagation & bend losses."""
        layers_cfg = self._config.dr.get("layers", None)
        transitions_cfg = self._config.dr.get("transitions", {})
        via_loss = float(transitions_cfg.get("0-1", {}).get("loss_taper", 0.08))

        layer_wls = getattr(current_net, "layer_wirelengths", None) or {}
        layer_bends = getattr(current_net, "layer_bendings", None) or {}

        if layer_wls and layers_cfg:
            prop_il = 0.0
            for z, wl in layer_wls.items():
                l_cfg = layers_cfg.get(z, layers_cfg.get(str(z), {}))
                alpha_db_per_um = float(l_cfg.get("loss_propagation", self.prop)) * 1e-4
                prop_il += wl * alpha_db_per_um
        else:
            prop_il = current_net.wirelength * (self.prop * 1e-4)

        if layer_bends and layers_cfg:
            bend_il = 0.0
            for z, deg in layer_bends.items():
                l_cfg = layers_cfg.get(z, layers_cfg.get(str(z), {}))
                b_loss_90 = float(l_cfg.get("loss_bending", 0.03))
                bend_il += (deg / 90.0) * b_loss_90
        else:
            default_b_90 = (
                float(layers_cfg[0].get("loss_bending", 0.01))
                if layers_cfg and 0 in layers_cfg
                else 0.01
            )
            bend_il = (current_net.bending / 90.0) * default_b_90

        via_count = getattr(current_net, "via_num", 0)
        return (
            prop_il
            + bend_il
            + current_net.crossing_num * self.cross
            + via_count * via_loss
        )

    def eval_net(self, net):
        return self._compute_net_routing_loss(net)

    def _waveguide_layer_properties(self, current_net):
        routing_layer = getattr(current_net.NetPort1, "routing_layer", None)
        if routing_layer is None:
            origin_path = getattr(current_net, "origin_path", [])
            if origin_path and len(origin_path[0]) > 3:
                routing_layer = origin_path[0][3]
        routing_layer = int(routing_layer or 0)

        layers = self._config.dr.get("layers", {}) or {}
        layer_info = layers.get(routing_layer, layers.get(str(routing_layer), {}))
        gds_layer = layer_info.get("gds_layer", [routing_layer + 1, 0])
        if isinstance(gds_layer, (int, np.integer)):
            gds_layer = (int(gds_layer), 0)
        else:
            gds_layer = tuple(int(value) for value in gds_layer)
            if len(gds_layer) == 1:
                gds_layer = (gds_layer[0], 0)
        if len(gds_layer) != 2:
            raise ValueError(
                f"Expected a GDS layer pair for routing layer {routing_layer}, "
                f"got {gds_layer!r}"
            )

        waveguide_width = float(
            layer_info.get("waveguide_width", getattr(current_net, "width", 0.5))
        )
        return gds_layer, waveguide_width

    def registar_net(self, cur_net):
        if self._config.show_temp:
            for comp in cur_net.wg_component:
                self._cirdb.tempLayout.add_ref(comp)
            self._cirdb.tempLayout.show()
        self.updateHistoryMap(cur_net.origin_path, cur_net)
        if cur_net.rect_route:
            routing_layer = cur_net.origin_path[0][3] if cur_net.origin_path else 0
            self._drcmgr.updateBitmap(
                cur_net.rect_route,
                cur_net.netName,
                routing_layer=routing_layer,
            )
        curnet_name = cur_net.netName
        for netID in cur_net.crossing_nets:
            net = self._cirdb.dbNets[netID]
            net.crossing_nets.add(curnet_name)

    def ripupfailedNets(self):
        if len(self.global_failedNet) == 0:
            return True
        else:
            self._ripup_times += 1
            bitmap = self._drcmgr.bitMap.bitMap
            for netID in self.global_failedNet:
                net = self._cirdb.dbNets[netID]
                for pt in net.rwguide:
                    layer = pt[2] if len(pt) == 3 else 0
                    bitmap[pt[0], pt[1], layer].delete(netID)
                net.clearNet(self._cirdb)

                if self._ripup_times == -1:
                    net.crossing_budget = max(net.crossing_budget, net.maximum_crossing)
                    net.crossing_budget = 100
                net.maximum_crossing = 0
            if self._ripup_times == 2:
                self.clearHistoryMap()
            self.global_failedNet.clear()
            return False

    def checkFailed(self):
        for _, value in self._cirdb._dbNets.items():
            if value.vionets == 0:
                value.crossing_num = len(value.crossing_nets)
        for _, value in self._cirdb._dbNets.items():
            if value.vionets != 0:
                value.crossing_num = value.vionets
                for net in value.vioNets:
                    self._cirdb._dbNets[net].crossing_num += 1

        radius = self._config.dr.bend_radius
        for net_name, current_net in self._cirdb.dbNets.items():
            if getattr(current_net, "via_num", 0) > 0 or not current_net.routed_path:
                continue
            segments, start_port, end_port = current_net.routed_path[0]
            align = alignment(
                segments, start_port, end_port, radius, bend=gf.path.euler
            )
            if align is not None:
                current_net.routed_path[0][0] = align

        for net_name, current_net in self._cirdb.dbNets.items():
            if getattr(current_net, "via_num", 0) > 0:
                self._finalize_3d_net(current_net)
                continue
            if not current_net.routed_path:
                continue
            path_count = len(current_net.routed_path)
            crossing_number = path_count - 1
            current_net.crossing_num += crossing_number
            current_net.wirelength = 0
            gds_layer, waveguide_width = self._waveguide_layer_properties(
                current_net
            )
            for i, path in enumerate(current_net.routed_path):
                P, _, _ = smooth(
                    points=path[0],
                    radius=self._config.dr.bend_radius - 1e-9,
                    bend=gf.path.euler,
                    # bend=gf.path.arc,
                    use_eff=True,
                )
                route = gf.path.extrude(
                    P, width=waveguide_width, layer=gds_layer
                )
                # Rotate the accessing waveguide

                def generate_accessing_waveguide(route, path, index, access_waveguide):
                    port1 = path[index]
                    orient = round(port1.orientation)
                    port2 = route.ports["o1"] if index == 1 else route.ports["o2"]
                    # rotation_angle = None

                    match orient:
                        case 0 | 180:
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return None, waveguide_length
                        case 90 | 270:
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return None, waveguide_length
                        case 45:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=0,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=180,
                                center=(x1 + dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            # generate fake component
                            #
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (45, x1, y1), waveguide_length
                        case 135:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=180,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=0,
                                center=(x1 - dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (-45, x1, y1), waveguide_length
                        case 225:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=180,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=0,
                                center=(x1 - dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (45, x1, y1), waveguide_length
                        case 315:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=0,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=180,
                                center=(x1 + dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (-45, x1, y1), waveguide_length

                access_waveguide1 = gf.Component()
                access_waveguide2 = gf.Component()
                rotation_angle1, component_length1 = generate_accessing_waveguide(
                    route, path, index=1, access_waveguide=access_waveguide1
                )
                rotation_angle2, component_length2 = generate_accessing_waveguide(
                    route, path, index=2, access_waveguide=access_waveguide2
                )

                final_component = gf.Component(name=(current_net.netName + str(i)))
                ref1 = final_component << access_waveguide1
                ref2 = final_component << access_waveguide2
                if rotation_angle1 is not None:
                    ref1.rotate(
                        rotation_angle1[0], (rotation_angle1[1], rotation_angle1[2])
                    )
                if rotation_angle2 is not None:
                    ref2.rotate(
                        rotation_angle2[0], (rotation_angle2[1], rotation_angle2[2])
                    )
                current_net.wirelength += component_length1
                current_net.wirelength += component_length2
                current_net.wirelength += route.info.model_extra.get("length", 0)
                final_component.add_ref(route)

                components = current_net.wg_component
                components.clear()
                components.append(final_component)
                self._cirdb.layout.add_ref(final_component)

    def clearHistoryMap(self):
        self.historyMap = np.zeros(
            (self._drcmgr.bitMap_width, self._drcmgr.bitMap_height, 8), dtype=np.int32
        )

    def mark_conflict_nets(self, violatedNets, cur_net):
        self.global_failedNet.add(cur_net)
        for net in violatedNets:
            self.global_failedNet.add(net)

    def updateHistoryMap(self, path, net):
        orientations = self.orientations
        historyCost = self._config.dr.historyCost
        historyMap = self.historyMap
        ports1 = set(net.NetPort1.port_grids)
        ports2 = set(net.NetPort2.port_grids)
        for point in path:
            x, y, ori = point[:3]
            check = (x, y)
            if check in ports1 or check in ports2:
                continue
            else:
                ori_index = orientations[ori]
                historyMap[x][y][ori_index] += historyCost

    def _generate_accessing_waveguide_ports(self, port1, port2, access_waveguide):
        """Connects an instance port (port1) to a routed waveguide port (port2) via s-bend."""
        orient = round(port1.orientation)
        match orient:
            case 0 | 180 | 90 | 270:
                waveguide_length = route_bundle_sbend(
                    access_waveguide,
                    [port1],
                    [port2],
                )
                return None, waveguide_length
            case 45 | 315:
                x1, y1 = port1.dcenter
                x2, y2 = port2.dcenter
                dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
                p1 = gf.Port(
                    name="o1",
                    orientation=0,
                    center=(x1, y1),
                    width=port1.dwidth,
                    layer=port1.layer,
                )
                p2 = gf.Port(
                    name="o2",
                    orientation=180,
                    center=(x1 + dist, y1),
                    width=port1.dwidth,
                    layer=port1.layer,
                )
                waveguide_length = route_bundle_sbend(access_waveguide, [p1], [p2])
                rot = 45 if orient == 45 else -45
                return (rot, x1, y1), waveguide_length
            case 135 | 225:
                x1, y1 = port1.dcenter
                x2, y2 = port2.dcenter
                dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
                p1 = gf.Port(
                    name="o1",
                    orientation=180,
                    center=(x1, y1),
                    width=port1.dwidth,
                    layer=port1.layer,
                )
                p2 = gf.Port(
                    name="o2",
                    orientation=0,
                    center=(x1 - dist, y1),
                    width=port1.dwidth,
                    layer=port1.layer,
                )
                waveguide_length = route_bundle_sbend(access_waveguide, [p1], [p2])
                rot = -45 if orient == 135 else 45
                return (rot, x1, y1), waveguide_length
            case _:
                return None, 0.0

    def _layer_properties(self, routing_layer: int):
        """Return (gds_layer, waveguide_width, bend_radius, layer_info) for a routing layer."""
        routing_layer = int(routing_layer)
        layers = self._config.dr.get("layers", {}) or {}
        layer_info = layers.get(routing_layer, layers.get(str(routing_layer), {})) or {}
        gds_layer = layer_info.get("gds_layer", [routing_layer + 1, 0])
        if isinstance(gds_layer, (int, np.integer)):
            gds_layer = (int(gds_layer), 0)
        else:
            gds_layer = tuple(int(value) for value in gds_layer)
            if len(gds_layer) == 1:
                gds_layer = (gds_layer[0], 0)
        if len(gds_layer) != 2:
            raise ValueError(
                f"Expected a GDS layer pair for routing layer {routing_layer}, "
                f"got {gds_layer!r}"
            )
        waveguide_width = float(layer_info.get("waveguide_width", 0.5))
        bend_radius = float(layer_info.get("bend_radius", self._config.dr.bend_radius))
        return gds_layer, waveguide_width, bend_radius, layer_info

    def _net_routing_layer(self, current_net) -> int:
        routing_layer = getattr(current_net.NetPort1, "routing_layer", None)
        if routing_layer is None:
            origin_path = getattr(current_net, "origin_path", [])
            if origin_path and len(origin_path[0]) > 3:
                routing_layer = origin_path[0][3]
        return int(routing_layer or 0)

    def _build_split_subpath_component(self, seg_pts, port1, port2, routing_layer: int):
        """Extrude a crossing-split subpath on routing_layer and connect it to port1/port2."""
        gds_layer, wg_width, bend_radius, _ = self._layer_properties(routing_layer)
        xs = gf.cross_section.strip(width=wg_width, layer=gds_layer)
        comp = gf.Component()
        try:
            P, _, _ = smooth(
                points=seg_pts,
                radius=bend_radius - 1e-3,
                bend=gf.path.euler,
                use_eff=True,
                alignment=False,
            )
        except Exception:
            P = gf.Path(seg_pts)
        route = gf.path.extrude(P, cross_section=xs)
        comp.add_ref(route)
        total_len = float(P.length())

        for target_port, route_port_name in ((port1, "o1"), (port2, "o2")):
            if target_port is None or route_port_name not in route.ports:
                continue
            r_port = route.ports[route_port_name]
            gap = float(
                np.linalg.norm(
                    np.array(target_port.dcenter) - np.array(r_port.dcenter)
                )
            )
            if gap < 0.05:
                continue
            access_wg = gf.Component()
            try:
                rot, alen = self._generate_accessing_waveguide_ports(
                    target_port, r_port, access_wg
                )
                ref = comp << access_wg
                if rot is not None:
                    ref.rotate(rot[0], (rot[1], rot[2]))
                total_len += float(alen)
            except Exception:
                bridge_p = gf.Path([target_port.dcenter, r_port.dcenter])
                comp.add_ref(gf.path.extrude(bridge_p, cross_section=xs))
                total_len += float(bridge_p.length())

        return comp, total_len

    def _finalize_3d_net(self, current_net):
        """Assembles pre-extruded multi-tier waveguides and adiabatic couplers into layout."""
        final_component = gf.Component(name=f"{current_net.netName}_3d")
        records = getattr(current_net, "subpath_records", None) or []
        split_by_wg_idx = {
            rec["wg_idx"]: rec
            for rec in records
            if rec.get("split_parts") is not None
        }
        wg_subpaths = []
        for idx, comp in enumerate(current_net.wg_component):
            if idx in split_by_wg_idx:
                rec = split_by_wg_idx[idx]
                for seg_pts, p1, p2 in rec["split_parts"]:
                    part_comp, _ = self._build_split_subpath_component(
                        seg_pts, p1, p2, rec["layer"]
                    )
                    final_component.add_ref(part_comp)
                continue
            final_component.add_ref(comp)
            if "o1" in comp.ports and "o2" in comp.ports:
                wg_subpaths.append(comp)

        has_first_split = bool(records and records[0].get("split_parts") is not None)
        has_last_split = bool(records and records[-1].get("split_parts") is not None)

        if wg_subpaths and current_net.routed_path:
            _, start_port, end_port = current_net.routed_path[0]
            if (
                not has_first_split
                and np.linalg.norm(
                    np.array(start_port.dcenter)
                    - np.array(wg_subpaths[0].ports["o1"].dcenter)
                )
                >= 0.05
            ):
                try:
                    access_wg1 = gf.Component()
                    try:
                        rot1, len1 = self._generate_accessing_waveguide_ports(
                            start_port, wg_subpaths[0].ports["o1"], access_wg1
                        )
                    except Exception:
                        gap = float(
                            np.linalg.norm(
                                np.array(start_port.dcenter)
                                - np.array(wg_subpaths[0].ports["o1"].dcenter)
                            )
                        )
                        if gap <= 2.5 * self._config.dr.grid_resolution:
                            xs = gf.cross_section.strip(
                                width=start_port.dwidth,
                                layer=start_port.layer,
                            )
                            bridge_p = gf.Path(
                                [start_port.dcenter, wg_subpaths[0].ports["o1"].dcenter]
                            )
                            access_wg1.add_ref(gf.path.extrude(bridge_p, cross_section=xs))
                            rot1, len1 = None, float(bridge_p.length())
                        else:
                            raise
                    ref1 = final_component << access_wg1
                    if rot1 is not None:
                        ref1.rotate(rot1[0], (rot1[1], rot1[2]))
                    current_net.wirelength += len1
                    start_l = getattr(current_net.NetPort1, "routing_layer", None) or 0
                    current_net.layer_wirelengths[start_l] = (
                        current_net.layer_wirelengths.get(start_l, 0.0) + len1
                    )
                except Exception as e:
                    warn_msg = (
                        f"[3D Router WARNING] Failed to connect start access waveguide "
                        f"for net '{current_net.netName}': {e}"
                    )
                    logger.warning(warn_msg)
                    print(warn_msg)

            if (
                not has_last_split
                and np.linalg.norm(
                    np.array(end_port.dcenter)
                    - np.array(wg_subpaths[-1].ports["o2"].dcenter)
                )
                >= 0.05
            ):
                try:
                    access_wg2 = gf.Component()
                    try:
                        rot2, len2 = self._generate_accessing_waveguide_ports(
                            end_port, wg_subpaths[-1].ports["o2"], access_wg2
                        )
                    except Exception:
                        gap = float(
                            np.linalg.norm(
                                np.array(end_port.dcenter)
                                - np.array(wg_subpaths[-1].ports["o2"].dcenter)
                            )
                        )
                        if gap <= 2.5 * self._config.dr.grid_resolution:
                            xs = gf.cross_section.strip(
                                width=end_port.dwidth,
                                layer=end_port.layer,
                            )
                            bridge_p = gf.Path(
                                [end_port.dcenter, wg_subpaths[-1].ports["o2"].dcenter]
                            )
                            access_wg2.add_ref(gf.path.extrude(bridge_p, cross_section=xs))
                            rot2, len2 = None, float(bridge_p.length())
                        else:
                            raise
                    ref2 = final_component << access_wg2
                    if rot2 is not None:
                        ref2.rotate(rot2[0], (rot2[1], rot2[2]))
                    current_net.wirelength += len2
                    end_l = getattr(current_net.NetPort2, "routing_layer", None) or 0
                    current_net.layer_wirelengths[end_l] = (
                        current_net.layer_wirelengths.get(end_l, 0.0) + len2
                    )
                except Exception as e:
                    warn_msg = (
                        f"[3D Router WARNING] Failed to connect end access waveguide "
                        f"for net '{current_net.netName}': {e}"
                    )
                    logger.warning(warn_msg)
                    print(warn_msg)

        current_net.wg_component.clear()
        current_net.wg_component.append(final_component)
        self._cirdb.layout.add_ref(final_component)

    def post_processing(self):
        """post-processing after routing sucessfully"""
        radius = self._config.dr.bend_radius
        for net_name, current_net in self._cirdb.dbNets.items():
            if getattr(current_net, "via_num", 0) > 0 or not current_net.routed_path:
                continue
            segments, start_port, end_port = current_net.routed_path[0]
            align = alignment(
                segments, start_port, end_port, radius, bend=gf.path.euler
            )
            if align is not None:
                current_net.routed_path[0][0] = align

        def _get_layer_subpaths(net):
            """Return list of (layer, [points, p1, p2], owner_kind, owner_ref, idx)."""
            if getattr(net, "via_num", 0) > 0:
                recs = getattr(net, "subpath_records", None) or []
                out = []
                for r_idx, rec in enumerate(recs):
                    if rec.get("split_parts") is not None:
                        for p_idx, part in enumerate(rec["split_parts"]):
                            out.append((rec["layer"], part, "3d_part", rec, p_idx))
                    else:
                        out.append(
                            (
                                rec["layer"],
                                [rec["points"], rec["start_port"], rec["end_port"]],
                                "3d_rec",
                                rec,
                                r_idx,
                            )
                        )
                return out
            layer = self._net_routing_layer(net)
            return [
                (layer, sp, "2d", net.routed_path, idx)
                for idx, sp in enumerate(net.routed_path)
            ]

        def _apply_split(entry, seg_parts, port_names, crossing_ports):
            _, sp, kind, owner, idx = entry
            part_a = [seg_parts[0], sp[1], crossing_ports[port_names[0]]]
            part_b = [seg_parts[1], crossing_ports[port_names[1]], sp[2]]
            if kind == "2d":
                owner[idx] = part_a
                owner.append(part_b)
            elif kind == "3d_rec":
                owner["split_parts"] = [part_a, part_b]
            elif kind == "3d_part":
                owner["split_parts"][idx] = part_a
                owner["split_parts"].append(part_b)

        for cur_net_name, current_net in self._cirdb.dbNets.items():
            for crossing_net_name in list(current_net.crossing_nets):
                cross_net = self._cirdb.dbNets[crossing_net_name]
                if cur_net_name in cross_net.crossing_nets:  # Double check the crossing
                    cross_net.crossing_nets.remove(cur_net_name)

                    entries1 = _get_layer_subpaths(current_net)
                    entries2 = _get_layer_subpaths(cross_net)

                    matched = None
                    for e1 in entries1:
                        l1, sp1 = e1[0], e1[1]
                        if len(sp1[0]) < 2:
                            continue
                        seg1 = LineString(sp1[0])
                        for e2 in entries2:
                            if e2[0] != l1 or len(e2[1][0]) < 2:
                                continue
                            seg2 = LineString(e2[1][0])
                            inter = seg1.intersection(seg2)
                            if not inter.is_empty and isinstance(inter, Point):
                                d1 = seg1.project(inter)
                                d2 = seg2.project(inter)
                                res1 = self.spilt_line_string(seg1, d1)
                                res2 = self.spilt_line_string(seg2, d2)
                                if len(res1) == 3 and len(res2) == 3:
                                    seg1_parts, ports1, ori = res1
                                    seg2_parts, ports2, _ = res2
                                    matched = (
                                        l1,
                                        e1,
                                        e2,
                                        seg1_parts,
                                        ports1,
                                        seg2_parts,
                                        ports2,
                                        [inter.coords._coords[0], ori],
                                    )
                                    break
                        if matched is not None:
                            break

                    if matched is None:
                        continue

                    (
                        shared_layer,
                        e1,
                        e2,
                        seg1_parts,
                        ports1,
                        seg2_parts,
                        ports2,
                        crossing,
                    ) = matched
                    crossing_ports = self.add_crossing_component(
                        crossing, routing_layer=shared_layer
                    )
                    _apply_split(e1, seg1_parts, ports1, crossing_ports)
                    _apply_split(e2, seg2_parts, ports2, crossing_ports)

        for net_name, current_net in self._cirdb.dbNets.items():
            if getattr(current_net, "via_num", 0) > 0:
                self._finalize_3d_net(current_net)
                continue
            if not current_net.routed_path:
                continue
            path_count = len(current_net.routed_path)
            crossing_number = max(0, path_count - 1)
            current_net.crossing_num = crossing_number
            current_net.wirelength = 0
            gds_layer, waveguide_width = self._waveguide_layer_properties(
                current_net
            )
            for i, path in enumerate(current_net.routed_path):
                P, _, _ = smooth(
                    points=path[0],
                    radius=self._config.dr.bend_radius - 1e-9,
                    bend=gf.path.euler,
                    # bend=gf.path.arc,
                    use_eff=True,
                )
                route = gf.path.extrude(
                    P, width=waveguide_width, layer=gds_layer
                )

                def generate_accessing_waveguide(route, path, index, access_waveguide):
                    port1 = path[index]
                    orient = round(port1.orientation)
                    port2 = route.ports["o1"] if index == 1 else route.ports["o2"]
                    # rotation_angle = None

                    match orient:
                        case 0 | 180:
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return None, waveguide_length
                        case 90 | 270:
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return None, waveguide_length
                        case 45:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=0,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=180,
                                center=(x1 + dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            # generate fake component
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (45, x1, y1), waveguide_length
                        case 135:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=180,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=0,
                                center=(x1 - dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (-45, x1, y1), waveguide_length
                        case 225:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=180,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=0,
                                center=(x1 - dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (45, x1, y1), waveguide_length
                        case 315:
                            x1, y1 = port1.dcenter
                            x2, y2 = port2.dcenter
                            dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

                            port1 = gf.Port(
                                name="o1",
                                orientation=0,
                                center=(x1, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                                # cross_section="xs"
                            )
                            port2 = gf.Port(
                                name="o2",
                                orientation=180,
                                center=(x1 + dist, y1),
                                width=waveguide_width,
                                layer=gds_layer,
                                # cross_section="xs"
                            )
                            waveguide_length = route_bundle_sbend(
                                access_waveguide,
                                [port1],
                                [port2],
                            )
                            return (-45, x1, y1), waveguide_length

                access_waveguide1 = gf.Component()
                access_waveguide2 = gf.Component()
                rotation_angle1, component_length1 = generate_accessing_waveguide(
                    route, path, index=1, access_waveguide=access_waveguide1
                )
                rotation_angle2, component_length2 = generate_accessing_waveguide(
                    route, path, index=2, access_waveguide=access_waveguide2
                )

                final_component = gf.Component(name=(current_net.netName + str(i)))
                ref1 = final_component << access_waveguide1
                ref2 = final_component << access_waveguide2
                if rotation_angle1 is not None:
                    ref1.rotate(
                        rotation_angle1[0], (rotation_angle1[1], rotation_angle1[2])
                    )
                if rotation_angle2 is not None:
                    ref2.rotate(
                        rotation_angle2[0], (rotation_angle2[1], rotation_angle2[2])
                    )
                current_net.wirelength += component_length1
                current_net.wirelength += component_length2
                current_net.wirelength += route.info.model_extra.get("length", 0)
                final_component.add_ref(route)

                components = current_net.wg_component
                components.clear()
                components.append(final_component)
                self._cirdb.layout.add_ref(final_component)

        """
            1. Align the segments
            2. Spilit the segments 
            3. Add the crossing
        """

    def evaluation(self):
        import networkx as nx

        propagation_loss = self.prop * 1e-4
        bending_loss = 0.01 / 90
        crossing_loss = self.cross
        transitions_cfg = self._config.dr.get("transitions", {})
        default_trans = transitions_cfg.get("0-1", {})
        via_loss = float(default_trans.get("loss_taper", 0.08))

        dbNets = self._cirdb.dbNets
        DRV = 0
        if self._config.eval == "comp":
            for net_name, current_net in dbNets.items():
                inst = current_net.NetPort1.instanceName
                device_loss = self._cirdb.device_loss[inst]
                output_node = current_net.NetPort2.idBlk
                if self._cirdb._netlist_graph.out_degree(output_node) == 0:
                    output_inst = current_net.NetPort2.instanceName
                    output_device_loss = self._cirdb.device_loss[output_inst]
                    device_loss += output_device_loss

                via_count = getattr(current_net, "via_num", 0)
                insertion_loss = self._compute_net_routing_loss(current_net) + device_loss
                DRV += current_net.vionets
                print(
                    f"Net: {net_name}, WL: {current_net.wirelength:.3f} um, Accumulated bend: {current_net.bending:.1f}, Crossing: {current_net.crossing_num}, Vias: {via_count}, insertion loss: {insertion_loss:.3f}, DRV: {current_net.vionets}"
                )
                self._cirdb._netlist_graph.add_edge(
                    current_net.NetPort1.idBlk,
                    current_net.NetPort2.idBlk,
                    weight=insertion_loss,
                    label=current_net.netName,
                )

            criticalPath = nx.dag_longest_path(self._cirdb._netlist_graph)
            lenCriticalPath = nx.dag_longest_path_length(self._cirdb._netlist_graph)
            node_num = len(criticalPath)
            nets = []
            crossing = 0
            vias = 0
            WL = 0
            DRV_path = 0
            for i, value in enumerate(criticalPath):
                if i < node_num - 1:
                    edge = self._cirdb._netlist_graph[value][criticalPath[i + 1]]
                    net = edge["label"]
                    crossing += dbNets[net].crossing_num
                    vias += getattr(dbNets[net], "via_num", 0)
                    WL += dbNets[net].wirelength
                    DRV_path += dbNets[net].vionets
                    nets.append(net)
            print(
                f"criticalPath: {nets}, WL: {WL:.2f}, crossing: {crossing}, vias: {vias}, Max Insertion loss: {lenCriticalPath:.3f}, DRV: {DRV}, DRV_path: {DRV_path}"
            )
        else:
            i = 0
            ilmax1 = 0
            path1 = (0, 0, 0)
            path2 = (0, 0, 0)
            ilmax2 = 0
            DRV = 0
            for net_name, current_net in dbNets.items():
                i += 1
                via_count = getattr(current_net, "via_num", 0)
                insertion_loss = self._compute_net_routing_loss(current_net)
                DRV += current_net.vionets
                print(
                    f"Net: {net_name}, WL: {current_net.wirelength:.3f} um, Accumulated bend: {current_net.bending:.1f}, Crossing: {current_net.crossing_num}, Vias: {via_count}, insertion loss: {insertion_loss:.3f}, DRV: {current_net.vionets}"
                )
                if i <= 8 and insertion_loss > ilmax1:
                    ilmax1 = insertion_loss
                    path1 = (
                        insertion_loss,
                        current_net.crossing_num,
                        current_net.wirelength,
                    )
                elif i > 8 and insertion_loss > ilmax2:
                    ilmax2 = insertion_loss
                    path2 = (
                        insertion_loss,
                        current_net.crossing_num,
                        current_net.wirelength,
                    )
            ilmax = path1[0] + path2[0] + crossing_loss * 6
            CR = path1[1] + path2[1] + 6
            WL = path1[2] + path2[2]
            print(f"criticalPath: ilmax = {ilmax}, CR = {CR}, WL = {WL}, DRV = {DRV}")

    def add_crossing_component(self, crossing, routing_layer: int = 0):
        import inspect
        from functools import partial

        point, ori = crossing
        gds_layer, wg_width, _, layer_info = self._layer_properties(routing_layer)
        xs = gf.cross_section.strip(width=wg_width, layer=gds_layer)
        default_arm = inspect.signature(gf.components.crossing).parameters["arm"].default

        is_silicon = (
            str(layer_info.get("material", "")).strip().lower() == "silicon"
            or str(layer_info.get("name", "")).strip().lower() == "si"
            or (not layer_info and gds_layer == (1, 0))
        )
        if "crossing_slab_layer" in layer_info:
            slab_layer = layer_info["crossing_slab_layer"]
            if isinstance(slab_layer, list):
                slab_layer = tuple(int(v) for v in slab_layer)
            arm_fn = partial(default_arm, layer_slab=slab_layer, cross_section=xs)
            crossing_comp = gf.components.crossing(arm=arm_fn, cross_section=xs)
        elif is_silicon:
            crossing_comp = gf.components.crossing(cross_section=xs)
        else:
            arm_fn = partial(default_arm, layer_slab=gds_layer, cross_section=xs)
            crossing_comp = gf.components.crossing(arm=arm_fn, cross_section=xs)

        c = gf.Component()
        ref1 = c << crossing_comp
        ref1.rotate(ori)
        ref1.move(point)
        c.add_ports(ref1.ports)
        self._cirdb.layout.add_ref(c)

        return c.ports

    def spilt_path(self, net1_path, net2_path):
        for index1, subpath1 in enumerate(net1_path):
            segment1 = LineString(subpath1[0])
            for index2, subpath2 in enumerate(
                net2_path
            ):  # Check crossing for each segment
                segment2 = LineString(subpath2[0])
                intersection = segment1.intersection(segment2)
                if not intersection.is_empty and isinstance(
                    intersection, Point
                ):  # Only one time crossing is allowed
                    distance_to_intersection1 = segment1.project(intersection)
                    distance_to_intersection2 = segment2.project(intersection)
                    segment1_parts, ports1, ori = self.spilt_line_string(
                        segment1, distance_to_intersection1
                    )
                    segment2_parts, ports2, _ = self.spilt_line_string(
                        segment2, distance_to_intersection2
                    )
                    return (
                        [index1, segment1_parts, ports1],
                        [index2, segment2_parts, ports2],
                        [intersection.coords._coords[0], ori],
                    )

    def spilt_line_string(self, line, distance):
        if distance <= 0.0 or distance >= line.length:
            return [LineString(line)]
        coords = list(line.coords)
        CL_0 = 4.5
        CL_45 = 4.5
        for i, p in enumerate(coords):
            pd = line.project(Point(p))
            if pd > distance:
                cp = line.interpolate(distance)
                x, y = coords[i]
                dx = cp.x - x
                dy = cp.y - y
                if dx == 0:
                    slope = 90
                else:
                    slope = dy / dx
                if slope != float("inf") and slope != float("-inf"):
                    slope = round(slope)
                else:
                    slope = 90
                match slope:
                    case 0:
                        if dx < 0:
                            return (
                                [
                                    coords[:i] + [(cp.x - CL_0, cp.y)],
                                    [(cp.x + CL_0, cp.y)] + coords[i:],
                                ],
                                ("o1", "o3"),
                                0,
                            )
                        else:
                            return (
                                [
                                    coords[:i] + [(cp.x + CL_0, cp.y)],
                                    [(cp.x - CL_0, cp.y)] + coords[i:],
                                ],
                                ("o3", "o1"),
                                0,
                            )
                    case 90:
                        if dy < 0:
                            return (
                                [
                                    coords[:i] + [(cp.x, cp.y - CL_0)],
                                    [(cp.x, cp.y + CL_0)] + coords[i:],
                                ],
                                ("o4", "o2"),
                                0,
                            )
                        else:
                            return (
                                [
                                    coords[:i] + [(cp.x, cp.y + CL_0)],
                                    [(cp.x, cp.y - CL_0)] + coords[i:],
                                ],
                                ("o2", "o4"),
                                0,
                            )
                    case -1:
                        if dy > 0:
                            return (
                                [
                                    coords[:i] + [(cp.x - CL_45, cp.y + CL_45)],
                                    [(cp.x + CL_45, cp.y - CL_45)] + coords[i:],
                                ],
                                ("o1", "o3"),
                                -45,
                            )
                        else:
                            return (
                                [
                                    coords[:i] + [(cp.x + CL_45, cp.y - CL_45)],
                                    [(cp.x - CL_45, cp.y + CL_45)] + coords[i:],
                                ],
                                ("o3", "o1"),
                                -45,
                            )
                    case 1:
                        if dy > 0:
                            return (
                                [
                                    coords[:i] + [(cp.x + CL_45, cp.y + CL_45)],
                                    [(cp.x - CL_45, cp.y - CL_45)] + coords[i:],
                                ],
                                ("o2", "o4"),
                                -45,
                            )
                        else:
                            return (
                                [
                                    coords[:i] + [(cp.x - CL_45, cp.y - CL_45)],
                                    [(cp.x + CL_45, cp.y + CL_45)] + coords[i:],
                                ],
                                ("o4", "o2"),
                                -45,
                            )
