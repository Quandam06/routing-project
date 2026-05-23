####################################################
# LSrouter.py
# Name: Đàm Hồng Quân
# HUID: 24022712
#####################################################

"""
LSrouter.py
Link-State Routing Algorithm Implementation
Harvard CS145 - Project 2: Intra-Domain Routing
"""

import json
import heapq
from router import Router
from packet import Packet


class LSrouter(Router):
    """Link-State Router.

    Each router floods its local link-state (direct neighbors + costs) to all
    other routers using sequence numbers to discard stale updates.  After
    receiving new information every router independently runs Dijkstra to
    compute shortest paths.
    """

    def __init__(self, addr, heartbeat_time):
        """
        Initialize the LSrouter.

        addr:           this router's address
        heartbeat_time: how often (ms) to re-broadcast own link state
        """
        super().__init__(addr, heartbeat_time)
        self.heartbeat_time = heartbeat_time
        self.last_heartbeat = 0

        # {port: (neighbor_addr, link_cost)}
        self.ports = {}

        # My own sequence number (incremented every time we broadcast)
        self.seq = 0

        # Stored link states for all routers (including self):
        #   {router_addr: {"neighbors": {nbr_addr: cost}, "seq": int}}
        self.link_states = {}

        # Forwarding table: {dest_addr: port}
        self.forwarding_table = {}

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _my_link_state(self):
        """Return the current neighbor map for this router."""
        return {nbr_addr: cost for _, (nbr_addr, cost) in self.ports.items()}

    def _broadcast_ls(self):
        """
        Increment sequence number, record our own LS, and flood to all neighbors.
        """
        self.seq += 1
        neighbors = self._my_link_state()
        self.link_states[self.addr] = {"neighbors": neighbors, "seq": self.seq}

        payload = json.dumps({
            "origin": self.addr,
            "seq": self.seq,
            "neighbors": neighbors
        })

        for port, (nbr_addr, _) in self.ports.items():
            pkt = Packet(Packet.ROUTING, self.addr, nbr_addr, payload)
            self.send(port, pkt)

    def _flood_ls(self, data, incoming_port):
        """
        Re-flood a received link-state packet to all ports *except* the one
        it arrived on.
        """
        payload = json.dumps(data)
        for port, (nbr_addr, _) in self.ports.items():
            if port != incoming_port:
                pkt = Packet(Packet.ROUTING, self.addr, nbr_addr, payload)
                self.send(port, pkt)

    def _dijkstra(self):
        """
        Run Dijkstra's algorithm over the stored link-state database and
        rebuild the forwarding table.
        """
        # Build adjacency: {node: {neighbor: cost}}
        graph = {}
        for router_addr, info in self.link_states.items():
            graph[router_addr] = dict(info["neighbors"])

        # Priority queue: (cost, node)
        dist = {self.addr: 0}
        prev = {}  # {node: previous_node}
        heap = [(0, self.addr)]

        while heap:
            d, u = heapq.heappop(heap)
            if d > dist.get(u, float("inf")):
                continue
            for v, w in graph.get(u, {}).items():
                nd = d + w
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd, v))

        # Rebuild forwarding table
        new_ft = {}
        for dest in dist:
            if dest == self.addr:
                continue
            # Walk back to find the first hop
            node = dest
            while prev.get(node) != self.addr:
                node = prev.get(node)
                if node is None:
                    break
            if node is None:
                continue
            # `node` is the direct neighbor we use to reach `dest`
            # Find which port connects to that neighbor
            for port, (nbr_addr, _) in self.ports.items():
                if nbr_addr == node:
                    new_ft[dest] = port
                    break

        self.forwarding_table = new_ft

    # ------------------------------------------------------------------
    # Required methods (called by the simulator)
    # ------------------------------------------------------------------

    def handle_packet(self, port, packet):
        """
        Called when a packet arrives on `port`.

        Routing packets: process LS update, flood if new, recompute paths.
        Traceroute packets: forward according to forwarding table.
        """
        if packet.kind == Packet.ROUTING:
            data = json.loads(packet.content)
            origin = data["origin"]
            seq = data["seq"]
            neighbors = data["neighbors"]

            # Discard stale or already-seen updates
            stored = self.link_states.get(origin)
            if stored is not None and stored["seq"] >= seq:
                return

            # Store the new link state
            self.link_states[origin] = {"neighbors": neighbors, "seq": seq}

            # Flood to other neighbors
            self._flood_ls(data, port)

            # Recompute shortest paths
            self._dijkstra()

        elif packet.kind == Packet.TRACEROUTE:
            dest = packet.dst_addr
            if dest == self.addr:
                return
            out_port = self.forwarding_table.get(dest)
            if out_port is not None:
                self.send(out_port, packet)

    def handle_new_link(self, port, endpoint, cost):
        """
        Called when a new link is added on `port` to `endpoint` with `cost`.
        """
        self.ports[port] = (endpoint, cost)
        self._broadcast_ls()
        self._dijkstra()

    def handle_remove_link(self, port):
        """
        Called when the link on `port` is removed.
        """
        if port not in self.ports:
            return
        self.ports.pop(port)
        self._broadcast_ls()
        self._dijkstra()

    def handle_time(self, time_ms):
        """
        Called regularly with the current time in milliseconds.
        Sends periodic heartbeat broadcasts of our own link state.
        """
        if time_ms - self.last_heartbeat >= self.heartbeat_time:
            self.last_heartbeat = time_ms
            self._broadcast_ls()

    def __repr__(self):
        lines = [f"LSrouter {self.addr}"]
        lines.append("  Forwarding Table:")
        for dest in sorted(self.forwarding_table):
            lines.append(f"    {dest} -> port {self.forwarding_table[dest]}")
        lines.append("  Link State DB:")
        for router in sorted(self.link_states):
            info = self.link_states[router]
            lines.append(f"    {router} (seq={info['seq']}): {info['neighbors']}")
        return "\n".join(lines)