####################################################
# DVrouter.py
# Name: Đàm Hồng Quân
# HUID: 24022712
#####################################################


import json
from router import Router
from packet import Packet

INFINITY = 16  # Max cost to treat as infinity (handles count-to-infinity)


class DVrouter(Router):
    """Distance-Vector Router.

    Maintains a distance vector (cost to each known destination) and
    a forwarding table (which port to use for each destination).
    Uses split horizon with poison reverse to handle count-to-infinity.
    """

    def __init__(self, addr, heartbeat_time):
        """
        Initialize the DVrouter.

        addr:           this router's address
        heartbeat_time: how often (ms) to broadcast distance vector
        """
        super().__init__(addr, heartbeat_time)
        self.heartbeat_time = heartbeat_time
        self.last_heartbeat = 0

        # {port: (neighbor_addr, link_cost)}
        self.ports = {}

        # My distance vector: {dest_addr: cost}
        self.dv = {self.addr: 0}

        # Neighbor distance vectors: {neighbor_addr: {dest_addr: cost}}
        self.neighbor_dv = {}

        # Forwarding table: {dest_addr: port}
        self.forwarding_table = {}

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _recompute(self):
        """
        Recompute distance vector and forwarding table using Bellman-Ford.
        Returns True if the distance vector changed.
        """
        new_dv = {self.addr: 0}
        new_ft = {}

        # Consider paths via each neighbor
        for port, (nbr_addr, link_cost) in self.ports.items():
            # Cost to reach the neighbor directly
            if link_cost < new_dv.get(nbr_addr, INFINITY):
                new_dv[nbr_addr] = link_cost
                new_ft[nbr_addr] = port

            # Extend through neighbor's distance vector
            if nbr_addr in self.neighbor_dv:
                for dest, nbr_cost in self.neighbor_dv[nbr_addr].items():
                    total = link_cost + nbr_cost
                    if total >= INFINITY:
                        total = INFINITY
                    if total < new_dv.get(dest, INFINITY):
                        new_dv[dest] = total
                        new_ft[dest] = port

        changed = new_dv != self.dv
        self.dv = new_dv
        self.forwarding_table = new_ft
        return changed

    def _send_dv_to_all(self):
        """
        Broadcast our distance vector to all neighbors.
        Uses split horizon with poison reverse:
        for each neighbor N on port p, advertise cost INFINITY for any
        destination whose best path goes *through* N (via port p).
        """
        for port, (nbr_addr, _) in self.ports.items():
            # Build advertisement with poison reverse
            adv = {}
            for dest, cost in self.dv.items():
                # If the best route to dest goes out through this port,
                # advertise INFINITY back to that neighbor (poison reverse)
                if self.forwarding_table.get(dest) == port and dest != self.addr:
                    adv[dest] = INFINITY
                else:
                    adv[dest] = cost

            pkt = Packet(Packet.ROUTING, self.addr, nbr_addr, json.dumps(adv))
            self.send(port, pkt)

    # ------------------------------------------------------------------
    # Required methods (called by the simulator)
    # ------------------------------------------------------------------

    def handle_packet(self, port, packet):
        """
        Called when a packet arrives on `port`.

        Routing packets: update neighbor DV and recompute.
        Traceroute packets: forward according to forwarding table.
        """
        if packet.kind == Packet.ROUTING:
            # Identify which neighbor sent this
            if port not in self.ports:
                return
            nbr_addr, _ = self.ports[port]

            # Decode the advertised DV
            received_dv = json.loads(packet.content)

            # Update stored neighbor DV
            if self.neighbor_dv.get(nbr_addr) != received_dv:
                self.neighbor_dv[nbr_addr] = received_dv
                changed = self._recompute()
                if changed:
                    self._send_dv_to_all()

        elif packet.kind == Packet.TRACEROUTE:
            dest = packet.dst_addr
            if dest == self.addr:
                return  # Packet reached its destination (shouldn't normally happen)
            out_port = self.forwarding_table.get(dest)
            if out_port is not None:
                self.send(out_port, packet)

    def handle_new_link(self, port, endpoint, cost):
        """
        Called when a new link is added on `port` to `endpoint` with `cost`.
        """
        self.ports[port] = (endpoint, cost)

        # Initialize neighbor's DV if unknown
        if endpoint not in self.neighbor_dv:
            self.neighbor_dv[endpoint] = {}

        self._recompute()
        self._send_dv_to_all()

    def handle_remove_link(self, port):
        """
        Called when the link on `port` is removed.
        """
        if port not in self.ports:
            return

        nbr_addr, _ = self.ports.pop(port)

        # Remove that neighbor's DV so we don't route through a dead link
        self.neighbor_dv.pop(nbr_addr, None)

        self._recompute()
        self._send_dv_to_all()

    def handle_time(self, time_ms):
        """
        Called regularly with the current time in milliseconds.
        Sends periodic heartbeat broadcasts.
        """
        if time_ms - self.last_heartbeat >= self.heartbeat_time:
            self.last_heartbeat = time_ms
            self._send_dv_to_all()

    def __repr__(self):
        lines = [f"DVrouter {self.addr}"]
        lines.append("  Distance Vector:")
        for dest in sorted(self.dv):
            port = self.forwarding_table.get(dest, "-")
            lines.append(f"    {dest}: cost={self.dv[dest]}, port={port}")
        lines.append("  Ports:")
        for port, (nbr, cost) in self.ports.items():
            lines.append(f"    port={port} -> {nbr} (cost={cost})")
        return "\n".join(lines)