"""Energy chain animation of the Rollon CTU PROTO (protos/RollonCTU.proto), for any supervisor controller.

The real chain: the lower strand lies still in the tray from the fixed end, the upper strand is carried by the
carriage, and the loop runs at half the carriage speed. The PROTO builds it that way (static lower links
CTU_LOW_ii, upper links CTU_UP_jj on the carriage, loop body on CTU_LOOP_JOINT); this module only
  - moves the loop: CTU_LOOP_JOINT position = q / 2,
  - shows / parks each link (park joint 0 = in place, -3 = 3 m below) depending on where the loop is.
Only the links whose state changes are touched (a few setJointPosition per step).

    from ctu_chain import CtuChain
    chain = CtuChain(rail_node)        # rail_node: the RollonCTU node (robot.getSelf() if the rail is the supervisor)
    ...
    chain.update(q)                    # q = "rail sensor" value (m), every step

Constants: protos/meshes/rollon_ctu/rollon_ctu.json ("chain"), written by tools/rollon_ctu_to_proto.py; keep in sync.
"""
X_FIXED = -2.23        # first lower link start (fixed end), m (rail frame)
X_MOVING_REL = -0.13   # upper strand end relative to the carriage position q
K0 = 4.5               # chain length - pi * bend radius
PITCH = 0.05
PARK = -3.0


def loop_x(q):
    """x of the loop centre (half the carriage speed)."""
    return (X_FIXED + q + X_MOVING_REL + K0) / 2


class CtuChain:
    def __init__(self, rail_node):
        self.loop = rail_node.getFromProtoDef("CTU_LOOP_JOINT")
        if self.loop is None:
            raise RuntimeError("CtuChain: node is not a RollonCTU")
        self.low, self.up = [], []
        while True:
            n = rail_node.getFromProtoDef("CTU_LOW_%02d" % len(self.low))
            if n is None:
                break
            self.low.append(n)
        while True:
            n = rail_node.getFromProtoDef("CTU_UP_%02d" % len(self.up))
            if n is None:
                break
            self.up.append(n)
        self.state = {}        # node index -> park position currently set (unknown at start: everything is set once)

    def update(self, q):
        xl = loop_x(q)
        self.loop.setJointPosition(q / 2)
        for k, node in enumerate(self.low):
            self._set(("l", k), node, 0.0 if X_FIXED + k * PITCH < xl - PITCH else PARK)
        for k, node in enumerate(self.up):
            self._set(("u", k), node, 0.0 if q + X_MOVING_REL + k * PITCH < xl - PITCH else PARK)

    def _set(self, key, node, pos):
        if self.state.get(key) != pos:
            node.setJointPosition(pos)
            self.state[key] = pos
