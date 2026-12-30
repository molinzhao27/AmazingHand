"""Seating face of the dorsal elastic, in mm relative to the MCP pin."""
from digits import digit


def knot_y(name, dims):
    if name == "thumb":
        # The remaining rectangular tab uses the original seat.
        return digit.TAB_Y[0] + 3
    # On each swinging finger base only the 2.2 mm land separates
    # the knot pocket from the circular opening at the joint.
    return digit._guide_y(dims, 0)[0] - 2.2


# The index base has ten degrees of built-in tilt. Flat against the palm
# means +10 degrees at its MCP. Leaving the universal -1 degree stop here
# puts the index pad 7 mm off the open target in the tendon simulation.
INDEX_STOP = 9.5


def extension_limit(name, joint):
    """First contact of the dorsal stop faces, relative to the local base."""
    return INDEX_STOP if name == "index" and joint == 0 else -digit.EXT_STOP_GAP
