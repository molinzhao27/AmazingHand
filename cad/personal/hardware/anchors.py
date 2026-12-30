"""Seating face of the dorsal elastic, in mm relative to the MCP pin."""
from digits import digit


def knot_y(name, dims):
    if name == "thumb":
        # The remaining rectangular tab uses the original seat.
        return digit.TAB_Y[0] + 3
    # On each swinging finger base only the 2.2 mm land separates
    # the knot pocket from the circular opening at the joint.
    return digit._guide_y(dims, 0)[0] - 2.2
