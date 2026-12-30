"""Projection shared by the CAD drawing and the standalone reading tool. Units in mm."""

import numpy as np

CARD_X = -13.0  # printed face of the card; clears the foot's flared root by 0.8
CAMERA = 1000.0  # card to lens


def angles_from(points):
    """Joint angles from points MCP, PIP, DIP, dot given as (z, y) on the card. MCP is against the palm."""
    d = np.diff(np.asarray(points, float), axis=0)
    lean = np.degrees(np.arctan2(-d[:, 0], d[:, 1]))  # from straight up towards the palm side
    return (np.r_[lean[0], np.diff(lean)] + 90) % 360 - 90
