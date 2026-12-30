"""Configure the station's two zone boundaries in the LiDAR frame."""


def define_zones():
    """Return (danger_boundary, warning_boundary) in metres.

    Each boundary is a list of (x, y) vertices ordered around the polygon.
    The danger polygon must sit wholly inside the warning polygon.
    List the first vertex only once. The area beyond the warning boundary
    is the Safe zone.
    """
    # Replace this line with the measured boundaries and return both polygons.
    raise NotImplementedError("Set the measured boundaries in zones.py before starting LiDAR.")
