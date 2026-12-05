from typing import Tuple

_PENDANT_SPECS: dict[str, Tuple[float, float]] = {
    "E2": (0.0000, 45.6000),
    "REPLAY": (0.0000, 49.7000),
    "REPLAY_MINI": (-11.3000, 0.1000),
}

_GRIPPER_SPECS: dict[str, Tuple[float, float]] = {
    "G2": (0.0000, 72.0000),  # Gripper2
    "G2L": (0.0000, 100.0000),  # Gripper2 Long
    # TODO: ADD NEW G2T GRIPPER
    "G2P": (
        0.0000,
        95.0000,
    ),  # G2T Gripper FIXME: confirm the real name & range and replace the value here
}


def map_pendant_to_gripper(
    pos: float,
    *,
    from_pendant: str,
    to_gripper: str,
    clamp: bool = True,
) -> float:
    """
    Map teach pendant travel to gripper travel by device model.

    Parameters
    ----------
    pos : float
        Current pendant position in millimeters.
    from_pendant : str
        Model name of teach pendant, e.g. "E2", "REPLAY".
    to_gripper : str
        Model name of gripper, e.g. "G2", "G2L".
    clamp : bool
        Whether to clamp input and output to device ranges.

    Returns
    -------
    float
        Gripper target position in millimeters.
    """
    try:
        p_min, p_max = _PENDANT_SPECS[from_pendant]
    except KeyError:
        raise ValueError(
            f"Unknown pendant model: {from_pendant}. "
            f"Available: {list(_PENDANT_SPECS)}"
        )

    try:
        g_min, g_max = _GRIPPER_SPECS[to_gripper]
    except KeyError:
        raise ValueError(
            f"Unknown gripper model: {to_gripper}. "
            f"Available: {list(_GRIPPER_SPECS)}"
        )

    if p_max == p_min:
        raise ValueError("Invalid pendant spec")

    if clamp:
        pos = max(min(pos, max(p_min, p_max)), min(p_min, p_max))

    ratio = (pos - p_min) / (p_max - p_min)
    g_pos = g_min + ratio * (g_max - g_min)

    if clamp:
        g_pos = max(min(g_pos, max(g_min, g_max)), min(g_min, g_max))

    return g_pos
