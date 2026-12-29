"""Shared by HTTP and the dependency-free CLI. No arm or angle defaults."""


def inspection_issue(scan, arm=None, view_yaw_deg=None, view_yaws_deg=None):
    if scan != 'off' and not arm:
        return '--scan auto/always requires --arm'
    if view_yaw_deg is None and view_yaws_deg is None:
        return None
    if scan == 'off' or arm not in ('left', 'right'):
        return '--view-yaw/--view-yaws requires --scan auto/always and --arm left/right'
    if view_yaw_deg is not None and view_yaws_deg is not None:
        return 'choose either --view-yaw or --view-yaws'
    angles = [view_yaw_deg] if view_yaws_deg is None else view_yaws_deg
    if not all(-180 <= v <= 180 for v in angles):
        return 'view angles must be in [-180, 180] degrees'
    if view_yaws_deg is not None:
        gap = abs(angles[0]-angles[1])
        if not 30 <= min(gap, 360-gap) <= 120:
            return '--view-yaws requires a separation of 30 to 120 degrees'
    return None
