"""Simulator-only task scoring for Web/episodes. No target poses enter RUA planning."""
from shared.objects import GSO_LAYOUTS, WORK_ITEMS
from shared.schemas import TaskObject
from .scene_builder import BIN_HALF, RIM
from .task_stations import STATIONS, StationMonitor


def make_monitor(scene, model):
    """Build an optional display/episode observer, never a contact rule."""
    if scene in STATIONS:
        return StationMonitor(scene, model)
    if scene in WORK_ITEMS:
        from .objectives import WorksiteMonitor
        return WorksiteMonitor(scene, model)
    return None


def task_state(d, scene, score):
    if score is not None:
        progress, success, checks = score
        names = ({k: v[0] for k, v in WORK_ITEMS[scene].items()} if scene in WORK_ITEMS else STATIONS[scene])
        objects = [TaskObject(id=name, name=label, xyz_mm=d.body(name).xipos*1000)
                   for name, label in names.items()]
        return dict(objects=objects, task_progress=progress, task_success=success, task_checks=checks)

    m, box = d.model, d.body('bin')
    objects = []
    for key, (label, _, _) in GSO_LAYOUTS.get(scene, {'cube': ('橙色积木', 0, 0)}).items():
        body = d.body(key)
        x, y, z = box.xmat.reshape(3, 3).T @ (body.xipos - box.xpos)
        inside = abs(x) < BIN_HALF and abs(y) < BIN_HALF and .006 <= z <= RIM
        contacts = {int(b) for pair in d.contact.geom for a, b in (pair, pair[::-1])
                    if m.geom_bodyid[a] == body.id} if inside else set()
        released = m.geom('floor').id in contacts and all(m.geom_bodyid[g] == box.id for g in contacts)
        objects.append(TaskObject(id=key, name=label, xyz_mm=body.xipos*1000,
                                  in_box=inside, released_in_box=released))
    success = any(o.released_in_box for o in objects)
    return dict(objects=objects, object_mm=objects[0].xyz_mm, in_box=any(o.in_box for o in objects),
                task_success=success, task_progress=float(success))
