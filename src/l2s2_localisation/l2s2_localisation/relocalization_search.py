"""Eight-second, map-guided look-and-hold camera search."""
import math


class RelocalizationSearch:
    def __init__(self, start_stamp, family, limit, last_bearing=None, reach=None, pan_offset=0.):
        self.start_stamp = start_stamp
        self.family = family
        self.limit = limit
        # Tags up to `reach` degrees off the heading are searched for, aiming the camera no
        # further than `limit`: with the pan at its limit, the lens still sees beyond it.
        # From curling targets 4/5 the nearest edge tag is about 124 degrees off the heading.
        self.reach = limit if reach is None else max(limit, reach)
        # Map directions are true bearings; the head points pan_offset from the command.
        self.pan_offset = pan_offset
        self.held = set()
        self.skipped = set()
        self.hold_until = None
        self.holding_ids = set()
        self.target_id = None
        self.arrived_since = None
        self.sweep_direction = 1
        self.last_bearing = last_bearing

    def step(self, control, now, pose, markers, accepted):
        visible = set(control.tracked_ids)
        if self.hold_until is not None:
            holding = next(iter(self.holding_ids))
            if now < self.hold_until and holding in visible:
                return control.tracks[holding]['angle'], 'relocalize_hold'
            self.held.update(self.holding_ids)
            self.hold_until = None
        new_visible = visible - self.held
        if new_visible:
            # Hold one tag at a time, centred: the midpoint of two tags put both about 45
            # degrees off the image centre, where ranges were 15-20 cm and bearings 3-4
            # degrees off (calibration sweep), which moved the final pose by about 30 cm.
            tag = min(new_visible, key=lambda t: abs(control.tracks[t]['angle'] - control.pan))
            self.holding_ids = {tag}
            self.hold_until = now + 1.
            self.target_id = None
            return control.tracks[tag]['angle'], 'relocalize_hold'

        if not visible and self.last_bearing is not None:
            target = max(-self.limit, min(self.limit, self.last_bearing))
            if abs(control.pan-target) > 2.:
                return target, 'relocalize_last_tag'
            self.last_bearing = None
        elif visible:
            self.last_bearing = None

        candidates = {}
        if pose is not None:
            x, y, heading = pose
            for tag, position in markers.items():
                if tag not in control.ids or tag in self.skipped:
                    continue
                label = f'{self.family}:{tag}'
                if accepted.get(label, 0.) > self.start_stamp or tag in self.held:
                    continue
                angle = math.degrees(math.atan2(position[1]-y, position[0]-x)-heading) - self.pan_offset
                angle = (angle+180.) % 360. - 180.
                if abs(angle) <= self.reach:
                    candidates[tag] = max(-self.limit, min(self.limit, angle))
        if self.target_id not in candidates:
            self.target_id = min(candidates, key=lambda tag: abs(candidates[tag]-control.pan)) if candidates else None
            self.arrived_since = None
        if self.target_id is not None:
            target = candidates[self.target_id]
            if abs(control.pan-target) <= 2. and self.arrived_since is None:
                self.arrived_since = now
            if self.arrived_since is not None and now-self.arrived_since >= 1.:
                self.skipped.add(self.target_id)
                self.target_id = None
            else:
                return target, 'relocalize_search'
        if abs(control.pan-self.sweep_direction*self.limit) <= 1e-9:
            self.sweep_direction *= -1
        return self.sweep_direction*self.limit, 'relocalize_sweep'
