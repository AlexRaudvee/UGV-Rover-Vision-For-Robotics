"""EKF-guided goal navigation with LiDAR gap and diagonal obstacle avoidance."""
from dataclasses import dataclass
import math
import numpy as np


GAP_BLOCKED_S = 3.   # Something must block the gap this long before the rover gives up on it.
SIDESTEP_BLOCKED_S = 5.   # A blocked sidestep waits this long, then turns back and re-plans.
BACKOFF_M = .30           # The most the rover backs up to be able to turn (re-checking behind as it goes)...
BACKOFF_SPEED = .05       # ...and how fast, in m/s. The only reverse movement the controller makes.
BACKOFF_GIVE_UP_S = 10.   # Back-up not enough this long: look around instead (FAULT only if it moves with the rover).
LOOK_WAIT_S = 5.          # STOP with both sides blocked waits this long, then looks around...
ESCAPE_M = .5             # ...and drives this far towards the first clear direction it finds.
LOOK_STEP_DEG = 5         # The look-around checks the LiDAR scan every this many degrees.
ARC_SPEED = .08           # Forward speed while turning when a turn on the spot is not allowed.


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


def turn_direction_mismatch(sent, requested, yaw_rate):
    """Diagnose sign only during a steady, commanded in-place turn."""
    sent_v, sent_w = sent
    requested_v, requested_w = requested
    return (abs(sent_v) < .02 and abs(requested_v) < .02 and
            abs(sent_w) > .20 and abs(requested_w) > .20 and
            sent_w * requested_w > 0 and abs(yaw_rate) > .10 and
            sent_w * yaw_rate < -.02)


def rotation(angle):
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,-s],[s,c]])

def relative_pose(pose, origin):
    """Convert a field pose into coordinates relative to the assumed start.

    pose: current (x metres, y metres, heading radians).
    origin: assumed starting (x metres, y metres, heading radians).
    Assumes the starting heading is zero.
    """

    # Convert the current pose into a NumPy array of floating-point numbers.
    pose = np.asarray(pose, dtype=float)

    # Convert the assumed starting pose into the same array format.
    origin = np.asarray(origin, dtype=float)

    # Require both arrays to contain exactly three values: x, y and heading.
    if pose.shape != (3,) or origin.shape != (3,):
        # Reject inputs with missing values, extra values or incorrect dimensions.
        raise ValueError('Pose and origin must each contain three values')

    # Check that every input value is a real, finite number—not NaN or infinity.
    if not np.isfinite(pose).all() or not np.isfinite(origin).all():
        # Reject invalid numbers before they reach the navigation calculations.
        raise ValueError('Pose and origin must contain only finite values')

    # Subtract starting x and y from current x and y.
    # No rotation is needed because the starting heading is zero.
    position = pose[:2] - origin[:2]

    # Keep the current heading, normalized to the range -pi to +pi.
    heading = wrap(pose[2])

    # Return the relative x, relative y and current heading as one NumPy array.
    return np.array([position[0], position[1], heading])
    
def ekf_goal_guidance(goal_map, ekf_pose, motion_at_capture, motion_now):
    """Express a fixed map goal in the continuous wheel/gyro motion frame.

    The EKF and motion_at_capture must refer to the same acquisition time.
    Return the local goal and the EKF pose advanced by subsequent local motion.
    """
    goal_map = np.asarray(goal_map, dtype=float)
    ekf_pose = np.asarray(ekf_pose, dtype=float)
    motion_at_capture = np.asarray(motion_at_capture, dtype=float)
    motion_now = np.asarray(motion_now, dtype=float)
    if (goal_map.shape != (2,) or any(p.shape != (3,) for p in
            (ekf_pose, motion_at_capture, motion_now))
            or not all(np.isfinite(p).all() for p in
                       (goal_map, ekf_pose, motion_at_capture, motion_now))):
        raise ValueError('Goal and navigation poses must have valid dimensions and finite values')

    # Align headings as well as positions; these are different coordinate frames.
    heading_offset = wrap(ekf_pose[2] - motion_at_capture[2])
    goal_motion = motion_at_capture[:2] + rotation(-heading_offset) @ (goal_map - ekf_pose[:2])

    # Account for movement since the EKF sample without moving the fixed map goal.
    position_map = ekf_pose[:2] + rotation(heading_offset) @ (motion_now[:2] - motion_at_capture[:2])
    pose_map = np.array([position_map[0], position_map[1], wrap(motion_now[2] + heading_offset)])
    return goal_motion, pose_map


def final_uncertainty_reason(report, position_limit_m, heading_limit_deg):
    """Why a FUSED pose is too uncertain to finish on, or '' when it is good enough.

    With one marker in view the EKF cannot see a rotation of the rover about it, so a
    heading error becomes a position error of range x heading error (8-19 cm from the
    curling targets for 4 degrees). The largest position sigma shows this.
    """
    reasons = []
    if report['sigma_position_m'] > position_limit_m:
        reasons.append(f'position sigma {report["sigma_position_m"]:.3f} m > {position_limit_m:.3f} m')
    if report['sigma_heading_deg'] > heading_limit_deg:
        reasons.append(f'heading sigma {report["sigma_heading_deg"]:.1f} deg > {heading_limit_deg:.1f} deg')
    return '; '.join(reasons)


def second_search_reason(distance, tolerance, report, last_search, position_limit_m, heading_limit_deg):
    """Reason for one more camera search before finishing, or '' to finish now.

    Only after the regular final-approach search timed out, and only once: arrival is
    then declared even if the pose is still uncertain, so the rover never waits for good.
    """
    if (distance > tolerance + 1e-9 or not last_search
            or last_search.get('purpose') != 'final_approach' or last_search.get('outcome') != 'timeout'):
        return ''
    return final_uncertainty_reason(report, position_limit_m, heading_limit_deg)


@dataclass
class Settings:
    goal_distance: float = 8.0
    speed: float = 1.3
    avoidance_speed: float = .25
    angular_speed: float = .65
    half_length: float = .13
    half_width: float = .15
    side_margin: float = .08
    stop_clearance: float = .30
    # Bumper clearance at which the approach stops for an obstacle while the goal is more than
    # rejoin_check_distance away: room to turn on the spot without backing up first (the
    # turning circle is 0.23 m). Near the goal stop_clearance applies, to get close.
    stop_clearance_far: float = .25
    emergency_clearance: float = .08
    sidestep_min: float = .50
    sidestep_max: float = 1.20
    bypass_angle_margin_deg: float = 5.0
    bypass_max_distance: float = 2.20
    rejoin_check_distance: float = 1.0
    rejoin_clear_time: float = .2
    occupied_goal_radius_m: float = .20
    occupied_goal_clearance_m: float = .10
    # Closest approach: once the rover has been this close to the goal, it keeps trying to get
    # closer, but after final_attempt_s without getting 3 cm closer it drives back to the
    # closest point it reached and finishes there. Run 3 got to 0.20 m, kept sidestepping and
    # ended 0.8 m off the goal.
    blocked_finish_m: float = .35
    final_attempt_s: float = 40.
    braking_deceleration: float = .5
    angular_acceleration: float = 1.2
    reaction_time: float = .20
    heading_tolerance: float = .04
    distance_tolerance: float = .035
    goal_tolerance_m: float = .08
    # Final centring: once within goal_tolerance_m, stand still for centre_hold_s, average the
    # goal offset, and nudge (turn to face it when the turning circle is clear, then a short
    # straight drive at centre_speed) until within centre_tolerance_m, at most
    # centre_attempts nudges. centre_tolerance_m at or above goal_tolerance_m turns it off
    # (the code default, whatever goal_tolerance_m is: DONE at the tolerance edge, as before;
    # controller.yaml turns it on).
    centre_tolerance_m: float = 1.
    centre_hold_s: float = 2.
    centre_attempts: int = 4
    centre_speed: float = .05
    # Other rovers are wider than the one LiDAR slice that hits them (wheels and chassis below
    # the scan plane): centring nudges, the occupied-goal creep and centring turns keep this
    # much more from every LiDAR point (30 Nov: centring nudges ran into a rover beside the goal).
    body_margin_m: float = .08
    settle_time: float = .25
    minimum_coverage: float = .65
    mission_timeout: float = 180.
    # Gap between two obstacles. Look for one when an obstacle is this close ahead.
    # The rover drives to a point in front of the gap (at most gap_max_angle off
    # the route and gap_max_offset sideways), turns parallel to the route, and
    # drives through until gap_exit beyond obstacles up to obstacle_length long.
    # Obstacles must lie within gap_side_window on both sides of its corridor.
    gap_lookahead: float = 1.5
    gap_max_angle: float = .70
    gap_max_offset: float = .80
    gap_runup: float = .30
    gap_exit: float = .50
    gap_side_window: float = .60
    obstacle_length: float = .50
    # Room on each side of the rover in a gap, used instead of side_margin there.
    # The smallest gap is 2 * (half_width + gap_margin). While driving through,
    # only something directly in the rover's path stops it.
    gap_margin: float = .06

    def __post_init__(self):
        if not all(math.isfinite(v) and v>0 for v in vars(self).values()):
            raise ValueError('Controller settings must be finite and positive')
        if not 5<=self.goal_distance<=10 or not self.avoidance_speed<=self.speed<=1.3:
            raise ValueError('Use goal_distance 5..10 m and avoidance_speed <= speed <= 1.3 m/s')
        if self.angular_speed>1. or self.emergency_clearance>=self.stop_clearance:
            raise ValueError('Invalid turn speed or obstacle clearances')
        if self.sidestep_min>self.sidestep_max or self.minimum_coverage>1:
            raise ValueError('Invalid sidestep limits or coverage fraction')
        if self.bypass_angle_margin_deg > 45:
            raise ValueError('Bypass angle margin must not exceed 45 degrees')

    @property
    def radius(self):
        return math.hypot(self.half_length,self.half_width)+self.side_margin


class Scan:
    """One scan in mission coordinates; small gaps are allowed, blind sectors are not rays."""
    def __init__(self,msg,transform,pose,stamp,previous=None,half_length=.13,half_width=.15):
        self.stamp=stamp;self.pose=np.array(pose);self.origin=np.array([transform.translation.x,transform.translation.y])
        q=transform.rotation
        self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        ranges=np.asarray(msg.ranges,dtype=float)
        if (len(ranges)<36 or not math.isfinite(msg.angle_increment) or msg.angle_increment==0
                or not 0<msg.range_min<msg.range_max):
            raise ValueError('Malformed LiDAR scan')
        self.angle_min=msg.angle_min;self.increment=msg.angle_increment
        self.ranges=ranges.copy()
        finite=np.isfinite(ranges)&(ranges>=msg.range_min)&(ranges<=msg.range_max)
        angles=msg.angle_min+np.arange(len(ranges))*msg.angle_increment
        local=np.column_stack((ranges[finite]*np.cos(angles[finite]),ranges[finite]*np.sin(angles[finite])))
        base=local@rotation(self.yaw).T+self.origin
        own=(abs(base[:,0])<half_length)&(abs(base[:,1])<half_width)
        indices=np.flatnonzero(finite);finite[indices[own]]=False
        base=base[~own];indices=indices[~own]
        # A real face has adjacent returns. An isolated ray must recur in the
        # previous scan instead of becoming an obstacle from one noisy sample.
        supported=np.zeros(len(base),dtype=bool)
        if len(base)>1:
            gaps=np.diff(indices)
            expected=np.minimum(np.linalg.norm(base[:-1],axis=1),np.linalg.norm(base[1:],axis=1))*abs(msg.angle_increment)*gaps
            near=(np.linalg.norm(np.diff(base,axis=0),axis=1)<.06+1.5*expected)&(gaps<=3)
            supported[:-1]|=near;supported[1:]|=near
        world=base@rotation(pose[2]).T+pose[:2]
        if previous is not None and len(previous.points) and len(world):
            unsupported=np.flatnonzero(~supported)
            if len(unsupported):
                supported[unsupported]=np.min(np.linalg.norm(world[unsupported,None,:]-previous.raw_points[None,:,:],axis=2),axis=1)<.06
        self.raw_points=world
        self.points=world[supported]
        self.ranges[~finite]=np.nan
        self.ranges[indices[~supported]]=np.nan
        self.ranges[np.isposinf(ranges)]=msg.range_max

    def observed(self,world_point):
        base=(world_point-self.pose[:2])@rotation(self.pose[2])
        point=(base-self.origin)@rotation(self.yaw)
        angle=math.atan2(point[1],point[0]);middle=self.angle_min+(len(self.ranges)-1)*self.increment/2
        index=int(round((middle+wrap(angle-middle)-self.angle_min)/self.increment))
        if not 0<=index<len(self.ranges):return False
        reach=max(1,int(math.radians(6)/abs(self.increment)))
        lo=max(0,index-reach);hi=min(len(self.ranges),index+reach+1)
        return bool(np.isfinite(self.ranges[lo:hi]).any())

    def visible_free(self, world_point):
        """True only when the ray through the point reaches beyond it."""
        base=(world_point-self.pose[:2])@rotation(self.pose[2])
        point=(base-self.origin)@rotation(self.yaw)
        angle=math.atan2(point[1],point[0]);middle=self.angle_min+(len(self.ranges)-1)*self.increment/2
        index=int(round((middle+wrap(angle-middle)-self.angle_min)/self.increment))
        if not 0<=index<len(self.ranges):return False
        measured=self.ranges[index]
        return bool(math.isfinite(measured) and measured >= np.linalg.norm(point)+.02)


class View:
    def __init__(self,scans,pose,cfg,age):
        self.pose=np.asarray(pose);self.cfg=cfg;self.age=max(0.,age);self.scans=scans
        world=[s.points for s in scans]
        self.sources = [(len(scan.points), 'lidar_current' if i == len(scans)-1 else 'lidar_history',
                         getattr(scan, 'stamp', None)) for i, scan in enumerate(scans)]
        self.gap_options = None
        self.world=np.vstack(world) if world else np.empty((0,2))
        self.points=(self.world-self.pose[:2])@rotation(self.pose[2])
        self.latest_points=((scans[-1].points-self.pose[:2])@rotation(self.pose[2])
                            if scans else np.empty((0,2)))

    def clearance_points(self, heading=0., margin=None):
        p=self.points@rotation(heading)
        margin=self.cfg.side_margin if margin is None else margin
        # Only points ahead of the bumper (less 2 cm) are in front. Points beside the front
        # half of the body cannot be hit by driving straight on; turns are checked by
        # rotation_clear. Run 10e: a box beside the rover gave "Emergency front clearance"
        # with nothing in front.
        return p, (p[:,0]>self.cfg.half_length-.02)&(abs(p[:,1])<self.cfg.half_width+margin)

    def clearance(self, heading=0., margin=None):
        p, front = self.clearance_points(heading, margin)
        return float(p[front, 0].min()-self.cfg.half_length) if front.any() else math.inf

    def goal_clearance(self, heading, distance):
        """Clearance to points the rover could hit before its centre reaches the goal."""
        p, front = self.clearance_points(heading)
        front &= p[:,0] <= distance + self.cfg.half_length
        return float(p[front,0].min()-self.cfg.half_length) if front.any() else math.inf

    def occupied_goal_standoff(self, heading, distance):
        """Signed travel to a fresh goal blocker with the requested bumper clearance."""
        p = self.latest_points @ rotation(heading)
        front = ((p[:,0] > self.cfg.half_length-.02) &
                 (abs(p[:,1]) < self.cfg.half_width+self.cfg.side_margin))
        front &= p[:,0] <= distance + self.cfg.half_length
        if not front.any():
            return None
        nearest = p[np.flatnonzero(front)[np.argmin(p[front, 0])]]
        # Along the route: the first thing in the rover's corridor ends this close before the
        # goal. Straight-line distance from one returned point made a box on the goal depend
        # on which of its corner points happened to be nearest.
        if distance - nearest[0] > self.cfg.occupied_goal_radius_m:
            return None
        return float(nearest[0]-self.cfg.half_length-self.cfg.occupied_goal_clearance_m)

    def point_evidence(self, indices):
        """Return robot-frame coordinates and acquisition provenance for selected points."""
        intervals = []
        end = 0
        for count, source, stamp in self.sources:
            intervals.append((end, end+count, source, stamp))
            end += count
        return [
            dict(point_base_m=self.points[i].tolist(), source=source, stamp_s=stamp)
            for i in indices for start, end, source, stamp in intervals if start <= i < end
        ]

    def clearance_evidence(self, heading=0., margin=None):
        p, front = self.clearance_points(heading, margin)
        indices = np.flatnonzero(front)
        nearest = indices[np.argmin(p[indices, 0])] if len(indices) else None
        return dict(heading_rad=float(heading),
                    corridor_half_width_m=self.cfg.half_width+(self.cfg.side_margin if margin is None else margin),
                    measured_m=float(p[nearest, 0]-self.cfg.half_length) if nearest is not None else None,
                    points=self.point_evidence([nearest]) if nearest is not None else [])

    def rotation_evidence(self):
        radii = np.linalg.norm(self.points, axis=1)
        indices = np.flatnonzero(radii < self.cfg.radius)
        ordered = indices[np.argsort(radii[indices])]
        return dict(measured_m=float(radii[ordered[0]]) if len(ordered) else None,
                    threshold_m=self.cfg.radius, points=self.point_evidence(ordered[:8]))

    def coverage(self,heading,distance):
        distance=max(self.cfg.half_length+.2,distance)
        targets=np.column_stack((np.full(9,distance),np.linspace(-self.cfg.half_width,self.cfg.half_width,9)))
        world=targets@rotation(heading+self.pose[2]).T+self.pose[:2]
        return sum(any(s.observed(point) for s in self.scans) for point in world)/len(world)

    def segment_blockers(self, heading, distance):
        p=self.points@rotation(heading)
        return (p[:,0]>0)&(p[:,0]<distance+self.cfg.half_length)&(
            abs(p[:,1])<self.cfg.half_width+self.cfg.side_margin)

    def segment_clear(self,heading,distance):
        return (not self.segment_blockers(heading, distance).any()
                and self.coverage(heading,distance)>=self.cfg.minimum_coverage)

    def rejoin_clear(self, heading, distance):
        """Check the footprint corridor and ray visibility, including occluded space."""
        if not self.rotation_clear() or self.segment_blockers(heading, distance).any():
            return False
        # The robot already occupies the first part of the corridor. Sample the
        # remainder, including the front overhang at the end of the planned leg.
        end = distance + self.cfg.half_length
        start = min(end, self.cfg.half_length + .10)
        width = self.cfg.half_width + self.cfg.side_margin
        for x in np.linspace(start, end, max(2, math.ceil((end-start)/.15)+1)):
            for y in np.linspace(-width, width, 5):
                world = np.array([x, y]) @ rotation(heading+self.pose[2]).T + self.pose[:2]
                if not self.scans or not self.scans[-1].visible_free(world):
                    return False
        return True

    def sidestep_evidence(self, side, distance, clear):
        heading = side*math.pi/2
        entry = dict(distance_m=distance, clear=clear, heading_rad=heading)
        if distance > self.cfg.sidestep_max:
            return dict(entry, rejected_by='sidestep_distance_limit')
        indices = np.flatnonzero(self.segment_blockers(heading, distance))
        coverage = self.coverage(heading, distance)
        return dict(entry, coverage=coverage, points=self.point_evidence(indices[:12]),
                    rejected_by='obstacle' if len(indices) else
                    'unobserved_corridor' if not clear else None)

    def rotation_clear(self):
        return not np.any(np.linalg.norm(self.points,axis=1)<self.cfg.radius)

    def side_distance(self,side,route_heading=0.,goal_distance=None):
        p=self.points@rotation(route_heading)
        clearance=(self.clearance(route_heading) if goal_distance is None else
                   self.goal_clearance(route_heading,goal_distance))
        if not math.isfinite(clearance):return math.inf
        front=clearance+self.cfg.half_length
        p=p[(p[:,0]>max(.05,front-.12))&
            (p[:,0]<front+.30)&(abs(p[:,1])<.9)]
        if not len(p):
            return max(self.cfg.sidestep_min,.20+self.cfg.half_width+self.cfg.side_margin+.05)
        # The nearest free lane on that side: the smallest offset whose corridor holds none of
        # these points. Using the farthest point within 0.9 m instead counted an unrelated box
        # on that side as part of the obstacle: it made a 5 cm shift look like 1.07 m (over
        # sidestep_max), so the rover went 0.78 m the other way, away from the goal, and
        # then back, four times (simulated cluttered goal).
        lateral=side*p[:,1];width=self.cfg.half_width+self.cfg.side_margin
        lanes=np.sort(lateral[lateral+width>0]+width+1e-3)
        lane=next((float(c) for c in lanes if not np.any(abs(lateral-c)<width)),math.inf)
        return max(self.cfg.sidestep_min,lane+.05)

    def bypass(self, side, route_heading, goal_distance=None):
        """Find a clear diagonal to the required lateral offset, in 1 degree steps."""
        relative_route = wrap(route_heading - self.pose[2])
        offset = self.side_distance(side, relative_route, goal_distance)
        if offset > self.cfg.sidestep_max:
            return None
        def candidate(degrees):
            angle = math.radians(degrees)
            distance = offset / math.sin(angle)
            # Bound the forward excursion and include stopping room at the end.
            if distance > self.cfg.bypass_max_distance:
                return None
            if goal_distance is not None and distance*math.cos(angle) >= goal_distance-self.cfg.goal_tolerance_m:
                return None
            heading = wrap(relative_route + side * angle)
            if not self.segment_clear(heading, distance + self.cfg.stop_clearance):
                return None
            return angle, distance
        for degrees in range(1, 91):
            if candidate(degrees) is not None:
                # Check the margin separately: a larger angle can meet another obstacle.
                result = candidate(min(90., degrees + self.cfg.bypass_angle_margin_deg))
                if result is not None:
                    return result
        return None

    def gap_sides(self):
        """Measured (right edge, left edge) of the gap around the rover, in its own frame, or None.

        Uses LiDAR points beside and just ahead of the rover: the nearest on each side,
        taking the third nearest so a single noisy return does not decide. Returns None
        unless both sides are seen and the opening is at least the rover's width.
        """
        p=self.points;near=(p[:,0]>-.05)&(p[:,0]<.90)
        left=np.sort(p[near&(p[:,1]>0)&(p[:,1]<.60),1]);right=np.sort(p[near&(p[:,1]<0)&(p[:,1]>-.60),1])[::-1]
        if len(left)<3 or len(right)<3:return None
        r,l=float(right[2]),float(left[2])
        return (r,l) if l-r>=2*self.cfg.half_width else None

    def escape_direction(self,route,free,excluded=()):
        """First clear direction, in degrees-from-the-route steps of LOOK_STEP_DEG, as an angle
        from the route (radians), or None. `route` is the route direction relative to the
        robot; `free` (+1 left, -1 right) is tried first at each step. Clear: nothing within
        stop_clearance + ESCAPE_M ahead of the bumper across the rover plus side margin,
        and that strip observed by the LiDAR (segment_clear)."""
        order=[0]
        for k in range(LOOK_STEP_DEG,181,LOOK_STEP_DEG):
            order+=[free*k] if k==180 else [free*k,-free*k]
        for deg in order:
            if round(deg)%360 in {e%360 for e in excluded}:continue
            relative=wrap(route+math.radians(deg))
            if self.clearance(relative)>self.cfg.stop_clearance+ESCAPE_M and self.segment_clear(relative,ESCAPE_M):
                return math.radians(deg)
        return None

    def freer_side(self):
        """+1 (left) or -1 (right): the side with fewer LiDAR points within 1.2 m; right on a tie."""
        p=self.points;near=(np.linalg.norm(p,axis=1)<1.2)&(p[:,0]>-.3)
        return 1 if np.sum(near&(p[:,1]>0))<np.sum(near&(p[:,1]<0)) else -1

    def rear_blockers(self, distance):
        p=self.points
        return (p[:,0]<-self.cfg.half_length+.02)&(p[:,0]>-self.cfg.half_length-distance)&(
            abs(p[:,1])<self.cfg.half_width+.02)

    def rear_clear(self,distance):
        """Nothing measured within `distance` behind the rover, across its width plus 2 cm."""
        return not self.rear_blockers(distance).any()

    def gap_plan(self,heading):
        """Plan a pass through a gap between two obstacles, or return None.

        `heading` is the blocked route direction relative to the robot. In route
        coordinates (x along the route), a lateral offset y is a gap when a corridor
        parallel to the route at y is clear from an entry point in front of the
        obstacles until gap_exit beyond them, obstacles lie on both sides of it, and
        the drive from the robot to the entry point is clear. The middle of the run
        of such offsets nearest the route wins.
        Returns (entry heading relative to robot, entry distance, through distance).
        """
        cfg=self.cfg;front=self.clearance(heading)+cfg.half_length
        # Only obstacles within the lookahead form a gap (run 10e planned a "gap" in front
        # of obstacles 8 m away from STOP, with its entry point 5.5 m ahead).
        self.gap_options = None
        if not math.isfinite(front) or front-cfg.half_length>cfg.gap_lookahead:return None
        q=self.points@rotation(heading)
        offsets=np.arange(-cfg.gap_max_offset,cfg.gap_max_offset+1e-9,.02)
        plans=[self.gap_offset(q,heading,front,y) for y in offsets]
        # Every check is per offset, so the chosen middle of a run is itself usable.
        runs,start=[],None
        for i,plan in enumerate(plans+[None]):
            if plan is not None and start is None:start=i
            if plan is None and start is not None:runs.append(offsets[(start+i-1)//2]);start=None
        self.gap_options = dict(tested_offsets=len(offsets), viable_offsets_m=[
            float(offset) for offset, plan in zip(offsets, plans) if plan is not None])
        if not runs:return None
        y=min(runs,key=abs);entry,through=self.gap_offset(q,heading,front,y)
        left, right = self.gap_side_masks(q, front, y)
        self.gap_options.update(selected_offset_m=float(y), entry_forward_m=float(entry),
                                through_m=float(through),
                                left_points=self.point_evidence(np.flatnonzero(left)[:24]),
                                right_points=self.point_evidence(np.flatnonzero(right)[:24]))
        return heading+math.atan2(y,entry),math.hypot(entry,y),through

    def gap_offset(self,q,heading,front,y):
        """(entry, through) when lateral offset y (route coordinates) is a usable gap, else None.

        The obstacles beside the gap may be staggered, up to obstacle_length nearer than
        the obstacle on the route. The entry point is placed in front of the nearest of
        them, so the rover lines up before reaching any of them.
        """
        cfg=self.cfg;corridor=cfg.half_width+cfg.gap_margin;d=q[:,1]-y
        if abs(y)<corridor:return None
        left, right = self.gap_side_masks(q, front, y)
        if not (left.any() and right.any()):return None
        near=min(front,float(q[left|right,0].min()))
        entry=near-cfg.half_length-cfg.stop_clearance-cfg.gap_runup
        if entry<=0 or abs(math.atan2(y,entry))>cfg.gap_max_angle:return None
        through=front+cfg.obstacle_length+cfg.gap_exit-entry
        channel=(q[:,0]>entry-cfg.half_length)&(q[:,0]<entry+through+cfg.half_length)
        if np.any(channel&(abs(d)<corridor)):return None
        return (entry,through) if self.gap_reachable(heading,entry,through,y) else None

    def gap_side_masks(self, q, front, offset):
        cfg = self.cfg
        corridor = cfg.half_width + cfg.gap_margin
        lateral = q[:, 1] - offset
        near_row = (q[:, 0] > front-cfg.obstacle_length) & (q[:, 0] < front+cfg.obstacle_length+.05)
        left = near_row & (lateral >= corridor) & (lateral < corridor+cfg.gap_side_window)
        right = near_row & (lateral <= -corridor) & (lateral > -corridor-cfg.gap_side_window)
        return left, right

    def gap_reachable(self,heading,entry,through,y):
        """The drive to the entry point is clear, also for the stop clearance beyond it that the
        forward speed limit keeps, and the scan has observed the far side of the gap."""
        # segment_clear reaches half_length past the distance, so this covers the bumper
        # at the entry point plus stop_clearance.
        if not self.segment_clear(heading+math.atan2(y,entry),
                                  math.hypot(entry,y)+self.cfg.stop_clearance):return False
        far=np.array([[entry+through*f,y] for f in (.5,1.)])@rotation(heading+self.pose[2]).T
        return all(any(s.observed(p+self.pose[:2]) for s in self.scans) for p in far)


class Centring:
    """Put the goal under the rover's centre after arriving within the goal tolerance.

    Run 2 on 30 Nov stopped on the 8 cm edge of the tolerance circle. Here: hold still,
    average the goal offset (the EKF wobbles a few cm), finish within centre_tolerance_m,
    otherwise nudge towards it and measure again.
    """

    def __init__(self, cfg, occupied=False):
        self.cfg = cfg
        # Occupied goal: creep towards it until blocked, then end as GOAL_OCCUPIED (as close
        # as the obstacle allows) unless the goal itself comes within centre_tolerance_m.
        self.occupied = occupied
        self.phase, self.samples, self.hold_since, self.last = 'hold', [], None, None
        self.attempts, self.done, self.result, self.note = 0, False, None, ''

    def step(self, pose, goal, view, now, yaw_rate, measured_speed, turn_ok):
        """Returns (v, w, reason)."""
        cfg = self.cfg
        if self.last is not None and now - self.last > .5:
            # Paused (camera search, input hold): measure again from standing still.
            self.phase, self.samples, self.hold_since = 'hold', [], None
        self.last = now
        if self.phase == 'hold':
            if abs(measured_speed) > .02 or abs(yaw_rate) > .05:
                self.samples, self.hold_since = [], None
                return 0., 0., 'Centring: settling before measuring'
            if self.hold_since is None:
                self.hold_since = now
            self.samples.append(np.asarray(goal, float) - pose[:2])
            if now - self.hold_since < cfg.centre_hold_s:
                return 0., 0., f'Centring: averaging the position ({now - self.hold_since:.1f} s)'
            offset = np.mean(self.samples, axis=0)
            self.result = float(np.linalg.norm(offset))
            self.samples, self.hold_since = [], None
            if self.result <= cfg.centre_tolerance_m or self.attempts >= cfg.centre_attempts:
                self.done = True
                return 0., 0., f'Centring: {self.result:.3f} m from the goal'
            self.attempts += 1
            heading = pose[2]
            angle = math.atan2(offset[1], offset[0])
            forward = abs(wrap(angle - heading)) <= math.pi / 2
            if turn_ok:
                self.face = angle if forward else wrap(angle + math.pi)
                self.distance, self.direction = min(self.result, .15), (1 if forward else -1)
                self.phase = 'turn'
            else:
                # Turning is not safe here: correct the part of the offset along the heading.
                along = float(offset @ np.array([math.cos(heading), math.sin(heading)]))
                self.distance, self.direction = min(abs(along), .15), (1 if along >= 0 else -1)
                self.start, self.move_heading, self.phase = pose[:2].copy(), heading, 'move'
            return 0., 0., f'Centring: {self.result:.3f} m off, nudge {self.attempts}'
        if self.phase == 'turn':
            error = wrap(self.face - pose[2])
            if not turn_ok:
                self.phase = 'hold'          # something came close: measure again, then decide
                return 0., 0., 'Centring: turning circle not clear'
            if abs(error) <= math.radians(2):
                if abs(yaw_rate) < .05:
                    self.start, self.move_heading, self.phase = pose[:2].copy(), pose[2], 'move'
                    return 0., 0., 'Centring: facing the goal'
                return 0., 0., 'Centring: settling the turn'
            turn = float(np.clip(1.5 * error, -.3, .3))
            if abs(turn) < .08:
                turn = math.copysign(.08, error)
            return 0., turn, f'Centring: turning {math.degrees(error):+.0f} degrees'
        # move
        direction = np.array([math.cos(self.move_heading), math.sin(self.move_heading)])
        remaining = self.distance - self.direction * float((pose[:2] - self.start) @ direction)
        if remaining <= .005:
            self.phase = 'hold'
            return 0., 0., 'Centring: nudge done, measuring again'
        room = nudge_room(view, cfg, self.direction)
        if room <= .01:
            self.done, self.note = True, '; nudge blocked'
            self.result = float(np.linalg.norm(np.asarray(goal, float) - pose[:2]))
            return 0., 0., 'Centring: nudge blocked, finishing here'
        remaining = min(remaining, room)
        speed = min(cfg.centre_speed, max(.02, remaining))
        return (self.direction * speed, float(np.clip(1.5 * wrap(self.move_heading - pose[2]), -.2, .2)),
                f'Centring: nudging {100 * remaining:.0f} cm {"forward" if self.direction > 0 else "back"}')


def nudge_room(view, cfg, direction):
    """Free travel for a centring nudge (forward +1, back -1): to the nearest LiDAR point in a
    corridor widened by the body margin, less the body margin."""
    p = view.points
    width = cfg.half_width + cfg.side_margin + cfg.body_margin_m / 2
    if direction > 0:
        ahead = (p[:, 0] > cfg.half_length - .02) & (abs(p[:, 1]) < width)
        gap = float(p[ahead, 0].min()) - cfg.half_length if ahead.any() else math.inf
    else:
        behind = (p[:, 0] < -cfg.half_length + .02) & (abs(p[:, 1]) < width)
        gap = -float(p[behind, 0].max()) - cfg.half_length if behind.any() else math.inf
    return gap - cfg.body_margin_m


def centring_turn_clear(view, cfg):
    """Nothing within the turning circle plus the body margin (another rover's wheels)."""
    return not np.any(np.linalg.norm(view.points, axis=1) < cfg.radius + cfg.body_margin_m)


def start_occupied_centring(controller, now):
    """Goal occupied: creep as close as the obstacle allows instead of ending at the standoff.
    With centring off (code default) this ends at once as before."""
    cfg = controller.cfg
    if cfg.centre_tolerance_m >= cfg.goal_tolerance_m:
        return False
    controller.centring = Centring(cfg, occupied=True)
    controller.change('CENTRE', now, 'Goal occupied: creeping as close as the obstacle allows')
    return True


def centring_arrival(controller, distance, now, source):
    """Shared arrival rule for both controllers: DONE at the tolerance edge (centring off), or
    start centring there and declare DONE once the Centring has finished."""
    cfg = controller.cfg
    if controller.state == 'CENTRE':
        centring = controller.centring
        if centring.done:
            if centring.occupied and centring.result > cfg.centre_tolerance_m:
                controller.change('GOAL_OCCUPIED', now, f'Goal occupied: stopped {centring.result:.3f} m from it, '
                                  f'as close as the obstacle allows ({centring.attempts} nudge(s){centring.note})')
                return False
            controller.change('DONE', now, f'{source} target reached: centred {centring.result:.3f} m from '
                              f'the goal after {centring.attempts} nudge(s){centring.note}')
            return True
        return False
    if distance <= cfg.goal_tolerance_m + 1e-9:
        if cfg.centre_tolerance_m >= cfg.goal_tolerance_m:
            controller.change('DONE', now, f'{source} target reached: {distance:.3f} m '
                              f'<= {cfg.goal_tolerance_m:.3f} m')
            return True
        controller.centring = Centring(cfg)
        controller.change('CENTRE', now, f'Within {cfg.goal_tolerance_m:.2f} m: centring on the goal')
    return False


class Controller:
    def __init__(self,cfg=None):
        self.cfg=cfg or Settings();self.state='IDLE';self.reason='Call start when LiDAR, gyro and odometry are available'
        self.side=0;self.passes=0;self.target=None;self.side_choices={};self.side_blocked_since=None;self.backoff_start=None
        self.stop_blocked_since=None;self.look_free=-1;self.look_excluded=set();self.look_target=None;self.now=0.
        self.rejoin_clear_since=None
        self.decision = None

    @property
    def active(self):return self.state not in ('IDLE','DONE','FAULT','GOAL_OCCUPIED')

    def start(self,pose,now):
        self.goal=np.array([self.cfg.goal_distance,0.]);self.started=now;self.passes=0;self.side=0
        self.leg_heading=0.;self.target=self.goal.copy();self.change('APPROACH',now,'Driving to original endpoint')
        self.best_distance=math.inf;self.best_position=np.array(pose[:2],dtype=float);self.best_improved_at=now;self.best_mark=math.inf
        self.return_blocked_since=None
        self.progress_pose=np.array(pose);self.progress_at=now

    def set_goal(self,goal):
        """Update the goal representation without changing a committed bypass."""
        goal=np.asarray(goal,dtype=float)
        if goal.shape!=(2,) or not np.isfinite(goal).all():
            raise ValueError('Goal must contain two finite coordinates')
        self.goal=goal.copy()
        if self.state in ('APPROACH','REJOIN'):
            self.target=self.goal.copy()

    def change(self,state,now,reason):
        self.state=state;self.entered=now;self.reason=reason;self.settled_since=None
        if state in ('TURN_OUT','REPLAN','RELOCALIZE'):self.rejoin_clear_since=None

    def stop(self):
        self.state='IDLE';self.reason='Mission stopped';self.target=None

    def fail(self,reason):
        self.state='FAULT';self.reason=reason;return 0.,0.

    def finish_if_at_goal(self,distance,now,source='Estimated'):
        """Arrival takes priority over every active manoeuvre, including backing up."""
        if not self.active:
            return False
        if not math.isfinite(distance) or distance<0:
            raise ValueError('Goal distance must be finite and nonnegative')
        return centring_arrival(self,distance,now,source)

    def speed_limit(self,available,ceiling,age):
        a=self.cfg.braking_deceleration;t=self.cfg.reaction_time+age
        return min(ceiling,max(0.,math.sqrt((a*t)**2+2*a*max(0.,available))-a*t))

    def note_clearance(self, kind, view, threshold, heading=0., margin=None, **options):
        self.decision = dict(kind=kind, check='bumper_clearance',
                             clearance=view.clearance_evidence(heading, margin),
                             threshold_m=threshold, options=options)

    def rejoin_route(self, pose, view):
        """Return the observed route to the goal or to a safe occupied-goal stop."""
        delta = self.goal - pose[:2]
        distance = float(np.linalg.norm(delta))
        heading = wrap(math.atan2(delta[1], delta[0]) - pose[2])
        if view.rejoin_clear(heading, min(distance, self.cfg.rejoin_check_distance)):
            return 'direct', distance
        if distance <= self.cfg.rejoin_check_distance:
            standoff = view.occupied_goal_standoff(heading, distance)
            if standoff is not None and standoff >= 0. and view.rejoin_clear(heading, standoff):
                return 'occupied', standoff
        return None

    def turn(self,pose,view,now,yaw_rate,next_state):
        error=wrap(self.turn_heading-pose[2])
        if not view.rotation_clear():
            # Run 10g: TURN_OUT waited here for good. Back up until the turn is possible.
            return self.back_off(pose,view,now,'Something inside the turning circle')
        # Hysteresis: once inside the tolerance, settling continues within twice it.
        # Otherwise gyro drift at the band edge restarts the settle timer forever.
        band=self.cfg.heading_tolerance*(2 if self.settled_since is not None else 1)
        if abs(error)<=band:
            if abs(yaw_rate)<.08:
                if self.settled_since is None:self.settled_since=now
                if now-self.settled_since>=self.cfg.settle_time:
                    self.leg_start=pose[:2].copy();self.change(next_state,now,'Turn finished using gyro angle')
            return 0.,0.
        self.settled_since=None
        speed=min(self.cfg.angular_speed,math.sqrt(2*self.cfg.angular_acceleration*abs(error)),max(.10,1.8*abs(error)))
        self.reason=f'Turning: {math.degrees(error):.1f} degrees remaining'
        return 0.,math.copysign(speed,error)

    def forward(self,pose,view,heading,remaining,ceiling,margin=None,goal_limited=False,
                stop_clearance=None):
        stop_clearance=self.cfg.stop_clearance if stop_clearance is None else stop_clearance
        error=wrap(heading-pose[2])
        if abs(error)>.20:
            if view.rotation_clear():
                self.reason=f'{self.state}: turning {math.degrees(error):+.0f} degrees towards the target'
                return 0.,float(np.clip(1.8*error,-self.cfg.angular_speed,self.cfg.angular_speed))
            # Something within the turning circle (run 10f: after the gap, in REJOIN, it waited
            # here silently for good). If the way ahead is clear, turn while creeping forward,
            # which moves the rover away from it; otherwise back up until it can turn.
            if view.clearance()>stop_clearance+.15:
                self.reason=f'{self.state}: too close to turn on the spot; turning while moving'
                return ARC_SPEED,float(np.clip(1.5*error,-.3,.3))
            return self.back_off(pose,view,self.now,'Something inside the turning circle')
        clearance=view.goal_clearance(error,remaining) if goal_limited else view.clearance(error,margin)
        allowed=min(remaining,clearance-stop_clearance)
        speed=self.speed_limit(allowed,ceiling,view.age)
        if clearance <= stop_clearance:
            self.note_clearance('hold', view, stop_clearance, error, margin)
        horizon=self.cfg.half_length+stop_clearance+(self.cfg.reaction_time+view.age)*speed+speed**2/(2*self.cfg.braking_deceleration)
        if goal_limited:horizon=min(horizon,remaining+self.cfg.half_length)
        if view.coverage(error,horizon)<self.cfg.minimum_coverage:
            self.reason='Forward LiDAR sector not observed; waiting';return 0.,0.
        self.reason=f'{self.state}: clearance {clearance:.2f} m, remaining {remaining:.2f} m'
        return speed*max(0.,math.cos(error)),float(np.clip(1.5*error,-.3,.3)) if abs(error)>.025 else 0.

    def step(self,pose,view,now,yaw_rate=0.,measured_speed=0.,arrival_distance=None):
        if not self.active or self.state == 'RELOCALIZE':return 0.,0.
        self.now=now
        self.decision = None
        pose=np.asarray(pose)
        # ROS supplies the validated FUSED distance. Standalone simulations retain local arrival.
        distance=float(np.linalg.norm(self.goal-pose[:2])) if arrival_distance is None else arrival_distance
        if self.finish_if_at_goal(distance,now,'Estimated' if arrival_distance is None else 'FUSED'):
            return 0.,0.
        if not self.active:return 0.,0.   # ended inside the arrival check (occupied goal)
        if self.state=='CENTRE':
            v,w,self.reason=self.centring.step(pose,self.goal,view,now,yaw_rate,measured_speed,
                                               centring_turn_clear(view,self.cfg))
            return v,w
        if now-self.started>self.cfg.mission_timeout:return self.fail('Mission timeout')
        # Closest approach so far, and when it last got 3 cm closer than at the previous mark
        # (a steady approach gains about 1 cm per step, which must count too).
        if distance<self.best_distance:
            self.best_distance=distance;self.best_position=pose[:2].copy()
        if distance<self.best_mark-.03:
            self.best_mark=distance;self.best_improved_at=now
        if self.state=='RETURN' or (self.best_distance<=self.cfg.blocked_finish_m
                and now-self.best_improved_at>=self.cfg.final_attempt_s):
            return self.return_to_best(pose,view,now,distance)
        if np.linalg.norm(pose[:2]-self.progress_pose[:2])>.03 or abs(wrap(pose[2]-self.progress_pose[2]))>.05:
            self.progress_pose=pose.copy();self.progress_at=now
        if now-self.progress_at>25 and abs(measured_speed)>.03:return self.fail('No position progress despite measured motion')
        margin=0. if self.state=='GAP_THROUGH' else None
        # A turn on the spot does not move the bumper forward, and turn() checks the turning
        # circle before every command. A box corner within the side margin but outside that
        # circle used to stop a sidestep turn half way, with the rear blocked: the rover then
        # chose new look directions without ever moving (simulated, 150 s).
        turning=self.state in ('TURN_OUT','LOOK','GAP_ALIGN') and view.rotation_clear()
        if not turning and view.clearance(0.,margin)<self.cfg.emergency_clearance:
            self.rejoin_clear_since=None
            # Something this close ahead is also inside the turning circle, so the only way
            # out is back (runs 10d and 10g waited here for good).
            return self.back_off(pose,view,now,'Emergency front clearance', margin)
        # A back-up continues until the rover can turn again; only then is it finished.
        if view.rotation_clear():self.backoff_start=None
        if self.state in ('APPROACH','REJOIN'):
            delta=self.goal-pose[:2];distance=float(np.linalg.norm(delta))
            heading=math.atan2(delta[1],delta[0]);error=wrap(heading-pose[2])
            if distance<=self.cfg.rejoin_check_distance:
                standoff=view.occupied_goal_standoff(error,distance)
                if standoff is not None:
                    if standoff < -.02:
                        return self.back_off(pose,view,now,'Occupied goal closer than 10 cm')
                    if standoff<=.015 and abs(error)<.20:
                        if abs(measured_speed)>.05:
                            self.settled_since=None
                            return 0.,0.
                        if self.settled_since is None:self.settled_since=now
                        if now-self.settled_since>=self.cfg.settle_time:
                            if not start_occupied_centring(self,now):
                                self.change('GOAL_OCCUPIED',now,
                                    'Goal occupied; stopped with 10 cm bumper clearance')
                        return 0.,0.
                    if view.rejoin_clear(error,standoff):
                        self.settled_since=None
                        return self.forward(pose,view,heading,distance,self.cfg.avoidance_speed,
                                            goal_limited=True,
                                            stop_clearance=self.cfg.occupied_goal_clearance_m)
            self.settled_since=None
            # Run 4 stopped 7 cm from tag 0's stand, inside the turning circle, and had to back up.
            stop_clearance=(max(self.cfg.stop_clearance_far,self.cfg.stop_clearance)
                            if distance>self.cfg.rejoin_check_distance else self.cfg.stop_clearance)
            if abs(error)<.20:
                clearance = view.goal_clearance(error,distance)
                stop_threshold = stop_clearance + self.cfg.distance_tolerance
                # Only plan around an obstacle if it would bring the rover within
                # the stopping threshold before or at the goal.
                gap_threshold = min(self.cfg.gap_lookahead, distance + stop_threshold)
                if clearance <= gap_threshold and self.enter_gap(pose, view, heading, now, gap_threshold):
                    return 0.,0.
                if clearance <= stop_threshold:
                    self.note_clearance('stop', view, stop_threshold, error, gap=view.gap_options)
                    self.leg_heading=heading;self.change('STOP',now,'Stopping before obstacle');return 0.,0.
            return self.forward(pose,view,heading,distance,self.cfg.speed,goal_limited=True,
                                stop_clearance=stop_clearance)
        if self.state=='STOP':
            if abs(measured_speed)>.05:return 0.,0.
            if self.settled_since is None:self.settled_since=now
            if now-self.settled_since<self.cfg.settle_time:return 0.,0.
            if self.resume_direct_if_clear(pose,view,now):return 0.,0.
            goal_distance=float(np.linalg.norm(self.goal-pose[:2]))
            self.leg_heading=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0])
            relative=wrap(self.leg_heading-pose[2])
            facing=abs(relative)<=.20
            unobserved=not math.isfinite(view.goal_clearance(relative,goal_distance))
            if not facing and view.rotation_clear() and (unobserved or goal_distance<=self.cfg.blocked_finish_m):
                # The rover's body hides the LiDAR rays behind it, so a route to a goal beside or
                # behind it never counts as observed: face the goal, then judge the route
                # (runs 1 and 3 waited here until the mission ended).
                self.stop_blocked_since=None
                self.reason=f'Turning {math.degrees(relative):+.0f} degrees to face the goal before judging the route'
                return 0.,float(np.clip(1.8*relative,-self.cfg.angular_speed,self.cfg.angular_speed))
            if unobserved:
                if not facing:
                    return self.back_off(pose,view,now,'Something inside the turning circle')
                # Facing the goal and still not observed: wait briefly, then look around.
                if self.stop_blocked_since is None:self.stop_blocked_since=now
                if now-self.stop_blocked_since>=LOOK_WAIT_S:
                    self.stop_blocked_since=None
                    return self.start_look(pose,view,now)
                self.reason='No obstacle before goal, but direct route is not fully observed; waiting'
                return 0.,0.
            if self.enter_gap(pose,view,self.leg_heading,now):
                return 0.,0.
            candidates=[];self.side_choices={}
            for side in (-1,1):
                offset=view.side_distance(side,relative,goal_distance)
                plan=view.bypass(side,self.leg_heading,goal_distance)
                self.side_choices['right' if side<0 else 'left']=dict(distance_m=offset,clear=plan is not None)
                if plan is not None:candidates.append((plan[0],side,plan[1]))
            if not candidates:
                # Wait briefly in case it is a person; then look around instead of staring
                # at the same blocked view until the mission timeout (run 10e). This applies
                # near the goal too: a row of boxes in front of it held the rover there for good.
                if self.stop_blocked_since is None:self.stop_blocked_since=now
                if now-self.stop_blocked_since>=LOOK_WAIT_S:
                    self.stop_blocked_since=None
                    return self.start_look(pose,view,now)
                self.reason=('No safe goal-bounded bypass; waiting before looking around'
                             if goal_distance<=self.cfg.rejoin_check_distance else
                             'Both sidestep corridors blocked/unobserved; waiting for clearance')
                return 0.,0.
            self.stop_blocked_since=None
            smallest=min(p[0] for p in candidates)
            angle,self.side,distance=next((p for p in candidates if p[1]<0 and p[0]<=smallest+math.radians(1)),min(candidates))
            self.side_length=distance;self.turn_heading=wrap(self.leg_heading+self.side*angle)
            self.target=pose[:2]+distance*np.array([math.cos(self.turn_heading),math.sin(self.turn_heading)])
            sides = {
                name: view.sidestep_evidence(sign, self.side_choices[name]['distance_m'],
                                             self.side_choices[name]['clear'])
                for name, sign in (('right', -1), ('left', 1))
            }
            self.note_clearance('sidestep', view, None, wrap(self.leg_heading-pose[2]),
                                gap=view.gap_options, gap_lookahead_m=self.cfg.gap_lookahead,
                                sides=sides, selected_side='right' if self.side < 0 else 'left',
                                selected_angle_deg=math.degrees(angle), diagonal_distance_m=distance,
                                sidestep_max_m=self.cfg.sidestep_max,
                                minimum_coverage=self.cfg.minimum_coverage)
            self.decision['check'] = 'sidestep_corridors'
            self.change('TURN_OUT',now,'Committed to diagonal bypass');return 0.,0.
        if self.state=='TURN_OUT':return self.turn(pose,view,now,yaw_rate,'SIDESTEP')
        if self.state=='SIDESTEP':
            progress=float((pose[:2]-self.leg_start)@np.array([math.cos(self.turn_heading),math.sin(self.turn_heading)]))
            remaining=self.side_length-progress
            along=np.array([math.cos(self.leg_heading),math.sin(self.leg_heading)])
            if remaining<=self.cfg.distance_tolerance or float((self.goal-pose[:2])@along)<=self.cfg.goal_tolerance_m:
                self.change('REPLAN',now,'Diagonal finished; checking a new route to goal');return 0.,0.
            route=self.rejoin_route(pose,view)
            if route is not None:
                if self.rejoin_clear_since is None:self.rejoin_clear_since=now
                if now-self.rejoin_clear_since>=self.cfg.rejoin_clear_time:
                    self.change('REPLAN',now,
                        'Goal route clear during sidestep; stopping to confirm rejoin')
                    return 0.,0.
            else:
                self.rejoin_clear_since=None
            if view.clearance()<=self.cfg.stop_clearance+self.cfg.distance_tolerance:
                # A blocked diagonal needs a fresh route decision from this position.
                if self.side_blocked_since is None:self.side_blocked_since=now
                if now-self.side_blocked_since>=SIDESTEP_BLOCKED_S:
                    self.side_blocked_since=None
                    self.note_clearance('stop', view, self.cfg.stop_clearance+self.cfg.distance_tolerance)
                    self.change('REPLAN',now,'Diagonal blocked; checking a new route to goal');return 0.,0.
                self.note_clearance('hold', view, self.cfg.stop_clearance+self.cfg.distance_tolerance)
                self.reason='Sidestep path became blocked; waiting';return 0.,0.
            self.side_blocked_since=None
            return self.forward(pose,view,self.turn_heading,remaining,self.cfg.avoidance_speed)
        if self.state=='REPLAN':
            if abs(measured_speed)>.05:return 0.,0.
            route=self.rejoin_route(pose,view)
            if route is not None:
                if self.rejoin_clear_since is None:self.rejoin_clear_since=now
                if now-self.rejoin_clear_since>=self.cfg.rejoin_clear_time:
                    self.passes+=1;self.target=self.goal.copy()
                    self.change('REJOIN',now,'Route to goal is clear' if route[0]=='direct'
                                else 'Goal occupied; approaching safe stopping point')
                    return 0.,0.
            else:
                self.rejoin_clear_since=None
                if now-self.entered>=self.cfg.rejoin_clear_time:
                    delta=self.goal-pose[:2]
                    self.leg_heading=math.atan2(delta[1],delta[0])
                    self.change('STOP',now,'New route blocked; planning another avoidance move')
            return 0.,0.
        if self.state=='GAP':
            # Re-aim at the entry point every cycle so the rover arrives on the gap's centre line.
            delta=self.gap_entry-pose[:2];fixed=np.array([math.cos(self.gap_heading),math.sin(self.gap_heading)])
            remaining=float(delta@fixed)
            if remaining<=self.cfg.distance_tolerance:
                self.leg_start=self.gap_entry.copy();self.turn_heading=self.leg_heading
                self.target=self.gap_entry+self.gap_through*np.array([math.cos(self.leg_heading),math.sin(self.leg_heading)])
                self.change('GAP_ALIGN',now,'In front of the gap; turning parallel to the route')
                return 0.,0.
            heading=math.atan2(delta[1],delta[0]) if np.linalg.norm(delta)>.10 else self.gap_heading
            error=wrap(heading-pose[2])
            if abs(error)<.20 and view.clearance(error)<=self.cfg.stop_clearance+self.cfg.distance_tolerance:
                # The speed limit will not drive closer. Within 10 cm of the entry point,
                # line up from here: the run-up corrects the small sideways error.
                if remaining<=.10:
                    # Keep the planned entry: it defines the gap's centre line, and the
                    # few centimetres short are added to the drive through automatically.
                    self.leg_start=self.gap_entry.copy();self.turn_heading=self.leg_heading
                    self.target=self.gap_entry+self.gap_through*np.array([math.cos(self.leg_heading),math.sin(self.leg_heading)])
                    self.change('GAP_ALIGN',now,'Close to the gap entry; turning parallel to the route');return 0.,0.
                if self.gap_blocked_since is None:self.gap_blocked_since=now
                if now-self.gap_blocked_since>=GAP_BLOCKED_S:
                    self.note_clearance('stop', view, self.cfg.stop_clearance+self.cfg.distance_tolerance, error)
                    self.change('STOP',now,'Drive to the gap entry blocked; stopping');return 0.,0.
                self.note_clearance('hold', view, self.cfg.stop_clearance+self.cfg.distance_tolerance, error)
                self.reason='Drive to the gap entry blocked; waiting';return 0.,0.
            self.gap_blocked_since=None
            return self.forward(pose,view,heading,remaining,self.cfg.avoidance_speed)
        if self.state=='GAP_ALIGN':
            # Gyro turn on the spot; turn() keeps leg_start at the planned entry point.
            entry=self.leg_start;command=self.turn(pose,view,now,yaw_rate,'GAP_THROUGH')
            self.leg_start=entry
            if self.state=='GAP_THROUGH':self.reason='Aligned with the gap; driving through';self.gap_blocked_since=None
            return command
        if self.state=='GAP_THROUGH':
            along=np.array([math.cos(self.leg_heading),math.sin(self.leg_heading)]);left=np.array([-along[1],along[0]])
            offset=pose[:2]-self.leg_start;remaining=self.gap_through-float(offset@along)
            if float((self.goal-pose[:2])@along)<=self.cfg.goal_tolerance_m:
                self.change('REPLAN',now,'Goal reached or passed along gap route; replanning');return 0.,0.
            if remaining<=self.cfg.distance_tolerance:
                self.passes+=1;self.target=self.goal.copy()
                self.change('REJOIN',now,'Through the gap; diagonal directly to original endpoint');return 0.,0.
            # Steer for the middle of the gap as the LiDAR measures it, aiming 0.4 m ahead.
            # Odometry drifts by a few cm over the approach (run 10d entered 10 cm off
            # centre), so the planned centre line is only used while a side is not seen.
            sides=view.gap_sides()
            if sides is not None:
                heading=wrap(pose[2]+math.atan2((sides[0]+sides[1])/2,.40))
            else:
                heading=wrap(self.leg_heading-math.atan2(float(offset@left),.40))
            # Only gentle corrections inside the gap: a larger error would make forward()
            # turn on the spot, which a box beside the rover does not allow.
            error=float(np.clip(wrap(heading-pose[2]),-.15,.15));heading=wrap(pose[2]+error)
            # The corridor was planned with the gap margin. Inside the gap the sides are
            # known to be close, so only something directly in the rover's path (its own
            # width) blocks it, and it must stay blocked for GAP_BLOCKED_S before the rover
            # gives up on the gap; until then it waits. This keeps single noisy LiDAR
            # points from the gap's sides from stopping it.
            if abs(error)<.20 and view.clearance(error,0.)<=self.cfg.stop_clearance+self.cfg.distance_tolerance:
                if self.gap_blocked_since is None:self.gap_blocked_since=now
                if now-self.gap_blocked_since>=GAP_BLOCKED_S:
                    self.note_clearance('stop', view, self.cfg.stop_clearance+self.cfg.distance_tolerance, error, 0.)
                    self.change('STOP',now,'Gap blocked; stopping');return 0.,0.
                self.note_clearance('hold', view, self.cfg.stop_clearance+self.cfg.distance_tolerance, error, 0.)
                self.reason='Something in the gap ahead; waiting';return 0.,0.
            self.gap_blocked_since=None
            return self.forward(pose,view,heading,remaining,self.cfg.avoidance_speed,0.)
        if self.state=='LOOK':return self.turn(pose,view,now,yaw_rate,'LOOK_CHECK')
        if self.state=='LOOK_CHECK':return self.choose_look(pose,view,now)
        if self.state=='ESCAPE':
            direction=np.array([math.cos(self.escape_heading),math.sin(self.escape_heading)])
            remaining=ESCAPE_M-float((pose[:2]-self.leg_start)@direction)
            goal_forward=float((self.goal-self.leg_start)@direction)
            if goal_forward>0:
                remaining=min(remaining,float((self.goal-pose[:2])@direction)-self.cfg.goal_tolerance_m)
            if remaining<=self.cfg.distance_tolerance:
                self.target=self.goal.copy()
                self.change('REJOIN',now,'Escape leg ended; driving toward goal');return 0.,0.
            if view.clearance()<=self.cfg.stop_clearance+self.cfg.distance_tolerance:
                self.note_clearance('stop', view, self.cfg.stop_clearance+self.cfg.distance_tolerance)
                self.change('STOP',now,'Escape path blocked; stopping');return 0.,0.
            return self.forward(pose,view,self.escape_heading,remaining,self.cfg.avoidance_speed)
        return self.fail('Unexpected controller state')

    def return_to_best(self,pose,view,now,distance):
        """No closer for final_attempt_s: drive back to the closest point reached and finish there."""
        if self.state!='RETURN':
            self.return_blocked_since=None
            self.change('RETURN',now,f'No closer than {self.best_distance:.2f} m for '
                        f'{self.cfg.final_attempt_s:.0f} s; returning to the closest point reached')
        delta=self.best_position-pose[:2];remaining=float(np.linalg.norm(delta))
        if remaining<=.05 or distance<=self.best_distance+.03:
            self.change('GOAL_OCCUPIED',now,f'Closest reachable: stopped {distance:.2f} m from the goal '
                        f'(closest reached {self.best_distance:.2f} m)')
            return 0.,0.
        command=self.forward(pose,view,math.atan2(delta[1],delta[0]),remaining,self.cfg.avoidance_speed)
        if command==(0.,0.):
            # Something in the way back: after 3 s finish where the rover is.
            if self.return_blocked_since is None:self.return_blocked_since=now
            if now-self.return_blocked_since>=3.:
                self.change('GOAL_OCCUPIED',now,f'Way back blocked: stopped {distance:.2f} m from the goal '
                            f'(closest reached {self.best_distance:.2f} m)')
            return 0.,0.
        self.return_blocked_since=None
        return command

    def start_look(self,pose,view,now):
        """Both sides blocked: find a way out from the 360 degree LiDAR scan, standing still."""
        self.look_free=view.freer_side();self.look_excluded=set()
        return self.choose_look(pose,view,now)

    def choose_look(self,pose,view,now):
        """Check every LOOK_STEP_DEG from the current scan, nearest the route first and the
        freer side first (5 freer, 5 other, 10 freer, ... 180). Facing the first clear one
        already: ESCAPE. Otherwise turn to it (LOOK, then LOOK_CHECK checks again). If no
        direction is clear, turn 90 degrees towards the freer side to see past anything
        hiding part of the scan, and check again: it never gives up (only the mission
        timeout ends it)."""
        facing_clear=view.clearance()>self.cfg.stop_clearance+ESCAPE_M and view.segment_clear(0.,ESCAPE_M)
        if self.state=='LOOK_CHECK' and self.look_target is not None and facing_clear:
            angle=self.look_target    # turned to the chosen direction and it is still clear: commit
        else:
            angle=view.escape_direction(wrap(self.leg_heading-pose[2]),self.look_free,self.look_excluded)
        if angle is None:
            self.look_target=None;self.turn_heading=wrap(pose[2]+self.look_free*math.pi/2)
            self.change('LOOK',now,'No clear direction in the scan; turning 90 degrees to look again');return 0.,0.
        target=wrap(self.leg_heading+angle)
        if abs(wrap(target-pose[2]))<=2*self.cfg.heading_tolerance:
            self.escape_heading=pose[2];self.leg_start=pose[:2].copy()
            self.target=pose[:2]+ESCAPE_M*np.array([math.cos(pose[2]),math.sin(pose[2])])
            self.change('ESCAPE',now,f'Clear towards {math.degrees(angle):+.0f} degrees from the route; moving there');return 0.,0.
        self.look_target=angle;self.turn_heading=target
        self.change('LOOK',now,f'Clear towards {math.degrees(angle):+.0f} degrees from the route; turning there');return 0.,0.

    def next_look(self,pose,view,now):
        """A LOOK turn could not be made (boxed in): try a different direction."""
        if self.look_target is not None:self.look_excluded.add(round(math.degrees(self.look_target)))
        return self.choose_look(pose,view,now)

    def back_off(self,pose,view,now,why,margin=None):
        """Too close to drive on or to turn on the spot (something within emergency_clearance
        ahead, or inside the turning circle). After 1 s back straight up, slowly, by at most
        BACKOFF_M if nothing is behind, until a turn on the spot is possible; then the
        state's own logic carries on. If that is not enough within BACKOFF_GIVE_UP_S, look
        around (or, when already looking, skip to the next direction) instead of waiting."""
        if self.backoff_start is None:self.backoff_start=pose[:2].copy();self.backoff_since=now
        if now-self.backoff_since<1.:
            self.note_backoff('backoff_stop', view, why, margin)
            self.reason=f'{why}; stopped';return 0.,0.
        backed=float(np.linalg.norm(pose[:2]-self.backoff_start))
        if backed>=BACKOFF_M or not view.rear_clear(.15):
            if now-self.backoff_since>=BACKOFF_GIVE_UP_S:
                self.backoff_start=None
                if why.startswith('Emergency') and backed>=BACKOFF_M:
                    # Backed up the full distance with nothing behind and it is still just
                    # ahead: it moves with the rover. Looking around cannot fix that.
                    return self.fail(f'{why} even after backing up {backed:.2f} m: something moves with '
                                     'the rover; check for a cable or part in front of the LiDAR')
                if self.state!='LOOK':return self.start_look(pose,view,now)
                return self.next_look(pose,view,now)
            self.note_backoff('backoff_blocked', view, why, margin, backed)
            self.reason=f'{why}; cannot back up further';return 0.,0.
        self.note_backoff('backoff', view, why, margin, backed)
        self.reason=f'{why}; backing up';return -BACKOFF_SPEED,0.

    def note_backoff(self, kind, view, why, margin, backed=0.):
        options = dict(rear_checked_m=.15, max_reverse_m=BACKOFF_M, backed_m=backed)
        if kind != 'backoff_stop':
            blockers = np.flatnonzero(view.rear_blockers(.15))
            options.update(rear_clear=not len(blockers), rear_points=view.point_evidence(blockers[:12]))
        if why.startswith('Emergency'):
            self.note_clearance(kind, view, self.cfg.emergency_clearance, margin=margin, **options)
        else:
            clearance = view.rotation_evidence()
            self.decision = dict(kind=kind, check='turning_circle', clearance=clearance,
                                 threshold_m=self.cfg.radius, options=options)

    def resume_direct_if_clear(self, pose, view, now):
        """Recheck the latest goal and observed corridor before committing to a detour."""
        delta = self.goal - pose[:2]
        distance = float(np.linalg.norm(delta))
        heading = math.atan2(delta[1], delta[0])
        relative = wrap(heading - pose[2])
        threshold = distance + self.cfg.stop_clearance + self.cfg.distance_tolerance
        if view.goal_clearance(relative,distance) <= self.cfg.stop_clearance+self.cfg.distance_tolerance:
            return False
        if abs(relative) > .20 and not view.rotation_clear():
            return False
        if (not view.segment_clear(relative, distance)
                or view.coverage(relative, distance/2) < self.cfg.minimum_coverage
                or not view.rejoin_clear(relative, min(distance, self.cfg.rejoin_check_distance))):
            return False

        self.note_clearance('direct_resume', view, threshold, relative,
                            distance_to_goal_m=distance)
        self.stop_blocked_since = None
        self.target = self.goal.copy()
        self.change('REJOIN', now, 'Direct route to goal is clear again')
        return True

    def enter_gap(self,pose,view,heading,now,threshold=None):
        """Switch to GAP when a gap between two obstacles fits the rover; heading is the route in mission frame."""
        plan=view.gap_plan(wrap(heading-pose[2]))
        if plan is None:return False
        relative,distance,through=plan
        direction=np.array([math.cos(heading),math.sin(heading)])
        entry_forward=distance*math.cos(wrap(pose[2]+relative-heading))
        if entry_forward+through >= float((self.goal-pose[:2])@direction)-self.cfg.goal_tolerance_m:
            return False
        self.leg_heading=heading;self.gap_heading=wrap(pose[2]+relative)
        self.gap_through=through;self.gap_blocked_since=None
        self.gap_entry=pose[:2]+distance*np.array([math.cos(self.gap_heading),math.sin(self.gap_heading)])
        self.target=self.gap_entry.copy()
        side='left' if wrap(self.gap_heading-heading)>0 else 'right'
        threshold = self.cfg.gap_lookahead if threshold is None else threshold
        self.note_clearance('gap', view, threshold, wrap(heading-pose[2]),
                            gap=view.gap_options, selected_side=side,
                            entry_local_m=self.gap_entry.tolist(), through_m=float(through))
        self.change('GAP',now,f'Gap found on the {side}; driving to its entry');return True
