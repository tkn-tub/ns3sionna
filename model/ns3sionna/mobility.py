import numpy as np
from abc import ABC, abstractmethod
from copy import copy as _copy, deepcopy as _deepcopy
from numbers import Integral

'''
    All mobility models defined here

    author: Zubow
'''
class AbstractMobility(ABC):
    '''
    Base class for all mobile models

    author: Zubow
    '''
    def __init__(self, node_id, pos, collect_history=True, history_limit=1024):
        if isinstance(history_limit, bool) or not isinstance(history_limit, Integral) or history_limit < 0:
            raise ValueError('history_limit must be a nonnegative integer')
        self.node_id = node_id
        self.pos = np.array(pos, dtype=np.float64, copy=True)
        self.velocity = np.array([0.0, 0.0, 0.0])
        self.last_update = 0

        self.collect_history = collect_history
        self.history_limit = int(history_limit)
        self._reset_history()

    def _reset_history(self):
        self.pos_history = {} # time -> independently owned position
        self.velo_history = {} # time -> independently owned velocity
        self._history_allocations = 0
        self._history_reuses = 0
        self._history_overwrites = 0
        self._history_evictions = 0

    def _record_history(self, sim_time):
        """Keep paired float64 vectors; after filling the cap, recycle the oldest pair."""
        if not self.collect_history or self.history_limit == 0:
            return
        if sim_time in self.pos_history:
            saved_pos = self.pos_history[sim_time]
            saved_velocity = self.velo_history[sim_time]
            self._history_overwrites += 1
        elif len(self.pos_history) >= self.history_limit:
            oldest = next(iter(self.pos_history))
            saved_pos = self.pos_history.pop(oldest)
            saved_velocity = self.velo_history.pop(oldest)
            self.pos_history[sim_time] = saved_pos
            self.velo_history[sim_time] = saved_velocity
            self._history_reuses += 1
            self._history_evictions += 1
        else:
            saved_pos = np.empty(3, dtype=np.float64)
            saved_velocity = np.empty(3, dtype=np.float64)
            self.pos_history[sim_time] = saved_pos
            self.velo_history[sim_time] = saved_velocity
            self._history_allocations += 1
        np.copyto(saved_pos, self.pos)
        np.copyto(saved_velocity, self.velocity)

    def history_statistics(self):
        """JSON-ready storage counters; allocations/reuses count vector pairs.

        Bytes cover retained NumPy vector data only, excluding dictionary overhead.
        """
        return {
            'enabled': bool(self.collect_history and self.history_limit),
            'limit': self.history_limit,
            'entries': len(self.pos_history),
            'bytes': sum(value.nbytes for value in self.pos_history.values())
                     + sum(value.nbytes for value in self.velo_history.values()),
            'allocations': self._history_allocations,
            'reuses': self._history_reuses,
            'overwrites': self._history_overwrites,
            'evictions': self._history_evictions,
        }

    def clone_for_prediction(self):
        """Copy mutable motion state without copying retained history.

        A missing local RNG intentionally keeps the legacy global NumPy RNG;
        the prediction caller must save and restore that global state.
        """
        clone = _copy(self)
        clone.pos = self.pos.copy()
        clone.velocity = self.velocity.copy()
        memo = {}
        for name in ('mode_params', 'time_period', 'distance_period',
                     'speed_params', 'direction_params', 'rng'):
            if hasattr(self, name):
                setattr(clone, name, _deepcopy(getattr(self, name), memo))
        clone.collect_history = False
        clone.history_limit = 0
        clone._reset_history()
        return clone


    def update_pos(self, sim_time, pos, velocity, hit_wall):
        assert sim_time >= self.last_update
        self.last_update = sim_time
        self.pos = np.array(pos, dtype=np.float64, copy=True)
        self.velocity = np.array(velocity, dtype=np.float64, copy=True)
        self.hit_wall = hit_wall

        self._record_history(sim_time)


    @abstractmethod
    def get_pos_at(self, req_time):
        pass


    @abstractmethod
    def get_velo_at(self, req_time):
        pass


    @abstractmethod
    def get_next_direction_angle(self):
        pass


    @abstractmethod
    def check_set_new_velocity(self, sim_time, distance, allow_change=True):
        pass


    def print(self):
        print(f'Mobility:: Id: {self.node_id}, t: {self.last_update}, pos: {self.pos}, velocity: {self.velocity}')


class ConstantMobility(AbstractMobility):
    '''
    Just static placement of nodes. The position is set from ns3.
    '''
    def __init__(self, node_id, pos, collect_history=True, history_limit=1024):
        super(ConstantMobility, self).__init__(node_id, pos, collect_history, history_limit)
        self.update_pos(0, self.pos.copy(), self.velocity.copy(), False)


    def get_next_direction_angle(self):
        return 0.0


    def check_set_new_velocity(self, sim_time, distance, allow_change=True):
        pass


    def get_pos_at(self, req_time):
        return self.pos.copy()


    def get_velo_at(self, req_time):
        return self.velocity.copy()


class RandomWalkMobility(AbstractMobility):
    # modes:
    MODE_WALL = 1 # constant speed & duration until hitting the wall
    MODE_TIME = 2
    MODE_DISTANCE = 3

    # speed:
    SPEED_UNIFORM = 1
    SPEED_CONSTANT = 2
    SPEED_NORMAL = 3

    # direction
    DIRECTION_UNIFORM = 1
    DIRECTION_CONSTANT = 2
    DIRECTION_NORMAL = 3

    '''
    A random walk mobility model with different modes and configurations.
    '''
    def __init__(self, node_id, pos, mode, mode_params, speed, speed_params, direction, direction_params, rng=None, collect_history=True, history_limit=1024):
        super(RandomWalkMobility, self).__init__(node_id, pos, collect_history, history_limit)
        self.mode = mode
        self.mode_params = mode_params
        self.speed = speed
        self.speed_params = speed_params
        self.direction = direction
        self.direction_params = direction_params
        self.rng = rng

        if self.mode == RandomWalkMobility.MODE_WALL:
            pass
        elif self.mode == RandomWalkMobility.MODE_TIME:
            self.time_period = self.mode_params
        elif self.mode == RandomWalkMobility.MODE_DISTANCE:
            self.distance_period = self.mode_params

        # init with some speed and direction
        self._set_new_velocity()
        self.update_pos(0, self.pos.copy(), self.velocity.copy(), False)


    def get_pos_at(self, req_time):
        if req_time == self.last_update:
            return self.pos.copy()
        return self.pos_history[req_time].copy()


    def get_velo_at(self, req_time):
        if req_time == self.last_update:
            return self.velocity.copy()
        return self.velo_history[req_time].copy()


    def _set_new_velocity(self, ts=0):
        speed = self._get_next_speed()
        direction_rad = self.get_next_direction_angle()
        # Calculate new velocity
        self.velocity = np.array([np.cos(direction_rad) * speed, np.sin(direction_rad) * speed, 0.0])
        self.last_update_velocity = ts # MODE_TIME
        self.segment_distance = 0.0 # MODE_DISTANCE


    def check_set_new_velocity(self, sim_time, distance, allow_change=True):
        if self.mode == RandomWalkMobility.MODE_WALL:
            return
        elif self.mode == RandomWalkMobility.MODE_TIME:
            if allow_change and sim_time - self.last_update_velocity >= self.time_period:
                self._set_new_velocity(sim_time)
                self._record_history(sim_time)
        elif self.mode == RandomWalkMobility.MODE_DISTANCE:
            self.segment_distance += distance
            if allow_change and self.segment_distance >= self.distance_period:
                self._set_new_velocity(sim_time)
                self._record_history(sim_time)


    def _get_next_speed(self):
        if self.speed == RandomWalkMobility.SPEED_UNIFORM:
            if self.rng is None:
                return np.random.uniform(self.speed_params[0], self.speed_params[1])
            return self.rng.uniform(self.speed_params[0], self.speed_params[1])
        elif self.speed == RandomWalkMobility.SPEED_CONSTANT:
            return self.speed_params[0]
        elif self.speed == RandomWalkMobility.SPEED_NORMAL:
            if self.rng is None:
                return np.random.normal(self.speed_params[0], self.speed_params[1])
            return self.rng.normal(self.speed_params[0], self.speed_params[1])


    def get_next_direction_angle(self):
        if self.direction == RandomWalkMobility.DIRECTION_UNIFORM:
            if self.rng is None:
                return np.random.uniform(self.direction_params[0], self.direction_params[1])
            return self.rng.uniform(self.direction_params[0], self.direction_params[1])
        elif self.direction == RandomWalkMobility.DIRECTION_CONSTANT:
            return self.direction_params[0]
        elif self.direction == RandomWalkMobility.DIRECTION_NORMAL:
            if self.rng is None:
                return np.random.normal(self.direction_params[0], self.direction_params[1])
            return self.rng.normal(self.direction_params[0], self.direction_params[1])


class WaypointMobility(AbstractMobility):
    '''
    Server-side waypoint mobility for passive objects (e.g. a walking person).

    The object travels a polyline path at constant speed and pauses at each
    waypoint upon arrival (the first waypoint's pause is ignored). The motion
    is fully deterministic and analytic: the state at any time follows from
    the path geometry alone (no RNG, no wall reflection -- waypoints are
    expected to be collision-free). After the last waypoint the object stays
    put.

    Waypoint positions refer to the mesh's axis-aligned bounding-box center
    when the mobility drives a scene object.

    author: Zubow
    '''
    def __init__(self, node_id, waypoints, speed, collect_history=True, history_limit=1024):
        '''
        :param waypoints: sequence of (position[3], pause_seconds); the first
                          entry is the start position at t=0
        :param speed: constant travel speed [m/s], must be > 0
        '''
        if len(waypoints) < 1:
            raise ValueError('WaypointMobility requires at least one waypoint')
        speed = float(speed)
        if not np.isfinite(speed) or speed <= 0.0:
            raise ValueError(f'WaypointMobility speed must be finite and > 0, got {speed}')

        points = []
        pauses = []
        for entry in waypoints:
            pos, pause = entry
            pos = np.array(pos, dtype=np.float64)
            pause = float(pause)
            if pos.shape != (3,) or not np.all(np.isfinite(pos)):
                raise ValueError(f'Waypoint position must be a finite 3-vector, got {pos}')
            if not np.isfinite(pause) or pause < 0.0:
                raise ValueError(f'Waypoint pause must be finite and >= 0, got {pause}')
            points.append(pos)
            pauses.append(pause)
        self.waypoints = points
        self.pauses = pauses
        self.speed = speed

        # Timeline: [departure_i, arrival_i] travel segments; pauses at
        # waypoints 1..n-1 are inserted between segments. The final arrival
        # ends all motion.
        self._segment_departs = []
        self._segment_arrivals = []
        self._segment_dirs = []
        self._segment_lengths = []
        t = 0.0
        for i in range(len(points) - 1):
            delta = points[i + 1] - points[i]
            length = float(np.linalg.norm(delta))
            self._segment_dirs.append(delta / length if length > 0 else None)
            self._segment_lengths.append(length)
            self._segment_departs.append(t)
            t += length / speed
            self._segment_arrivals.append(t)
            if i + 1 < len(points) - 1:  # pause at intermediate waypoint
                t += pauses[i + 1]
        self._motion_end_time = t  # arrival at the last waypoint
        self._last_point = points[-1].copy()

        super(WaypointMobility, self).__init__(node_id, points[0], collect_history, history_limit)
        self.update_pos(0, self.pos.copy(), self._velocity_at(0), False)


    def _velocity_at(self, req_time):
        # req_time is in ns; the schedule is in seconds.
        t = req_time / 1e9
        if t >= self._motion_end_time:
            return np.zeros(3)
        for i, (depart, arrive) in enumerate(zip(self._segment_departs, self._segment_arrivals)):
            if t < depart:  # inside a pause before segment i
                return np.zeros(3)
            if t <= arrive:
                if self._segment_dirs[i] is None:  # degenerate zero-length segment
                    continue
                return self._segment_dirs[i] * self.speed
        return np.zeros(3)


    def _position_at(self, req_time):
        # req_time is in ns; the schedule is in seconds.
        t = req_time / 1e9
        if t >= self._motion_end_time:
            return self._last_point.copy()
        for i, (depart, arrive) in enumerate(zip(self._segment_departs, self._segment_arrivals)):
            if t <= depart:
                return self.waypoints[i].copy()
            if t <= arrive:
                travelled = (t - depart) * self.speed
                return self.waypoints[i] + self._segment_dirs[i] * travelled
        return self._last_point.copy()


    def update_to_time(self, req_time):
        '''Advance the analytic state to ``req_time`` [ns] and record history.

        Monotonic in req_time like the other mobility models (update_pos
        asserts sim_time >= last_update).
        '''
        req_time = int(req_time)
        if req_time < self.last_update:
            raise ValueError(f'WaypointMobility time went backwards: {req_time} < {self.last_update}')
        if req_time == self.last_update:
            return
        self.update_pos(req_time, self._position_at(req_time), self._velocity_at(req_time), False)


    def motion_end_time(self):
        '''Simulation time [ns] at which the object reached its last waypoint.'''
        return int(self._motion_end_time * 1e9)


    def get_distance_traveled(self, req_time):
        '''Cumulative path distance [m] traveled by ``req_time`` [ns].

        Gait animation couples to this value (one gait period = one stride),
        so the phase freezes during waypoint pauses and after the final
        arrival, exactly like the motion itself.
        '''
        # req_time is in ns; the schedule is in seconds.
        t = req_time / 1e9
        travelled = 0.0
        for i, (depart, arrive) in enumerate(zip(self._segment_departs, self._segment_arrivals)):
            if t >= arrive:
                travelled += self._segment_lengths[i]
            elif t >= depart:
                travelled += (t - depart) * self.speed
                break
            else:
                break
        return travelled


    def get_pos_at(self, req_time):
        return self._position_at(req_time)


    def get_velo_at(self, req_time):
        return self._velocity_at(req_time)


    def get_next_direction_angle(self):
        # Waypoint paths are predefined; no random direction changes.
        return 0.0


    def check_set_new_velocity(self, sim_time, distance, allow_change=True):
        # Motion is fully determined by the waypoint schedule.
        pass
