#!/usr/bin/env python

# Copyright (c) 2020-2021 Intel Corporation
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

"""
This module provides an example control for vehicles which
does not use CARLA's vehicle engine.

Limitations:
- Does not respect any traffic regulation: speed limit, priorities, etc.
- Can only consider obstacles in forward facing reaching (i.e. in tight corners obstacles may be ignored).
"""

from distutils.util import strtobool
import math

import carla

from srunner.scenariomanager.actorcontrols.basic_control import BasicControl
from srunner.scenariomanager.actorcontrols.visualizer import Visualizer
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.timer import GameTime

# The obstacle sensor only fires a callback when it actually detects something -- there is
# no "nothing ahead" event -- so a stored reading has to be aged out explicitly.
#
# Keep this generous. The sensor does not report on every tick even while an obstacle is
# plainly in front of the actor, so a tight window reads those delivery gaps as "road clear"
# and lets the actor lurch into a vehicle it was correctly holding behind. What this guards
# against is a reading that is *seconds* stale, so half a second of slack at the default
# 20Hz is ample.
OBSTACLE_MAX_AGE_FRAMES = 10

# Default gap to keep behind a leading obstacle, in metres. Overridable per scenario with
# the (standoff_distance, float) controller property.
DEFAULT_STANDOFF_DISTANCE = 5.0

# A CARLA vehicle standing still still reports a few centimetres per second of velocity
# jitter. Anything below this is read as stopped, so a follower holding at the standoff
# distance does not creep forward chasing that noise.
OBSTACLE_SPEED_DEADBAND = 0.1

# Deceleration the follower plans its approach with, as a fraction of max_deceleration (which
# is the emergency limit). Planning against the full value starts braking at the last possible
# moment and overshoots the standoff distance.
FOLLOW_DECEL_FACTOR = 0.5

# Deceleration assumed when the actor declares no max_deceleration, in m/s^2.
DEFAULT_FOLLOW_DECELERATION = 10.0

# The obstacle sensor is a straight ray, so in a curve it sees vehicles in the next lane.
# A hit only counts within the actor's half width plus this margin of its next metres of path.
OBSTACLE_PATH_MARGIN = 0.5
OBSTACLE_PATH_LENGTH = 40.0

# Max seconds to turn the body onto the next waypoint. The yaw rate scales with speed, so
# without a cap a car creeping through a curve barely turns and drifts to the outside.
# Inactive above ~5 m/s.
MAX_ALIGN_TIME_S = 1.0

# Traffic lights are looked for along the plan, so a car stops before the line instead of
# reacting only once it is in the 1 m trigger box (from ~10 m/s it used to leave the box and run the red).
LIGHT_STOP_BEFORE_M = 1.0  # nose to stop waypoint; the box starts 0.5 m before it
LIGHT_YELLOW_DECEL = 3.0  # a yellow that needs more than this is driven through
LIGHT_GO_SPEED = 3.0  # slower than this a car always stops
LIGHT_LOOK_EXTRA_M = 15.0
LIGHT_HEADING_TOL = math.radians(60)
LIGHT_SAME_LEVEL_M = 3.0


class SimpleVehicleControl(BasicControl):

    """
    Controller class for vehicles derived from BasicControl.

    The controller directly sets velocities in CARLA, therefore bypassing
    CARLA's vehicle engine. This allows a very precise speed control, but comes
    with limitations during cornering.

    In addition, the controller can consider blocking obstacles, which are
    classified as dynamic (i.e. vehicles, bikes, pedestrians). Activation of this
    features is controlled by passing proper arguments to the class constructor.
    The collision detection uses CARLA's obstacle sensor (sensor.other.obstacle),
    which checks for obstacles in the direct forward channel of the vehicle, i.e.
    there are limitation with sideways obstacles and while cornering.

    The controller can also respect red traffic lights, and use a given deceleration
    value for more realistic behavior. Both behaviors are activated via the corresponding
    controller arguments.

    Args:
        actor (carla.Actor): Vehicle actor that should be controlled.
        args (dictionary): Dictonary of (key, value) arguments to be used by the controller.
                           May include: (consider_obstacles, true/false)     - Enable consideration of obstacles
                                        (proximity_threshold, distance)      - Distance in front of actor in which
                                                                               obstacles are considered
                                        (consider_trafficlights, true/false) - Enable consideration of traffic lights
                                        (max_deceleration, float)            - Use a reasonable deceleration value for
                                                                               this vehicle
                                        (max_acceleration, float)            - Use a reasonable acceleration value for
                                                                               this vehicle
                                        (standoff_distance, float)           - Gap to keep behind a leading obstacle
                                                                               (defaults to 5.0m)
                                        (attach_camera, true/false)          - Attach OpenCV display to actor
                                                                               (useful for debugging)

    Attributes:

        _generated_waypoint_list (list of carla.Transform): List of target waypoints the actor
            should travel along. A waypoint here is of type carla.Transform!
            Defaults to [].
        _last_update (float): Last time step the update function (tick()) was called.
            Defaults to None.
        _consider_obstacles (boolean): Enable/Disable consideration of obstacles
            Defaults to False.
        _proximity_threshold (float): Distance in front of actor in which obstacles are considered
            Defaults to infinity.
        _cv_image (CV Image): Contains the OpenCV image, in case a debug camera is attached to the actor
            Defaults to None.
        _camera (sensor.camera.rgb): Debug camera attached to actor
            Defaults to None.
        _obstacle_sensor (sensor.other.obstacle): Obstacle sensor attached to actor
            Defaults to None.
        _obstacle_distance (float): Distance of the closest obstacle returned by the obstacle sensor
            Defaults to infinity.
        _obstacle_actor (carla.Actor): Closest obstacle returned by the obstacle sensor
            Defaults to None.
        _obstacle_frame (int): Frame the obstacle sensor last reported in. Used to age out a
            stale reading, since the sensor never reports the absence of an obstacle.
            Defaults to -1.
        _standoff_distance (float): Gap the controller aims to keep behind a leading obstacle.
            Defaults to DEFAULT_STANDOFF_DISTANCE.
        _last_target_speed (float): Speed commanded on the previous step. The acceleration and
            deceleration limits are applied against this rather than against the measured speed,
            which would otherwise feed the actor's own physics back into its next command.
            Defaults to None (seeded from the measured speed on the first step).
    """

    def __init__(self, actor, args=None):
        super(SimpleVehicleControl, self).__init__(actor)
        self._generated_waypoint_list = []
        self._last_update = None
        self._consider_traffic_lights = False
        self._consider_obstacles = False
        self._proximity_threshold = float('inf')
        self._max_deceleration = None
        self._max_acceleration = None

        self._obstacle_sensor = None
        self._obstacle_distance = float('inf')
        self._obstacle_actor = None
        self._obstacle_frame = -1
        self._standoff_distance = DEFAULT_STANDOFF_DISTANCE
        self._last_target_speed = None

        self._visualizer = None

        self._brake_lights_active = False
        self._light_decisions = {}

        if args and 'consider_obstacles' in args and strtobool(args['consider_obstacles']):
            self._consider_obstacles = strtobool(args['consider_obstacles'])
            bp = CarlaDataProvider.get_world().get_blueprint_library().find('sensor.other.obstacle')
            bp.set_attribute('distance', '250')
            if args and 'proximity_threshold' in args:
                self._proximity_threshold = float(args['proximity_threshold'])
                bp.set_attribute('distance', str(max(float(args['proximity_threshold']), 250)))
            bp.set_attribute('hit_radius', '1')
            bp.set_attribute('only_dynamics', 'True')
            self._obstacle_sensor = CarlaDataProvider.get_world().spawn_actor(
                bp, carla.Transform(carla.Location(x=self._actor.bounding_box.extent.x, z=1.0)), attach_to=self._actor)
            self._obstacle_sensor.listen(lambda event: self._on_obstacle(event))  # pylint: disable=unnecessary-lambda

        if args and 'consider_trafficlights' in args and strtobool(args['consider_trafficlights']):
            self._consider_traffic_lights = strtobool(args['consider_trafficlights'])

        if args and 'max_deceleration' in args:
            self._max_deceleration = float(args['max_deceleration'])

        if args and 'max_acceleration' in args:
            self._max_acceleration = float(args['max_acceleration'])

        if args and 'standoff_distance' in args:
            self._standoff_distance = max(float(args['standoff_distance']), 0.0)

        if args and 'attach_camera' in args and strtobool(args['attach_camera']):
            self._visualizer = Visualizer(self._actor)

    def _on_obstacle(self, event):
        """
        Callback for the obstacle sensor

        Sets _obstacle_distance and _obstacle_actor according to the closest obstacle
        found by the sensor.
        """
        if not event:
            return
        self._obstacle_distance = event.distance
        self._obstacle_actor = event.other_actor
        self._obstacle_frame = event.frame

    def reset(self):
        """
        Reset the controller
        """

        if self._visualizer:
            self._visualizer.reset()
        if self._obstacle_sensor:
            self._obstacle_sensor.destroy()
            self._obstacle_sensor = None
        if self._actor and self._actor.is_alive:
            self._actor = None

    def run_step(self):
        """
        Execute on tick of the controller's control loop

        If _waypoints are provided, the vehicle moves towards the next waypoint
        with the given _target_speed, until reaching the final waypoint. Upon reaching
        the final waypoint, _reached_goal is set to True.

        If _waypoints is empty, the vehicle moves in its current direction with
        the given _target_speed.

        For further details see :func:`_set_new_velocity`
        """

        if self._reached_goal:
            # Reached the goal, so stop
            velocity = carla.Vector3D(0, 0, 0)
            self._actor.set_target_velocity(velocity)
            return

        if self._visualizer:
            self._visualizer.render()

        self._reached_goal = False

        if not self._waypoints:
            # No waypoints are provided, so we have to create a list of waypoints internally
            # get next waypoints from map, to avoid leaving the road
            self._reached_goal = False

            map_wp = None
            if not self._generated_waypoint_list:
                map_wp = CarlaDataProvider.get_map().get_waypoint(CarlaDataProvider.get_location(self._actor))
            else:
                map_wp = CarlaDataProvider.get_map().get_waypoint(self._generated_waypoint_list[-1].location)
            while len(self._generated_waypoint_list) < 50:
                map_wps = map_wp.next(2.0)
                if map_wps:
                    self._generated_waypoint_list.append(map_wps[0].transform)
                    map_wp = map_wps[0]
                else:
                    break

            # Remove all waypoints that are too close to the vehicle
            while (self._generated_waypoint_list and
                   self._generated_waypoint_list[0].location.distance(self._actor.get_location()) < 0.5):
                self._generated_waypoint_list = self._generated_waypoint_list[1:]

            direction_norm = self._set_new_velocity(self._offset_waypoint(self._generated_waypoint_list[0]))
            if direction_norm < 2.0:
                self._generated_waypoint_list = self._generated_waypoint_list[1:]
        else:
            # When changing from "free" driving without pre-defined waypoints to a defined route with waypoints
            # it may happen that the first few waypoints are too close to the ego vehicle for obtaining a
            # reasonable control command. Therefore, we drop these waypoints first.
            while self._waypoints and self._waypoints[0].location.distance(self._actor.get_location()) < 0.5:
                self._waypoints = self._waypoints[1:]

            self._reached_goal = False
            if not self._waypoints:
                self._reached_goal = True
            else:
                direction_norm = self._set_new_velocity(self._offset_waypoint(self._waypoints[0]))
                if direction_norm < 4.0:
                    self._waypoints = self._waypoints[1:]
                    if not self._waypoints:
                        self._reached_goal = True

    def _offset_waypoint(self, transform):
        """
        Given a transform (which should be the position of a waypoint), displaces it to the side,
        according to a given offset

        Args:
            transform (carla.Transform): Transform to be moved

        returns:
            offset_location (carla.Transform): Moved transform
        """
        if self._offset == 0:
            offset_location = transform.location
        else:
            right_vector = transform.get_right_vector()
            offset_location = transform.location + carla.Location(x=self._offset*right_vector.x,
                                                                  y=self._offset*right_vector.y)

        return offset_location

    def _obstacle_in_path(self, other):
        """
        Whether the obstacle `other` overlaps the path the actor is about to drive.

        Without upcoming waypoints the sensor's hit is kept.
        """
        upcoming = self._waypoints if self._waypoints else self._generated_waypoint_list
        if not upcoming:
            return True

        here = CarlaDataProvider.get_location(self._actor)
        path = [(here.x, here.y)]
        length = 0.0
        for transform in upcoming:
            loc = self._offset_waypoint(transform)
            length += math.hypot(loc.x - path[-1][0], loc.y - path[-1][1])
            path.append((loc.x, loc.y))
            if length > OBSTACLE_PATH_LENGTH:
                break

        # Footprint corners too, not just the centre: a car standing across the lane has its
        # centre off the path. CarlaDataProvider.get_transform returns None for actors
        # ScenarioRunner did not spawn (background traffic), so ask the actor directly.
        other_transform = other.get_transform()
        centre = other_transform.transform(other.bounding_box.location)
        fwd = other_transform.get_forward_vector()
        right = other_transform.get_right_vector()
        ex, ey = other.bounding_box.extent.x, other.bounding_box.extent.y
        probes = [(centre.x, centre.y)]
        for sx, sy in ((1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1)):
            probes.append((centre.x + sx * ex * fwd.x + sy * ey * right.x,
                           centre.y + sx * ex * fwd.y + sy * ey * right.y))

        reach = self._actor.bounding_box.extent.y + OBSTACLE_PATH_MARGIN
        for px, py in probes:
            for (x0, y0), (x1, y1) in zip(path, path[1:]):
                dx, dy = x1 - x0, y1 - y0
                seg = dx * dx + dy * dy
                u = 0.0 if seg < 1e-9 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / seg))
                if math.hypot(px - (x0 + u * dx), py - (y0 + u * dy)) <= reach:
                    return True
        return False

    _stop_lines = {}

    @classmethod
    def _all_stop_lines(cls):
        """[(light, x, y, z, ux, uy, half lane width)] of every stop waypoint, once per world."""
        world = CarlaDataProvider.get_world()
        if world.id not in cls._stop_lines:
            out = []
            for tl in world.get_actors().filter('traffic.traffic_light'):
                for wp in tl.get_stop_waypoints():
                    loc, yaw = wp.transform.location, math.radians(wp.transform.rotation.yaw)
                    out.append((tl, loc.x, loc.y, loc.z, math.cos(yaw), math.sin(yaw), wp.lane_width / 2.0))
            cls._stop_lines = {world.id: out}
        return cls._stop_lines[world.id]

    def _light_ahead(self, look):
        """(light, metres from the nose to its stop waypoint along the plan) of the first one within look."""
        plan = self._waypoints or self._generated_waypoint_list
        loc = self._actor.get_location()
        near = [s for s in self._all_stop_lines()
                if abs(s[3] - loc.z) < LIGHT_SAME_LEVEL_M and math.hypot(s[1] - loc.x, s[2] - loc.y) < look]
        if not plan or not near:
            return None
        ax, ay, arc, best = loc.x, loc.y, 0.0, None
        for wp in plan:
            bx, by = wp.location.x, wp.location.y
            seg = math.hypot(bx - ax, by - ay)
            if seg > 1e-3:
                ux, uy = (bx - ax) / seg, (by - ay) / seg
                for tl, sx, sy, _sz, hx, hy, half in near:
                    u = (sx - ax) * ux + (sy - ay) * uy
                    if (0.0 <= u <= seg and abs(-(sx - ax) * uy + (sy - ay) * ux) <= half and
                            math.acos(max(-1.0, min(1.0, ux * hx + uy * hy))) <= LIGHT_HEADING_TOL and
                            (best is None or arc + u < best[1])):
                        best = (tl, arc + u)
            if best or arc > look:
                break
            arc += seg
            ax, ay = bx, by
        return best and (best[0], best[1] - self._actor.bounding_box.extent.x)

    def _traffic_light_speed(self, target_speed, speed):
        """Cap the speed to stop before a red (or a yellow it can still stop for) on the plan."""
        for key in [k for k, (tl, _d) in self._light_decisions.items()
                    if tl.get_state() not in (carla.TrafficLightState.Red, carla.TrafficLightState.Yellow)]:
            del self._light_decisions[key]
        decel = FOLLOW_DECEL_FACTOR * (self._max_deceleration or DEFAULT_FOLLOW_DECELERATION)
        hit = self._light_ahead(speed * speed / (2.0 * decel) + LIGHT_LOOK_EXTRA_M)
        if hit is None:
            tl = self._actor.get_traffic_light() if self._actor.is_at_traffic_light() else None
            go = tl is not None and self._light_decisions.get(tl.id, (None, ''))[1] == 'go'
            if tl is not None and tl.get_state() == carla.TrafficLightState.Red and not go:
                return 0.0
            return target_speed
        tl, nose = hit
        state = tl.get_state()
        if state not in (carla.TrafficLightState.Red, carla.TrafficLightState.Yellow):
            return target_speed
        gap = nose - LIGHT_STOP_BEFORE_M
        if tl.id not in self._light_decisions:
            need = speed * speed / (2.0 * gap) if gap > 0 else float('inf')
            limit = (LIGHT_YELLOW_DECEL if state == carla.TrafficLightState.Yellow
                     else self._max_deceleration or DEFAULT_FOLLOW_DECELERATION)
            self._light_decisions[tl.id] = (tl, 'go' if speed > LIGHT_GO_SPEED and need > limit else 'stop')
        if self._light_decisions[tl.id][1] == 'go':
            return target_speed
        return min(target_speed, math.sqrt(2.0 * decel * max(gap, 0.0)))

    def _set_new_velocity(self, next_location):
        """
        Calculate and set the new actor veloctiy given the current actor
        location and the _next_location_

        If _consider_obstacles is true, the speed is adapted according to the closest
        obstacle in front of the actor, if it is within the _proximity_threshold distance.
        If _consider_trafficlights is true, the vehicle will enforce a stop at a red
        traffic light.
        If _max_deceleration is set, the vehicle will reduce its speed according to the
        given deceleration value.
        If the vehicle reduces its speed, braking lights will be activated.

        Args:
            next_location (carla.Location): Next target location of the actor

        returns:
            direction (carla.Vector3D): Length of direction vector of the actor
        """

        current_time = GameTime.get_time()
        target_speed = self._target_speed

        if not self._last_update:
            self._last_update = current_time

        current_speed = math.sqrt(self._actor.get_velocity().x**2 + self._actor.get_velocity().y**2)

        if self._consider_obstacles:
            # Age out the last sensor reading. Without this the most recent detection is kept
            # forever, so a single close-range reading pins the actor at a standstill for the
            # rest of the run, whatever is or is not in front of it.
            if GameTime.get_frame() - self._obstacle_frame > OBSTACLE_MAX_AGE_FRAMES:
                self._obstacle_distance = float('inf')
                self._obstacle_actor = None

            # If distance is less than the proximity threshold, adapt velocity
            if (self._obstacle_distance < self._proximity_threshold and
                    self._obstacle_actor is not None and self._obstacle_actor.is_alive and
                    self._obstacle_in_path(self._obstacle_actor)):
                current_speed_other = math.sqrt(
                    self._obstacle_actor.get_velocity().x**2 + self._obstacle_actor.get_velocity().y**2)
                if current_speed_other < OBSTACLE_SPEED_DEADBAND:
                    current_speed_other = 0.0
                # Brake towards the leading actor's speed at _standoff_distance rather than at a
                # zero gap: matching speeds only as the gap reaches 0 means the actor always ends
                # up touching the obstacle, and a touching obstacle reports distance == 0.
                distance = self._obstacle_distance - self._standoff_distance
                if distance > 0:
                    # Cap the command at the speed the remaining gap can still absorb. Overwriting
                    # it with a value derived from the *measured* speed instead makes every metre
                    # per second lost to a gradient or to cornering scrub the new ceiling, and
                    # leaves the acceleration branch below unreachable while an obstacle is in range.
                    decel = self._max_deceleration or DEFAULT_FOLLOW_DECELERATION
                    target_speed = min(target_speed, current_speed_other + math.sqrt(
                        2.0 * FOLLOW_DECEL_FACTOR * decel * distance))
                else:
                    # Inside the standoff distance: follow the obstacle's own speed, tapering to a
                    # stop as the gap closes. Commanding a flat 0 here made the actor stop dead and
                    # never release once the obstacle moved away again.
                    taper = min(max(self._obstacle_distance, 0) / max(self._standoff_distance, 0.1), 1.0)
                    target_speed = min(target_speed, current_speed_other * taper)

        if self._consider_traffic_lights:
            target_speed = self._traffic_light_speed(target_speed, current_speed)

        # The rate limits below are applied against the previously commanded speed, not against
        # the measured one. This controller writes velocity straight into the physics engine and
        # derives its yaw rate from the commanded speed, so clamping against the measured speed
        # closes a feedback loop: cornering scrub lowers the measured speed, which lowers the next
        # command, which lowers the yaw rate, which increases the scrub. That converges to a crawl
        # of a few tenths of a metre per second which the actor never recovers from.
        if self._last_target_speed is None:
            self._last_target_speed = current_speed

        if target_speed < current_speed:
            if not self._brake_lights_active:
                self._brake_lights_active = True
                light_state = self._actor.get_light_state()
                light_state |= carla.VehicleLightState.Brake
                self._actor.set_light_state(carla.VehicleLightState(light_state))
            if self._max_deceleration is not None:
                target_speed = max(target_speed, self._last_target_speed - (current_time -
                                                                           self._last_update) * self._max_deceleration)
        else:
            if self._brake_lights_active:
                self._brake_lights_active = False
                light_state = self._actor.get_light_state()
                light_state &= ~carla.VehicleLightState.Brake
                self._actor.set_light_state(carla.VehicleLightState(light_state))
            if self._max_acceleration is not None:
                tmp_speed = min(target_speed, self._last_target_speed + (current_time -
                                                                        self._last_update) * self._max_acceleration)
                # If the tmp_speed is < 0.5 the vehicle may not properly accelerate.
                # Therefore, we bump the speed to 0.5 m/s if target_speed allows.
                target_speed = max(tmp_speed, min(0.5, target_speed))

        self._last_target_speed = target_speed

        # set new linear velocity
        velocity = carla.Vector3D(0, 0, 0)
        direction = next_location - CarlaDataProvider.get_location(self._actor)
        direction_norm = math.sqrt(direction.x**2 + direction.y**2)
        velocity.x = direction.x / direction_norm * target_speed
        velocity.y = direction.y / direction_norm * target_speed

        self._actor.set_target_velocity(velocity)

        # set new angular velocity
        current_yaw = CarlaDataProvider.get_transform(self._actor).rotation.yaw
        # When we have a waypoint list, use the direction between the waypoints to calculate the heading (change)
        # otherwise use the waypoint heading directly
        if self._waypoints:
            delta_yaw = math.degrees(math.atan2(direction.y, direction.x)) - current_yaw
        else:
            new_yaw = CarlaDataProvider.get_map().get_waypoint(next_location).transform.rotation.yaw
            delta_yaw = new_yaw - current_yaw

        if math.fabs(delta_yaw) > 360:
            delta_yaw = delta_yaw % 360

        if delta_yaw > 180:
            delta_yaw = delta_yaw - 360
        elif delta_yaw < -180:
            delta_yaw = delta_yaw + 360

        angular_velocity = carla.Vector3D(0, 0, 0)
        if target_speed == 0:
            angular_velocity.z = 0
        else:
            align_time = direction_norm / abs(target_speed)
            angular_velocity.z = delta_yaw / max(min(align_time, MAX_ALIGN_TIME_S), 1e-3)
        self._actor.set_target_angular_velocity(angular_velocity)

        self._last_update = current_time

        return direction_norm
