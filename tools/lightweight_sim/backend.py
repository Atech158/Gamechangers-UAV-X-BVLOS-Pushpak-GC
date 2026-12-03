"""Deterministic, explicitly advanced kinematic implementation of FlightBackend."""
import math
from uavx.coordinates import gps_to_local_xy, local_xy_to_gps
from uavx.flight.mavsdk_interface import UAVTelemetryState


INSTANT_RECHARGE = False  # set by --instant-recharge; default off


class MockFlightBackend:
    def __init__(self, uav_id, *, home=(0., 0., 0.), speed_mps, endurance_s, clock, **_):
        if speed_mps <= 0 or endurance_s <= 0:
            raise ValueError('speed and endurance must be positive')
        self.uav_id, self.clock = uav_id, clock
        self.home, self.speed_mps, self.endurance_s = tuple(home), speed_mps, endurance_s
        self.state = UAVTelemetryState(uav_id=uav_id)
        self.state.local_x_m, self.state.local_y_m, self.state.local_z_m = self.home
        self.state.home_latitude_deg, self.state.home_longitude_deg = local_xy_to_gps(*self.home[:2])
        self.state.home_altitude_m = self.home[2]
        self.state.home_is_valid = True
        self.target = self.home
        self.failure = None
        self._touchdown_at = None
        self._sync()
        clock.subscribe(self.step)

    def _sync(self):
        s = self.state
        s.latitude_deg, s.longitude_deg = local_xy_to_gps(s.local_x_m, s.local_y_m)
        s.relative_altitude_m = max(0., s.local_z_m - self.home[2])
        s.absolute_altitude_m = s.local_z_m
        s.last_update_s = s.last_position_update_s = s.last_battery_update_s = self.clock.now

    def inject_failure(self, failure):
        if failure not in (None, 'stuck', 'disconnect', 'command_reject'):
            raise ValueError(f'unknown failure: {failure}')
        self.failure = failure
        if failure == 'disconnect':
            self.state.connected = False

    def _check_command(self):
        if not self.state.connected or self.failure == 'command_reject':
            raise RuntimeError(f'{self.uav_id}: command unavailable')

    async def connect(self, timeout_s=30.):
        self.state.connected = self.failure != 'disconnect'
        self.state.flight_mode = 'GUIDED'
        self.state.roll_deg = self.state.pitch_deg = 0.0
        self.state.gps_fix_type = 'FIX_3'
        self.state.gps_num_satellites = 10
        self._sync()
        return self.state.connected

    async def takeoff(self, altitude_m=15.):
        self._check_command()
        if altitude_m <= 0:
            raise ValueError('altitude must be positive')
        self.state.armed = self.state.in_air = True
        self.state.landed_state, self.state.flight_mode = 'IN_AIR', 'TAKEOFF'
        self.target = (self.state.local_x_m, self.state.local_y_m, self.home[2] + altitude_m)

    async def goto_location(self, latitude_deg, longitude_deg, altitude_m, yaw_deg=0.):
        self._check_command()
        x, y = gps_to_local_xy(latitude_deg, longitude_deg)
        self.target = (x, y, altitude_m)
        self.state.yaw_deg, self.state.flight_mode = yaw_deg, 'MISSION'

    async def hold(self):
        self._check_command()
        s = self.state
        self.target = (s.local_x_m, s.local_y_m, s.local_z_m)
        s.flight_mode = 'HOLD'

    async def return_to_launch(self):
        self._check_command()
        self.target = (self.home[0], self.home[1], self.state.local_z_m)
        self.state.flight_mode = 'RTL'

    async def land(self):
        self._check_command()
        self.target = (self.state.local_x_m, self.state.local_y_m, self.home[2])
        self.state.flight_mode = 'LAND'

    async def disconnect(self):
        self.state.connected = False

    def step(self, dt):
        s = self.state
        if dt <= 0:
            return
        if s.in_air:
            s.battery_percentage = max(0., s.battery_percentage - 100. * dt / self.endurance_s)
        elif not s.armed and math.hypot(s.local_x_m-self.home[0], s.local_y_m-self.home[1]) <= 2.0 and s.relative_altitude_m <= .5:
            # Experimental campaign assumption: a full charge takes 300 simulated seconds.
            # --instant-recharge (default OFF): organiser-approved instantaneous recharge,
            # applied only once disarmed, landed (<=0.5 m) and within 2 m of the OWN home pad.
            if INSTANT_RECHARGE:
                s.battery_percentage = 100.
            else:
                s.battery_percentage = min(100., s.battery_percentage + 100. * dt / 300.)
        pos = [s.local_x_m, s.local_y_m, s.local_z_m]
        old = (s.velocity_ned[1], s.velocity_ned[0], -s.velocity_ned[2])
        delta = [b-a for a,b in zip(pos, self.target)]
        horizontal = math.hypot(*delta[:2])
        accel = 2.916  # configured minimum braking acceleration, OA-MEAS-BRAKE-03
        desired_speed = min(self.speed_mps, math.sqrt(2 * accel * horizontal))
        desired = [desired_speed * d / horizontal if horizontal else 0. for d in delta[:2]]
        dz = delta[2]
        desired.append(math.copysign(min(2.5 if dz > 0 else 1.5, math.sqrt(2 * accel * abs(dz))), dz) if dz else 0.)
        vel = []
        for previous, target in zip(old, desired):
            change = max(-accel * dt, min(accel * dt, target - previous))
            vel.append(previous + change)
        if self.failure in ('stuck', 'disconnect'):
            vel = [0., 0., 0.]
        for i in range(3):
            step = vel[i] * dt
            if abs(step) >= abs(delta[i]) and step * delta[i] >= 0:
                pos[i] = self.target[i]; vel[i] = 0.
            else:
                pos[i] += step
        s.local_x_m, s.local_y_m, s.local_z_m = pos
        s.velocity_ned = (vel[1], vel[0], -vel[2])
        s.ground_speed_m_s = math.hypot(*vel[:2])
        if s.flight_mode == 'LAND' and math.dist(pos, self.target) < 1e-9:
            s.in_air = False
            s.landed_state = 'ON_GROUND'
            if self._touchdown_at is None:
                self._touchdown_at = self.clock.now
            if self.clock.now - self._touchdown_at >= 3.0:
                s.armed = False
        else:
            self._touchdown_at = None
        self._sync()


class MockArduPilotBackend(MockFlightBackend):
    """ArduPilot-facing adapter; clock and endurance are injected by the factory."""
    def __init__(self, vehicle, uav_id, *, clock, max_speed_mps, max_flight_time_s, return_alt_m=20., **kwargs):
        from types import SimpleNamespace
        self.vehicle = vehicle
        super().__init__(uav_id, home=tuple(vehicle.spawn_enu[:3]), speed_mps=max_speed_mps,
                         endurance_s=max_flight_time_s, clock=clock)
        self.iface = SimpleNamespace(_target_system=int(vehicle.sysid), _target_component=1,
                                     sysid=int(vehicle.sysid), battery_remaining_raw=100,
                                     landed_state_raw=1, request_abort=self._abort,
                                     foreign_detail={}, world_frame_fault=None)
        self.return_alt_m = return_alt_m
        self.max_altitude_m = kwargs.get('max_altitude_m', 100.)
        self.iface.companion_heartbeats_sent = 0
        self.iface.companion_lease_ok = False
        self.iface.gcs_failsafe_active = False
        self.iface.renew_companion_lease = self._renew_lease
        self.iface.set_mode = self._set_mode
        self.lease_until = 0.
        self.rts_requested = False
        self.rts_outcome = None
        self._rts_task = None
        self.last_error = None
        self.mission_target_enu = None
        self.forced_land_requested = False
        self.aborted = False

    def _set_mode(self, mode):
        self.state.flight_mode = mode
        return True

    async def _command(self, name, command, *args, **kwargs):
        return command(*args)

    def _renew_lease(self):
        self.lease_until = self.clock.now + 2.0
        self.iface.companion_lease_ok = True

    def step(self, dt):
        super().step(dt)
        self.iface.landed_state_raw = 1 if not self.state.in_air else 2
        self.iface.battery_remaining_raw = round(self.state.battery_percentage)
        self.iface.companion_lease_ok = self.clock.now <= self.lease_until
        if self.iface.companion_lease_ok:
            self.iface.companion_heartbeats_sent += 1

    @property
    def sim_time_s(self):
        return self.clock.now

    def _abort(self):
        self.aborted = True

    def rx_age_s(self, kind):
        return 0.0 if self.state.connected else None

    async def _wait_target(self):
        import asyncio
        while math.dist((self.state.local_x_m, self.state.local_y_m, self.state.local_z_m), self.target) > .01:
            if self.aborted or not self.state.connected:
                return False
            await asyncio.sleep(.2)
        return True

    async def takeoff(self, altitude_m=15.):
        self.aborted = False
        import asyncio
        await asyncio.sleep(16.0)  # SITL takeoff initiation and climb to 25 m total about 26 s.
        await super().takeoff(altitude_m)
        self.iface.landed_state_raw = 2
        self.state.flight_mode = 'GUIDED'
        return await self._wait_target()

    async def goto_location(self, latitude_deg, longitude_deg, altitude_m, yaw_deg=0.):
        from uavx.coordinates import GCS_ORIGIN_ALT
        from uavx.flight.ardupilot_async_backend import MIN_COMMAND_ALT_M
        if self.rts_requested or self.state.flight_mode != 'GUIDED':
            return False
        self._check_command()
        relative = altitude_m - GCS_ORIGIN_ALT if altitude_m > 200. else altitude_m
        altitude = min(max(MIN_COMMAND_ALT_M, relative), self.max_altitude_m)
        yaw = self.state.yaw_deg
        await super().goto_location(latitude_deg, longitude_deg, altitude, yaw)
        self.mission_target_enu = self.target
        self.state.flight_mode = 'GUIDED'
        return True

    async def hold(self):
        if self.rts_requested or self.state.flight_mode != 'GUIDED':
            return False
        self.mission_target_enu = None
        await super().hold()
        self.state.flight_mode = 'GUIDED'
        return True

    async def land(self):
        self.iface._mission_land_mode_requested = True
        await super().land()
        if not await self._wait_target():
            return False
        import asyncio
        while self.state.armed:
            await asyncio.sleep(.2)
        return True

    async def disarm(self):
        if self.state.relative_altitude_m > .5:
            return False
        self.state.armed = self.state.in_air = False
        self.state.landed_state = 'ON_GROUND'
        self.iface.landed_state_raw = 1
        return True

    async def return_to_spawn(self):
        self.rts_requested = True
        self.aborted = False
        await super().return_to_launch()
        if not await self._wait_target():
            return False
        await super().land()
        ok = await self._wait_target()
        self.rts_requested = False
        return ok

    async def forced_land(self):
        self.forced_land_requested = True
        return await self.land()

    async def land_if_open_ground(self):
        return await self.land()
