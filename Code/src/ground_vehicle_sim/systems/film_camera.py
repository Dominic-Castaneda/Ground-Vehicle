"""Moves the film camera along with the vehicle, like someone walking next to it with a camera. Only for making videos:
the launch file loads it when it is given film:=FILE (see Code/tools/film.py)."""
import math

from gz.math7 import Pose3d
from gz.sim8 import Link, Model, World

BACK, UP = 1.75, 2.75               # metres south of the vehicle and above the floor


class FilmCamera:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.world, self.at, self.cam, self.car, self.last = World(entity), None, None, None, None

    def pre_update(self, info, ecm):
        t = info.sim_time.total_seconds()
        if info.paused or (self.last is not None and t - self.last < 0.0099):
            return
        self.last, dt = t, 0.01
        if self.car is None:
            m = self.world.model_by_name(ecm, 'ground_vehicle')
            if not m or m > 1 << 62:
                return
            self.cam = Model(self.world.model_by_name(ecm, 'film_camera'))
            self.car = Link(Model(m).link_by_name(ecm, 'base_footprint'))
            self.car.enable_velocity_checks(ecm, True)          # makes Gazebo keep its world pose up to date
            return
        p = self.car.world_pose(ecm)
        if p is None:
            return
        x, y = p.x(), p.y()
        if self.at is None or math.hypot(x - self.at[0], y - self.at[1]) > 1.5:     # put back at the start
            self.at = [x, y, x, y, x, y]
        a = self.at
        for i, (goal, slow) in enumerate(((x, .5), (y, .5), (a[0], .5), (a[1], .5), (a[2], 1.2), (a[3], 1.2))):
            a[i] += (goal - a[i]) * dt / slow                   # a[2:4]: where it looks, a[4:6]: where it stands
        cx, cy = a[4] + (4.5 - a[4]) * .12, a[5] - BACK
        dx, dy, dz = a[2] - cx, a[3] - cy, .08 - UP
        self.cam.set_world_pose_cmd(ecm, Pose3d(cx, cy, UP, 0, -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx)))


def get_system():
    return FilmCamera()
