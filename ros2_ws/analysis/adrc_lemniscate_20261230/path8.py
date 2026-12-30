"""Time scaling for the stock 42 m Bernoulli path, with smooth entry and exit."""
import math
import numpy as np
from phoenix_tailsitter_control.reference_trajectories import LemniscateTrajectory, quintic_segment
from phoenix_tailsitter_control.adrc_takeoff import early_lift_segment
from phoenix_tailsitter_control.paper_trajectory_mission import PaperTrajectoryAdapter


class Course(PaperTrajectoryAdapter):
    climb = 12.
    hold = 3.
    ramp = 4.
    overrun = 5.
    start = climb+hold+ramp
    def __init__(self, speed, laps, fixed=False):
        super().__init__('lemniscate', entry_duration=self.ramp)
        self.reference = LemniscateTrajectory(speed=speed, lap_time=42./speed, laps=laps)
        self.laps,self.lap_time,self.speed = laps,42./speed,speed
        self.total_duration = self.lap_time*laps
        first = self._extended_sample(-self.ramp/2)
        self.offset = np.r_[-first[0][:2],0.]
        self.initial_yaw = first[4]
        self.end = self.start+self.total_duration
        self.done = self.end+self.ramp+self.overrun
        self.fixed = fixed
        self.center = self.reference.center + self.offset
        self.nadir = self.center[[1,0]]   # Gazebo East and North
    def at(self,t,initial_yaw):
        if t < self.climb+self.hold:
            # Preserve the 1 m early-lift term, add a gentle 9 m quintic.
            one = early_lift_segment(np.array([0.,0.,-1.]),np.clip(t/5,0,1),5.)
            rest = quintic_segment(np.array([0.,0.,-9.]),np.clip(t/self.climb,0,1),self.climb)
            yaw = initial_yaw
            rate = 0.
            if not self.fixed:
                dy = math.remainder(self.initial_yaw-initial_yaw,2*math.pi)
                angle,rate,*_ = quintic_segment(dy,np.clip((t-3.)/9,0,1),9.)
                yaw += angle
            return (*[a+b for a,b in zip(one,rest)], yaw,rate)
        if t<self.start:
            q=self.entry_sample(t-self.climb-self.hold,self.ramp)
        elif t<self.end:
            q=self.sample(t-self.start)
        else:
            q=self.exit_sample(self.total_duration,min(t-self.end,self.ramp),self.ramp)
        return (q.position,q.velocity,q.acceleration,q.jerk,
                initial_yaw if self.fixed else q.yaw, 0. if self.fixed else q.yawspeed)
