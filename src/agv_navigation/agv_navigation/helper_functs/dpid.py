import numpy as np
from math import isnan

class DPID:
    def __init__(self, Kp=None, Ki=None, Kd=None, Ts=None, Umax=None, Umin=None): # use Ts in case of discrete controller
        self.update_gains(Kp, Ki, Kd, Ts)
        self.error = [0.0, 0.0, 0.0] #* ek, ek-1, ek-2
        self.uk = [0.0, 0.0] #* uk, uk-1
        if Umax is not None:
            self.Umax = Umax
        else:
            self.Umax = 100000000.
        
        if Umin is not None:
            self.Umin = Umin
        else:
            self.Umin = -10000000.

    ## discrete control law
    def get_value(self, error): #
        # compute control signal
        self.error[0] = error
        self.uk[0] = self.q0*self.error[0] + self.q1*self.error[1] + self.q2*self.error[2] + self.uk[1]
        
        if isnan(self.uk[0]):
            self.uk[0] = 0.0

        # update register variables: shift the oldest first, so e(k-2) gets the
        # old e(k-1) before e(k-1) is overwritten with e(k)
        self.uk[1] = self.uk[0]
        self.error[2] = self.error[1]
        self.error[1] = self.error[0]

        if self.uk[0] < self.Umin:
            self.uk[0] = self.Umin
        
        if self.uk[0] > self.Umax:
            self.uk[0] = self.Umax

        # send control signal
        return self.uk[0] 
    
    def flush(self):
        # uk[1] is the state the next output builds on, so it has to go too
        self.uk[0] = 0.
        self.uk[1] = 0.
        self.error[0] = 0.
        self.error[1] = 0.
        self.error[2] = 0.

    def update_discr_gains(self):
        ti = self.kp/self.ki
        td = self.kd/self.kp
        # compute discr. gains
        self.q0 = self.kp*(1 + self.Ts/(2*ti) + td/self.Ts)
        self.q1 = self.kp*(self.Ts/(2*ti) - 2*td/self.Ts - 1)
        self.q2 = self.kp*(td/self.Ts)
        print(f'updated discr gains: {self.q0} {self.q1} {self.q2}')

    def update_gains(self, kp, ki, kd, Ts=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.Ts = Ts

        if isinstance(Ts, (int, float)):
            self.update_discr_gains()
        else:
            self.q0 = 0.0
            self.q1 = 0.0
            self.q2 = 0.0           
