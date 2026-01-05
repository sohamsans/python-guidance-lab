import numpy as np
from .environment import get_gravity, get_atmosphere

class PointMass3D:
    def __init__(self, initial_state):
        """
        Args:
            initial_state (np.array): [x, y, z, vx, vy, vz, mass]
                                      Position in ECI [m], Velocity in ECI [m/s], Mass [kg]
        """
        self.state = np.array(initial_state, dtype=float)
        
    def get_derivative(self, t, state, forces_eci, mass_flow_rate=0):
        """
        Calculate state derivative [dx, dy, dz, dvx, dvy, dvz, dm].
        
        Args:
            t (float): Current time
            state (np.array): Current state vector
            forces_eci (np.array): Sum of external forces in ECI frame (Thrust + Drag + Lift) [N]
                                   Does NOT include Gravity (calculated internally)
            mass_flow_rate (float): dm/dt (usually negative for fuel burn) [kg/s]
            
        Returns:
            np.array: Derivative of state vector
        """
        r = state[0:3]
        v = state[3:6]
        m = state[6]
        
        if m <= 0:
            raise ValueError("Mass must be positive")

        # Gravity Force
        g_acc = get_gravity(r)
        F_gravity = m * g_acc
        
        # Total Acceleration
        # F_total = F_external + F_gravity
        # a = F_total / m
        
        a = (forces_eci + F_gravity) / m
        
        # State Derivative
        # dr/dt = v
        # dv/dt = a
        # dm/dt = mass_flow_rate
        
        d_state = np.zeros(7)
        d_state[0:3] = v
        d_state[3:6] = a
        d_state[6] = mass_flow_rate
        
        return d_state
