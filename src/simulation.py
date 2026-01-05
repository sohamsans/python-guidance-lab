import numpy as np
import copy
from .dynamics import PointMass3D
from .missile import Missile
from .environment import get_atmosphere, get_gravity

class Simulation:
    def __init__(self, missile_config, target_config, dt=0.01, t_max=100.0):
        self.dt = dt
        self.t_max = t_max
        self.t = 0.0
        
        # Initialize Objects
        self.missile_hw = Missile(missile_config)
        
        m0_pos = missile_config['initial_position']
        m0_vel = missile_config['initial_velocity']
        m0_mass = missile_config.get('initial_mass', 100.0)
        
        self.missile_dyn = PointMass3D(np.concatenate([m0_pos, m0_vel, [m0_mass]]))
        
        # Simple Target (Constant Velocity for now, can be upgraded)
        self.target_state = np.concatenate([target_config['position'], target_config['velocity']]) # 6 elements
        
        # Guidance
        from .guidance import GuidanceSystem
        self.guidance = GuidanceSystem(mode=missile_config.get('guidance_mode', 'PN'), 
                                       N=missile_config.get('guidance_gain', 3.0))
        
        # History
        self.history = {
            't': [],
            'missile_pos': [],
            'missile_vel': [],
            'target_pos': [],
            'acc_cmd': [],
            'forces': []
        }

    def run(self):
        while self.t < self.t_max:
            # Record Step
            self._log_step()
            
            # Check Termination (Ground collision or Intercept)
            if self._check_termination():
                break
                
            # Update Step
            self._step_rk4()
            self.t += self.dt
            
            # Propagate Target (Simple linear for now)
            # r = r + v * dt
            self.target_state[0:3] += self.target_state[3:6] * self.dt
            
    def _check_termination(self):
        # Ground Collision (Altitude < 0)
        # Simple check: Magnitude < R_Earth (roughly)
        r_m = self.missile_dyn.state[0:3]
        if np.linalg.norm(r_m) < 6378137.0: # Approx Earth Radius
            print("Impact with ground.")
            return True
        
        # Intercept condition
        r_t = self.target_state[0:3]
        dist = np.linalg.norm(r_m - r_t)
        if dist < 5.0: # 5m hit radius
            print(f"Intercept! Miss distance: {dist:.2f} m")
            return True
            
        return False

    def _log_step(self):
        self.history['t'].append(self.t)
        self.history['missile_pos'].append(self.missile_dyn.state[0:3].copy())
        self.history['missile_vel'].append(self.missile_dyn.state[3:6].copy())
        self.history['target_pos'].append(self.target_state[0:3].copy())
        
    def _step_rk4(self):
        # 4th Order Runge-Kutta Integration for Missile
        
        # Need to capture everything needed to calculate derivatives
        # State: [r, v, m]
        # Inputs dependent on state: Atmosphere, Forces (Thrust, Aero, Guidance)
        
        state = self.missile_dyn.state
        
        def derivatives(time, s):
            # Extract position/velocity/mass
            r = s[0:3]
            v = s[3:6]
            m = s[6]
            
            # Environment
            # Altitude = |r| - R_Earth (Approx)
            alt = np.linalg.norm(r) - 6378137.0
            env = get_atmosphere(alt)
            
            # Guidance Command (Acceleration)
            # Need TARGET state at this future time step? 
            # For small dt, using current target state is acceptable approximation, 
            # or linearly extrapolate target.
            t_current = self.target_state # Current target
            # Ideally propagate target to 'time'
            
            # Calculate Guidance
            # Note: Guidance usually operates on sensed data. 
            # We pass current (or slightly predicted) states.
            
            # Construct temporary missile state for guidance call
            m_state_temp = copy.deepcopy(s)
            acc_cmd = self.guidance.get_command(m_state_temp, self.target_state)
            
            # Forces
            # 1. Thrust
            F_thrust = self.missile_hw.get_thrust_vector(time, v)
            
            # 2. Aero (Lift + Drag)
            # Lift is generated to meet acc_cmd
            F_aero = self.missile_hw.get_aero_forces(s, env, lift_acc_cmd=acc_cmd)
            
            # Total external forces (excluding gravity, which dynamics handles)
            F_ext = F_thrust + F_aero
            
            # Mass flow
            dm = self.missile_hw.get_mass_flow_rate(time)
            
            return self.missile_dyn.get_derivative(time, s, F_ext, dm)

        # RK4 Constants
        k1 = derivatives(self.t, state)
        k2 = derivatives(self.t + self.dt/2, state + k1 * self.dt/2)
        k3 = derivatives(self.t + self.dt/2, state + k2 * self.dt/2)
        k4 = derivatives(self.t + self.dt, state + k3 * self.dt)
        
        # Update
        self.missile_dyn.state += (self.dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
