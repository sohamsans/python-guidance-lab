import numpy as np
from .environment import get_atmosphere

class Missile:
    def __init__(self, config):
        self.RefArea = config.get('S_ref', 0.1) # Reference area [m^2]
        self.Cd0 = config.get('Cd0', 0.3)       # Zero-lift drag coef
        self.Isp = config.get('Isp', 250.0)      # Specific impulse [s]
        self.Thrust_max = config.get('Thrust_max', 10000.0)
        self.BurnTime = config.get('BurnTime', 10.0)
        
        self.g0 = 9.80665
        
    def get_mass_flow_rate(self, t):
        if t < self.BurnTime:
            # Simple constant thrust model
            thrust = self.Thrust_max
            dm_dt = -thrust / (self.Isp * self.g0)
            return dm_dt
        return 0.0

    def get_thrust_vector(self, t, v_eci, attitude_cmd=None):
        """
        Get thrust force vector in ECI.
        For point mass, usually assume thrust aligns with velocity vector (0 AoA assumption for thrust)
        unless we have body attitude.
        
        Args:
            t (float): Time
            v_eci (np.array): Velocity vector
            attitude_cmd (np.array): Optional direction for thrust (if TVC or body incidence modeled)
            
        Returns:
            np.array: Thrust vector [N]
        """
        if t >= self.BurnTime:
            return np.zeros(3)
        
        thrust_mag = self.Thrust_max
        
        # Direction
        v_mag = np.linalg.norm(v_eci)
        if v_mag > 0:
            v_dir = v_eci / v_mag
        else:
            v_dir = np.array([1,0,0]) # Launch rail direction?
            
        # For now, align thrust with velocity (gravity turn / zero-angle approximation)
        # TODO: Support attitude command for TVC
        
        return thrust_mag * v_dir

    def get_aero_forces(self, state, env, lift_acc_cmd=None):
        """
        Calculate Aerodynamic forces (Lift, Drag) in ECI.
        
        Args:
            state (np.array): [r, v, m]
            env (dict): Environmental properties (rho, a)
            lift_acc_cmd (np.array): commanded lateral acceleration [m/s^2] (usually from guidance)
                                   This is perpendicular to velocity.
        
        Returns:
            np.array: Total Aero Force vector [N]
        """
        v_eci = state[3:6]
        v_mag = np.linalg.norm(v_eci)
        
        if v_mag == 0:
            return np.zeros(3)
            
        rho = env['rho']
        a_sound = env['a']
        mach = v_mag / a_sound
        
        # Dynamic Pressure q
        q = 0.5 * rho * v_mag**2
        S = self.RefArea
        
        # Drag
        # Simple Cd model: Cd increases transonic, drops supersonic
        # Placeholder wrapper:
        Cd = self._get_drag_coef(mach)
        Drag_mag = q * S * Cd
        
        # Drag acts opposite to velocity
        v_dir = v_eci / v_mag
        F_drag = -Drag_mag * v_dir
        
        # Lift via induced drag and commanded acceleration
        # In a point mass 3-DOF model with guidance, we often apply 'lift' force
        # directly to achieve commanded acceleration, limited by structural/aero max G.
        
        F_lift = np.zeros(3)
        if lift_acc_cmd is not None:
            # Ensure cmd is perpendicular to velocity (ideally it is)
            # Projection to be safe
            # acc_perp = acc - (acc . v_dir) * v_dir
            
            # Limit Max G
            # max_g = 20 * 9.81
            # clip magnitude
            
            mass = state[6]
            F_lift_req = mass * lift_acc_cmd 
            
            # TODO: Check if F_lift_req exceeds C_L_max capabilities
            # For now, assume sufficient control authority (idealized)
            F_lift = F_lift_req

        return F_drag + F_lift
        
    def _get_drag_coef(self, mach):
        # Very simple fit for Cd vs Mach
        if mach < 0.8:
            return self.Cd0
        elif mach < 1.2:
            return self.Cd0 + 0.2 * (mach - 0.8) # Rise
        else:
            return self.Cd0 + 0.08 - 0.05 * (mach - 1.2) # Decay (simplified)
