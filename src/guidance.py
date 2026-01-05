import numpy as np

class GuidanceSystem:
    def __init__(self, mode='PN', N=3.0):
        self.mode = mode
        self.N = N  # Navigation Constant (for PN)

    def get_command(self, missile_state, target_state):
        """
        Calculate acceleration command.
        
        Args:
            missile_state (np.array): [r_m, v_m, m] (7 elements, we need first 6)
            target_state (np.array): [r_t, v_t] (6 elements)
            
        Returns:
            np.array: Acceleration command in ECI [m/s^2]
        """
        r_m = missile_state[0:3]
        v_m = missile_state[3:6]
        
        r_t = target_state[0:3]
        v_t = target_state[3:6]
        
        # Relative Position and Velocity
        r_tm = r_t - r_m
        v_tm = v_t - v_m
        
        R = np.linalg.norm(r_tm)
        if R < 1.0:
            return np.zeros(3) # Too close or intercepted
            
        # Line of Sight Rate Vector (Omega)
        # Omega = (r x v) / (r . r)
        # Here: Omega_los = (r_tm x v_tm) / (R^2)
        
        Omega_los = np.cross(r_tm, v_tm) / (R**2)
        
        if self.mode == 'PN':
            # Proportional Navigation
            # a_c = N * V_c * Omega_los
            # Strictly: a_c = N * V_c x Omega_los
            # But common vector form: a_c = N * (v_r x Omega) where v_r is closing velocity?
            # Standard vector PN: a_n = N * V_closing * (Omega x Unit_LOS) ?
            # Better form: a_cmd = N * V_rel x Omega_los
            
            # Use Zarchan's Vector Form:
            # a_cmd = N * V_closing * Omega (scalar check)
            
            # Robust Vector Form:
            # a_cmd = N * np.cross(v_tm, Omega_los)  Warning: v_tm is V_t - V_m.
            # Usually we use Closing Velocity Vc = -dR/dt.
            
            # True Proportional Navigation (TPN): Command is perpendicular to LOS
            # Pure Proportional Navigation (PPN): Command is perpendicular to Velocity
            
            # Let's use TPN vector form which is effective:
            # a_cmd = N * V_c * Omega  (scalar direction?)
            
            # Standard Vector Implementation:
            # a_cmd = N * (Vc * Omega_los_vec) -> No.
            
            # Correct Vector Form (Zarchan):
            # n_c = N * V_c * (Omega) vector?
            
            # Let's use:
            # a_cmd = N * V_effective * Omega
            # where V_effective can be simply V_m (Pure PN) or V_closing (True PN).
            # Let's use Pure PN: Accel perpendicular to missile velocity.
            # a_cmd = N * np.cross(v_m, Omega_los)
            # Wait, v_m x Omega gives vector Perp to v_m and Omega. Omega is perp to plane of motion.
            # So a_cmd is in plane of motion, perp to v_m. This is good for aerodynamic control.
            
            return self.N * np.cross(v_m, Omega_los)
            
        elif self.mode == 'PURSUIT':
            # Velocity Pursuit: Steer velocity vector to point at target
            # Desired velocity direction
            u_r = r_tm / R
            
            v_mag = np.linalg.norm(v_m)
            if v_mag == 0:
                return np.zeros(3)
                
            u_v = v_m / v_mag
            
            # Error angle or vector
            # We want to turn u_v towards u_r
            # A simple way is to command acceleration:
            # a_cmd = k * (u_r - u_v)
            
            k = 500.0 # Gain
            a_cmd = k * (u_r - u_v)
            
            # Project to be perp to velocity (if we assume aerodynamic control only changes direction, not speed)
            a_perp = a_cmd - np.dot(a_cmd, u_v) * u_v
            
            return a_perp
            
        return np.zeros(3)
