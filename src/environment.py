import numpy as np

# Constants
G0 = 9.80665          # Standard gravity [m/s^2]
R_EARTH = 6378137.0   # Earth radius [m]
MU_EARTH = 3.986004418e14 # Earth standard gravitational parameter [m^3/s^2]
R_GAS = 287.058       # Specific gas constant for dry air [J/(kg K)]
GAMMA = 1.4           # Ratio of specific heats

def get_gravity(r_eci):
    """
    Calculate gravitational acceleration vector at position r_eci.
    Uses inverse-square law.
    
    Args:
        r_eci (np.array): Position vector in ECI [m]
        
    Returns:
        np.array: Acceleration vector [m/s^2]
    """
    r_mag = np.linalg.norm(r_eci)
    if r_mag == 0:
        return np.zeros(3)
        
    # g = -mu * r / |r|^3
    g_vec = -MU_EARTH * r_eci / (r_mag**3)
    return g_vec

def get_atmosphere(alt):
    """
    Calculate atmospheric properties based on 1976 Standard Atmosphere.
    Simplified for Troposphere and Stratosphere (up to 20km approx for now, 
    can extend if needed).
    
    Args:
        alt (float): Altitude above sea level [m]
        
    Returns:
        dict: {
            'rho': density [kg/m^3],
            'p': pressure [Pa],
            'T': temperature [K],
            'a': speed of sound [m/s]
        }
    """
    # Sea level values
    rho0 = 1.225    # kg/m^3
    p0 = 101325.0   # Pa
    T0 = 288.15     # K
    
    # Layer 1: Troposphere (0 - 11000m)
    h_trop = 11000.0
    L_trop = -0.0065 # Temp lapse rate [K/m]
    
    # Layer 2: Tropopause/Stratosphere (11000 - 20000m+)
    # Assumed isothermal for lower stratosphere
    
    if alt < 0:
        # Below sea level, clamp to sea level
        T = T0
        p = p0
        rho = rho0
        
    elif alt <= h_trop:
        T = T0 + L_trop * alt
        p = p0 * (T / T0)**(-G0/(R_GAS*L_trop))
        rho = p / (R_GAS * T)
        
    else:
        # Above troposphere (simplified Stratosphere model)
        T_trop = T0 + L_trop * h_trop
        p_trop = p0 * (T_trop / T0)**(-G0/(R_GAS*L_trop))
        
        # Isothermal region (11km to 20km)
        T = T_trop
        # Height above tropopause
        dh = alt - h_trop
        p = p_trop * np.exp(-G0 * dh / (R_GAS * T))
        rho = p / (R_GAS * T)

    # Speed of sound
    a = np.sqrt(GAMMA * R_GAS * T)
    
    return {
        'rho': rho,
        'p': p,
        'T': T,
        'a': a
    }
