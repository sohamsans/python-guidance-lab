import numpy as np

# Constants (WGS84)
A_EARTH = 6378137.0  # semi-major axis [m]
R_EARTH = A_EARTH    # Alias for mean radius usage
F_EARTH = 1 / 298.257223563 # flattening
B_EARTH = A_EARTH * (1 - F_EARTH) # semi-minor axis [m]
E2_EARTH = 1 - (B_EARTH**2 / A_EARTH**2) # eccentricity squared
OMEGA_EARTH = 7.292115e-5 # rotation rate [rad/s]

def lla_to_eci(lat, lon, alt, t=0):
    """
    Convert Latitude, Longitude, Altitude to ECI coordinates.
    Args:
        lat (float): Latitude [rad]
        lon (float): Longitude [rad]
        alt (float): Altitude [m]
        t (float): Time since epoch [s]
    Returns:
        np.array: [x, y, z] position in ECI [m]
    """
    N = A_EARTH / np.sqrt(1 - E2_EARTH * np.sin(lat)**2)
    x_ecef = (N + alt) * np.cos(lat) * np.cos(lon)
    y_ecef = (N + alt) * np.cos(lat) * np.sin(lon)
    z_ecef = (N * (1 - E2_EARTH) + alt) * np.sin(lat)
    
    # Rotate ECEF to ECI
    theta = OMEGA_EARTH * t
    c, s = np.cos(theta), np.sin(theta)
    
    x_eci = x_ecef * c - y_ecef * s
    y_eci = x_ecef * s + y_ecef * c
    z_eci = z_ecef
    
    return np.array([x_eci, y_eci, z_eci])

def eci_to_enu(r_eci, r_ref_eci, lat_ref, lon_ref, t=0):
    """
    Convert ECI position vector to ENU frame located at r_ref.
    """
    theta = OMEGA_EARTH * t
    c, s = np.cos(theta), np.sin(theta)
    
    dx = r_eci[0] - r_ref_eci[0]
    dy = r_eci[1] - r_ref_eci[1]
    dz = r_eci[2] - r_ref_eci[2]
    
    # ECI difference -> ECEF difference (approx)
    dx_ecef = dx * c + dy * s
    dy_ecef = -dx * s + dy * c
    dz_ecef = dz
    
    sl, cl = np.sin(lat_ref), np.cos(lat_ref)
    sp, cp = np.sin(lon_ref), np.cos(lon_ref)
    
    e = -sp * dx_ecef + cp * dy_ecef
    n = -sl * cp * dx_ecef - sl * sp * dy_ecef + cl * dz_ecef
    u = cl * cp * dx_ecef + cl * sp * dy_ecef + sl * dz_ecef
    
    return np.array([e, n, u])

def enu_to_eci_vector(v_enu, lat_ref, lon_ref, t=0):
    """
    Convert velocity/force vector from ENU to ECI.
    Note: Does NOT apply rotation rate effects (Coriolis/Centrifugal) if v is velocity relative to surface.
    Strictly transforms the vector components from ENU basis to ECI basis.
    
    Args:
        v_enu (np.array): [East, North, Up] vector
    Returns:
        np.array: Vector in ECI frame
    """
    sl, cl = np.sin(lat_ref), np.cos(lat_ref)
    sp, cp = np.sin(lon_ref), np.cos(lon_ref)
    
    e, n, u = v_enu
    
    # ENU -> ECEF matrix (Transpose of ECEF->ENU)
    # R_ecef_enu = R_enu_ecef.T
    # Row1 of R_enu_ecef was [-sin(lon), cos(lon), 0]
    # So Col1 of R_ecef_enu is [-sin(lon), cos(lon), 0]
    
    # x_ecef = -sin(lon)*e - sin(lat)cos(lon)*n + cos(lat)cos(lon)*u
    # y_ecef = cos(lon)*e - sin(lat)sin(lon)*n + cos(lat)sin(lon)*u
    # z_ecef = 0*e + cos(lat)*n + sin(lat)*u
    
    dx_ecef = -sp*e - sl*cp*n + cl*cp*u
    dy_ecef = cp*e - sl*sp*n + cl*sp*u
    dz_ecef = cl*n + sl*u
    
    # ECEF -> ECI
    theta = OMEGA_EARTH * t
    ct, st = np.cos(theta), np.sin(theta)
    
    dx_eci = dx_ecef * ct - dy_ecef * st
    dy_eci = dx_ecef * st + dy_ecef * ct
    dz_eci = dz_ecef
    
    return np.array([dx_eci, dy_eci, dz_eci])

def azel_to_enu(az_deg, el_deg, magnitude):
    """
    Convert Azimuth (deg from North), Elevation (deg from Horizon) to ENU vector.
    """
    az = np.radians(az_deg)
    el = np.radians(el_deg)
    
    u = magnitude * np.sin(el)
    h = magnitude * np.cos(el)
    
    n = h * np.cos(az)
    e = h * np.sin(az)
    
    return np.array([e, n, u])
