import numpy as np
import pytest
from src.utils import lla_to_eci, eci_to_enu, R_EARTH
from src.environment import get_atmosphere, get_gravity

def test_lla_to_eci_at_equator():
    # 0 lat, 0 lon, 0 alt should be at [R_EARTH, 0, 0] approx
    # Note: R_EARTH in utils is semi-major axis, so yes.
    r = lla_to_eci(0, 0, 0)
    expected = np.array([6378137.0, 0, 0])
    assert np.allclose(r, expected, atol=1.0)

def test_eci_to_enu_origin():
    # ECI at origin, Ref at origin -> ENU should be 0
    # But ref must be on surface usually. 
    # Let's test a point slightly East of ref.
    
    ref_lla = (0, 0, 0)
    r_ref = lla_to_eci(*ref_lla)
    
    # Point 100m East (approx along Y in ECI at 0,0 lat/lon?)
    # At 0 lat 0 lon:
    # X points to prime meridian. Y points 90 deg East. Z points North.
    # So 100m East should be +Y.
    
    # Actually, let's just use the function
    # r_ref is [R, 0, 0]
    # target is [R, 100, 0]
    r_target = r_ref + np.array([0, 100, 0]) 
    
    enu = eci_to_enu(r_target, r_ref, 0, 0)
    
    # Expected: East=100, North=0, Up=0
    assert np.allclose(enu, np.array([100, 0, 0]), atol=1e-5)

def test_atmosphere_sea_level():
    env = get_atmosphere(0)
    assert np.isclose(env['rho'], 1.225)
    assert np.isclose(env['p'], 101325.0)
    assert np.isclose(env['T'], 288.15)

def test_gravity_surface():
    r = np.array([R_EARTH, 0, 0])
    g = get_gravity(r)
    g_mag = np.linalg.norm(g)
    assert np.isclose(g_mag, 9.80, rtol=1e-2)
