import numpy as np
import matplotlib.pyplot as plt
from src.simulation import Simulation
from src.utils import lla_to_eci

def main():
    # 1. Configuration
    # Initial Position: 0,0,0 LLA (on surface)
    r0 = lla_to_eci(0, 0, 100) # Launch 100m ASL
    # Initial Velocity: Vertical launch
    v0 = np.array([10.0, 0, 0]) # Small initial velocity X-axis (Local Up at 0,0 is X-axis in ECI)
    # Wait, at 0,0: X is through surface. Yes.
    
    missile_config = {
        'initial_position': r0,
        'initial_velocity': v0,
        'initial_mass': 300.0, # kg
        'S_ref': 0.2,
        'Cd0': 0.2,
        'Thrust_max': 8000.0, # N (High T/W > 1)
        'BurnTime': 15.0,
        'Isp': 240.0,
        'guidance_mode': 'PN',
        'guidance_gain': 3.0
    }
    
    # Target: 5km away, flying constant
    # Target at roughly [R+3000, 5000, 2000] ECI
    r_t_start = r0 + np.array([2000, 5000, 1000]) 
    v_t = np.array([0, -100, 0]) # Flying towards
    
    target_config = {
        'position': r_t_start,
        'velocity': v_t
    }
    
    # 2. Run Simulation
    sim = Simulation(missile_config, target_config, dt=0.05, t_max=60.0)
    sim.run()
    
    # 3. Visualization
    hist = sim.history
    t = hist['t']
    m_pos = np.array(hist['missile_pos'])
    t_pos = np.array(hist['target_pos'])
    
    # 3D Plot
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    ax.plot(m_pos[:,0], m_pos[:,1], m_pos[:,2], label='Missile')
    ax.plot(t_pos[:,0], t_pos[:,1], t_pos[:,2], 'r--', label='Target')
    
    # Mark Start/End
    ax.scatter(m_pos[0,0], m_pos[0,1], m_pos[0,2], c='g', marker='o')
    ax.scatter(m_pos[-1,0], m_pos[-1,1], m_pos[-1,2], c='k', marker='x')
    
    ax.set_xlabel('X ECI [m]')
    ax.set_ylabel('Y ECI [m]')
    ax.set_zlabel('Z ECI [m]')
    ax.set_title('Missile Trajectory Intercept')
    ax.legend()
    
    plt.savefig('trajectory_3d.png')
    print("Saved trajectory_3d.png")
    
    # Altitude and Speed
    m_vel = np.array(hist['missile_vel'])
    m_speed = np.linalg.norm(m_vel, axis=1)
    
    # Altitude (approx r - R_earth)
    r_mag = np.linalg.norm(m_pos, axis=1)
    alt = r_mag - 6378137.0
    
    fig2, (ax1, ax2) = plt.subplots(2, 1, sharex=True)
    ax1.plot(t, alt)
    ax1.set_ylabel('Altitude [m]')
    ax1.grid(True)
    
    ax2.plot(t, m_speed)
    ax2.set_ylabel('Speed [m/s]')
    ax2.set_xlabel('Time [s]')
    ax2.grid(True)
    
    plt.savefig('flight_data.png')
    print("Saved flight_data.png")

if __name__ == "__main__":
    main()
