import sys
import os
# Allow running directly from src/ or root
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
import numpy as np
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, 
                             QFormLayout, QLabel, QDoubleSpinBox, QPushButton, QTabWidget,
                             QScrollArea, QGroupBox)
from PyQt6.QtCore import Qt

import matplotlib
matplotlib.use('QtAgg')
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d import Axes3D

from src.utils import lla_to_eci, azel_to_enu, enu_to_eci_vector, R_EARTH
from src.simulation import Simulation

class MplCanvas(FigureCanvasQTAgg):
    def __init__(self, parent=None, width=5, height=4, dpi=100, projection='3d'):
        fig = Figure(figsize=(width, height), dpi=dpi)
        self.axes = fig.add_subplot(111, projection=projection)
        super(MplCanvas, self).__init__(fig)

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Missile Trajectory Simulation")
        self.resize(1200, 800)

        # Main Layout
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)

        # 1. Sidebar (Controls)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(400)
        
        control_widget = QWidget()
        self.form_layout = QFormLayout(control_widget)
        
        # --- Launch Parameters ---
        self.add_section("Launch Site")
        self.lat_input = self.add_param("Latitude (deg)", 0.0, -90, 90)
        self.lon_input = self.add_param("Longitude (deg)", 0.0, -180, 180)
        self.alt_input = self.add_param("Altitude (m)", 100.0, 0, 100000)
        
        self.add_section("Launch Vector")
        self.speed_input = self.add_param("Speed (m/s)", 10.0, 0, 5000)
        self.az_input = self.add_param("Azimuth (deg)", 90.0, 0, 360) # East by default
        self.el_input = self.add_param("Elevation (deg)", 45.0, -90, 90)
        
        # --- Missile Parameters ---
        self.add_section("Missile Config")
        self.mass_input = self.add_param("Mass (kg)", 300.0, 1, 10000)
        self.thrust_input = self.add_param("Max Thrust (N)", 8000.0, 0, 1e6)
        self.burn_input = self.add_param("Burn Time (s)", 15.0, 0, 500)
        self.cd_input = self.add_param("Cd0", 0.2, 0.01, 2.0, step=0.01)
        self.area_input = self.add_param("Ref Area (m^2)", 0.2, 0.01, 10.0, step=0.01)
        self.nav_gain_input = self.add_param("Nav Gain (N)", 3.0, 1.0, 10.0, step=0.1)
        
        # --- Target Parameters ---
        self.add_section("Target (Relative ENU)")
        self.t_east_input = self.add_param("Target East (m)", 3000.0, -1e5, 1e5)
        self.t_north_input = self.add_param("Target North (m)", 1000.0, -1e5, 1e5)
        self.t_alt_input = self.add_param("Target Altitude (m)", 2000.0, 0, 1e5)
        
        # --- Sim Control ---
        self.run_btn = QPushButton("Run Simulation")
        self.run_btn.clicked.connect(self.run_simulation)
        self.form_layout.addRow(self.run_btn)
        
        scroll.setWidget(control_widget)
        main_layout.addWidget(scroll)
        
        # 2. Visualization Area
        self.tabs = QTabWidget()
        main_layout.addWidget(self.tabs)
        
        # Tab 1: 3D Preview
        self.preview_canvas = MplCanvas(self, width=5, height=4, projection='3d')
        self.tabs.addTab(self.preview_canvas, "Launch Preview (3D)")
        
        # Tab 2: Results
        self.result_canvas = MplCanvas(self, width=5, height=4, projection='3d')
        self.tabs.addTab(self.result_canvas, "Simulation Visualization")

        # Connect signals for Live Preview
        for widget in [self.lat_input, self.lon_input, self.az_input, self.el_input, self.speed_input]:
            widget.valueChanged.connect(self.update_preview)
            
        # Initial Preview
        self.update_preview()

    def add_section(self, title):
        label = QLabel(title)
        label.setStyleSheet("font-weight: bold; margin-top: 10px;")
        self.form_layout.addRow(label)

    def add_param(self, label, val, min_val, max_val, step=1.0):
        spin = QDoubleSpinBox()
        spin.setRange(min_val, max_val)
        spin.setValue(val)
        spin.setSingleStep(step)
        self.form_layout.addRow(label, spin)
        return spin

    def update_preview(self):
        # Clear Axis
        ax = self.preview_canvas.axes
        ax.clear()
        
        # Get Inputs
        lat = np.radians(self.lat_input.value())
        lon = np.radians(self.lon_input.value())
        az = self.az_input.value()
        el = self.el_input.value()
        speed = self.speed_input.value() # Length of vector
        
        # ENU Vector
        # Just visualize in local ENU frame for clarity? 
        # Or ECI? The user wants "where we are launching towards".
        # Local ENU is easiest to understand for "Azimuth/Elevation".
        
        v_enu = azel_to_enu(az, el, speed)
        
        # Plot Origin
        ax.scatter([0], [0], [0], color='black', label='Launch Point')
        
        # Plot Arrow
        ax.quiver(0, 0, 0, v_enu[0], v_enu[1], v_enu[2], length=1.0, normalize=False, color='red', label='Velocity Vector')
        
        # Set Limits
        limit = speed * 1.5
        ax.set_xlim(-limit, limit)
        ax.set_ylim(-limit, limit)
        ax.set_zlim(0, limit)
        ax.set_xlabel('East')
        ax.set_ylabel('North')
        ax.set_zlabel('Up')
        ax.set_title(f"Launch Vector (Local Frame)\nAz: {az:.1f}°, El: {el:.1f}°")
        ax.legend()
        
        self.preview_canvas.draw()

    def run_simulation(self):
        # 1. Gather Inputs
        lat = np.radians(self.lat_input.value())
        lon = np.radians(self.lon_input.value())
        alt = self.alt_input.value()
        
        az = self.az_input.value()
        el = self.el_input.value()
        speed = self.speed_input.value()
        
        # 2. Config Objects
        # Position ECI
        r0_eci = lla_to_eci(lat, lon, alt)
        
        # Velocity ECI
        # First get ENU velocity
        v0_enu = azel_to_enu(az, el, speed)
        # Convert to ECI
        v0_eci = enu_to_eci_vector(v0_enu, lat, lon)
        
        # Add surface velocity if we want Earth Relative?
        # Typically 'speed' is relative to surface. 
        # But simulation works in Inertial.
        # So V_inertial = V_surface_rel + V_earth_rotation_at_r
        # r vector from axis:
        # omega x r.
        # For now, let's assume inputs are Inertial or ignore rotation added velocity for simplicity 
        # unless user specifies. 
        # Standard: Input is surface relative.
        # V_eci = V_surf_eci + Omega x R
        
        # Rotation correction
        w_earth = np.array([0, 0, 7.292115e-5])
        v_surf_rot = np.cross(w_earth, r0_eci)
        v_total_eci = v0_eci + v_surf_rot
        
        missile_config = {
            'initial_position': r0_eci,
            'initial_velocity': v_total_eci,
            'initial_mass': self.mass_input.value(),
            'S_ref': self.area_input.value(),
            'Cd0': self.cd_input.value(),
            'Thrust_max': self.thrust_input.value(),
            'BurnTime': self.burn_input.value(),
            'Isp': 250.0, # Fixed for now or add input
            'guidance_gain': self.nav_gain_input.value()
        }
        
        # Target
        # Defined as relative ENU offset from launch (simplification)
        t_enu = np.array([self.t_east_input.value(), self.t_north_input.value(), self.t_alt_input.value()])
        # Need target ECI
        # r_target = r_launch + t_enu (rotated) ?? No.
        # Use ECI logic: 
        # r_t_eci = r_launch_eci + enu_to_eci_vector(t_enu)
        # This is approximation for "flat earth" offset, but good enough for <100km.
        # Actually enu_to_eci_vector rotates the vector at that lat/lon properly.
        # So r_t_eci approx r_l + d_eci. 
        # Strictly r_t should be on surface or above surface.
        # This works.
        
        offset_eci = enu_to_eci_vector(t_enu, lat, lon)
        r_t_eci = r0_eci + offset_eci
        
        target_config = {
            'position': r_t_eci,
            'velocity': np.array([0, 0, 0]) # Stationary target for now? 
            # Or add target velocity inputs. Let's assume stationary to test intercept.
        }
        
        # 3. Run
        sim = Simulation(missile_config, target_config, dt=0.05, t_max=100.0)
        sim.run()
        
        # 4. Plot Results
        self.plot_results(sim)
        self.tabs.setCurrentIndex(1) # Switch to result tab

    def plot_results(self, sim):
        ax = self.result_canvas.axes
        ax.clear()
        
        hist = sim.history
        m_pos = np.array(hist['missile_pos'])
        t_pos = np.array(hist['target_pos'])
        
        # Plot ECI Trajectory
        # Maybe convert back to ENU relative to launch for better visualization?
        # ECI view is consistent though.
        
        xs, ys, zs = m_pos[:,0], m_pos[:,1], m_pos[:,2]
        ax.plot(xs, ys, zs, label='Missile')
        ax.plot(t_pos[:,0], t_pos[:,1], t_pos[:,2], 'rx', label='Target')
        
        # Draw Earth Surface (Wireframe sphere segment? or just ground plane at launch)
        # Just plot Launch point
        ax.scatter(xs[0], ys[0], zs[0], c='green', marker='o', label='Launch')
        
        ax.set_xlabel('X ECI')
        ax.set_ylabel('Y ECI')
        ax.set_zlabel('Z ECI')
        ax.set_title("Trajectory (ECI)")
        ax.legend()
        
        self.result_canvas.draw()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
