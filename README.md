# Missile Trajectory Simulation

A modular, 3-Degree-of-Freedom (3-DOF) missile trajectory simulation built in Python. This application models the flight dynamics, aerodynamics, and guidance systems of a missile intercepting a target in a 3D Earth-Centered Inertial (ECI) environment.

![Simulation Preview](trajectory_3d.png)

## Features

### Physics & Environment
- **3-DOF Dynamics**: Point-mass equations of motion in ECI frame.
- **Environment**: US Standard Atmosphere 1976 (Density, Pressure, Speed of Sound vs Altitude).
- **Gravity**: Inverse-square law gravity model.
- **Coordinate Systems**: Seamless transformations between ECI, ECEF, LLA (Lat/Lon/Alt), and ENU (East-North-Up).

### Missile Systems
- **Aerodynamics**: Drag modeling based on Mach number ($C_d$ variance) and dynamic pressure.
- **Propulsion**: Configurable thrust curves, specific impulse ($I_{sp}$), and mass depletion.
- **Guidance**: Proportional Navigation (PN) and Velocity Pursuit logic.

### Visualization & Control
- **Interactive GUI**: Built with PyQt6, featuring:
    - Real-time 3D launch vector preview.
    - Parameter inputs for Mass, Thrust, Launch Site (Lat/Lon).
    - Integrated 3D trajectory plotting.
- **Headless Mode**: Run simulations via CLI for batch processing or analysis.

## Installation

1. **Clone the repository:**
   ```bash
   git clone https://github.com/yourusername/missile-guidance.git
   cd missile-guidance
   ```

2. **Create a Virtual Environment (Optional but Recommended):**
   ```bash
   python -m venv venv
   source venv/bin/activate  # On Windows: venv\Scripts\activate
   ```

3. **Install Dependencies:**
   ```bash
   pip install -r requirements.txt
   ```

## Usage

### GUI Dashboard
Launch the interactive dashboard to configure and run simulations visually.
```bash
python src/gui.py
```
- **Left Panel**: Adjust Launch Site, Vector, Missile, and Target parameters.
- **Tabs**: Switch between "Launch Preview" (to see your setup) and "Simulation Visualization" (to see the results).

### Command Line Interface (CLI)
Run the standard simulation scenario script:
```bash
python -m src.main
```
This will generate `trajectory_3d.png` and `flight_data.png` in the project directory.

### Running Tests
Verify the installation and physics models:
```bash
python -m pytest tests/test_basics.py
# or
python tests/manual_test.py
```

## Project Structure

```
missile-guidance/
├── src/
│   ├── dynamics.py      # Physics engine (Equations of Motion)
│   ├── environment.py   # Atmosphere and Gravity models
│   ├── guidance.py      # Guidance laws (PN, Pursuit)
│   ├── gui.py           # PyQt6 Dashboard
│   ├── main.py          # CLI Entry point
│   ├── missile.py       # Missile entity (Aero/Propulsion)
│   ├── simulation.py    # Main Loop & Integrator (RK4)
│   └── utils.py         # Coordinate transforms
├── tests/               # Unit tests
├── requirements.txt     # Dependencies
└── README.md            # Documentation
```

## License

MIT License

## Simulation Results

![3D Proportional Navigation Intercept & Closing Range](docs/plots/guidance_intercept_3d.png)

