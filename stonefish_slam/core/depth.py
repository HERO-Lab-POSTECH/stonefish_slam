"""Sensor conversions of the dead-reckoning node: pressure to depth, DVL frame to body.

Pure numpy, no ROS imports, so it loads under the test fixture without
rclpy/gtsam contamination (mirrors the kalman_filter.py extraction pattern).
"""
import numpy as np

# Hydrostatic constants (seawater).
P_ATM_PA = 101325.0      # standard atmospheric pressure, Pascals
RHO_SEAWATER = 1025.0    # seawater density, kg/m^3
G = 9.80665              # standard gravity, m/s^2


def pressure_to_depth(fluid_pressure: float) -> float:
    """Convert an absolute fluid pressure to depth.

    ``sensor_msgs/FluidPressure.fluid_pressure`` is absolute pressure in
    Pascals. Hydrostatics give ``P = P_atm + rho*g*h``, so
    ``h = (P - P_atm) / (rho*g)``.

    Frame convention: NED (z-down), so a deeper measurement returns a larger
    POSITIVE depth; an above-atmospheric reading near the surface returns a
    small negative value (not clamped — honest sensor data).

    Args:
        fluid_pressure (float): absolute pressure in Pascals.

    Returns:
        float: depth in metres, positive downward (NED).
    """
    return (fluid_pressure - P_ATM_PA) / (RHO_SEAWATER * G)


def dvl_body_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation body <- DVL sensor frame from the mounting angles (rad).

    R = Rz(yaw) Ry(pitch) Rx(roll), the order the Stonefish scenario parser composes a
    sensor's <origin rpy> in (ScenarioParser.cpp, see test_sonar_tilt_matches_sim_scenario.py).
    A DVL reports velocity in its own frame, so body velocity = R @ v_dvl.
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx
