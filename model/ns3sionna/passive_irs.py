"""Scalar, one-sided aperture reference model for a static passive IRS."""

import numpy as np


SPEED_OF_LIGHT = 299792458.0
MAX_CELLS = 4096
RAY_ENDPOINT_MARGIN_M = 1e-5
CELL_BLOCK_SIZE = 64


class PassiveIrs:
    def __init__(self, config):
        center = np.array([config.x_m, config.y_m, config.z_m])
        angles = np.array([config.azimuth_deg, config.elevation_deg, config.roll_deg])
        pitches = np.array([config.row_pitch_m, config.column_pitch_m])
        phases = np.asarray(config.phase_rad, dtype=np.float64)
        count = config.rows * config.columns
        if not 0 < count <= MAX_CELLS or phases.size != count:
            raise ValueError(f"Passive IRS requires 1–{MAX_CELLS} cells and one phase per cell")
        if not np.all(np.isfinite(np.concatenate((center, angles, pitches, phases)))):
            raise ValueError("Passive IRS coordinates, pitches, angles and phases must be finite")
        if np.any(pitches <= 0) or not 0 <= config.reflection_efficiency <= 1:
            raise ValueError("Passive IRS needs positive pitches and reflection efficiency in [0,1]")

        azimuth, elevation, roll = np.deg2rad(angles)
        ca, ce, cr = np.cos([azimuth, elevation, roll])
        sa, se, sr = np.sin([azimuth, elevation, roll])
        yaw = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
        pitch = np.array([[ce, 0, -se], [0, 1, 0], [se, 0, ce]])
        roll_matrix = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        rotation = yaw @ pitch @ roll_matrix

        heights = (np.arange(config.rows) - (config.rows - 1) / 2) * pitches[0]
        widths = (np.arange(config.columns) - (config.columns - 1) / 2) * pitches[1]
        local = np.column_stack((np.zeros(count), np.tile(widths, config.rows),
                                 np.repeat(heights, config.columns)))
        self.centers = center + local @ rotation.T
        self.normal = rotation[:, 0]
        self.cell_area = config.row_pitch_m * config.column_pitch_m
        if not np.all(np.isfinite(self.centers)) or not np.isfinite(self.cell_area):
            raise ValueError("Passive IRS aperture geometry exceeds the numerical range")
        self.field_efficiency = np.sqrt(config.reflection_efficiency)
        self.set_phase_profile(phases)

    def set_phase_profile(self, phases):
        if len(phases) != len(self.centers):
            raise ValueError("Passive IRS requires one phase per cell")
        phases = np.asarray(phases, dtype=np.float64)
        if not np.all(np.isfinite(phases)):
            raise ValueError("Passive IRS phases must be finite")
        self.phases = phases.copy()
        self.reflection = self.field_efficiency * np.exp(1j * phases)

    def focus_phases(self, transmitter, target, carrier_hz, offset_rad=0):
        """Compensate the two-leg carrier phase at a point in the front half-space."""
        tx, rx = np.asarray(transmitter, dtype=np.float64), np.asarray(target, dtype=np.float64)
        if not (np.all(np.isfinite(tx)) and np.all(np.isfinite(rx)) and np.isfinite(offset_rad)):
            raise ValueError("Passive IRS focus positions and offset must be finite")
        to_tx, to_rx = tx - self.centers, rx - self.centers
        if np.any(to_tx @ self.normal <= 0) or np.any(to_rx @ self.normal <= 0):
            raise ValueError("Passive IRS focus requires TX and target in front of the panel")
        lengths = np.linalg.norm(to_tx, axis=1) + np.linalg.norm(to_rx, axis=1)
        phase = (2 * np.pi * carrier_hz / SPEED_OF_LIGHT) * lengths
        if not np.all(np.isfinite(phase)):
            raise ValueError("Passive IRS focus distance exceeds the numerical range")
        return np.remainder(np.remainder(phase, 2 * np.pi) + offset_rad % (2 * np.pi), 2 * np.pi)

    def paths(self, tx, rx, unobstructed):
        """Return carrier-independent cell coefficients and absolute delays."""
        tx_factors, tx_delays = self._port_legs([tx], unobstructed)
        rx_factors, rx_delays = self._port_legs([rx], unobstructed)
        coefficients = self.cell_area / (4 * np.pi) * self.reflection * tx_factors[0] * rx_factors[0]
        valid = coefficients != 0
        return coefficients[valid], (tx_delays[0, valid] + rx_delays[0, valid])

    def _port_legs(self, ports, unobstructed):
        """Calculate one field factor and travel time per port and cell."""
        factors = np.zeros((len(ports), len(self.centers)))
        delays = np.full(factors.shape, np.inf)
        radiating = self.reflection != 0
        for port_index, position in enumerate(ports):
            delta = position - self.centers
            distances = np.linalg.norm(delta, axis=1)
            projection = delta @ self.normal
            valid = np.flatnonzero(radiating & (projection > 0) & (distances > 2 * RAY_ENDPOINT_MARGIN_M))
            if valid.size:
                valid = valid[unobstructed(position, self.centers[valid])]
            # Unit-fill aperture with a cosine power pattern on each leg.
            factors[port_index, valid] = np.sqrt(projection[valid] / distances[valid]) / distances[valid]
            delays[port_index, valid] = distances[valid] / SPEED_OF_LIGHT
        return factors, delays

    def combine_channel(self, h_rt, rt_delays, offsets_hz, carrier_hz, tx_ports, rx_ports, unobstructed):
        """Add spherical-wave cell contributions to an [RX, TX, tone] CFR."""
        rt_delays = valid_path_delays(rt_delays)
        tx_factors, tx_delays = self._port_legs(tx_ports, unobstructed)
        rx_factors, rx_delays = self._port_legs(rx_ports, unobstructed)
        surface_first = np.min(tx_delays.min(axis=0) + rx_delays.min(axis=0))
        if not np.isfinite(surface_first):
            return rt_delays, h_rt

        # A single delay origin preserves inter-port phases for spatial processing.
        rt_first = rt_delays.min() if rt_delays.size else surface_first
        first = min(rt_first, surface_first)
        frequencies = np.asarray(offsets_hz, dtype=np.float64) + carrier_hz
        h = np.array(h_rt, dtype=np.complex128, copy=True)
        if rt_first > first:
            h *= np.exp(-2j * np.pi * frequencies * (rt_first - first))
        cell_response = self.cell_area / (4 * np.pi) * self.reflection
        for rx_index, rx_factor in enumerate(rx_factors):
            for tx_index, tx_factor in enumerate(tx_factors):
                coefficients = cell_response * rx_factor * tx_factor
                valid = coefficients != 0
                delays = rx_delays[rx_index, valid] + tx_delays[tx_index, valid]
                add_cell_cfr(h[rx_index, tx_index], frequencies, coefficients[valid], delays - first)
        return np.array([first]), h


def visible_cells(scene, endpoint, centers):
    """Test open line segments against Mitsuba scene geometry in one batch."""
    import mitsuba as mi

    delta = centers - endpoint
    distances = np.linalg.norm(delta, axis=1)
    directions = delta / distances[:, None]
    origins = endpoint + RAY_ENDPOINT_MARGIN_M * directions
    ray = mi.Ray3f(mi.Point3f(*origins.T), mi.Vector3f(*directions.T))
    ray.maxt = mi.Float(distances - 2 * RAY_ENDPOINT_MARGIN_M)
    return ~np.asarray(scene.ray_test(ray), dtype=bool).reshape(-1)


def valid_path_delays(delays):
    delays = np.asarray(delays).reshape(-1)
    return delays[np.isfinite(delays) & (delays >= 0)]


def add_cell_cfr(h, frequencies, coefficients, relative_delays):
    for start in range(0, relative_delays.size, CELL_BLOCK_SIZE):
        cells = slice(start, start + CELL_BLOCK_SIZE)
        phase = -2j * np.pi * relative_delays[cells, None] * frequencies
        h += np.sum(coefficients[cells, None] * np.exp(phase), axis=0)


def combine_siso_channel(h_rt, rt_delays, offsets_hz, carrier_hz, coefficients, delays):
    """Combine the first-arrival-aligned RT CFR and the IRS at a common time origin."""
    rt_delays = valid_path_delays(rt_delays)
    all_delays = np.concatenate((rt_delays, delays))
    if not delays.size:
        return all_delays, h_rt

    h = np.array(h_rt, dtype=np.complex128, copy=True)
    frequencies = np.asarray(offsets_hz, dtype=np.float64) + carrier_hz
    first = all_delays.min()
    # Sionna normalizes delays before applying the carrier phase in Paths.cir().
    if rt_delays.size:
        h *= np.exp(-2j * np.pi * frequencies * (rt_delays.min() - first))
    add_cell_cfr(h, frequencies, coefficients, delays - first)
    return all_delays, h
