"""Single specular reflection on an explicitly selected finite vertical wall."""

import numpy as np


class SpecularIrsWall:
    def __init__(self, config):
        self.center = np.array([config.x_m, config.y_m, config.z_m])
        dimensions = np.array([config.width_m, config.height_m])
        self.reflection = complex(config.reflection_real, config.reflection_imag)
        if (not np.all(np.isfinite([*self.center, *dimensions, config.azimuth_deg]))
                or np.any(dimensions <= 0) or not abs(self.reflection) <= 1):
            raise ValueError("Invalid passive IRS wall geometry or reflection coefficient")

        azimuth = np.deg2rad(config.azimuth_deg)
        self.normal = np.array([np.cos(azimuth), np.sin(azimuth), 0.0])
        self.horizontal = np.array([-self.normal[1], self.normal[0], 0.0])
        self.half_width, self.half_height = dimensions / 2

    def trace(self, port, centers, panel_normal, unobstructed, margin):
        """Return valid cell indices, total wall-leg lengths and IRS projection cosines."""
        port_height = (port - self.center) @ self.normal
        if port_height <= margin or self.reflection == 0:
            return np.empty(0, dtype=int), np.empty(0), np.empty(0)

        cell_height = (centers - self.center) @ self.normal
        indices = np.flatnonzero(cell_height > margin)
        centers = centers[indices]
        image = port - 2 * port_height * self.normal
        direction = image - centers
        points = centers + direction * (cell_height[indices] /
                                         (cell_height[indices] + port_height))[:, None]
        relative = points - self.center
        from_cell = points - centers
        projection = from_cell @ panel_normal
        inside = ((np.abs(relative @ self.horizontal) <= self.half_width)
                  & (np.abs(relative[:, 2]) <= self.half_height)
                  & (projection > 0))
        indices, points, centers, projection = (value[inside] for value in
                                                (indices, points, centers, projection))
        if not len(indices):
            return indices, np.empty(0), np.empty(0)

        # Test that the declared reflective plane is backed by scene geometry.
        # The crossing probe is independent of the two open propagation segments.
        probe = 8 * margin * self.normal
        present = ~unobstructed(points + probe, points - probe)
        clear = present & unobstructed(port, points) & unobstructed(centers, points)
        cell_length = np.linalg.norm(points[clear] - centers[clear], axis=1)
        leg_length = cell_length + np.linalg.norm(points[clear] - port, axis=1)
        return indices[clear], leg_length, projection[clear] / cell_length
