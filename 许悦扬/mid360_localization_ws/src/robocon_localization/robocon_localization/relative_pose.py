"""Express poses in the first valid MID-360 IMU frame."""

import numpy as np


class RelativePose:
    def __init__(self):
        self.origin = None

    def update(self, position, orientation):
        position = np.asarray(position, dtype=float)
        orientation = np.asarray(orientation, dtype=float)
        if not np.isfinite(position).all() or not np.isfinite(orientation).all():
            return None
        norm = np.linalg.norm(orientation)
        if norm < 1e-8 or not np.isfinite(norm):
            return None
        orientation = orientation / norm
        if self.origin is None:
            self.origin = (position, orientation)
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)

        initial_position, initial_orientation = self.origin
        inverse_vector, inverse_scalar = -initial_orientation[:3], initial_orientation[3]
        delta = position - initial_position
        cross = 2.0 * np.cross(inverse_vector, delta)
        relative_position = delta + inverse_scalar * cross + np.cross(inverse_vector, cross)

        vector, scalar = orientation[:3], orientation[3]
        relative_vector = (inverse_scalar * vector + scalar * inverse_vector
                           + np.cross(inverse_vector, vector))
        relative_scalar = inverse_scalar * scalar - np.dot(inverse_vector, vector)
        return relative_position, (*relative_vector, relative_scalar)
