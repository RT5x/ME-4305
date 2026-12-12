
# ME 4305 Term Project
# Discrete Disturbance Observer
# observer.py

from ulab import numpy as np


class Observer:

    def __init__(self):

        # Observer state matrix (3x3)
        self.Ao = np.array([
    [0.78812762774531098, -1.5587797347057724, 0.008898639634696939],
    [0.008898639634696939, 0.68245772436277163, 4.6257135342728616e-05],
    [0, -68.411442294808154, 1],
])
        self.Bo = np.array([
    [0.79452139595508364, 1.5587797347057724],
    [0.0041301013698864832, 0.31754227563722837],
    [0, 68.411442294808154],
])

        # Initialize observer states
        # [angular velocity, angular position, disturbance]
        self.x_hat = np.array([
            [0.0],
            [0.0],
            [0.0]
        ])

    def get_velocity(self):

        # Step 1: Extract estimated angular velocity
        omega_hat = self.x_hat[0, 0]

        return float(omega_hat)

    def update(self, voltage, theta):

        # Step 8: Construct known-information vector
        # voltage = applied motor voltage [V]
        # theta = measured encoder position [rad]
        w = np.array([
            [voltage],
            [theta]
        ])

        # Step 9: Calculate next observer state
        self.x_hat = (np.dot(self.Ao, self.x_hat)
                      + np.dot(self.Bo, w))

    def reset(self):

        # Reset observer states to zero
        self.x_hat = np.array([
            [0.0],
            [0.0],
            [0.0]
        ])
