from ulab import numpy as np

Ao = np.array([
    [0.81873075307798182, -40.113281815738723, 0.018126924692201819],
    [0.018126924692201816, -0.62770739516848284, 0.00018730753077981859],
    [0, -699.01537285849872, 1],
])

Bo = np.array([
    [1.0545817304666043, 40.113281815738723],
    [0.010897110419628184, 1.6277073951684828],
    [0, 699.01537285849872],
])

class Observer():

    def __init__(self, Ao, Bo):

        # Observer Matrices Ao and Bo
        self._Ao = Ao
        self._Bo = Bo

        # Empty state space matrix
        self._x_hat = np.array([0.0, 0.0, 0.0])
        # Velocity [rad/s], Position [rad], Disturbance [rad/s^2]

        # Empty input matrix
        self._u = np.array([0.0, 0.0])
        # Voltage [V], Position [rad]

        # Empty next state matrix after update
        self._x_next = np.array([0.0, 0.0, 0.0])

    def reset(self, position = 0):

        # Establishing reset/initial conditions with each new run
        self._x_hat[0] = 0
        self._x_hat[1] = position
        self._x_hat[2] = 0


        for i in range(3):

            self._x_next[i] = self._x_hat[i]

        # Establishing reset/initial conditions with each new run
        self._u[0] = 0
        self._u[1] = position

    # Getting the updated Velocity, Position, and Disturbance Terms
    def get_velocity(self):

        return self._x_hat[0]

    def get_position(self):

        return self._x_hat[1]

    def get_disturbance(self):

        return self._x_hat[2]

    # Updating them to the desired inputs
    def update(self, voltage, position):

        self._u[0] = voltage
        self._u[1] = position

        # Calculate all next-state values first
        for i in range(3):
            value = 0.0

            for j in range(3):
                value += self._Ao[i, j] * self._x_hat[j]

            for j in range(2):
                value += self._Bo[i, j] * self._u[j]

            self._x_next[i] = value

        # Only now replace the current state
        for i in range(3):
            self._x_hat[i] = self._x_next[i]