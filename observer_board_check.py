
from ulab import numpy as np

# Paste the full-precision matrices printed by MATLAB here.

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

Co = np.array([
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
])

Do = np.array([
    [0, 0],
    [0, 0],
    [0, 0],
])

# Test values specified in the MATLAB Live Script
x_check = np.array([1.0, 0.2, -0.5])
w_check = np.array([2.0, 0.21])

# Current estimated outputs
y_check = np.dot(Co, x_check) + np.dot(Do, w_check)

# Next estimated state
x_next_check = np.dot(Ao, x_check) + np.dot(Bo, w_check)

print("Current output:")
print(y_check)

print("Next observer state:")
print(x_next_check)
