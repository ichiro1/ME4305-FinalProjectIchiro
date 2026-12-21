
from closedloop import DiscretePI

# Baseline controller parameters
KP = 0.5
KI_D = 0.020
VMAX = 7.2
VMIN = -7.2

controller = DiscretePI()

def check(name, actual, expected):
    assert abs(actual - expected) < 1e-5, (
        name + " failed: " + str(actual)
        + " != " + str(expected)
    )
    print("PASS:", name)


# TEST 1: Unsaturated integration
controller.reset()

u = controller.update(
    2.0, 0.0, KP, KI_D, VMAX, VMIN
)

check("Unsaturated voltage", u, 1.0)
check("Integral accumulates", controller.get_integral(), 2.0)

u = controller.update(
    2.0, 0.0, KP, KI_D, VMAX, VMIN
)

check("Next voltage uses integral", u, 1.04)
check("Integral accumulates again", controller.get_integral(), 4.0)


# TEST 2: Upper saturation holds integral
controller.reset()

u = controller.update(
    20.0, 0.0, KP, KI_D, VMAX, VMIN
)

check("Upper saturation", u, 7.2)
check("Upper integral held", controller.get_integral(), 0.0)


# TEST 3: Lower saturation holds integral
controller.reset()

u = controller.update(
    -20.0, 0.0, KP, KI_D, VMAX, VMIN
)

check("Lower saturation", u, -7.2)
check("Lower integral held", controller.get_integral(), 0.0)


# TEST 4: Reversed error unwinds upper saturation
controller.reset()

# Artificially establish a saturated integral state
controller._I_k = 500.0

u = controller.update(
    0.0, 2.0, KP, KI_D, VMAX, VMIN
)

check("Upper saturation while unwinding", u, 7.2)
check("Upper integral unwinds", controller.get_integral(), 498.0)


# TEST 5: Reversed error unwinds lower saturation
controller.reset()

controller._I_k = -500.0

u = controller.update(
    2.0, 0.0, KP, KI_D, VMAX, VMIN
)

check("Lower saturation while unwinding", u, -7.2)
check("Lower integral unwinds", controller.get_integral(), -498.0)


# TEST 6: Reset clears state
controller.reset()

check("Integral reset", controller.get_integral(), 0.0)
check("Residual reset", controller.get_residual(), 0.0)

print("All numerical PI checks passed.")
