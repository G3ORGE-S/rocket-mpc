import casadi as ca
import numpy as np

# --- problem: find x that minimises (x - 3)^2
# obvious answer: x = 3

x = ca.SX.sym('x')
cost = (x - 3)**2

# package as NLP
nlp = {
    'x': x,      # decision variable
    'f': cost,   # objective to minimise
}

# create solver — 'ipopt' is the algorithm
opts = {'ipopt.print_level': 0, 'print_time': False}
solver = ca.nlpsol('solver', 'ipopt', nlp, opts)

# solve — x0 is the initial guess
result = solver(x0=0.0, lbx=-100.0, ubx=100.0)

print(f"optimal x: {float(result['x']):.6f}")   # should be 3.000000
print(f"cost:      {float(result['f']):.6f}")   # should be 0.000000