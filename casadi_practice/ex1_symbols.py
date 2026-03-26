import casadi as ca

# --- symbols ---
# SX = sparse scalar, the standard type for NLP variables
x = ca.SX.sym('x')
y = ca.SX.sym('y')

# --- expressions ---
# these are NOT numbers — they're symbolic expressions
f = x**2 + 3*x*y + y**2

print("expression:", f)
# prints: (((x^2)+(((3*x)*y)))+(y^2))

# --- differentiation ---
dfdx = ca.jacobian(f, x)
dfdy = ca.jacobian(f, y)
print("df/dx:", dfdx)    # 2x + 3y
print("df/dy:", dfdy)    # 3x + 2y

# --- make it callable ---
# ca.Function wraps a symbolic expression into something you can evaluate
func = ca.Function('func', [x, y], [f, dfdx, dfdy])

# evaluate at x=2, y=3
val, gx, gy = func(2.0, 3.0)
print(f"\nat x=2, y=3:")
print(f"  f    = {float(val):.1f}")   # 4 + 18 + 9 = 31
print(f"  df/dx = {float(gx):.1f}")   # 4 + 9 = 13
print(f"  df/dy = {float(gy):.1f}")   # 6 + 6 = 12