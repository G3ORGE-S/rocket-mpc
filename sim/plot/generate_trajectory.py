
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
import os


def f1(s1, s2):
    return s2

def f2(s1, s2,Ft):
    return (1/m)*(Ft - 0.5*rho*Cd*A*s2**2 - m*g)


# RK4 step
def rk4(s1,s2,Ft,dt): 
    k1_1 = f1(s1, s2)
    k1_2 = f2(s1, s2,Ft)

    k2_1 = f1(s1 + 0.5*dt*k1_1, s2 + 0.5*dt*k1_2)
    k2_2 = f2(s1 + 0.5*dt*k1_1, s2 + 0.5*dt*k1_2,Ft)

    k3_1 = f1(s1 + 0.5*dt*k2_1, s2 + 0.5*dt*k2_2)
    k3_2 = f2(s1 + 0.5*dt*k2_1, s2 + 0.5*dt*k2_2,Ft)

    k4_1 = f1(s1 + dt*k3_1, s2 + dt*k3_2)
    k4_2 = f2(s1 + dt*k3_1, s2 + dt*k3_2,Ft)

    s1 += (dt/6.0)*(k1_1 + 2*k2_1 + 2*k3_1 + k4_1)
    s2 += (dt/6.0)*(k1_2 + 2*k2_2 + 2*k3_2 + k4_2)

    return s1,s2

# can use csv for finding thrust since it is not run on microcontroller
def FindThrust(time):

    time_data = thrust_data["Time"].to_numpy()
    force_data = thrust_data["Thrust"].to_numpy()

    if (time < time_data[0]) :
        # print("hello")
        # print(force_data[0])
        # print(time_data[0])

        thrust = force_data[0]/time_data[0]*time
    else:
        thrust = np.interp(time, time_data, force_data)

    return thrust


# ---- main program ----

# thrust curve
print(os.getcwd())

# thrust_data = pd.read_csv("/Users/georgesenior/Desktop/rocket-mpc/sim/plot/AeroTech_I200W.csv")
thrust_data = pd.read_csv("AeroTech_I200W.csv")
print(thrust_data.columns)
print(thrust_data.head())

h = 0
v = 0
t = 0

A = 3.1415962*(0.084/2)**2
rho = 1
Cd = 1 # replace with look up
m = 2
g = 9.81 # changes slightly with altitude

burn_time = 1.8

# Storage for plotting
time_history = [0.0]
altitude_history = [0.0]
velocity_history = [0.0]
thrust_history = [0.0]

dt = 0.2
# will need interupts for a bunch of stuff


# need to add mass changing - IMPORTANT
# need to add density curve
# CFD lookup

while (1) :

    if (v < 0 and h > 100):
        break


    if (t < burn_time) :
        # find thrust
        thrust_force = FindThrust(t)
        

    else :
        thrust_force = 0


    print(f"thrust = {thrust_force:.2f}")
    h,v = rk4(h,v,thrust_force,dt)
    if (t < burn_time):
        h = max(h,0)
        v = max(v,0)

    # Store data
    time_history.append(t)
    altitude_history.append(h)
    velocity_history.append(v)
    thrust_history.append(thrust_force)

    print(f"t = {t:.2f}, h = {h:.2f}, v = {v:.2f}, thrust = {thrust_force:.2f}")
    t += dt


# Create plots
fig, axes = plt.subplots(2, 2, figsize=(12, 10))

# Plot 1: Height over time
axes[0, 0].plot(time_history, altitude_history, 'b-', linewidth=2, label='Altitude')
# axes[0, 0].axhline(y=href, color='r', linestyle='--', linewidth=1.5, label=f'Reference h={href}')
axes[0, 0].set_xlabel('Time (s)')
axes[0, 0].set_ylabel('Altitude (m)')
axes[0, 0].set_title('Altitude vs Time')
axes[0, 0].grid(True, alpha=0.3)
axes[0, 0].legend()

axes[0, 1].plot(time_history, velocity_history, 'r-', linewidth=2, label='Velocity')
axes[0, 1].set_xlabel('Time (s)')
axes[0, 1].set_ylabel('Velocity (m/s)')
axes[0, 1].set_title('Velocity vs Time')
axes[0, 1].grid(True, alpha=0.3)
axes[0, 1].legend()

plt.tight_layout()
plt.savefig('trajectory_plots.png', dpi=300, bbox_inches='tight')
print("\nPlots saved to trajectory_plots.png")
plt.show()