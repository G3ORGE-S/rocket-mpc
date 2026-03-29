
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
import os


def ABS(a):
    if (a < 0):
        return -a
    else:
        return a


def f1(s1, s2):
  return s2

def f2(s1, s2,Ft,Cd):
  return (1/m)*(Ft - 0.5*rho*Cd*A*s2**2 - m*g)


# RK4 step
def rk4(s1,s2,Ft,Cd,dt): 
    k1_1 = f1(s1, s2)
    k1_2 = f2(s1, s2,Ft,Cd)

    k2_1 = f1(s1 + 0.5*dt*k1_1, s2 + 0.5*dt*k1_2)
    k2_2 = f2(s1 + 0.5*dt*k1_1, s2 + 0.5*dt*k1_2,Ft,Cd)

    k3_1 = f1(s1 + 0.5*dt*k2_1, s2 + 0.5*dt*k2_2)
    k3_2 = f2(s1 + 0.5*dt*k2_1, s2 + 0.5*dt*k2_2,Ft,Cd)

    k4_1 = f1(s1 + dt*k3_1, s2 + dt*k3_2)
    k4_2 = f2(s1 + dt*k3_1, s2 + dt*k3_2,Ft,Cd)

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

# drag function
def GetCd(u):
  # linear relationship between Cd and control input for now
  min_Cd = Cd_unc
  max_Cd = 1.5 
  Cd = (max_Cd - min_Cd)/70.0 * u + min_Cd
  Cd = min(max_Cd,max(min_Cd,Cd))
  return Cd


# mpc optimiser - optimises for 1 variable - should be very fast but not accurate at all 
def OptimiseControlInput(h,v,u_prev): 

    iterations = 30
    objectiveVal = 0.0
    min_objectiveVal = 1000.0
    u_opt = u_prev
    alpha = 0.5
    for i in range(iterations):
        u = (u_max - u_min)/(iterations-1) * i
        # print(f"u try = {u:.2f}")
        apogee = PredictApogee(h,v,u)
        # print(f"Predicted apogee: = {apogee:.2f}")
        # error = href - apogee
        objectiveVal = alpha * (href - apogee)**2  + (1 - alpha) * (u - u_prev) ** 2
        # print(f"Predicted apogee: = {apogee:.2f}, u = {u:.2f}, error = {error:.2f}")
        if (objectiveVal < min_objectiveVal):
            min_objectiveVal = objectiveVal
            u_opt = u
            # print(f"u optimised = {u_opt:.2f}")

    return u_opt


def PredictApogee(h,v,u):

    # this function is intended to only be called during coast phase

    # uses mass after burn

    dt_predict = 0.001
    Cd = GetCd(u)
    # print(f"test cd = {Cd:.2f}")
    while (v > 0):
        # print("hello")
        h,v = rk4(h,v,0,Cd,dt_predict)
        
    return h









# ---- main program ----

# thrust curve
# print(os.getcwd())

# thrust_data = pd.read_csv("/Users/georgesenior/Desktop/rocket-mpc/sim/plot/AeroTech_I200W.csv")
thrust_data = pd.read_csv("AeroTech_I200W.csv")
# print(thrust_data.columns)
# print(thrust_data.head())



# Rocket parameters
A = 3.1415962*(0.084/2)**2
m_initial = 2.5
m_final = 2.0
g = 9.81 # changes slightly with altitude
burn_time = 1.8

# atmospheric parameters
rho = 1

# uncontrolled state
h = 0.0
v = 0.0
t = 0.0
# active state
h_con = 0.0
v_con = 0.0

Cd_unc = 0.5
Cd_con = Cd_unc 




# Storage for plotting
time_history = [0.0]
altitude_history = [0.0]
velocity_history = [0.0]
thrust_history = [0.0]

# control plotting
active_altitude_history = [0.0]
active_velocity_history = [0.0]

control_input_history = [0.0]
predicted_apogee_history = [0.0]
predicted_apogee_con_history = [0.0]

dt = 0.1


# control 
href = 475.0
u = 0.0
u_prev = 0.0
u_max = 70.0
u_min = 0.0

# servo dynamcis - 0.2s/60 degrees
u_dt_max = dt/0.2*60.0

# will need interrupts for a bunch of stuff when doing embedded implementation


# need to add mass changing - IMPORTANT
# need to add density curve
# CFD lookup

# need to tidy up initial launch stuff - thrust

while (1) :

    if (v < 0.0 and h > 100.0):
        break

    if (t < burn_time) :
        # find thrust
        thrust_force = FindThrust(t)   
        m = (m_initial - m_final)/burn_time*t + m_initial
        # h_control = h
        # v_control = v
    else :
        thrust_force = 0

    h,v = rk4(h,v,thrust_force,Cd_unc,dt)
    h_con, v_con = rk4(h_con,v_con,thrust_force,Cd_con,dt)

    if (t < burn_time):
        h = max(h,0)
        v = max(v,0)
        h_con = max(h_con,0)
        v_con = max(v_con,0)
        h_pred = 0.0
        h_pred_con = 0.0
    elif (t > burn_time):
        u = OptimiseControlInput(h_con,v_con,u_prev)
        du = u - u_prev
        du = max(-u_dt_max*dt, min(u_dt_max*dt, du))
        u = u_prev + du
        u_prev = u

        Cd_con = GetCd(u)
        h_pred = PredictApogee(h,v,0)
        h_pred_con = PredictApogee(h_con,v_con,u)

        # print(f"Predicted apogee = {h_pred:.2f}")



    # Store data
    time_history.append(t)
    altitude_history.append(h)
    velocity_history.append(v)
    thrust_history.append(thrust_force)

    #control data
    active_altitude_history.append(h_con)
    active_velocity_history.append(v_con)
    control_input_history.append(u)

    predicted_apogee_history.append(h_pred)
    predicted_apogee_con_history.append(h_pred_con)

    print(f"t = {t:.2f}, thrust = {thrust_force:.2f}, h = {h:.2f}, v = {v:.2f}, h_con = {h_con:.2f}, v_con = {v_con:.2f}, Control input = {u:.2f}")
    t += dt



# Create plots
fig, axes = plt.subplots(2, 2, figsize=(12, 10))

# Plot 1: Height over time
axes[0, 0].plot(time_history, altitude_history, 'b-', linewidth=2, label='Altitude')
axes[0, 0].axhline(y=href, color='r', linestyle='--', linewidth=1.5, label=f'Reference h={href}')
axes[0, 0].plot(time_history, active_altitude_history, 'm-', linewidth=2, label='Active Altitude')
axes[0, 0].plot(time_history, predicted_apogee_history, 'g-', linewidth=2, label='Predicted Altitude')
axes[0, 0].plot(time_history, predicted_apogee_con_history, 'r-', linewidth=2, label='Predicted Altitude active')

axes[0, 0].set_xlabel('Time (s)')
axes[0, 0].set_ylabel('Altitude (m)')
axes[0, 0].set_title('Altitude vs Time')
axes[0, 0].grid(True, alpha=0.3)
axes[0, 0].legend()

axes[0, 1].plot(time_history, velocity_history, 'r-', linewidth=2, label='Velocity')
axes[0, 1].plot(time_history, active_velocity_history, 'm-', linewidth=2, label='Active Velocity')

axes[0, 1].set_xlabel('Time (s)')
axes[0, 1].set_ylabel('Velocity (m/s)')
axes[0, 1].set_title('Velocity vs Time')
axes[0, 1].grid(True, alpha=0.3)
axes[0, 1].legend()

# plotting control input
axes[1, 0].plot(time_history, control_input_history, 'c-', linewidth=2, label='Control input')
axes[1, 0].axhline(y=u_max, color='r', linestyle='--', linewidth=1.5, label=f'Reference h={u_max}')
axes[1, 0].axhline(y=u_min, color='r', linestyle='--', linewidth=1.5, label=f'Reference h={u_min}')

axes[1, 0].set_xlabel('Time (s)')
axes[1, 0].set_ylabel('Control input (degrees)')
axes[1, 0].set_title('Control input vs Time')
axes[1, 0].grid(True, alpha=0.3)
axes[1, 0].legend()

plt.tight_layout()
plt.savefig('trajectory_plots.png', dpi=300, bbox_inches='tight')
print("\nPlots saved to trajectory_plots.png")
plt.show()