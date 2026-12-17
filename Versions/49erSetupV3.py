import math
import numpy as np
import matplotlib.pyplot as plt

pKp1 = 283.7 # Tire Spring Rate Coefficients
pKp2 = 22.4
pKp3 = -13.73
g = 32.2 

Wlf = 112.6
Wrf = 113.5
Wlr = 124.4
Wrr = 126.4
Wusf = 42.20
Wusr = 49.02

Wf   = Wlf + Wrf
Wr   = Wlr + Wrr
Wtot = Wf + Wr
Wsf = Wf - Wusf
Wsr = Wr - Wusr
Ws = Wsf + Wsr
m = Wtot / g

Ipitch = 167.3
Iroll = 108
Iyaw = 227.4

k = math.sqrt(Iyaw / (Wtot/32.2))

rw_lf = (-0.0015 * Wlf + 7.9244) / 12
rw_rf = (-0.0015 * Wrf + 7.9244) / 12
rw_lr = (-0.0015 * Wlr + 7.9244) / 12
rw_rr = (-0.0015 * Wrr + 7.9244) / 12

tf = 48
tr = 47 
l = 60.5

camber_f_s = -1.5
camber_r_s = -0.625

toe_lf_s = 0
toe_rf_s = 0

rhf = 3.45
rhr = 3.9
rcf = 1.428 * rhf - 3.58151
rcr = 1.354 * rhr - 2.532

pcx = 28.224
pcz = 0.834

h_tot = 10.896 # Total CG Height, in
h_us = 7.92 # Unsprung CG Height, in
h_sp = (Wtot / Ws * h_tot ) - (Wusf/Ws * (rw_lf + rw_rf)/2) - ( Wusr/Ws * (rw_lr + rw_rr)/2) # Sprung Mass CG Height, in

b = (Wr / Wtot) * l # CG Distance to Front Axle 
c = (Wf / Wtot) * l # CG Distance to Rear Axle

h_ra = h_tot - ((((rcr - rcf) / l) * b) + rcf) # Static CG Height to Roll Axis, in

k_springf = 300 # Front Spring Rate, lb/in
ir_f = 0.898 # Static Front IR
k_arbf = 0 # ARB Stiffness, ft-lb/deg
ir_arbf = 0.146 # Static Front ARB Motion Ratio (deg Bar Twist / deg Body Roll)
pressure_f = 12 # Front Tire Pressure, psi
k_tiref = (pKp1 + pKp2*pressure_f) + (pKp3*camber_f_s) # Tire Spring Rate, lb/in

k_springr = 400 # Rear Spring Rate, lb/in
ir_r = 0.71 # Static Rear IR
k_arbr = 0 # ARB Stiffness, ft-lb/deg
ir_arbr = 0.186 # Static Rear ARB Motion Ratio (deg Bar Twist / deg Body Roll)
pressure_r = 12 # Rear Tire Pressure, psi
k_tirer = (pKp1 + pKp2*pressure_r) + (pKp3*camber_r_s) # Tire Spring Rate, lb/in

k_ridef = (1/(k_springf*ir_f**2) + 1/k_tiref)**-1
k_rollf = (tf**2 * k_ridef / (2*12)) * (2*math.pi / 360)

k_rider = (1/(k_springr*ir_r**2) + 1/k_tirer)**-1
k_rollr = (tr**2 * k_rider / (2*12)) * (2*math.pi / 360)

roll_dist = k_rollf / (k_rollf + k_rollr) * 100

k_rolltot = k_rollf + k_rollr
k_roll_dist = k_rollf / (k_rolltot)
k_pitch = ((pcx**2 * 2 * k_ridef) + (l-pcx)**2 * (2 * k_rider)) * (2*math.pi / 360) / 12

RG = Ws * h_ra / ((k_rolltot * 12) - (Ws * h_ra * (2*math.pi)/360)) # Roll Gradient, deg/g
PG = 1/12 * Ws * (h_tot - pcz) / k_pitch # Pitch Gradient, deg/g

# Cornering Stiffness Calculations
pKy1 = -1.121
pKy2 = 2.045
pKy3 = 2.491
pKy4 = 1.244
pKy5 = 1.049
pPy1 = 1
pPy2 = 1
Fz0 = 150

Fz = [Wlf, Wrf, Wlr, Wrr]
camber = [camber_f_s, camber_f_s, camber_r_s, camber_r_s]
p = [pressure_f, pressure_f, pressure_r, pressure_r]
Cs = [0, 0, 0, 0]

for i in range(4):
    Fz_i = Fz[i]
    gamma_i = np.sin((2 * np.pi/360) * camber[i])
    dpi_i = p[i]

    Kya = pKy1 * Fz0 * (1 + pPy1 * dpi_i) * (1 - pKy3 * gamma_i) * math.sin( pKy4 * math.atan( (Fz_i / Fz0) / ((pKy2 + pKy5 * gamma_i**2) * (1 + pPy2 * dpi_i)) ) )
    Cs[i] = Kya

Csf = Cs[0] + Cs[1]
Csr = Cs[2] + Cs[3]

# Stability and Control Calculations
V = np.linspace(1, 60, 99) 
V_mph = V * 3600 / 5280

Yb = Csf + Csr # Total Cornering Stiffness, lb/deg
Yr = 1/(V*12) * (b*Csf - c*Csr) 
Yo = -Csf

Nb = (b*Csf - c*Csr)
Nr = 1/(V*12) * (b**2 * Csf + c**2 * Csr)
No = -b*Csf

NSP = Csr / (Csf + Csr)
SM = NSP - b/l
C0 = ((1 / Wtot) * (Csf * Csr) / (Csf + Csr)) * 360 / (2*math.pi)
K = -SM / (C0 * l/12 * g)

vel_yaw = (V / (l/12)) / (1 + K * V**2)

#Transient Handling
Cornering_Factor = ((Csf + Csr)*360/(2*math.pi)) / (Wtot/g)**2
Weight_Factor = (l/12)**2 / k**2
Stability_Factor = (1 + K*V**2) / V**2
wn= np.sqrt(abs(Cornering_Factor * Weight_Factor * Stability_Factor)) * 1/ (2*np.pi)

t = np.linspace(1, 2, 100) 

tau = -m * V / Yb

# Frequency and Damping Calculations
ratio = 0.8 # Damping Ratio 

# Heave
freq_f_heave = 1 / (2 * math.pi) * math.sqrt(12 * 2*k_ridef / (Wsf/g))
freq_r_heave = 1 / (2 * math.pi) * math.sqrt(12 * 2*k_rider / (Wsr/g))

Ccrit_f_heave = 2*math.sqrt(2 * k_ridef*12 * Wsf/g) / 12
Ccrit_r_heave = 2*math.sqrt(2 * k_rider*12 * Wsr/g) / 12

Cf = ratio * Ccrit_f_heave
Cr = ratio * Ccrit_r_heave

Cfi = Cf / (ir_f**2)
Cri = Cr / (ir_r**2)

wd_f = freq_f_heave * np.sqrt(1 - ratio)
wd_r = freq_r_heave * np.sqrt(1 - ratio)

# Pitch 
Rc_Pc = math.sqrt((b-pcx)**2 + (h_tot-pcz)**2)
IPc = Ipitch*144 + (Wtot/g * Rc_Pc**2)
freq_pitch = 1 / (2 * math.pi) * math.sqrt(k_pitch / IPc)

Ccrit_pitch = 2*math.sqrt(k_pitch * 180/math.pi * IPc/144) * (2*math.pi/360)
Cpitch = ((pcx/12)**2 * (2*Cf) + ((l-pcx)/12)**2 * (2*Cr)) * (2*math.pi/360)
ratio_pitch = Cpitch / Ccrit_pitch

# Roll
IRc = Iroll*144 + (Wtot/g * h_ra**2)
freq_roll = 1 / (2 * math.pi) * math.sqrt(k_rolltot / IRc)

Ccrit_roll = 2*math.sqrt(k_rolltot * 180/math.pi * IRc/144) * (2*math.pi/360)
Croll_f = (((tf/12)**2 * Cf**2) / (2 * Cf)) * (2*math.pi/360)
Croll_r = ((tr/12)**2 * Cr**2) / (2 * Cr) * (2*math.pi/360)
Croll_tot = Croll_f + Croll_r
ratio_roll = Croll_tot / Ccrit_roll
roll_dist_damped = Croll_f / (Croll_f + Croll_r) * 100

# Damper Click Calculations LSC & R
import numpy as np
import matplotlib.pyplot as plt

VELOCITY = 3.0  # in/s
TOLERANCE = 10.0  # allowable +/- on damping coefficient

def force_for_click(click):
    coeffs = [-2.63e-5, 5.66e-3, -0.408, 15.4 - click]
    roots = np.roots(coeffs)

    # Keep real roots
    real_roots = [r.real for r in roots if abs(r.imag) < 1e-8]

    if not real_roots:
        return None, "No real root"

    # Choose physically meaningful root
    root = max(real_roots)

    # Enforce physics
    if root < 0:
        return 0.0, "Minimal or 0"
    elif root < 25 or root > 130:
        return root, "Extrapolated outside tested force range(25-130)"
    else:
        return root, "Valid"

# Build table
clicks = np.arange(0, 28)
forces = []
damping = []


for c in clicks:
    f, note = force_for_click(c)

    if f is None:
        forces.append(np.nan)
        damping.append(np.nan)
        f_str = "   N/A"
        c_str = "   N/A"
    else:
        forces.append(f)
        c_val = f / VELOCITY
        damping.append(c_val)
        f_str = f"{f:8.3f}"
        c_str = f"{c_val:10.3f}"


# Filter valid data
valid_clicks = [c for c, f in zip(clicks, forces) if not np.isnan(f)]
valid_forces = [f for f in forces if not np.isnan(f)]
valid_damping = [d for d in damping if not np.isnan(d)]

# Front LSC & R clicks from fully closed 
def solve_click_for_damping_front(target_damping_front, tolerance=TOLERANCE):
    matches = []
    for c, d in zip(clicks, damping):
        if not np.isnan(d):
            error = abs(d - target_damping_front)
            if error <= tolerance:
                matches.append((c, d, error))
    if not matches:
        return None
    matches.sort(key=lambda x: x[2])
    return matches

# Rear LSC & R clicks from fully closed 
def solve_click_for_damping_rear(target_damping_rear, tolerance=TOLERANCE):
    matches = []
    for c, d in zip(clicks, damping):
        if not np.isnan(d):
            error = abs(d - target_damping_rear)
            if error <= tolerance:
                matches.append((c, d, error))
    if not matches:
        return None
    matches.sort(key=lambda x: x[2])
    return matches

target_damping_front = Cfi  
matches_front = solve_click_for_damping_front(target_damping_front)

target_damping_rear = Cri 
matches_rear = solve_click_for_damping_rear(target_damping_rear)



# Outputs 
print("Ben is a stinky troglodyte who loves dick in his ass")
print(f"Roll Gradient: {RG:.3f} deg/g")
print(f"Pitch Gradient: {PG:.3f} deg/g")
print()
print(f"Neutral Steer Point: {NSP:.3f}")
print("Static Margin: {:.4f}".format(SM))
print("Weight Factor: {:.3f}".format(Weight_Factor))
print(f"Cornering Factor: {Cornering_Factor:.3f}")
print()
print("Front Ride Frequency: {:.3f} Hz".format(wd_f))
print("Rear Ride Frequency: {:.3f} Hz".format(wd_r))
print(f"Required Front Damping Coefficent for {ratio: .1f} of Critcal: {Cfi: .2f} ")
print(f"Required Rear Damping Coefficent for {ratio: .1f} of Critcal: {Cri: .2f} ")
if matches_front is None:
    print(f"Front LSC & R clicks out from fully closed: not possible with damper config" f" - Reference damping coefficient: {target_damping_front:.3f} lbf*s/in")
else:
    best_click, best_damping, best_error = matches_front[0]
    print(f"Front LSC & R clicks out from fully closed: {best_click}" f"  -   Reference damping coefficient: {target_damping_front:.3f} lbf*s/in")

if matches_rear is None:
    print(f"Rear LSC & R clicks out from fully closed: not possible with damper config" f" - Reference damping coefficient: {target_damping_rear:.3f} lbf*s/in")
else:
    best_click, best_damping, best_error = matches_rear[0]
    print(f"Rear LSC & R clicks out from fully closed: {best_click}  -   Reference damping coefficient: {target_damping_rear:.3f} lbf*s/in")
print(f"total roll stiffness: {k_rolltot:.3f} ft-lb/deg")
print(f"Roll Stiffness Distribution: {k_roll_dist:.3f} %")


plt.figure(6)
plt.plot(V_mph, wn)
plt.xlabel("Speed (mph)")
plt.ylabel("Response Frequency (Hz)")

plt.figure(8)
plt.plot(V_mph, vel_yaw)
plt.xlabel("Speed (mph)")
plt.ylabel("Yaw Velocity Norm (deg/s / deg)")
