# 49erSetup ~ Vehicle setup script for 49er's Racing FSAE Car
import math
import numpy as np


#implement coner weight calaculations
#-----------
# Inputs

#Front

k_springf = 200          #lbf/in
#k_arbf = 195 * (12*(180/math.pi))            #(lbf/in) was 2 i also converted to (lbf*ft)/deg
tire_pressuref = 10      #PSI

#Rear

k_springr = 200          #lbf/in
#k_arbr = 207 * (12*(180/math.pi))               #(lbf/in) was 2 i also converted to (lbf*ft)/deg
tire_pressurer = 10      #PSI
#-----------------------


#----------------------------------
# Front tire spring rate
def k_tire_find(tire_pressuref):
    if tire_pressuref <= 10:
        return 675
    elif tire_pressuref <= 12:
        return 750
    elif tire_pressuref <= 14:
        return 775

k_tiref =k_tire_find(tire_pressuref)
#----------------------------------------------


#----------------------------------
# Rear Tire Spring Rate
def k_tire_find(tire_pressurer):
    if tire_pressurer <= 10:
        return 675
    elif tire_pressurer <= 12:
        return 750
    elif tire_pressurer <= 14:
        return 775

k_tirer =k_tire_find(tire_pressurer)
#--------------------------------------------

#-----------------------
# Overall Parameters
w_tot = 502 #lbf
cg_height = 10.957  #inches
A = 30.612  #cg to front axle
B = 29.888   #cg to rear axle
pcx = 42.37 #pitch center to front axle
pcz = 1.376   #pitch center height
ADf = 18.6    # anti-dive
ALr = 19.2 # anti-lift
L = 60.5    #wheelbase
Twf = 48 # track width front
Twr = 47 # track width rear
ws_rf = 102
ws_rr = 105
#------------------------

# ARB Paramters------------------------------------------------------------
import math
Rad_to_Deg = 57.3



#----------------------------------------------
# Tires and Geo
Front_Track_Width = 48 # inches
Rear_Track_Width = 47 # inches
Front_Tire_Spring_Rate = 615.52 # lbf/in
Rear_Tire_Spring_Rate = 687.5 # lbf/in
#----------------------------------------------
# ARB Inputs

Bar_Shear_Modulus = 11603019   # 4130 Steel Shear Modulus in psi

# Droplink Positions (P1 Stiffest)

#Front
F_P1 = 4.3
F_P2 = 4.65
F_P3 = 5 
#Rear
R_P1 = 2.1
R_P2 = 2.7
R_P3 = 3.3


# Front Bar Inputs
FrontBar_Outer_Diameter = 0.5 # inches
FrontBar_Wall_Thickness = 0.035 # inches
FrontBar_Inner_Diameter = FrontBar_Outer_Diameter - (2 * FrontBar_Wall_Thickness) # inches
FrontBar_Length = 20.25 # inches
F_P1_Max_Twist_Angle = 6.84 # degrees
F_P1_Max_Linear_Displacement = 0.5 # inches
F_P2_Max_Twist_Angle = 6.6 # degrees
F_P2_Max_Linear_Displacement = 0.52 # inches
F_P3_Max_Twist_Angle = 6.33 # degrees
F_P3_Max_Linear_Displacement = 0.54 # inches
J_front = math.pi/32 * (FrontBar_Outer_Diameter**4 - FrontBar_Inner_Diameter**4)  # Calculate the moment of inertia of the front bar


# Rear Bar Inputs
RearBar_Outer_Diameter = 0.5 # inches
RearBar_Wall_Thickness = 0.035 # inches
RearBar_Inner_Diameter = RearBar_Outer_Diameter - (2 * RearBar_Wall_Thickness) # inches
RearBar_Length = 20 # inches
R_P1_Max_Twist_Angle = 11.4 # degrees
R_P1_Max_Linear_Displacement = 0.42 # inches
R_P2_Max_Twist_Angle = 9.5 # degrees
R_P2_Max_Linear_Displacement = 0.45 # inches
R_P3_Max_Twist_Angle = 8.2 # degrees
R_P3_Max_Linear_Displacement = 0.42 # inches
J_rear = math.pi/32 * (RearBar_Outer_Diameter**4 - RearBar_Inner_Diameter**4)  # Calculate the moment of inertia of the rear bar


# Angular Stiffness Calculations
Front_ARB_Angular_Stiffness_P1 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P1)*math.pi/180)
Front_ARB_Angular_Stiffness_P2 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P2)*math.pi/180)
Front_ARB_Angular_Stiffness_P3 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P3)*math.pi/180)
Rear_ARB_Angular_Stiffness_P1 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P1)*math.pi/180)
Rear_ARB_Angular_Stiffness_P2 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P2)*math.pi/180)
Rear_ARB_Angular_Stiffness_P3 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P3)*math.pi/180)   

#Linear Stiffness Calculations
Front_ARB_Linear_Stiffness_P1 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P1)*math.pi/180)*((F_P1_Max_Twist_Angle) / F_P1_Max_Linear_Displacement)
Front_ARB_Linear_Stiffness_P2 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P2)*math.pi/180)*((F_P2_Max_Twist_Angle) / F_P2_Max_Linear_Displacement)
Front_ARB_Linear_Stiffness_P3 = ((((((math.pi*(FrontBar_Outer_Diameter**4-FrontBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/FrontBar_Length)/F_P3)*math.pi/180)*((F_P3_Max_Twist_Angle) / F_P3_Max_Linear_Displacement)
Rear_ARB_Linear_Stiffness_P1 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P1)*math.pi/180)*((R_P1_Max_Twist_Angle) / R_P1_Max_Linear_Displacement)
Rear_ARB_Linear_Stiffness_P2 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P2)*math.pi/180)*((R_P2_Max_Twist_Angle) / R_P2_Max_Linear_Displacement)
Rear_ARB_Linear_Stiffness_P3 = ((((((math.pi*(RearBar_Outer_Diameter**4-RearBar_Inner_Diameter**4))/32)*Bar_Shear_Modulus)/RearBar_Length)/R_P3)*math.pi/180)*((R_P3_Max_Twist_Angle) / R_P3_Max_Linear_Displacement)   

# Front ARB Motion Ratios
Front_ARB_MR_P1 = 1.56
Front_ARB_MR_P2 = 1.55
Front_ARB_MR_P3 = 1.5
# Rear ARB Motion Ratios
Rear_ARB_MR_P1 = 2.14
Rear_ARB_MR_P2 = 2.03
Rear_ARB_MR_P3 = 1.94

#P1
Front_ARB_Wheel_Rate_P1 =  (Front_ARB_Linear_Stiffness_P1 / Front_ARB_MR_P1**2)
Rear_ARB_Wheel_Rate_P1 = (Rear_ARB_Linear_Stiffness_P1 / Rear_ARB_MR_P1**2)
Front_ARB_Effective_Rate = ((1/Front_ARB_Wheel_Rate_P1) + (1/Front_Tire_Spring_Rate))**-1
Rear_ARB_Effective_Rate = ((1/Rear_ARB_Wheel_Rate_P1) + (1/Rear_Tire_Spring_Rate))**-1
#P2
Front_ARB_Wheel_Rate_P2 = (Front_ARB_Linear_Stiffness_P2 / Front_ARB_MR_P2**2)
Rear_ARB_Wheel_Rate_P2 = (Rear_ARB_Linear_Stiffness_P2 / Rear_ARB_MR_P2**2)
Front_ARB_Effective_Rate_P2 = ((1/Front_ARB_Wheel_Rate_P2))**-1
Rear_ARB_Effective_Rate_P2 = ((1/Rear_ARB_Wheel_Rate_P2))**-1
#P3
Front_ARB_Wheel_Rate_P3 = (Front_ARB_Linear_Stiffness_P3 / Front_ARB_MR_P3**2)
Rear_ARB_Wheel_Rate_P3 = (Rear_ARB_Linear_Stiffness_P3 / Rear_ARB_MR_P3**2)
Front_ARB_Effective_Rate_P3 = ((1/Front_ARB_Wheel_Rate_P3) + (1/Front_Tire_Spring_Rate))**-1
Rear_ARB_Effective_Rate_P3 = ((1/Rear_ARB_Wheel_Rate_P3) + (1/Rear_Tire_Spring_Rate))**-1

kf_arbp1 = (Front_ARB_Effective_Rate * Twf**2 / 2) / 12 / 57.3# front roll stiffness from ARB p1
kr_arbp1 = (Rear_ARB_Effective_Rate * Twr**2 / 2) / 12 / 57.3 # rear roll stiffness from ARB p1


kf_arbp2 = (Front_ARB_Effective_Rate_P2 * Twf**2 / 2) / 12 / 57.3# front roll stiffness from ARB p2
kr_arbp2 = (Rear_ARB_Effective_Rate_P2 * Twr**2 / 2) / 12 / 57.3 # rear roll stiffness from ARB p2

kf_arbp3 = (Front_ARB_Effective_Rate_P3 * Twf**2 / 2) / 12 / 57.3# front roll stiffness from ARB p3
kr_arbp3 = (Rear_ARB_Effective_Rate_P3 * Twr**2 / 2) / 12 / 57.3 # rear roll stiffness from ARB p3


#-------------------------
# Front Parameters
mr_f = 0.8 # motion ratio front (shock/wheel)
wr_f = k_springf * (mr_f**2) # RIDE wheel rate front
rr_f = ((1/wr_f) + (1/Front_Tire_Spring_Rate))**-1 # ride rate front
ROLL_wr_f = wr_f * 0.5 * Twf**2 # ROLL wheel rate front
kf_s = ((rr_f * Twf**2)/2)/ 12 /57.3 # roll stiffness from springs
tf_rsp1 = kf_s + kf_arbp1   #total front roll stiffness p1
tf_rsp2 = kf_s + kf_arbp2   #total front roll stiffness p2
tf_rsp3 = kf_s + kf_arbp3   #total front roll stiffness p3


#-------------------------

#---------------------
#Rear Parameters
mr_r = 1 # motion ratio rear (shock/wheel)
wr_r = k_springr * (mr_r**2)# wheel rate rear
rr_r = ((1/wr_r) + (1/Rear_Tire_Spring_Rate))**-1 # ride rate rear
ROLL_wr_r = wr_r * 0.5 * Twf**2
kr_s = ((rr_r * Twr**2)/2)/ 12 /57.3 # roll stiffness from springs
tr_rsp1 = kr_s + kr_arbp1  # total rear roll stiffnessp1
tr_rsp2 = kr_s + kr_arbp2  # total rear roll stiffnessp2
tr_rsp3 = kr_s + kr_arbp3  # total rear roll stiffnessp3

#---------------------------------
#Combined Roll Sitffness Calulations With Combined Wheel Rate

True_Front_Roll_Stiffness_P1 = ((wr_f + Front_ARB_Wheel_Rate_P1)* Front_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Rear_Roll_Stiffness_P1 = ((wr_r + Rear_ARB_Wheel_Rate_P1)* Rear_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Total_Roll_Stiffness_P1 = True_Front_Roll_Stiffness_P1 + True_Rear_Roll_Stiffness_P1

True_Front_Roll_Stiffness_P2 = ((wr_f + Front_ARB_Wheel_Rate_P2)* Front_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Rear_Roll_Stiffness_P2 = ((wr_r + Rear_ARB_Wheel_Rate_P2)* Rear_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Total_Roll_Stiffness_P2 = True_Front_Roll_Stiffness_P2 + True_Rear_Roll_Stiffness_P2

True_Front_Roll_Stiffness_P3 = ((wr_f + Front_ARB_Wheel_Rate_P3)* Front_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Rear_Roll_Stiffness_P3 = ((wr_r + Rear_ARB_Wheel_Rate_P3)* Rear_Track_Width**2) / 2 / 12 / Rad_to_Deg
True_Total_Roll_Stiffness_P3 = True_Front_Roll_Stiffness_P3 + True_Rear_Roll_Stiffness_P3

#---------------------
#Ride / Roll Frequency Calculations

Ride_Frequency_Front = (1/(2*math.pi))*math.sqrt((rr_f*386.22)/ws_rf)
Ride_Frequency_Rear = (1/(2*math.pi))*math.sqrt((rr_r*386.22)/ws_rr)

kxf = 10
kxr = 10

ixf = ws_rf * kxf**2
ixr = ws_rr * kxr**2

Roll_Fequency_Front = 1/(2*math.pi)*math.sqrt(True_Front_Roll_Stiffness_P2/ixf)
Roll_Fequency_Rear = 1/(2*math.pi)*math.sqrt(True_Rear_Roll_Stiffness_P2/ixr)

#---------------------
#Ride Height Calculations

#      * SETUP CHANGES *

front_axle_shims_change = 0.750 #INCHES
rear_axle_shims_change = 0.750 #INCHES
#-------------------------------------------
k_springf_change = 200 #LB/IN
k_springr_change = 200 #LB/IN
#-------------------------------------------
front_tire_pressure_new = 10 #PSI
rear_tire_pressure_new = 10 #PSI

#      * ORIGINAL SETUP *

k_springf = 200 #LB/IN
k_springr = 200 #LB/IN
#-------------------------------------------
lf_weight = 127.4 #LBS
rf_weight = 132.9 #LBS
lr_weight = 136.5 #LBS
rr_weight = 136.5 #LBS
#-------------------------------------------
front_axle_shims = 0.750 #INCHES
rear_axle_shims = 0.750 #INCHES
#-------------------------------------------
front_tire_pressure = 10 #PSI
rear_tire_pressure = 10 #PSI

#                    math and shi                    #

import math

# ---- constants for the CG weight shift (set these for your car) ----
CG_HEIGHT = 3.0          # in, sprung CG height ABOVE THE AXLE LINE (not above the ground)
SPRUNG_WEIGHT = 450.0     # lb
WHEELBASE = 60.5          # in, moment arm for front/rear weight transfer
RIDE_HEIGHT_SPAN = 58.0   # in, distance between where front/rear ride height changes are measured
TRACK_WIDTH = 48.0        # in, PLACEHOLDER, only matters if left/right ride height changes differ

tire_rate_table = {8: 615.52, 10: 675, 12: 750, 14: 775}   # PSI: LB/IN

def tire_rate(pressure):
    if pressure not in tire_rate_table:
        raise ValueError(f"No tire spring rate for {pressure} psi, add it to tire_rate_table")
    return tire_rate_table[pressure]

front_tire_spring_rate_new = tire_rate(front_tire_pressure_new)
rear_tire_spring_rate_new = tire_rate(rear_tire_pressure_new)
front_tire_spring_rate = tire_rate(front_tire_pressure)
rear_tire_spring_rate = tire_rate(rear_tire_pressure)

front_rod_direction = -1   # pullrod: shorter rod raises ride height
rear_rod_direction = +1    # pushrod: longer rod raises ride height

# Motion ratio sweeps: (travel, motion ratio) pairs, both axles use the same convention.
# travel = 0 at the shop (static) ride height, + = suspension compressed (bump), - = extended (droop).
front_mr_sweep = [
    (0.8, 1.176),
    (0.7, 1.189),
    (0.6, 1.202),
    (0.5, 1.214),
    (0.4, 1.228),
    (0.3, 1.240),
    (0.2, 1.255),
    (0.1, 1.270),
    (0.00, 1.280),
    (-0.1, 1.290),
    (-0.2, 1.305),
    (-0.3, 1.320),
    (-0.4, 1.333),
    (-0.5, 1.348),
    (-0.6, 1.362),
    (-0.7, 1.377),
    (-0.8, 1.394),  # your data ends here; beyond this the lookup holds the last value
]

rear_mr_sweep = [
    (-0.8, 0.908),
    (-0.7, 0.914),
    (-0.6, 0.922),
    (-0.5, 0.928),
    (-0.4, 0.935),
    (-0.3, 0.940),
    (-0.2, 0.950),
    (-0.1, 0.950),
    ( 0.000, 0.960),
    ( 0.1, 0.970),
    ( 0.2, 0.975),
    ( 0.3, 0.983),
    ( 0.4, 0.993),
    ( 0.5, 0.998),
    ( 0.6, 1.007),
    ( 0.7, 1.014),
    ( 0.8, 1.023),
]

front_rod_ir_sweep = [
    (0.50, 2.002),
    (0.45, 1.995),
    (0.40, 1.989),
    (0.35, 1.982),
    (0.30, 1.976),
    (0.25, 1.970),
    (0.20, 1.963),
    (0.15, 1.957),
    (0.10, 1.951),
    (0.05, 1.945),
    (0.00, 1.941),
    (-0.05, 1.936),
    (-0.10, 1.930),
    (-0.15, 1.924),
    (-0.20, 1.919),
    (-0.25, 1.913),
    (-0.30, 1.907),
    (-0.35, 1.902),
    (-0.40, 1.896),
    (-0.45, 1.891),
    (-0.50, 1.885),
]

rear_rod_ir_sweep = [
    (0.50, 1.424),
    (0.45, 1.422),
    (0.40, 1.420),
    (0.35, 1.417),
    (0.30, 1.415),
    (0.25, 1.412),
    (0.20, 1.410),
    (0.15, 1.408),
    (0.10, 1.406),
    (0.05, 1.403),
    (0.00, 1.401),
    (-0.05, 1.400),
    (-0.10, 1.397),
    (-0.15, 1.395),
    (-0.20, 1.393),
    (-0.25, 1.390),
    (-0.30, 1.388),
    (-0.35, 1.386),
    (-0.40, 1.384),
    (-0.45, 1.382),
    (-0.50, 1.380),
]

corner_weights = {
    "LF": lf_weight,
    "RF": rf_weight,
    "LR": lr_weight,
    "RR": rr_weight,
}
corner_spring_rates = {
    "LF": k_springf,
    "RF": k_springf,
    "LR": k_springr,
    "RR": k_springr,
    "LF_new": k_springf_change,
    "RF_new": k_springf_change,
    "LR_new": k_springr_change,
    "RR_new": k_springr_change,
}
tire_spring_rates = {
    "LF": front_tire_spring_rate,
    "RF": front_tire_spring_rate,
    "LR": rear_tire_spring_rate,
    "RR": rear_tire_spring_rate,
    "LF_new": front_tire_spring_rate_new,
    "RF_new": front_tire_spring_rate_new,
    "LR_new": rear_tire_spring_rate_new,
    "RR_new": rear_tire_spring_rate_new,
}

def motion_ratio_at(travel, sweep):
    pts = sorted(sweep)
    if travel <= pts[0][0]:
        return pts[0][1]
    if travel >= pts[-1][0]:
        return pts[-1][1]
    for (t0, mr0), (t1, mr1) in zip(pts, pts[1:]):
        if t0 <= travel <= t1:
            frac = (travel - t0) / (t1 - t0)
            return mr0 + frac * (mr1 - mr0)


def static_travel(weight, spring_rate, tire_rate, sweep):
    """Deflection of the shop setup. The shop ride height is 0 on the sweep,
    so the MR there is simply the sweep's value at 0 (no iteration needed)."""
    mr0 = motion_ratio_at(0.0, sweep)
    wheel_rate = spring_rate * ((1 / mr0) ** 2)
    series_rate = (1 / wheel_rate + 1 / tire_rate) ** -1
    return weight / series_rate


def spring_travel(weight, spring_rate, tire_rate, sweep, offset, iterations=20):
    """Deflection under `weight`. `offset` is the shop deflection, so the sweep is
    read at (deflection - offset): 0 = shop ride height."""
    travel = offset  # starting guess: the shop position
    for _ in range(iterations):
        mr = motion_ratio_at(travel - offset, sweep)
        wheel_rate = spring_rate * ((1 / mr) ** 2)
        series_rate = (1 / wheel_rate + 1 / tire_rate) ** -1
        new_travel = weight / series_rate
        done = abs(new_travel - travel) < 1e-9
        travel = new_travel
        if done:
            break
    return travel, motion_ratio_at(travel - offset, sweep)   # MR at the final travel


def find_total_wheel_travel(corner, mr_sweep, rod_sweep, shim_change, direction,
                            new_weight, iterations=10):
    # spring part: shop setup (known weight) vs new setup (new_weight is being solved for)
    old_travel = static_travel(corner_weights[corner], corner_spring_rates[corner],
                               tire_spring_rates[corner], mr_sweep)
    new_travel, mr_new = spring_travel(new_weight, corner_spring_rates[corner + "_new"],
                                       tire_spring_rates[corner + "_new"], mr_sweep, old_travel)
    spring_change = old_travel - new_travel   # + = ride height goes up

    # rod part: IR is looked up where the wheel actually is (after the spring change)
    rod_change = 0.0
    for _ in range(iterations):
        ir = motion_ratio_at(spring_change + rod_change / 2, rod_sweep)
        rod_change = direction * shim_change * ir

    return spring_change + rod_change, spring_change, rod_change, mr_new


def cg_shift_weights(base_weights, totals):
    """Corner weights after the CG shifts from the ride height changes in `totals`.
    Always starts from base_weights so the shift is never counted twice."""
    front_change = (totals["LF"] + totals["RF"]) / 2
    rear_change = (totals["LR"] + totals["RR"]) / 2
    left_change = (totals["LF"] + totals["LR"]) / 2
    right_change = (totals["RF"] + totals["RR"]) / 2

    pitch = math.atan((rear_change - front_change) / RIDE_HEIGHT_SPAN)   # + = nose down
    roll = math.atan((left_change - right_change) / TRACK_WIDTH)         # + = rolled toward the right

    to_front = SPRUNG_WEIGHT * CG_HEIGHT * math.sin(pitch) / WHEELBASE
    to_right = SPRUNG_WEIGHT * CG_HEIGHT * math.sin(roll) / TRACK_WIDTH

    return {
        "LF": base_weights["LF"] + to_front / 2 - to_right / 2,
        "RF": base_weights["RF"] + to_front / 2 + to_right / 2,
        "LR": base_weights["LR"] - to_front / 2 - to_right / 2,
        "RR": base_weights["RR"] - to_front / 2 + to_right / 2,
    }


def solve_ride_heights_and_weights(front_shim_delta, rear_shim_delta,
                                   tolerance=1e-6, max_iterations=50):
    """Weights set ride heights, ride heights shift the CG, the CG shift changes the
    weights. Repeat until the weights stop changing."""
    base_weights = {"LF": lf_weight, "RF": rf_weight,
                    "LR": lr_weight, "RR": rr_weight}   # original (shop) corner weights
    weights = dict(base_weights)   # first guess for the new weights = original weights

    for iteration in range(1, max_iterations + 1):
        # 1. ride heights from the current weights
        totals = {}
        for corner in ["LF", "RF", "LR", "RR"]:
            if corner[1] == "F":
                args = (front_mr_sweep, front_rod_ir_sweep, front_shim_delta, front_rod_direction)
            else:
                args = (rear_mr_sweep, rear_rod_ir_sweep, rear_shim_delta, rear_rod_direction)
            totals[corner] = find_total_wheel_travel(corner, *args, new_weight=weights[corner])[0]

        # 2. weights from those ride heights
        shifted = cg_shift_weights(base_weights, totals)

        # 3. stop when the weights no longer change
        error = max(abs(shifted[c] - weights[c]) for c in weights)
        weights = shifted
        if error < tolerance:
            return totals, weights, base_weights, iteration

    raise RuntimeError(f"Did not converge in {max_iterations} iterations (last change {error:.2e} lb)")




#---------------------
#Damping Settings

critical_damping = (k_springr * w_tot)**0.5 * 2
damping_ratio_target = critical_damping * 0.8



# ---------- Inputs (use your script's values) ----------
G = 386.22               # in/s^2
V_DAMPER = 3.0           # in/s, shaft velocity the click data was taken at
ZETA_TARGET = 0.8      # target damping ratio for LSC (tune this)

corners = {
    #          spring   MR(shock/wheel)  tire rate  sprung wt (lbf per corner)
    "Front": (k_springf, mr_f,           Front_Tire_Spring_Rate, ws_rf),
    "Rear":  (k_springr, mr_r,           Rear_Tire_Spring_Rate,  ws_rr),
}

def click_from_force(F):
    # your fit: clicks = a*F^3 + b*F^2 + c*F + d
    return -2.63e-5*F**3 + 5.66e-3*F**2 - 0.408*F + 15.4

print("\nCorner | ride rate | zeta  | c_target (damper) | Force @3in/s | Clicks")
for name, (k_spring, mr, k_tire, w_sprung) in corners.items():
    wheel_rate = k_spring * mr**2
    ride_rate = 1 / (1/wheel_rate + 1/k_tire)        # lbf/in at the wheel
    m = w_sprung / G                                 # lbf*s^2/in
    c_crit_wheel = 2 * np.sqrt(ride_rate * m)        # lbf*s/in at the wheel
    c_target_wheel = ZETA_TARGET * c_crit_wheel
    c_target_damper = c_target_wheel / mr**2         # lbf*s/in at the shaft
    F_target = c_target_damper * V_DAMPER
    clicks = click_from_force(F_target)

    flag = "" if 25 <= F_target <= 130 else "  <-- outside tested range"
    print(f"{name:6s} | {ride_rate:8.1f}  | {ZETA_TARGET:.2f} | {c_target_damper:10.2f}        | "
          f"{F_target:8.1f}     | {clicks:5.1f}{flag}")

#---------------------------------------------------
# Solve for Pitch Stiffness & Anti-geo correlation

print(" ")

k_pitch = ((pcx)**2*((k_springf*mr_f**2)+(k_springf*mr_f**2)) +(L-pcx)**2 * ((k_springr*mr_r**2)+(k_springr*mr_r**2)))/12*(math.pi/180)
pitch_grad = ((w_tot)*((cg_height/12)-(pcz/12))/k_pitch)
pitch_grad_ag = ((w_tot)*((cg_height/12)-(pcz/12))/k_pitch) * (1- ((B*ADf)/(100*L))-((A*ALr)/(100*L)))
roll_grad_p1 = (w_tot* (cg_height/12))/((True_Total_Roll_Stiffness_P1))
roll_grad_p2 = (w_tot* (cg_height/12))/((True_Total_Roll_Stiffness_P2))
roll_grad_p3 = (w_tot* (cg_height/12))/((True_Total_Roll_Stiffness_P3))
roll_grad_noarb = (w_tot* (cg_height/12))/((kf_s + kr_s))

print("Pitch Gradient Target Based off 0.4 inches alllowable displacement = 0.391 deg/g")
print("Anti-dive percentage", ADf)
print("Anti-lift percentage", ALr)
print("Pitch Stiffness (lbf*ft)/deg:", round(k_pitch,3)) 
print("Pitch Gradient NO ANTI'S (deg/g):", round(pitch_grad,3))
print("Pitch Gradient WITH ANTI'S:", round(pitch_grad_ag,3))
print(" ")
print("p1 Front Roll Stiffness:", True_Front_Roll_Stiffness_P1)
print("p1 Rear Roll Stiffness:", True_Rear_Roll_Stiffness_P1)
print("p1 Total Roll Stifffness:", True_Total_Roll_Stiffness_P1)
print(" ")
print("p2 Front Roll Stiffness:", True_Front_Roll_Stiffness_P2)
print("p2 Rear Roll Stiffness:", True_Rear_Roll_Stiffness_P2)
print("p2 Total Roll Stifffness:", True_Total_Roll_Stiffness_P2)
print(" ")
print("p3 Front Roll Stiffness:", True_Front_Roll_Stiffness_P3)
print("p3 Rear Roll Stiffness:", True_Rear_Roll_Stiffness_P3)
print("p3 Total Roll Stifffness:", True_Total_Roll_Stiffness_P3)
print(" ")
print("p1 Roll Gradient:", roll_grad_p1)
print("p2 Roll Gradient:", roll_grad_p2)
print("p3 Roll Gradient:", roll_grad_p3)
print("no arb Roll Gradient:", roll_grad_noarb)
print(" ")
print("Ride Frequency Front:", Ride_Frequency_Front)
print("Ride Frequency Front:", Ride_Frequency_Rear)
print("Roll Frequency Front:", Roll_Fequency_Front)
print("Roll Frequency Rear:", Roll_Fequency_Rear)
print(" ")
if __name__ == "__main__":
    front_shim_delta = front_axle_shims_change - front_axle_shims
    rear_shim_delta = rear_axle_shims_change - rear_axle_shims

    totals, weights, base_weights, iterations = solve_ride_heights_and_weights(front_shim_delta, rear_shim_delta)
    print(f"Converged in {iterations} iterations")

    for corner in ["LF", "RF", "LR", "RR"]:
        print(f"{corner}: ride height change {totals[corner]:+.4f} in, "
              f"weight {weights[corner]:.3f} lb ({weights[corner] - base_weights[corner]:+.3f} from CG shift)")

    front_change = (totals["LF"] + totals["RF"]) / 2
    rear_change = (totals["LR"] + totals["RR"]) / 2
    angle = math.atan((rear_change - front_change) / RIDE_HEIGHT_SPAN)
    front_wing_travel = front_change - 37.66 * math.tan(angle)

    front_load_change = (weights["LF"] - base_weights["LF"]) + (weights["RF"] - base_weights["RF"])
    print(f"Front wing height change: {front_wing_travel} inches")
    print(f"Front axle load change from CG shift: {front_load_change:+.3f} lbs")



##print(damping_ratio_target_front)
#-----------------------------------------------------------------
