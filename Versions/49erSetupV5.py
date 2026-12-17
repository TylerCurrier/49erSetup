# 49erSetup ~ Vehicle setup script for 49er's Racing FSAE Car
import math


#-----------
# Inputs

#Front

k_springf = 200          #lbf/in
k_arbf = 2               #(lbf/in)
tire_pressuref = 10      #PSI


#Rear

k_springr = 200          #lbf/in
k_arbr = 2               #(lbf/in)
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
#------------------------


#-------------------------
# Front Parameters
mr_f = 0.8 # motion ratio front (shock/wheel)
wr_f = k_springf * (mr_f**2) # RIDE wheel rate front
ROLL_wr_f = 1  # ROLL wheel rate front
rr_f = ((1/wr_f) + (1/k_tiref))**-1 # ride rate front

#-------------------------

#---------------------
#Rear Parameters
mr_r = 1 # motion ratio rear (shock/wheel)
wr_r = k_springr * (mr_r**2) # wheel rate rear
ROLL_wr_r = 1  # ROLL wheel rate rear
rr_r = ((1/wr_r) + (1/k_tirer))**-1 # ride rate rear
#---------------------







#---------------------------------------------------
# Solve for Pitch Stiffness & Anti-geo correlation

k_pitch = ((pcx)**2*((k_springf*mr_f**2)+(k_springf*mr_f**2)) +(L-pcx)**2 * ((k_springr*mr_r**2)+(k_springr*mr_r**2)))/12*(math.pi/180)
pitch_grad = ((w_tot)*((cg_height/12)-(pcz/12))/k_pitch)
pitch_grad_ag = ((w_tot)*((cg_height/12)-(pcz/12))/k_pitch) * (1- ((B*ADf)/(100*L))-((A*ALr)/(100*L)))

print("Pitch Gradient Target Based off 0.4 inches alllowable displacement = 0.391 deg/g")
print("Anti-dive percentage", ADf)
print("Anti-lift percentage", ALr)
print("Pitch Stiffness (lbf*ft)/deg:", round(k_pitch,3)) 
print("Pitch Gradient NO ANTI'S (deg/g):", round(pitch_grad,3))
print("Pitch Gradient WITH ANTI'S:", round(pitch_grad_ag,3))
#-----------------------------------------------------------------

