import math

'INPUTS'

MODE = 'A'          #Enter A, H, or I (adiabatic, heat transfer, or isothermal)
V = 50 # L
percent_tank = 100  # percent of tank full of gas
R_ = 8.31446        # J/K/mol
p0 = 5200            # psia, tank
pb = 15             # psia, ambient
T0 = 300             # Kelvin, tank start temp
Ta = 300             # Kelvin, ambient temp
gamma = 1.4         # Nitrogen
mol_wt = 0.028      # kg/mol
h = 1000            # W/m^2/K

D_orf = 10/64       #in (use some valve you find)
ID_tank = 8         #in (WAG from COPV options)
p_target = 1500       # psia (arbitrary for the moment)
time_step = 0.1     # seconds
margin = 0.01       # percent



'CONVERSIONS'

p0 *= 6894.76           # psi -> Pa
pb *= 6894.76           # psi -> Pa
p_target *= 6894.76     # psi -> Pa
D_orf *= 0.0254         # in -> m
ID_tank *= 0.0254       # in -> m
V *= 1/1000             # L -> m^3


'INITIAL CALCULATIONS'

R = R_/mol_wt                       # J/K/kg
Cv = R/(gamma-1)                    # J/K/kg
rho0 = p0/R/T0                      # kg/m^3
M = V*rho0*percent_tank/100         # kg
choke_check = ((gamma+1)/2)**(gamma/(gamma-1))
A_orf = (D_orf)**2 *math.pi/4       # m^2
A_tank_top = (ID_tank)**2 *math.pi/4     # m^2
A_wall = (V/A_tank_top)*(ID_tank*math.pi) #m^2



'BLOWDOWN SIM'

#define mdot
#take 1 timestep
#mass out of system -> moles out of system
#find new density
#find new temp, isentropically
#find new pressure from state equation
#repeat for new mdot

t = 0
p = p0
T = T0
rho = rho0
if pb < p_target:
    while (p/p_target - 1) > margin:
        if p/pb > choke_check:
            Mach = 1
        else:
            Mach = math.sqrt(2/(gamma-1)*((p/pb)**((gamma-1)/gamma) - 1)) # find Mach at throat
        
        mdot = A_orf*p*Mach * math.sqrt(gamma/R/T) * (1 + (gamma-1)/2*Mach**2)**((-gamma-1)/(2*(gamma-1))) # isentropic, adiabatic, incompressible mdot
        m_out = time_step*mdot
        M -= m_out # remove mass from tank
        rho = M/V # recalc density

        if MODE == 'I': # Thermal block! Checks what case to run
            T = T0
        else:
            T = T0*(rho/rho0)**(gamma-1)
            if MODE == 'H':
                T_in = h*A_wall*(Ta-T)*time_step / (M*Cv)
                print('Temp Increase: ', T_in)
                T += T_in

        p = rho*T*R # recalculate pressure 
        t += time_step

        print('Elapsed Time (s): ', t)
        print('Tank Pressure (psia): ', p*0.000145038)
        print('Tank Temperature (K): ', T)
        print('')

    print('Wall Internal Area (m^2): ', A_wall)
    print('Final Time (s): ', t)
    print('Final Tank Pressure (psia): ', p*0.000145038)
    print('Final Tank Temperature (K): ', T)
else:
    print('***ERROR: Back Pressure must not be greater than target pressure.***')