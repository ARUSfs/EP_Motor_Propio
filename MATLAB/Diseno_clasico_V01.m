%% Estator

% Eléctricos
Vn = 350; %V
Imax = 103; %A
J = 12; %A/mm2
p = 5; %polos
fn = 1000; %Hz


% Físicos
Nn = 12000; %rpm
Sigma_tan = 24500; %Pa


% Magnéticos
Uo = 4*pi*10^(-7); %H/m
B_delta = 0.8; %Tesla
B_sat = 1.9; %Tesla
B_cd = 1.46; %Tesla

% Dimensiones
Dext = 85; %mm
Lu = 90; %mm
delta = 0.9; %mm
Ns = 12; %ranuras/dientes
w_sz = 2; %mm (separación entre zapatas)
t_lam = 0.3; %mm
alpha_chaflan = 30; %deg


% Constantes
ksat = 1.225;
Kst = 0.95;
kfill = 0.55;
%% Ecuaciones

syms Dei;

% Paso linear de ranura y diente (en mm)
tau_est_d = (pi*Dei)/Ns;

% Flujo magnético máximo (Unidades T*mm2, el factor 10^-6 se cancelará luego)
Phi_d_max = B_delta * tau_est_d * Lu * ksat;

% Ancho del cuerpo del diente (en mm)
w_cd = Phi_d_max/(Kst * Lu * B_cd);

% Carga lineal (en Amperios / Metro)
A_carga_Am = Sigma_tan/B_delta;

% Carga lineal (en Amperios / Milímetro) -> ¡EL ARREGLO ESTÁ AQUÍ!
A_carga_Amm = A_carga_Am / 1000;

% Area útil
A_u = (A_carga_Amm*tau_est_d)/(kfill*J);

% Altura del diente (usamos A/mm para que cruce bien con J en A/mm2)
hd = (A_carga_Amm*tau_est_d)/(kfill*J*(tau_est_d-w_cd));

% Profundidad de zapata 
% (Usamos A_carga_Am en A/m porque Uo está en H/m y las unidades cuadran a mm)
hz = (Uo*A_carga_Am*tau_est_d)/(2*(B_sat-B_delta)) * (w_sz/delta);

% Altura zapata
Deltax = ((tau_est_d-w_sz)-w_cd)/2;
dchaflan = Deltax*tand(alpha_chaflan);

% Altura Yugo
Phi_p = 1.2* Phi_d_max;
hy = Phi_p/(2*Kst*Lu*B_cd);

% Diámetro interior
eq = Dext == Dei + 2*(hd + hz + dchaflan + hy);

% Resolver y mostrar
Dei_solucion = vpasolve(eq, Dei);

%% Rotor

% Mecánicos
D_eje = 20; %mm

% Magnéticos
Bry = 1.4; %Tesla

% Constantes
alpha_polar = 0.75;

%% Ecuaciones

% Diámetro externo rotor
Dre = Dei + 2*delta;

% Paso polar rotor
tau_rot_u = (pi*Dre)/(2*p);

% Factor de concentración
C_phi = (2*w_m)/(alpha_polar*tau_rot_u);

% Factor de fugas
Kl = 1 - (B_sat * (2*w_br_ext + w_br_cent) * Kst)/(2 * Br * w_m);

% Longitud de imán
lm = (Kr * uR * delta_ef)/(C_phi * (((Kl * C_phi * Br)/B_delta) - 1));

% Ángulo imanes
Beta_m = asind((alpha_polar * tau_rot_u - 2 * w_br_ext)/(2 * w_m));

% Longitud yugo rotor
w_yugo = (alpha_polar * B_delta * tau_rot_u)/(2 * Kst * B_ry);

