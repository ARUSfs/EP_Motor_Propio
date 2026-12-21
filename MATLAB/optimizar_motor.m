function optimizar_motor()
    clc;

    %% 1. DATOS CONOCIDOS Y PARÁMETROS FIJOS
    p.D_estator_ext = 100;      % [mm] Diámetro exterior estator
    p.Lu            = 90;       % [mm] Longitud activa
    p.delta         = 0.9;      % [mm] Entrehierro mecánico
    p.w_sz          = 2.0;      % [mm] Apertura entre zapatas
    p.w_raire       = 1.5;      % [mm] Bolsa de aire en extremos del imán
    p.t_lam         = 0.3;      % [mm] Espesor de chapa
    p.alpha_chaflan = 30;       % [deg] Ángulo del chaflán
    p.d_eje         = 20;       % [mm] Diámetro del eje (ref. Fischer)

    % Topología y operación
    p.Ns            = 12;       % Ranuras estator
    p.p             = 5;        % Pares de polos
    p.m             = 3;        % Fases
    p.qslots        = p.Ns / (2 * p.p * p.m); % 0.4 ranuras/polo/fase
    p.Nn            = 12000;    % [rpm] Velocidad nominal
    p.fe            = p.Nn * p.p / 60; % [Hz] Frecuencia eléctrica (1000 Hz)
    p.V_DC          = 600;      % [V] Bus DC máximo
    p.Vobj_RMS      = (p.V_DC / sqrt(6)) * 0.9; % [V] 220.45 V RMS objetivo
    p.Imax          = 107;      % [A] Corriente máxima inversor
    p.J             = 19;       % [A/mm^2] Densidad corriente (punto pico 15 Nm)
    p.Sigma_tan     = 24500;    % [Pa] Tensión tangencial de referencia
    p.T_min         = 15;       % [Nm] Par mínimo objetivo

    % Coeficientes y límites magnéticos
    p.uo            = 4*pi*1e-7;% [H/m] Permeabilidad del vacío
    p.Kst           = 0.95;     % Factor de apilamiento
    p.kfill         = 0.65;     % Factor de llenado de ranura
    p.ksat          = 1.225;    % Factor saturación diente
    p.Ksat_q        = 1.20;     % Factor saturación eje q
    p.Bsat          = 1.90;     % [T] Saturación chapa
    p.Bcd           = 1.65;     % [T] Límite inducción cuerpo diente
    p.By            = 1.55;     % [T] Límite inducción yugo estator
    p.Bry           = 1.55;     % [T] Límite inducción yugo rotor
    p.Br            = 1.22;     % [T] Remanencia imán N38SH a T_max
    p.ur            = 1.05;     % Permeabilidad relativa imán
    p.Kr            = 1.05;     % Factor de reluctancia rotor (Hanselman)
    p.Kd            = 1.0;      % Factor distribución (bobinado concentrado)
    p.Ksq           = 1.0;      % Factor skewing
    p.Nph_1         = p.Ns / p.m; % 4 espiras base en serie por fase

    % Cobre y temperatura
    p.rho20         = 1.724e-8; % [Ohm*m] Resistividad Cu a 20°C
    p.alpha_Cu      = 0.00393;  % [1/°C] Coeficiente térmico Cu
    p.T_max_m       = 140;      % [°C] Temperatura máx. imán SH
    p.n_hilos       = 6;        % Hilos en paralelo por conductor
    p.k_aisl        = 1.08;     % Relación diámetro exterior/cobre del hilo

    % Pérdidas Fe (Bertotti) y ref. AMK
    p.rho_Fe        = 7650;     % [kg/m^3]
    p.sigma_Fe      = 2.0e6;    % [S/m]
    p.kh            = 0.015;    % Coef. histéresis
    p.kexc          = 0.004;    % Coef. exceso
    p.n_steinmetz   = 1.8;      % Exponente Steinmetz
    p.P_PM_AMK      = 60;       % [W] Pérdidas imán AMK
    p.w_slot_AMK    = 2*pi*12*(12000/60); % [rad/s]
    p.w_mag_AMK     = 8.0;      % [mm] Ancho imán ref. AMK
    p.V_PM_AMK      = 1.8e-5;   % [m^3] Volumen imanes ref. AMK
    p.P_mec_AMK     = 100;      % [W] Pérdidas mecánicas AMK a 12000 rpm
    p.k_mec_seg     = 1;        % Factor seguridad pérdidas mecánicas

    %% 2. VECTOR DE VARIABLES INDEPENDIENTES (x) Y LÍMITES (ENFOQUE B)
    % x = [Dei, w_cd, h_ey, beta_V_deg, idx_lm, w_br_ext, w_br_cen, h_ry, idx_wm]
    % idx_lm es entero -> l_m = idx_lm * 0.5 (ej. 3 -> 1.5 mm, 6 -> 3.0 mm, 14 -> 7.0 mm)
    % idx_wm es entero -> w_m = idx_wm * 0.5 (ej. 9 -> 4.5 mm, 16 -> 8.0 mm, 17 -> 8.5 mm)
    lb = [56,  6.0,  3.5, 57.5,       3,      0.8,      0.8,      3.0,  9];
    ub = [74,  14.0, 11.0,60.0,       14,     2.5,      3.0,      11.0, 30];

    % Punto inicial (idx_lm = 6 -> l_m = 3.0 mm; idx_wm = 17 -> w_m = 8.5 mm; ambos enteros)
    x0 = [62,  8.5,  5.5, 58.5,       6,      0.9,      1.0,      5.0,  17];

    % Índices de las variables enteras (5ª: idx_lm y 9ª: idx_wm)
    IntCon = [5, 9];

    %% 3. LLAMADA AL OPTIMIZADOR
    opts = optimoptions('ga', ...
        'PopulationSize', 200, ...
        'MaxGenerations', 150, ...
        'MaxStallGenerations', 40, ...
        'InitialPopulationMatrix', x0, ...
        'Display', 'iter', ...
        'UseVectorized', false);

    [x_opt, fval, exitflag] = ga(@(x) objetivo_motor(x, p), length(lb), ...
                                 [], [], [], [], lb, ub, ...
                                 @(x) restricciones_motor(x, p), IntCon, opts);

    %% 4. GENERAR ESTRUCTURA DE COTAS PARA CAD Y ENVIAR AL WORKSPACE
    [~, r] = modelo_motor(x_opt, p);
    [c_final, ~] = restricciones_motor(x_opt, p);

    % --- Cálculos geométricos listos para croquis CAD (todas en mm y grados) ---
    R_ext = p.D_estator_ext / 2;
    R_ei  = r.Dei / 2;
    R_re  = r.Dre / 2;
    R_eje = p.d_eje / 2;

    R_ini_cuerpo = R_ei + r.d_sz + r.d_chaflan;
    R_fondo_ran  = R_ext - r.h_ey;
    w_zapata     = (pi * r.Dei / p.Ns) - p.w_sz;
    w_ran_inf    = 2 * R_ini_cuerpo * sin(pi/p.Ns) - r.w_cd;
    w_ran_sup    = 2 * R_fondo_ran  * sin(pi/p.Ns) - r.w_cd;

    % Rotor en V: coordenadas (X, Y) de las 4 esquinas del imán derecho de un polo
    % P1: esquina inferior cara superior | P2: esquina superior cara superior (junto a puente ext.)
    % P3: esquina superior cara inferior | P4: esquina inferior cara inferior
    x1 = r.w_br_cen / 2;
    x2 = x1 + r.w_m * sin(r.beta_V);
    y2 = sqrt(max(0, (R_re - r.w_br_ext)^2 - x2^2)); % Garantiza espesor w_br_ext exacto al OD
    y1 = y2 - r.w_m * cos(r.beta_V);

    P1_int_der = [x1, y1];
    P2_int_sup = [x2, y2];
    P3_ext_sup = [x2 + r.l_m * cos(r.beta_V), y2 - r.l_m * sin(r.beta_V)];
    P4_ext_inf = [x1 + r.l_m * cos(r.beta_V), y1 - r.l_m * sin(r.beta_V)];

    h_ry_real  = P4_ext_inf(2) - R_eje; % Espesor real resultante del yugo del rotor

    d_hilo_cobre = sqrt(4 * r.S_cond / (pi * p.n_hilos));
    d_hilo_aisl  = p.k_aisl * d_hilo_cobre;

    CAD.General = struct( ...
        'Longitud_activa_Lu_mm', p.Lu, ...
        'Entrehierro_delta_mm',  p.delta, ...
        'Num_ranuras_Ns',        p.Ns, ...
        'Pares_de_polos_p',      p.p);

    CAD.Estator = struct( ...
        'D_ext_mm',              p.D_estator_ext, ...
        'D_int_Dei_mm',          r.Dei, ...
        'Paso_angular_deg',      360 / p.Ns, ...
        'Ancho_diente_w_cd_mm',  r.w_cd, ...
        'Altura_diente_hd_mm',   r.h_d, ...
        'Espesor_yugo_hy_mm',    r.h_ey, ...
        'Apertura_zapata_wsz_mm',p.w_sz, ...
        'Ancho_zapata_mm',       w_zapata, ...
        'Prof_zapata_dsz_mm',    r.d_sz, ...
        'Altura_chaflan_mm',     r.d_chaflan, ...
        'Angulo_chaflan_deg',    p.alpha_chaflan, ...
        'Radio_inicio_cuerpo_mm',R_ini_cuerpo, ...
        'Radio_fondo_ranura_mm', R_fondo_ran, ...
        'Ancho_ranura_inf_mm',   w_ran_inf, ...
        'Ancho_ranura_sup_mm',   w_ran_sup);

    CAD.Rotor = struct( ...
        'D_ext_Dre_mm',          r.Dre, ...
        'D_eje_mm',              p.d_eje, ...
        'Paso_polar_deg',        360 / (2 * p.p), ...
        'Ancho_iman_wm_mm',      r.w_m, ...
        'Espesor_iman_lm_mm',    r.l_m, ...
        'Cobertura_alpha_m',     r.alpha_m, ...
        'Semiangulo_beta_deg',   rad2deg(r.beta_V), ...
        'Angulo_total_V_deg',    rad2deg(2 * r.beta_V), ...
        'Puente_ext_wbrext_mm',  r.w_br_ext, ...
        'Puente_cen_wbrcen_mm',  r.w_br_cen, ...
        'Bolsa_aire_wraire_mm',  p.w_raire, ...
        'Yugo_rotor_real_mm',    h_ry_real);

    CAD.Iman_Coords_XY_mm = table( ...
        [P1_int_der(1); P2_int_sup(1); P3_ext_sup(1); P4_ext_inf(1)], ...
        [P1_int_der(2); P2_int_sup(2); P3_ext_sup(2); P4_ext_inf(2)], ...
        'VariableNames', {'X_mm', 'Y_mm'}, ...
        'RowNames', {'P1_Int_PuenteCen', 'P2_Int_Sup', 'P3_Ext_PuenteExt', 'P4_Ext_Inf'});

    CAD.Bobinado = struct( ...
        'Espiras_por_bobina_W',  r.W, ...
        'Ramas_paralelo_Npp',    r.Npp, ...
        'Hilos_en_paralelo',     p.n_hilos, ...
        'Seccion_total_mm2',     r.S_cond, ...
        'Diam_hilo_cobre_mm',    d_hilo_cobre, ...
        'Diam_hilo_esmaltado_mm',d_hilo_aisl);

    assignin('base', 'CAD', CAD);
    assignin('base', 'RES', r);
    assignin('base', 'PARAM', p);

    fprintf('\n=== OPTIMIZACIÓN TERMINADA (exitflag = %d | Te/Ploss = %.4f Nm/W | Te = %.2f Nm | eta = %.1f%%) ===\n', ...
            exitflag, -fval, r.Te, r.eta*100);
    if any(c_final > 1e-3)
        warning('Restricciones incumplidas: %s', num2str(find(c_final > 1e-3)'));
    else
        fprintf('TODAS LAS RESTRICCIONES CUMPLIDAS (w_m = %.1f mm | l_m = %.1f mm | alpha_m = %.3f).\n', ...
                r.w_m, r.l_m, r.alpha_m);
    end
    fprintf('Variables guardadas en el Workspace: CAD (cotas 3D), RES (electromagnético) y PARAM (entradas).\n');
    disp(CAD.Estator);
    disp(CAD.Rotor);
    disp(CAD.Iman_Coords_XY_mm);
end

function obj = objetivo_motor(x, p)
    [obj, ~] = modelo_motor(x, p);
end

function [obj, r] = modelo_motor(x, p)
    Dei        = x(1);
    w_cd       = x(2);
    h_ey       = x(3);
    beta_V_deg = x(4);
    l_m        = x(5) * 0.5;   % Discretizado en pasos de 0.5 mm
    w_br_ext   = x(6);
    w_br_cen   = x(7);
    h_ry       = x(8);
    w_m        = x(9) * 0.5;   % Discretizado en pasos de 0.5 mm

    % --- 2.2.2 ROTOR E INDUCCIÓN EN ENTREHIERRO ---
    Dre     = Dei - 2 * p.delta;
    tau_u   = pi * Dei / p.Ns;
    tau_p   = pi * Dre / (2 * p.p);
    beta_V  = deg2rad(beta_V_deg);

    % Cobertura polar alpha_m calculada a partir del ancho discreto w_m
    alpha_m = (2 * w_m * sin(beta_V) + 2 * w_br_ext) / tau_p;

    C_phi    = (2 * w_m) / (alpha_m * tau_p);
    Phi_fuga = p.Bsat * (2*w_br_ext + w_br_cen) * p.Lu * p.Kst;
    Phi_PM   = p.Br * (2 * w_m * p.Lu);
    Kl       = max(0.05, 1 - Phi_fuga / Phi_PM);

    kC      = 1 / (1 - 1 / ((tau_u / p.w_sz) * (5 * p.delta / p.w_sz + 1)));
    delta_e = kC * p.delta;
    B_delta = (Kl * C_phi / (1 + p.Kr * (p.ur * delta_e / (l_m * C_phi)))) * p.Br;

    R_re_min = p.d_eje/2 + h_ry + w_m*cos(beta_V) + l_m*sin(beta_V) + ...
               w_br_cen / (2 * tan(beta_V)) + w_br_ext;

    % --- 2.2.1 DIENTES Y YUGO DEL ESTATOR ---
    A_carga_Am = p.Sigma_tan / max(B_delta, 0.1);
    d_sz_mag   = (p.uo * A_carga_Am * (tau_u*1e-3)) / (2 * max(p.Bsat - B_delta, 0.1)) * (p.w_sz / p.delta) * 1e3;
    d_sz       = max(1.5 * p.t_lam, d_sz_mag);

    Deltax    = ((tau_u - p.w_sz) - w_cd) / 2;
    d_chaflan = max(0, Deltax * tand(p.alpha_chaflan));

    h_d = (p.D_estator_ext - Dei)/2 - h_ey - d_sz - d_chaflan;
    A_s = max(1e-3, (tau_u - w_cd) * h_d);

    Phi_d_max = B_delta * (tau_u*1e-3) * (p.Lu*1e-3) * p.ksat;
    B_cd_calc = Phi_d_max / (p.Kst * (p.Lu*1e-3) * (w_cd*1e-3));
    Phi_p     = (p.Ns / (2 * p.p)) * Phi_d_max;
    B_y_calc  = Phi_p / (2 * p.Kst * (p.Lu*1e-3) * (h_ey*1e-3));
    B_ry_calc = (alpha_m * B_delta * (tau_p*1e-3)) / (2 * p.Kst * (h_ry*1e-3));

    % --- 2.2.3 MODELO BASE 1 ESPIRA ---
    beta_p = (2 * p.p / p.Ns) * pi;
    kp     = sin(beta_p / 2);
    kw     = kp * p.Kd * p.Ksq;

    S_cond_1  = (A_s * p.kfill) / 2;
    Is_RMS_1  = p.J * S_cond_1;
    Is_pico_1 = sqrt(2) * Is_RMS_1;

    lambda_m_1 = (2 / pi) * kw * p.Nph_1 * alpha_m * B_delta * (tau_p*1e-3) * (p.Lu*1e-3);

    Pc       = l_m / (delta_e * C_phi);
    L_geom_1 = (p.m / pi) * p.uo * ((kw * p.Nph_1 / p.p)^2) * (Dei*1e-3) * (p.Lu*1e-3);
    L_md_1   = L_geom_1 / ((delta_e*1e-3) * (1 + 1 / (p.ur * Pc)));
    L_mq_1   = L_geom_1 / ((delta_e*1e-3) * p.Ksat_q);

    w_ran = max(p.w_sz + 0.1, tau_u - w_cd);
    lambda_s = h_d / (3 * w_ran) + d_sz / p.w_sz + ...
               (d_chaflan / (w_ran - p.w_sz)) * log(w_ran / p.w_sz);

    L_ssigma_1 = 2 * p.uo * (p.Lu*1e-3) * ((p.Nph_1^2) / (p.p * p.qslots)) * lambda_s;
    Ld_1 = L_md_1 + L_ssigma_1;
    Lq_1 = L_mq_1 + L_ssigma_1;

    dL = Lq_1 - Ld_1;
    if abs(dL) > 1e-9
        sin_g = (-lambda_m_1 + sqrt(lambda_m_1^2 + 8 * (dL^2) * (Is_pico_1^2))) / ...
                (4 * dL * Is_pico_1);
        sin_g = min(max(sin_g, 0), 1);
        gamma_opt = asin(sin_g);
    else
        gamma_opt = 0;
    end

    Id_RMS_1 = -Is_RMS_1 * sin(gamma_opt);
    Iq_RMS_1 =  Is_RMS_1 * cos(gamma_opt);

    Te = 1.5 * p.p * (lambda_m_1 * Is_pico_1 * cos(gamma_opt) + ...
         0.5 * dL * (Is_pico_1^2) * sin(2 * gamma_opt));

    % --- 2.2.4 Y 2.2.5 CABLEADO Y RESISTENCIA AC ---
    rho_Cu  = p.rho20 * (1 + p.alpha_Cu * (p.T_max_m - 20));
    l_av    = 2 * p.Lu + 2.4 * w_cd + 10;
    Rs_DC_1 = rho_Cu * (4 * l_av * 1e-3) / (S_cond_1 * 1e-6);

    omega_e = 2 * pi * p.fe;
    Vs_RMS_1 = sqrt((Rs_DC_1 * Id_RMS_1 - omega_e * Lq_1 * Iq_RMS_1)^2 + ...
                    (Rs_DC_1 * Iq_RMS_1 + omega_e * Ld_1 * Id_RMS_1 + omega_e * lambda_m_1)^2);

    W_ideal = p.Vobj_RMS / max(Vs_RMS_1, 1e-6);
    Npp = 1;
    W   = max(1, floor(W_ideal));

    Is_RMS     = Is_RMS_1 * (Npp / W);
    S_cond     = Is_RMS / p.J;
    S_cond_lim = (A_s * p.kfill) / (2 * W);

    if (Is_RMS > p.Imax) || (S_cond > min(S_cond_lim, 4.5))
        Npp2  = 2;
        W2    = max(1, floor(W_ideal * Npp2));
        Is2   = Is_RMS_1 * (Npp2 / W2);
        Sc2   = Is2 / p.J;
        Slim2 = (A_s * p.kfill) / (2 * W2);
        if max(Is2/p.Imax, Sc2/min(Slim2, 4.5)) < max(Is_RMS/p.Imax, S_cond/min(S_cond_lim, 4.5))
            Npp = Npp2; W = W2; Is_RMS = Is2; S_cond = Sc2; S_cond_lim = Slim2;
        end
    end

    Rs_DC = Rs_DC_1 * (W / Npp)^2;

    d_hilo     = sqrt(4 * S_cond / (pi * p.n_hilos));
    d_hilo_ext = p.k_aisl * d_hilo;
    delta_pel  = sqrt(rho_Cu / (pi * p.fe * p.uo)) * 1e3;
    xi         = (d_hilo / delta_pel) * sqrt(pi / 4);
    zt         = max(1, (h_d / d_hilo_ext) * sqrt(p.n_hilos));

    phi_xi = xi * (sinh(2*xi) + sin(2*xi)) / max(cosh(2*xi) - cos(2*xi), 1e-9);
    psi_xi = 2*xi * (sinh(xi) - sin(xi)) / max(cosh(xi) + cos(xi), 1e-9);
    kRu    = phi_xi + ((zt^2 - 1) / 3) * psi_xi;
    kR     = 1 + (kRu - 1) * (2 * p.Lu / l_av);
    Rs_AC  = kR * Rs_DC;

    % --- 2.3 PÉRDIDAS Y RENDIMIENTO ---
    P_Cu = 3 * Rs_AC * (Is_RMS^2);

    kc = (pi^2 * (p.t_lam*1e-3)^2 * p.sigma_Fe) / (6 * p.rho_Fe);
    p_fe_diente = p.kh*p.fe*(B_cd_calc^p.n_steinmetz) + kc*(p.fe^2)*(B_cd_calc^2) + p.kexc*(p.fe^1.5)*(B_cd_calc^1.5);
    p_fe_yugo   = p.kh*p.fe*(B_y_calc^p.n_steinmetz)  + kc*(p.fe^2)*(B_y_calc^2)  + p.kexc*(p.fe^1.5)*(B_y_calc^1.5);

    V_dientes = p.Ns * (w_cd * h_d) * p.Lu * p.Kst * 1e-9;
    V_yugo    = (pi/4) * (p.D_estator_ext^2 - (p.D_estator_ext - 2*h_ey)^2) * p.Lu * p.Kst * 1e-9;
    P_Fe      = p.rho_Fe * (V_dientes * p_fe_diente + V_yugo * p_fe_yugo);

    w_slot = 2 * pi * p.Ns * (p.Nn / 60);
    V_PM   = 2 * (2 * p.p) * (w_m * l_m * p.Lu) * 1e-9;
    P_PM   = p.P_PM_AMK * (w_slot / p.w_slot_AMK)^2 * (w_m / p.w_mag_AMK)^2 * (V_PM / p.V_PM_AMK);

    P_mec   = p.k_mec_seg * p.P_mec_AMK;
    Omega_m = 2 * pi * p.Nn / 60;
    P_out   = max(0, Te * Omega_m - P_mec);
    P_stray = 0.01 * P_out;

    Ploss = P_Cu + P_Fe + P_PM + P_mec + P_stray;
    eta   = P_out / max(P_out + Ploss, 1e-6);

    obj = -Te / max(Ploss, 1e-3);

    r = struct('Dei',Dei, 'Dre',Dre, 'w_cd',w_cd, 'h_d',h_d, 'd_sz',d_sz, ...
               'd_chaflan',d_chaflan, 'h_ey',h_ey, 'w_m',w_m, 'l_m',l_m, ...
               'alpha_m',alpha_m, 'w_br_ext',w_br_ext, 'w_br_cen',w_br_cen, ...
               'beta_V',beta_V, 'h_ry',h_ry, 'R_re_min',R_re_min, 'B_delta',B_delta, ...
               'B_cd_calc',B_cd_calc, 'B_y_calc',B_y_calc, 'B_ry_calc',B_ry_calc, ...
               'W',W, 'Npp',Npp, 'Is_RMS',Is_RMS, 'S_cond',S_cond, ...
               'S_cond_lim',S_cond_lim, 'kR',kR, 'Te',Te, 'Ploss',Ploss, ...
               'P_Cu',P_Cu, 'P_Fe',P_Fe, 'P_PM',P_PM, 'P_mec',P_mec, 'eta',eta);
end

function [c, ceq] = restricciones_motor(x, p)
    ceq = [];
    [~, r] = modelo_motor(x, p);

    c = [
        (3.5 - r.h_d) / 3.5;                         % 1: Altura mínima diente >= 3.5 mm
        (0.65 - r.alpha_m) / 0.65;                   % 2a: Cobertura polar mínima >= 0.65
        (r.alpha_m - 0.88) / 0.88;                   % 2b: Cobertura polar máxima <= 0.88
        (r.R_re_min - r.Dre/2) / (r.Dre/2);          % 3: Rotor en V cabe en Dre/2
        r.B_cd_calc / p.Bcd - 1;                     % 4: Saturación diente
        r.B_y_calc  / p.By  - 1;                     % 5: Saturación yugo estator
        r.B_ry_calc / p.Bry - 1;                     % 6: Saturación yugo rotor
        r.Is_RMS / p.Imax - 1;                       % 7: Límite corriente inversor
        r.S_cond / min(r.S_cond_lim, 4.5) - 1;       % 8: Límite sección cable
        (p.T_min - r.Te) / p.T_min                   % 9: Par mínimo objetivo
    ];
end