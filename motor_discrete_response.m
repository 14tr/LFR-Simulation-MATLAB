function [] = motor_discrete_response(motor_tf, target_speed, KP, KI, KD, tim_req, t, OS, err_req, K, pf, lpf, db_in, ff, aw, T_samp)
    % Input: motor_tf: Motor transfer function
    %        target_speed: Setpoint speed (rpm) to be simulated
    %        KP, KI, KD: Controller gains
    %        tim_req: Time criteria (Settling, Rise, Time Constant)
    %        t: Time criteria value (s)
    %        OS: Overshoot (%)
    %        err_req: Error constant type based on system's order
    %        (Position, Velocity, Acceleration, Jerk)
    %        K: Error constant value
    %        pf: Prefilter transfer function, [] or 0 to not use, 1 for auto
    %        lpf: Low-pass filter transfer function, [] or 0 to not use
    %        db_in: Physical motor deadband (% PWM)
    %        ff: 1 to use feedforward, [] or other values to not use
    %        aw: 1 to use anti wind-up for control effort, [] or other values to not use
    %        T_samp: Discrete sampling time (s)
    % Output: Result are saved in folder named: Motor_Disc_Sim_date (Date format: DD/MM/YY)
    %        Plots saved as xxxx.jpg/.fig/.svg/.pdf and reports saved as motor_discrete_response.txt

    if nargin < 11, pf     = []; end
    if nargin < 12, lpf    = []; end
    if nargin < 13, db_in  = []; end
    if nargin < 14, ff     = []; end
    if nargin < 15, aw     = []; end
    if nargin < 16, T_samp = []; end

    % Refresh virtual drive handle & use an absolute path for Google Drive for Desktop
    cd(pwd);
    data_folder = fullfile(pwd, sprintf('Motor_Disc_Sim_%s', datestr(now, 'dd_mm_yy')));
    folder_name = sprintf('Motor_Disc_Sim_%s', datestr(now, 'dd/mm/yy'));
    if ~exist(data_folder, 'dir')
        mkdir(data_folder);
    end

    % Physical hardware setup
    u_pwm_min = 0.0;   % Lower hardware PWM saturation limit (%)
    u_pwm_max = 100.0; % Upper hardware PWM saturation limit (%)

    if isempty(db_in)
        u_deadband = 0.0;
    elseif abs(db_in) > 50.0
        error("Deadband too large (> 50%% PWM). Please retry a more appropriate deadband.");
    else
        u_deadband = abs(db_in);
    end

    if isempty(target_speed)
        target_speed = 500.0;
    elseif target_speed > 620 || target_speed <= 0
        error("Cannot reach this value, please choose target_speed in (0, 620] RPM.");
    end

    if isempty(T_samp)
        T_samp = 0.016;
    elseif T_samp <= 0
        error("Invalid T_samp. Please choose a strictly positive sampling time (T_samp > 0).");
    end

    use_ff          = (~isempty(ff) && ff == 1);
    use_anti_windup = (~isempty(aw) && aw == 1);

    if isempty(KP), KP = 0; end
    if isempty(KI), KI = 0; end
    if isempty(KD), KD = 0; end

    if KP == 0 && KI == 0 && KD == 0
        error("All controller gains (KP, KI, KD) are zero.");
    end

    % Control loop transfer functions
    s = tf('s');

    if isempty(motor_tf)
        motor_tf = 6.36 / (0.39 * s + 1);
    elseif ischar(motor_tf) || isstring(motor_tf)
        motor_tf = eval(regexprep(char(motor_tf), {'(\d|\))\s*s', '(\d|s|\))\s*\('}, {'$1*s', '$1*('}));
    else
        motor_tf = tf(motor_tf);
    end

    % Safely parse prefilter pf ([], 0 -> disabled; 1 -> auto zero-canceling filter)
    has_pf = true;
    if isempty(pf) || (isnumeric(pf) && isscalar(pf) && pf <= 0)
        has_pf = false;
        pf     = tf(1, 1);
    elseif isnumeric(pf) && isscalar(pf) && pf == 1
        if KI > 0 && KD == 0
            zc = round(KI / max(KP, 1e-6), 2);
            pf = zc / (s + zc);
        elseif KD > 0 && KI == 0
            zc = round(KP / max(KD, 1e-6), 2);
            pf = zc / (s + zc);
        elseif KI > 0 && KD > 0
            pf = KI / (KD * s^2 + KP * s + KI);
        else
            has_pf = false;
            pf     = tf(1, 1);
        end
    elseif ischar(pf) || isstring(pf)
        pf_str = strtrim(char(pf));
        if isempty(pf_str) || strcmp(pf_str, '0')
            has_pf = false;
            pf     = tf(1, 1);
        else
            pf = eval(regexprep(pf_str, {'(\d|\))\s*s', '(\d|s|\))\s*\('}, {'$1*s', '$1*('}));
        end
    else
        pf = tf(pf);
        if isempty(pole(pf)) && isequal(dcgain(pf), 1)
            has_pf = false;
        end
    end

    % Safely parse low-pass filter lpf ([], 0 -> disabled)
    has_lpf = true;
    if isempty(lpf) || (isnumeric(lpf) && isscalar(lpf) && lpf <= 0)
        has_lpf = false;
        lpf     = tf(1, 1);
    elseif ischar(lpf) || isstring(lpf)
        lpf_str = strtrim(char(lpf));
        if isempty(lpf_str) || strcmp(lpf_str, '0')
            has_lpf = false;
            lpf     = tf(1, 1);
        else
            lpf = eval(regexprep(lpf_str, {'(\d|\))\s*s', '(\d|s|\))\s*\('}, {'$1*s', '$1*('}));
        end
    else
        lpf = tf(lpf);
        if isempty(pole(lpf)) && isequal(dcgain(lpf), 1)
            has_lpf = false;
        end
    end

    if isempty(err_req) || strlength(string(err_req)) == 0
        err_req = "VELOCITY";
    end

    if isempty(K) || K <= 0
        K = 50.0;
    end

    % Run default discrete Step simulation + requested error-constant simulation
    [t_vec, r_t, e_t, i_t, r_p, e_p, i_p, err_sim] = sim_result( ...
        motor_tf, target_speed, KP, KI, KD, tim_req, t, OS, err_req, K, ...
        pf, lpf, has_pf, has_lpf, u_pwm_min, u_pwm_max, u_deadband, use_ff, use_anti_windup, ...
        T_samp, data_folder, folder_name);

    % Plot default discrete Step figures + requested error-constant figures
    plot_response(t_vec, target_speed, r_t, e_t, i_t, r_p, e_p, i_p, err_sim, data_folder);
end

% Backward Euler (BE) discretization helper: substitutes s = (z - 1) / (t_s * z)
function sys_z = c2d_be(sys_s, t_s)
    [num_s, den_s] = tfdata(tf(sys_s), 'v');
    N     = max(length(num_s), length(den_s)) - 1;
    num_p = [zeros(1, N + 1 - length(num_s)), num_s];
    den_p = [zeros(1, N + 1 - length(den_s)), den_s];

    num_z = zeros(1, N + 1);
    den_z = zeros(1, N + 1);

    for idx = 0:N
        p_z_minus_1 = poly(ones(1, N - idx));
        term        = (t_s ^ idx) * [p_z_minus_1, zeros(1, idx)];
        num_z       = num_z + num_p(idx + 1) * term;
        den_z       = den_z + den_p(idx + 1) * term;
    end

    num_z = num_z / den_z(1);
    den_z = den_z / den_z(1);
    sys_z = tf(num_z, den_z, t_s);
end

% Simulation result function
function [t_vec, r_t, e_t, i_t, r_p, e_p, i_p, err_sim] = sim_result( ...
    m_tf, t_sp, KP, KI, KD, t_req, t_val, os, e_req, e_val, ...
    pf_tf, lpf_tf, has_pf, has_lpf, u_min, u_max, u_db, has_ff, has_aw, ...
    t_s, folder, fo_name)

    % Extract 1st-order motor parameters: K_plant / (tau_open * s + 1)
    [num_Gm, den_Gm] = tfdata(m_tf, 'v');
    K_plant  = num_Gm(end) / den_Gm(end);
    tau_open = den_Gm(1)   / den_Gm(end);

    % Extract feedback LPF time constant ONLY if LPF is enabled
    tau_lpf = 0.0;
    if has_lpf
        [~, den_lpf] = tfdata(lpf_tf, 'v');
        if length(den_lpf) >= 2 && den_lpf(1) > 0
            tau_lpf = den_lpf(1) / den_lpf(end);
        end
    end

    % Discretize plant (ZOH) and prefilter, feedback LPF, and PI controller via Backward Euler (BE)
    m_tf_z   = c2d(m_tf, t_s, 'zoh');
    pf_tf_z  = c2d_be(pf_tf,  t_s);
    lpf_tf_z = c2d_be(lpf_tf, t_s);

    if KD == 0
        C_tf_z = pid(KP, KI, 0, 0, t_s, 'IFormula', 'BackwardEuler');
    else
        C_tf_z = pid(KP, KI, KD, 0, t_s, ...
                     'IFormula', 'BackwardEuler', 'DFormula', 'BackwardEuler');
    end
    C_tf_z = tf(C_tf_z);

    % Closed-loop transfer functions with LPF on the feedback path
    if has_lpf
        loop_cl_z = feedback(C_tf_z * m_tf_z, lpf_tf_z);
        u_loop_z  = feedback(C_tf_z, m_tf_z * lpf_tf_z);
    else
        loop_cl_z = feedback(C_tf_z * m_tf_z, 1);
        u_loop_z  = feedback(C_tf_z, m_tf_z);
    end

    if has_pf
        cl_z       = minreal(pf_tf_z * loop_cl_z);
        input_cl_z = minreal(pf_tf_z * u_loop_z);
    else
        cl_z       = minreal(loop_cl_z);
        input_cl_z = minreal(u_loop_z);
    end

    % Simulation configuration
    t_sim   = 5.00;
    sim_dur = (0 : t_s : t_sim)';
    sp_vec  = t_sp * ones(size(sim_dur));

    % 1. Default Theoretical Discrete Step simulation
    [r_t, t_vec] = step(t_sp * cl_z, sim_dur);
    [i_t, ~]     = step(t_sp * input_cl_z, sim_dur);

    e_t   = sp_vec - r_t;
    e_pct = (e_t / t_sp) * 100;

    info_t     = stepinfo(r_t, t_vec, t_sp, 'SettlingTimeThreshold', 0.02);
    Ts_t       = info_t.SettlingTime;
    Tr_t       = info_t.RiseTime;
    OS_t       = info_t.Overshoot;
    max_t_rpm  = info_t.Peak;
    max_t_time = info_t.PeakTime;
    ess_t      = abs(e_t(end));
    ess_t_pct  = abs(e_pct(end));

    % Theoretical total error metrics
    MSE_t       = mean(e_t.^2);
    RMSE_t      = sqrt(MSE_t);
    MAE_t       = mean(abs(e_t));
    RMAE_t_sqrt = sqrt(MAE_t);
    IAE_t       = trapz(t_vec, abs(e_t));
    ISE_t       = trapz(t_vec, e_t.^2);
    ITAE_t      = trapz(t_vec, t_vec .* abs(e_t));

    % Theoretical steady-state error metrics
    if ~isnan(Ts_t) && (Ts_t < t_sim)
        t_ss_t_start = Ts_t;
    else
        t_ss_t_start = 0.5 * t_sim;
    end

    ss_start       = (t_vec >= t_ss_t_start);
    MSE_t_ss       = mean(e_t(ss_start).^2);
    RMSE_t_ss      = sqrt(MSE_t_ss);
    MAE_t_ss       = mean(abs(e_t(ss_start)));
    RMAE_t_ss_sqrt = sqrt(MAE_t_ss);

    % Theoretical control effort metrics
    i_t_int  = i_t(1);
    i_t_max  = max(i_t);
    i_t_min  = min(i_t);
    i_t_ss   = i_t(end);
    i_cal_ss = t_sp / K_plant;
    MAE_i_t  = mean(abs(i_t));
    MSE_i_t  = mean(i_t.^2);
    RMS_i_t  = sqrt(MSE_i_t);
    IS_i_t   = trapz(t_vec, i_t.^2);
    IA_i_t   = trapz(t_vec, abs(i_t));
    TV_i_t   = sum(abs(diff(i_t)));

    % 2. Default Physical Discrete Step simulation (apply BE PF only if has_pf is true)
    if has_pf
        [pf_sp, ~] = step(t_sp * pf_tf_z, t_vec);
    else
        pf_sp = sp_vec;
    end
    [r_p, e_p, i_p, ~] = run_phys_disc_motor(t_vec, t_s, sp_vec, pf_sp, K_plant, tau_open, tau_lpf, KP, KI, KD, u_min, u_max, u_db, has_ff, has_aw);

    info_p  = stepinfo(r_p, t_vec, t_sp, 'SettlingTimeThreshold', 0.02);
    Ts_p    = info_p.SettlingTime;
    Tr_p    = info_p.RiseTime;
    OS_p    = info_p.Overshoot;
    Peak_p  = info_p.Peak;
    ess_p   = abs(e_p(end));
    RMSE_p  = sqrt(mean(e_p.^2));
    MAE_p   = mean(abs(e_p));
    i_p_max = max(i_p);
    i_p_min = min(i_p);
    i_p_ss  = i_p(end);
    RMS_i_p = sqrt(mean(i_p.^2));

    % 3. Discrete Error-Constant Waveform Simulation (Ramp Input for VELOCITY / Kv check)
    err_type = upper(strtrim(string(e_req)));
    switch err_type
        case {"VELOCITY", "POSITION"}
            err_type   = "VELOCITY";
            wf_name    = "Ramp";
            A_coeff    = t_sp / t_sim;                       % Slope [RPM/s] reaching t_sp at t_sim
            sp_err     = A_coeff * t_vec;
            K_ach      = (KI > 0) * (K_plant * KI);          % Velocity constant Kv [s^-1]
            ess_theory = A_coeff / max(K_ach, 1e-9);
            ess_req    = A_coeff / max(e_val, 1e-9);

        case "ACCELERATION"
            wf_name    = "Parabola";
            A_coeff    = 2.0 * t_sp / (t_sim^2);             % Accel [RPM/s^2] reaching t_sp at t_sim
            sp_err     = 0.5 * A_coeff * (t_vec.^2);
            K_ach      = 0.0;                                % Type 0/1 motor loop has Ka = 0
            ess_theory = Inf;
            ess_req    = A_coeff / max(e_val, 1e-9);

        case "JERK"
            wf_name    = "Cubic";
            A_coeff    = 6.0 * t_sp / (t_sim^3);             % Jerk [RPM/s^3] reaching t_sp at t_sim
            sp_err     = (1.0 / 6.0) * A_coeff * (t_vec.^3);
            K_ach      = 0.0;
            ess_theory = Inf;
            ess_req    = A_coeff / max(e_val, 1e-9);

        otherwise
            error("Unknown err_req '%s'. Choose 'POSITION', 'VELOCITY', 'ACCELERATION', or 'JERK'.", string(e_req));
    end

    if has_pf
        pf_sp_err = lsim(pf_tf_z, sp_err, t_vec);
    else
        pf_sp_err = sp_err;
    end

    r_t_err = lsim(cl_z,       sp_err, t_vec);
    i_t_err = lsim(input_cl_z, sp_err, t_vec);
    e_t_err = sp_err - r_t_err;

    if has_lpf
        r_t_lpf_err = lsim(lpf_tf_z, r_t_err, t_vec);
    else
        r_t_lpf_err = r_t_err;
    end
    e_t_ctrl_err = pf_sp_err - r_t_lpf_err;

    [r_p_err, e_p_err, i_p_err, e_p_ctrl_err] = run_phys_disc_motor( ...
        t_vec, t_s, sp_err, pf_sp_err, K_plant, tau_open, tau_lpf, KP, KI, KD, u_min, u_max, u_db, has_ff, has_aw);

    err_sim = struct('need_plot',  true,         'err_type',   err_type, ...
                     'wf_name',    wf_name,      'A_coeff',    A_coeff, ...
                     'K_ach',      K_ach,        'K_req',      e_val, ...
                     'ess_theory', ess_theory,   'ess_req',    ess_req, ...
                     'has_lpf',    has_lpf,      'sp',         sp_err,     'pf_sp', pf_sp_err, ...
                     'r_t',        r_t_err,      'e_t',        e_t_err,    'e_t_ctrl', e_t_ctrl_err, 'i_t', i_t_err, ...
                     'r_p',        r_p_err,      'e_p',        e_p_err,    'e_p_ctrl', e_p_ctrl_err, 'i_p', i_p_err);

    % 4. Print & Save Report (motor_discrete_response.txt)
    report_lines = {
        '========================================================================';
        sprintf('  MOTOR DISCRETE RESPONSE REPORT (%s)', fo_name);
        '========================================================================';
        sprintf('  Target Speed        : %.2f RPM | Plant: K = %.4f, tau = %.4f s', t_sp, K_plant, tau_open);
        sprintf('  Sampling Time       : T_samp = %.5f s (%.2f ms) | f_s = %.2f Hz', t_s, t_s * 1000, 1 / t_s);
        sprintf('  Design Specs        : %s = %.3f s, OS = %.2f%%, %s K = %.2f', string(t_req), t_val, os, string(e_req), e_val);
        sprintf('  Controller Gains    : KP = %.4f, KI = %.4f, KD = %.4f | PF (BE) = %d, LPF (BE) = %d', KP, KI, KD, has_pf, has_lpf);
        sprintf('  Hardware Settings   : Deadband = %.2f%%, FF = %d, Anti-Windup = %d', u_db, has_ff, has_aw);
        '------------------------------------------------------------------------';
        '  [1] THEORETICAL DISCRETE STEP (UNCLAMPED) METRICS:';
        sprintf('      Ts (2%%) = %.4f s | Tr = %.4f s | OS = %.2f%% (Peak = %.2f RPM at %.4f s)', Ts_t, Tr_t, OS_t, max_t_rpm, max_t_time);
        sprintf('      Steady-State Err: %.5f RPM (%.5f%%)', ess_t, ess_t_pct);
        sprintf('      MSE = %.4f | RMSE = %.4f | MAE = %.4f (RMAE_sqrt = %.4f)', ...
                MSE_t, RMSE_t, MAE_t, RMAE_t_sqrt);
        sprintf('      IAE = %.4f | ISE = %.4f | ITAE = %.4f', IAE_t, ISE_t, ITAE_t);
        sprintf('      Steady-State    : MSE_ss = %.5f, RMSE_ss = %.5f, MAE_ss = %.5f (RMAE_ss_sqrt = %.5f)', ...
                MSE_t_ss, RMSE_t_ss, MAE_t_ss, RMAE_t_ss_sqrt);
        sprintf('      Control Effort  : u[0] = %.2f%%, Max = %.2f%%, Min = %.2f%%, u_ss = %.2f%% (Theory = %.2f%%)', ...
                i_t_int, i_t_max, i_t_min, i_t_ss, i_cal_ss);
        sprintf('      Effort Metrics  : MAE_u = %.2f%%, MSE_u = %.2f, RMS_u = %.2f%%, IS = %.2f, IA = %.2f, TV = %.2f', ...
                MAE_i_t, MSE_i_t, RMS_i_t, IS_i_t, IA_i_t, TV_i_t);
        '------------------------------------------------------------------------';
        '  [2] PHYSICAL DISCRETE STEP (CLAMPED [0, 100%] PWM) METRICS:';
        sprintf('      Ts (2%%) = %.4f s | Tr = %.4f s | OS = %.2f%% (Peak = %.2f RPM)', Ts_p, Tr_p, OS_p, Peak_p);
        sprintf('      Steady-State Err: %.5f RPM | RMSE = %.4f RPM | MAE = %.4f RPM', ess_p, RMSE_p, MAE_p);
        sprintf('      Clamped PWM     : Max = %.2f%%, Min = %.2f%%, RMS = %.2f%%, u_ss = %.2f%%', i_p_max, i_p_min, RMS_i_p, i_p_ss);
        '------------------------------------------------------------------------';
        sprintf('  [3] ERROR CONSTANT VERIFICATION (%s -> %s Input, Coeff A = %.2f):', err_type, wf_name, A_coeff);
        sprintf('      Achieved K = %.4f (Required K = %.4f) | Theoretical ess = %.4f RPM (Normalized 1/K = %.4f)', ...
                K_ach, e_val, ess_theory, ess_theory / max(A_coeff, 1e-9));
        sprintf('      Summing-Junction Error (pf_sp[k] - y_lpf[k]) at t = %.2f s: Theory = %.4f RPM | Physical = %.4f RPM', ...
                t_sim, abs(err_sim.e_t_ctrl(end)), abs(err_sim.e_p_ctrl(end)));
        sprintf('      Output Error (sp[k] - y[k]) at t = %.2f s: Theory = %.4f RPM (Norm = %.4f) | Physical = %.4f RPM (Norm = %.4f)', ...
                t_sim, abs(err_sim.e_t(end)), abs(err_sim.e_t(end)) / max(A_coeff, 1e-9), ...
                abs(err_sim.e_p(end)), abs(err_sim.e_p(end)) / max(A_coeff, 1e-9));
        '========================================================================'
    };

    for idx = 1:length(report_lines)
        fprintf('%s\n', report_lines{idx});
    end

    fid = fopen(fullfile(folder, 'motor_discrete_response.txt'), 'w');
    if fid ~= -1
        for idx = 1:length(report_lines)
            fprintf(fid, '%s\n', report_lines{idx});
        end
        fclose(fid);
    end
end

% Physical discrete time-domain motor simulation loop helper (BE LPF on feedback path)
function [r_p, e_p, i_p, e_ctrl_vec] = run_phys_disc_motor(t_vec, t_s, sp_vec, pf_sp, K_plant, tau_open, tau_lpf, KP, KI, KD, u_min, u_max, u_db, has_ff, has_aw)
    N_pts         = length(t_vec);
    r_p           = zeros(N_pts, 1);
    i_p           = zeros(N_pts, 1);
    e_p           = zeros(N_pts, 1);
    e_ctrl_vec    = zeros(N_pts, 1);
    alpha_p       = exp(-t_s / tau_open);
    beta_p        = K_plant * (1 - alpha_p);
    r_lpf         = 0.0;
    integral_err  = 0.0;
    err_ctrl_prev = 0.0;

    for k = 1:N_pts
        if k > 1
            u_prev = i_p(k-1);
            if abs(u_prev) <= u_db
                u_eff = 0.0;
            else
                u_eff = u_prev - sign(u_prev) * u_db;
            end

            r_p(k) = alpha_p * r_p(k-1) + beta_p * u_eff;
        end

        % Feedback Low-Pass Filter via Backward Euler: r_lpf[k] = alpha * r_lpf[k-1] + (1 - alpha) * r_p[k]
        if tau_lpf > 0
            r_lpf = (tau_lpf * r_lpf + t_s * r_p(k)) / (tau_lpf + t_s);
        else
            r_lpf = r_p(k);
        end

        e_p(k)        = sp_vec(k) - r_p(k);                             % Real error compared to true setpoint
        err_ctrl      = pf_sp(k)  - r_lpf;                              % Summing-junction controller error
        e_ctrl_vec(k) = err_ctrl;

        dI            = err_ctrl * t_s;
        integral_temp = integral_err + dI;

        if k == 1
            D_term = 0.0;
        else
            D_term = KD * (err_ctrl - err_ctrl_prev) / t_s;
        end

        u_ff = 0.0;
        if has_ff
            u_ff = u_db * sign(sp_vec(k));
        end

        unsat_u = KP * err_ctrl + KI * integral_temp + D_term + u_ff;
        sat_u   = min(max(unsat_u, u_min), u_max);

        if has_aw
            if (unsat_u - sat_u) * err_ctrl <= 0.0
                integral_err = integral_temp;
            end
        else
            integral_err = integral_temp;
        end

        i_p(k)        = sat_u;
        err_ctrl_prev = err_ctrl;
    end
end

% Simulation plot function
function [] = plot_response(t_vec, t_sp, r_t, e_t, i_t, r_p, e_p, i_p, err_sim, folder)

    % 1-3. Default Theoretical Discrete Step plots
    fig1 = figure('Name', 'Theoretical Discrete Speed Step Response', 'Color', 'w');
    hold on; grid on; box on;
    yline(t_sp, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint');
    stairs(t_vec, r_t, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Theoretical Discrete Response');
    xlabel('Time (s)'); ylabel('Speed (RPM)');
    title('Theoretical Discrete Motor Speed Step Response');
    legend('Location', 'southeast');
    save_all_formats(fig1, folder, 'theory_discrete_speed_step_response');

    fig2 = figure('Name', 'Theoretical Discrete Tracking Error', 'Color', 'w');
    hold on; grid on; box on;
    yline(0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Zero Error');
    stairs(t_vec, e_t, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Theoretical Discrete Error');
    xlabel('Time (s)'); ylabel('Error (RPM)');
    title('Theoretical Discrete Motor Speed Tracking Error');
    legend('Location', 'northeast');
    save_all_formats(fig2, folder, 'theory_discrete_tracking_error');

    fig3 = figure('Name', 'Theoretical Discrete Control Effort', 'Color', 'w');
    hold on; grid on; box on;
    yline(100, 'k:', 'LineWidth', 1.2, 'DisplayName', 'PWM Limit (0-100%)');
    yline(0, 'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    stairs(t_vec, i_t, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Theoretical Discrete Effort u[k]');
    xlabel('Time (s)'); ylabel('Control Effort (% PWM)');
    title('Theoretical Discrete Control Effort u[k]');
    legend('Location', 'northeast');
    save_all_formats(fig3, folder, 'theory_discrete_control_input');

    % 4-6. Default Physical Discrete Step plots
    fig4 = figure('Name', 'Physical Discrete Speed Step Response', 'Color', 'w');
    hold on; grid on; box on;
    yline(t_sp, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint');
    stairs(t_vec, r_p, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Physical Clamped Discrete Response');
    xlabel('Time (s)'); ylabel('Speed (RPM)');
    title('Physical Discrete Motor Speed Step Response');
    legend('Location', 'southeast');
    save_all_formats(fig4, folder, 'real_discrete_speed_step_response');

    fig5 = figure('Name', 'Physical Discrete Tracking Error', 'Color', 'w');
    hold on; grid on; box on;
    yline(0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Zero Error');
    stairs(t_vec, e_p, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Physical Clamped Discrete Error');
    xlabel('Time (s)'); ylabel('Error (RPM)');
    title('Physical Discrete Motor Speed Tracking Error');
    legend('Location', 'northeast');
    save_all_formats(fig5, folder, 'real_discrete_tracking_error');

    fig6 = figure('Name', 'Physical Discrete Control Effort', 'Color', 'w');
    hold on; grid on; box on;
    yline(100, 'k:', 'LineWidth', 1.2, 'DisplayName', 'PWM Limit (0-100%)');
    yline(0,   'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    stairs(t_vec, i_p, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Physical Clamped Discrete PWM');
    xlabel('Time (s)'); ylabel('Control Input (% PWM)');
    title('Physical Discrete Control Effort u[k]');
    legend('Location', 'northeast');
    save_all_formats(fig6, folder, 'real_discrete_control_input');

    % 7-12. Separated Theoretical and Physical Discrete Ramp / Error-Constant plots supporting Kv check
    if err_sim.need_plot
        wf_lower = lower(char(err_sim.wf_name));

        % 7. Theoretical Discrete Waveform Tracking Response
        fig7 = figure('Name', sprintf('Theoretical Discrete %s (%s) Tracking Response', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        stairs(t_vec, err_sim.sp,  'k--', 'LineWidth', 1.2, 'DisplayName', sprintf('%s Setpoint (A = %.1f RPM/s)', err_sim.wf_name, err_sim.A_coeff));
        stairs(t_vec, err_sim.r_t, 'b-',  'LineWidth', 1.8, 'DisplayName', 'Theoretical Discrete Response');
        xlabel('Time (s)'); ylabel('Speed (RPM)');
        title(sprintf('Theoretical Discrete Motor %s Tracking Response (%s Error Check, K_v = %.2f s^{-1})', err_sim.wf_name, err_sim.err_type, err_sim.K_ach));
        legend('Location', 'northwest');
        save_all_formats(fig7, folder, sprintf('theory_discrete_%s_tracking_response', wf_lower));

        % 8. Theoretical Discrete Waveform Tracking Error
        fig8 = figure('Name', sprintf('Theoretical Discrete %s (%s) Tracking Error', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        yline(0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Zero Error');
        stairs(t_vec, err_sim.e_t, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Output Error (r[k] - y[k])');
        if err_sim.has_lpf
            stairs(t_vec, err_sim.e_t_ctrl, 'c-.', 'LineWidth', 1.5, 'DisplayName', 'Summing-Junction Error (r_{pf}[k] - y_{lpf}[k])');
        end
        if isfinite(err_sim.ess_theory)
            yline(err_sim.ess_theory, 'm--', 'LineWidth', 1.3, ...
                  'DisplayName', sprintf('Theoretical e_{ss} = A/K_v = %.3f RPM', err_sim.ess_theory));
        end
        xlabel('Time (s)'); ylabel('Error (RPM)');
        title(sprintf('Theoretical Discrete Motor %s Tracking Error (%s Error Check)', err_sim.wf_name, err_sim.err_type));
        legend('Location', 'northeast');
        save_all_formats(fig8, folder, sprintf('theory_discrete_%s_tracking_error', wf_lower));

        % 9. Theoretical Discrete Waveform Control Effort
        fig9 = figure('Name', sprintf('Theoretical Discrete %s (%s) Control Effort', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        yline(100, 'k:', 'LineWidth', 1.2, 'DisplayName', 'PWM Limit (0-100%)');
        yline(0,   'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        stairs(t_vec, err_sim.i_t, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Theoretical Discrete Ramp Effort u[k]');
        xlabel('Time (s)'); ylabel('Control Effort (% PWM)');
        title(sprintf('Theoretical Discrete Motor %s Control Effort u[k] (%s Error Check)', err_sim.wf_name, err_sim.err_type));
        legend('Location', 'northwest');
        save_all_formats(fig9, folder, sprintf('theory_discrete_%s_control_input', wf_lower));

        % 10. Physical Discrete Waveform Tracking Response
        fig10 = figure('Name', sprintf('Physical Discrete %s (%s) Tracking Response', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        stairs(t_vec, err_sim.sp,  'k--', 'LineWidth', 1.2, 'DisplayName', sprintf('%s Setpoint (A = %.1f RPM/s)', err_sim.wf_name, err_sim.A_coeff));
        stairs(t_vec, err_sim.r_p, 'r-',  'LineWidth', 1.8, 'DisplayName', 'Physical Clamped Discrete Response');
        xlabel('Time (s)'); ylabel('Speed (RPM)');
        title(sprintf('Physical Discrete Motor %s Tracking Response (%s Error Check, K_v = %.2f s^{-1})', err_sim.wf_name, err_sim.err_type, err_sim.K_ach));
        legend('Location', 'northwest');
        save_all_formats(fig10, folder, sprintf('real_discrete_%s_tracking_response', wf_lower));

        % 11. Physical Discrete Waveform Tracking Error
        fig11 = figure('Name', sprintf('Physical Discrete %s (%s) Tracking Error', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        yline(0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Zero Error');
        stairs(t_vec, err_sim.e_p, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Physical Output Error (r[k] - y[k])');
        if err_sim.has_lpf
            stairs(t_vec, err_sim.e_p_ctrl, 'm-.', 'LineWidth', 1.5, 'DisplayName', 'Summing-Junction Error (r_{pf}[k] - y_{lpf}[k])');
        end
        if isfinite(err_sim.ess_theory)
            yline(err_sim.ess_theory, 'k:', 'LineWidth', 1.4, ...
                  'DisplayName', sprintf('Theoretical e_{ss} = A/K_v = %.3f RPM', err_sim.ess_theory));
        end
        xlabel('Time (s)'); ylabel('Error (RPM)');
        title(sprintf('Physical Discrete Motor %s Tracking Error (%s Error Check)', err_sim.wf_name, err_sim.err_type));
        legend('Location', 'northeast');
        save_all_formats(fig11, folder, sprintf('real_discrete_%s_tracking_error', wf_lower));

        % 12. Physical Discrete Waveform Control Effort
        fig12 = figure('Name', sprintf('Physical Discrete %s (%s) Control Effort', err_sim.wf_name, err_sim.err_type), 'Color', 'w');
        hold on; grid on; box on;
        yline(100, 'k:', 'LineWidth', 1.2, 'DisplayName', 'PWM Limit (0-100%)');
        yline(0,   'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        stairs(t_vec, err_sim.i_p, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Physical Clamped Discrete Ramp PWM u[k]');
        xlabel('Time (s)'); ylabel('Control Input (% PWM)');
        title(sprintf('Physical Discrete Motor %s Control Effort u[k] (%s Error Check)', err_sim.wf_name, err_sim.err_type));
        legend('Location', 'northwest');
        save_all_formats(fig12, folder, sprintf('real_discrete_%s_control_input', wf_lower));
    end
end

% Save plots as wanted format function (Google-Drive-safe via local tempdir staging)
function [] = save_all_formats(fig_h, f_path, f_name)
    if ~exist(f_path, 'dir')
        mkdir(f_path);
    end

    set(fig_h, 'Units', 'inches');
    fig_pos = get(fig_h, 'Position');
    set(fig_h, 'PaperUnits', 'inches', ...
               'PaperSize', [fig_pos(3), fig_pos(4)], ...
               'PaperPosition', [0, 0, fig_pos(3), fig_pos(4)], ...
               'PaperPositionMode', 'manual');

    ax_list = findall(fig_h, 'Type', 'axes');
    for k = 1:length(ax_list)
        if isprop(ax_list(k), 'Toolbar') && ~isempty(ax_list(k).Toolbar)
            ax_list(k).Toolbar.Visible = 'off';
        end
    end

    drawnow;

    tmp_base = tempname(tempdir);
    tmp_jpg  = [tmp_base, '.jpg'];
    tmp_pdf  = [tmp_base, '.pdf'];
    tmp_svg  = [tmp_base, '.svg'];
    tmp_fig  = [tmp_base, '.fig'];

    saveas(fig_h, tmp_jpg);
    saveas(fig_h, tmp_pdf);
    saveas(fig_h, tmp_svg);
    savefig(fig_h, tmp_fig);

    exts = {'.jpg', '.pdf', '.svg', '.fig'};
    tmps = {tmp_jpg, tmp_pdf, tmp_svg, tmp_fig};

    for i = 1:length(exts)
        dst_file = fullfile(f_path, [f_name, exts{i}]);
        for attempt = 1:3
            [ok, ~] = copyfile(tmps{i}, dst_file, 'f');
            if ok
                break;
            end
            pause(0.2);
        end
        if exist(tmps{i}, 'file')
            delete(tmps{i});
        end
    end
end