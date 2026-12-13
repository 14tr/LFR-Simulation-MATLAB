function [] = robot_discrete_response(motor_tf, Kp_m, Ki_m, Kd_m, pf_m, lpf_m, Kp_w, Ki_w, Kd_w, lpf_w, Kp_v, Ki_v, Kd_v, v_M, d_sensor, route_name, pd_mode, db_in, ff_m, aw_m, aw_out, T_samp_in, T_samp_out, skip_motor_tf)
    % Input: motor_tf: Inner motor transfer function(s) [Right, Left]
    %                  - [] -> default dual motors (Report Eq. 1-17): {7.04/(0.09s+1), 8.79/(0.09s+1)}
    %                  - single tf/string -> applied to both Right & Left motors
    %                  - 2-element cell {tf_R, tf_L}, string array, or 1x2 tf -> separate Right & Left
    %                  - 1, '1', or 'skip' -> skip motor TF (treat inner motor as ideal gain 1)
    %        Kp_m, Ki_m, Kd_m: Inner motor gains (scalar or [Right, Left]; default [1.20, 0.98], [7.95, 6.38], [0, 0])
    %        pf_m: Inner motor prefilter TF ([] or 0 to disable, 1 for auto per motor, single or {pf_R, pf_L})
    %        lpf_m: Inner motor feedback LPF TF ([] or 1 for report alpha=0.75 wc=33.33 rad/s, 0 to disable, single or {lpf_R, lpf_L})
    %        Kp_w, Ki_w, Kd_w: Outer steering gains in motor-shaft RPM units (default Report p.23: 3255.65, 0, 562.57)
    %        lpf_w: Outer steering derivative filter ([] or 1 for report App. III.2 alpha=0.75 -> tau_f=0.00667 s, 0 to disable, scalar tau_f, or tf/string)
    %        Kp_v, Ki_v, Kd_v: Outer driving braking gains in motor-shaft RPM units (default: 0, 0, 0 -> pure constant cruise v_M)
    %        v_M: Nominal cruise velocity (m/s, default 1.00)
    %        d_sensor: Look-ahead distance from axle midpoint O' to tracking point S (m, default 0.065)
    %        route_name: Map route ('CASE_1_RIGHT' or 'CASE_2_LEFT')
    %        pd_mode: Steering structure ('1DOF' or '2DOF')
    %        db_in: Physical motor deadband (% PWM, scalar or [Right, Left]; default App. III.1 slow-decay [12.0, 23.0])
    %        ff_m: 1 to use inner motor deadband feedforward, other values to not use
    %        aw_m: 1 to use inner motor anti-windup, other values to not use
    %        aw_out: 1 to use outer driving anti-windup, other values to not use
    %        T_samp_in: Inner motor loop sampling time (s, default 0.010)
    %        T_samp_out: Outer steering/driving loop sampling time (s, default 0.020)
    %        skip_motor_tf: 1 to skip inner motor TF (default 1), 0 to simulate dual motors (optional)
    % Output: Saved in folder Robot_Disc_Sim_<route_name>_DD_MM_YY as report-ready vector .pdf & .svg + .txt summary

    if nargin < 1,  motor_tf      = []; end
    if nargin < 2,  Kp_m          = []; end
    if nargin < 3,  Ki_m          = []; end
    if nargin < 4,  Kd_m          = []; end
    if nargin < 5,  pf_m          = 0;  end
    if nargin < 6,  lpf_m         = []; end
    if nargin < 7,  Kp_w          = []; end
    if nargin < 8,  Ki_w          = []; end
    if nargin < 9,  Kd_w          = []; end
    if nargin < 10, lpf_w         = []; end
    if nargin < 11, Kp_v          = []; end
    if nargin < 12, Ki_v          = []; end
    if nargin < 13, Kd_v          = []; end
    if nargin < 14, v_M           = []; end
    if nargin < 15, d_sensor      = []; end
    if nargin < 16, route_name    = []; end
    if nargin < 17, pd_mode       = []; end
    if nargin < 18, db_in         = []; end
    if nargin < 19, ff_m          = 0;  end
    if nargin < 20, aw_m          = 1;  end
    if nargin < 21, aw_out        = 1;  end
    if nargin < 22, T_samp_in     = []; end
    if nargin < 23, T_samp_out    = []; end
    if nargin < 24 || isempty(skip_motor_tf)
        skip_motor_tf = 1;
    end

    % Physical hardware & robot geometry matching Baocao.pdf (Sec. 1.2.3 & 1.2.4)
    u_pwm_min = 0.0;
    u_pwm_max = 100.0;
    rpm_gate  = 14.2;
    W_body    = 0.205;
    L_body    = 0.235;
    phi_wheel = 0.065;
    i_belt    = 2.0;
    phi_obs   = 0.050;

    u_deadband = parse_dual_scalar(db_in, [12.0, 23.0]);
    if any(abs(u_deadband) > 50.0)
        error('Deadband too large (> 50%% PWM). Please retry a more appropriate deadband.');
    end
    u_deadband = abs(u_deadband);

    if isempty(T_samp_in)
        T_samp_in = 0.010;
    elseif T_samp_in <= 0
        error('Invalid T_samp_in. Please choose a strictly positive inner sampling time.');
    end

    if isempty(T_samp_out)
        T_samp_out = 0.020;
    elseif T_samp_out <= 0
        error('Invalid T_samp_out. Please choose a strictly positive outer sampling time.');
    end

    if isempty(v_M) || v_M <= 0,           v_M = 1.00;                 end
    if isempty(d_sensor) || d_sensor <= 0, d_sensor = 0.065;           end
    if isempty(route_name),                route_name = 'CASE_1_RIGHT'; end
    route_name = upper(strtrim(char(route_name)));
    if ~strcmp(route_name, 'CASE_1_RIGHT') && ~strcmp(route_name, 'CASE_2_LEFT')
        error('Invalid route_name: ''%s''. Use ''CASE_1_RIGHT'' or ''CASE_2_LEFT''.', route_name);
    end
    data_folder = sprintf('Robot_Disc_Sim_%s_%s', route_name, datestr(now, 'dd_mm_yy'));
    folder_name = sprintf('Robot_Disc_Sim_%s_%s', route_name, datestr(now, 'dd/mm/yy'));
    if ~exist(data_folder, 'dir')
        mkdir(data_folder);
    end
    if isempty(pd_mode),                   pd_mode = '1DOF';           end

    has_ff_m   = (~isempty(ff_m)  && ff_m == 1);
    has_aw_m   = (isempty(aw_m)   || aw_m == 1);
    has_aw_out = (isempty(aw_out) || aw_out == 1);

    is_skip_motor = (skip_motor_tf == 1) || is_skip_token(motor_tf);

    s = tf('s');
    if is_skip_motor
        motor_tf_dual = {tf(1, 1), tf(1, 1)};
    elseif isempty(motor_tf)
        motor_tf_dual = {7.04 / (0.09 * s + 1), 8.79 / (0.09 * s + 1)};
    else
        motor_tf_dual = parse_dual_tf(motor_tf);
    end

    Kp_m = parse_dual_scalar(Kp_m, [1.20, 0.98]);
    Ki_m = parse_dual_scalar(Ki_m, [7.95, 6.38]);
    Kd_m = parse_dual_scalar(Kd_m, [0.00, 0.00]);

    pf_m_dual = parse_dual_filter(pf_m, Kp_m, Ki_m, true);
    if isempty(lpf_m)
        lpf_m = 1;
    end
    lpf_m_dual = parse_dual_filter(lpf_m, Kp_m, Ki_m, false);

    if isempty(Kp_w), Kp_w = 3255.65; end
    if isempty(Ki_w), Ki_w = 0.0000;  end
    if isempty(Kd_w), Kd_w = 562.57;  end
    if isempty(Kp_v), Kp_v = 0.0000;  end
    if isempty(Ki_v), Ki_v = 0.0000;  end
    if isempty(Kd_v), Kd_v = 0.0000;  end

    has_brake = (Kp_v ~= 0) || (Ki_v ~= 0) || (Kd_v ~= 0);

    tau_f = 0.0;
    if isempty(lpf_w)
        tau_f = T_samp_out * (1.0 - 0.75) / 0.75;
    elseif isnumeric(lpf_w) && isscalar(lpf_w)
        if lpf_w == 1
            tau_f = T_samp_out * (1.0 - 0.75) / 0.75;
        else
            tau_f = max(0, lpf_w);
        end
    else
        if ischar(lpf_w) || isstring(lpf_w)
            lpf_w = eval_tf_str(lpf_w);
        else
            lpf_w = tf(lpf_w);
        end
        [~, den_lw] = tfdata(lpf_w, 'v');
        if length(den_lw) >= 2 && den_lw(1) > 0
            tau_f = den_lw(1) / den_lw(end);
        end
    end

    [rt_act, rt_oth, sim_c, sim_k] = ...
        sim_result(motor_tf_dual, Kp_m, Ki_m, Kd_m, pf_m_dual, lpf_m_dual, ...
                   Kp_w, Ki_w, Kd_w, tau_f, Kp_v, Ki_v, Kd_v, has_brake, ...
                   v_M, d_sensor, W_body, phi_wheel, i_belt, route_name, pd_mode, ...
                   u_pwm_min, u_pwm_max, u_deadband, rpm_gate, ...
                   has_ff_m, has_aw_m, has_aw_out, T_samp_in, T_samp_out, is_skip_motor, ...
                   data_folder, folder_name);

    plot_response(rt_oth, sim_c, sim_k, has_brake, ...
                  v_M, d_sensor, L_body, W_body, phi_obs, ...
                  u_pwm_min, u_pwm_max, u_deadband, ...
                  T_samp_in, T_samp_out, is_skip_motor, route_name, pd_mode, data_folder);
end

% =========================================================================
% Input Parsing Helpers (Dual-Motor [Right, Left] & Skip-Motor Support)
% =========================================================================
function tf_flag = is_skip_token(x)
    tf_flag = false;
    if isnumeric(x) && isscalar(x) && x == 1
        tf_flag = true;
    elseif (ischar(x) || (isstring(x) && isscalar(x)))
        tok = lower(strtrim(char(x)));
        if strcmp(tok, '1') || strcmp(tok, 'skip') || strcmp(tok, 'gain1')
            tf_flag = true;
        end
    end
end

function sys = eval_tf_str(str_in)
    s   = tf('s'); %#ok<NASGU>
    sys = eval(regexprep(strtrim(char(str_in)), {'(\d|\))\s*s', '(\d|s|\))\s*\('}, {'$1*s', '$1*('}));
    sys = tf(sys);
end

function val = parse_dual_scalar(x, default_pair)
    if isempty(x)
        val = default_pair(:).';
    elseif isscalar(x)
        val = [double(x), double(x)];
    elseif numel(x) == 2
        val = [double(x(1)), double(x(2))];
    else
        error('Expected scalar or 2-element [Right, Left] vector.');
    end
end

function tf_pair = parse_dual_tf(tf_in)
    if iscell(tf_in)
        if numel(tf_in) == 1
            t1 = parse_single_tf(tf_in{1});
            tf_pair = {t1, t1};
        elseif numel(tf_in) == 2
            tf_pair = {parse_single_tf(tf_in{1}), parse_single_tf(tf_in{2})};
        else
            error('motor_tf cell must have 1 or 2 elements: {tf_Right, tf_Left}.');
        end
    elseif isstring(tf_in) && numel(tf_in) == 2
        tf_pair = {eval_tf_str(tf_in(1)), eval_tf_str(tf_in(2))};
    elseif isa(tf_in, 'DynamicSystem') && numel(tf_in) == 2
        tf_pair = {tf(tf_in(1)), tf(tf_in(2))};
    else
        t1 = parse_single_tf(tf_in);
        tf_pair = {t1, t1};
    end
end

function sys = parse_single_tf(x)
    if ischar(x) || isstring(x)
        sys = eval_tf_str(x);
    else
        sys = tf(x);
    end
end

function f_pair = parse_dual_filter(f_in, Kp_m, Ki_m, is_pf)
    s = tf('s');
    if isempty(f_in) || (isnumeric(f_in) && isscalar(f_in) && f_in <= 0)
        f_pair = {tf(1, 1), tf(1, 1)};
    elseif isnumeric(f_in) && isscalar(f_in) && f_in == 1
        if is_pf
            f_pair = cell(1, 2);
            for m = 1:2
                zc = round(Ki_m(m) / max(Kp_m(m), 1e-6), 2);
                f_pair{m} = zc / (s + zc);
            end
        else
            wc_def = 100.0 / 3.0;
            f_lpf  = wc_def / (s + wc_def);
            f_pair = {f_lpf, f_lpf};
        end
    elseif iscell(f_in) && numel(f_in) == 2
        f_pair = cell(1, 2);
        for m = 1:2
            tmp = parse_dual_filter(f_in{m}, [Kp_m(m), Kp_m(m)], [Ki_m(m), Ki_m(m)], is_pf);
            f_pair{m} = tmp{1};
        end
    elseif isstring(f_in) && numel(f_in) == 2
        f_pair = {eval_tf_str(f_in(1)), eval_tf_str(f_in(2))};
    elseif isa(f_in, 'DynamicSystem') && numel(f_in) == 2
        f_pair = {tf(f_in(1)), tf(f_in(2))};
    else
        t1 = parse_single_tf(f_in);
        f_pair = {t1, t1};
    end
end

% 1. Discrete simulation and report generation function
function [rt_act, rt_oth, sim_c, sim_k] = ...
    sim_result(m_tf, Kp_m, Ki_m, Kd_m, pf_m, lpf_m, ...
               Kp_w, Ki_w, Kd_w, tau_f, Kp_v, Ki_v, Kd_v, has_brake, ...
               v_M, d_s, W_b, phi_w, i_belt, r_name, pd_m, ...
               u_min, u_max, u_db, rpm_gate, ...
               has_ff_m, has_aw_m, has_aw_out, Ts_in, Ts_out, is_skip_motor, ...
               folder, fo_name)

    K_plant   = ones(1, 2);
    tau_open  = zeros(1, 2);
    zc_m      = zeros(1, 2);
    use_pf    = false(1, 2);
    tau_lpf_m = zeros(1, 2);

    for m = 1:2
        [num_m, den_m] = tfdata(m_tf{m}, 'v');
        K_plant(m)     = num_m(end) / den_m(end);
        if length(den_m) >= 2 && den_m(1) > 0
            tau_open(m) = den_m(1) / den_m(end);
        else
            tau_open(m) = 0.0;
        end

        [~, den_pf] = tfdata(pf_m{m}, 'v');
        if length(den_pf) >= 2 && den_pf(1) > 0
            zc_m(m)   = den_pf(end) / den_pf(1);
            use_pf(m) = true;
        else
            zc_m(m)   = Ki_m(m) / max(Kp_m(m), 1e-6);
            use_pf(m) = false;
        end

        [~, den_lpf] = tfdata(lpf_m{m}, 'v');
        if length(den_lpf) >= 2 && den_lpf(1) > 0
            tau_lpf_m(m) = den_lpf(1) / den_lpf(end);
        else
            tau_lpf_m(m) = 0.0;
        end
    end

    cfg = struct('Kp_w', Kp_w, 'Ki_w', Ki_w, 'Kd_w', Kd_w, ...
                 'Kp_v', Kp_v, 'Ki_v', Ki_v, 'Kd_v', Kd_v, 'has_brake', has_brake, ...
                 'v_M', v_M, 'd_sensor', d_s, 'Width', W_b, 'tau_f', tau_f, ...
                 'is_2dof', strcmpi(pd_m, '2DOF'), 'Phi_wheel', phi_w, 'i_belt', i_belt, ...
                 'K_plant', K_plant, 'tau_open', tau_open, ...
                 'Kp_m', Kp_m, 'Ki_m', Ki_m, 'Kd_m', Kd_m, 'zc_m', zc_m, 'tau_lpf_m', tau_lpf_m, ...
                 'u_pwm_min', u_min, 'u_pwm_max', u_max, 'u_deadband', u_db, ...
                 'rpm_gate', rpm_gate, 'use_prefilter', use_pf, ...
                 'use_ff_m', has_ff_m, 'use_aw_m', has_aw_m, 'use_aw_out', has_aw_out, ...
                 'dt_phys', 0.001, 'Ts_in', Ts_in, 'Ts_out', Ts_out, ...
                 'skip_motor_tf', is_skip_motor);

    R_1        = 0.500;
    R_2        = 0.800;
    e2_initial = 0.000;
    e3_initial = 0.000;
    e1_initial = 0.350;
    y_ref      = 0.000;

    rt_c1 = build_route('CASE_1_RIGHT', 2.50, 0.25, R_1, R_2);
    rt_c2 = build_route('CASE_2_LEFT',  2.50, 0.25, R_1, R_2);

    if strcmpi(r_name, 'CASE_1_RIGHT')
        rt_act = rt_c1;  rt_oth = rt_c2;
    else
        rt_act = rt_c2;  rt_oth = rt_c1;
    end

    sim_c = run_disc_sim(rt_act, cfg, e2_initial, e3_initial, y_ref, e1_initial, 'PHYSICAL');
    sim_k = run_disc_sim(rt_act, cfg, e2_initial, e3_initial, y_ref, e1_initial, 'KINEMATIC');

    idx_s1         = sim_c.t < sim_c.t_in(2);
    [Ts_st, OS_st] = calc_metrics(sim_c.t(idx_s1), sim_c.e2(idx_s1), y_ref, abs(e2_initial - y_ref));

    i500   = sim_c.t >= sim_c.t_in(2) & sim_c.t <= sim_c.t_out(2);
    i800   = sim_c.t >= sim_c.t_in(4) & sim_c.t <= sim_c.t_out(5);
    e2_500 = sim_c.e2(i500) * 1e3;  e3_500 = rad2deg(sim_c.e3(i500));
    e2_800 = sim_c.e2(i800) * 1e3;  e3_800 = rad2deg(sim_c.e3(i800));

    % Full-route & per-curve lateral tracking error statistics (time-weighted)
    T_sim     = sim_c.t(end) - sim_c.t(1);
    e2_all_mm = sim_c.e2 * 1e3;
    e2_min    = min(e2_all_mm);
    e2_max    = max(e2_all_mm);
    e2_peak   = max(abs(e2_all_mm));
    e2_mean   = trapz(sim_c.t, e2_all_mm) / max(T_sim, eps);
    e2_iae    = trapz(sim_c.t, abs(e2_all_mm));
    e2_ise    = trapz(sim_c.t, e2_all_mm.^2);
    e2_itae   = trapz(sim_c.t, sim_c.t .* abs(e2_all_mm));
    e2_mae    = e2_iae / max(T_sim, eps);
    e2_rmse   = sqrt(e2_ise / max(T_sim, eps));

    t_500    = sim_c.t(i500);
    t_800    = sim_c.t(i800);
    mae_500  = trapz(t_500, abs(e2_500)) / max(t_500(end) - t_500(1), eps);
    rmse_500 = sqrt(trapz(t_500, e2_500.^2) / max(t_500(end) - t_500(1), eps));
    mae_800  = trapz(t_800, abs(e2_800)) / max(t_800(end) - t_800(1), eps);
    rmse_800 = sqrt(trapz(t_800, e2_800.^2) / max(t_800(end) - t_800(1), eps));

    sat_R_pct = mean(sim_c.pwmR >= u_max | sim_c.pwmR <= u_min) * 100;
    sat_L_pct = mean(sim_c.pwmL >= u_max | sim_c.pwmL <= u_min) * 100;

    k_rpm2w = (pi * phi_w) / (30.0 * i_belt * W_b);
    k_rpm2v = (pi * phi_w) / (60.0 * i_belt);

    if has_brake
        idx_br                 = sim_c.t >= sim_c.t_brk;
        t_br                   = sim_c.t(idx_br) - sim_c.t_brk;
        e1_br                  = sim_c.e1(idx_br);
        [Ts_dr, OS_dr, ess_dr] = calc_metrics(t_br, e1_br, e1_br(end), abs(e1_initial));
        drive_lines = {
            sprintf('  2. DRIVING (Motor RPM*)  [Kp = %.2f (%.2f SI), Ki = %.2f (%.2f SI), Kd = %.2f | Outer AW = %d]', ...
                    Kp_v, Kp_v*k_rpm2v, Ki_v, Ki_v*k_rpm2v, Kd_v, has_aw_out);
            sprintf('     Braking Zone     : Trigger e1 = %.0f mm (t = %.2f s) -> Ts = %.3f s, OS = %.2f%%, ess = %.2f mm (%.2f%%)', ...
                    e1_initial*1e3, sim_c.t_brk, Ts_dr, OS_dr, abs(e1_br(end))*1e3, ess_dr)
        };
    else
        drive_lines = {
            sprintf('  2. DRIVING (Constant v) : Cruise v_M = %.2f m/s (Braking PI disabled; stops at finish line)', v_M)
        };
    end

    if is_skip_motor
        motor_lines = {
            '  3. INNER MOTOR HARDWARE : SKIPPED (T_inner,R = T_inner,L = 1, Ideal Gain-1 Actuation)'
        };
    else
        alpha_lpf = tau_lpf_m ./ (tau_lpf_m + Ts_in);
        motor_lines = {
            sprintf('  3. INNER MOTOR HARDWARE [PWM [%.0f%%, %.0f%%] | Deadband = [%.1f%%, %.1f%%] | FF = %d | Motor AW = %d]', ...
                    u_min, u_max, u_db(1), u_db(2), has_ff_m, has_aw_m);
            sprintf('     Right Motor Model: K = %.2f, tau = %.3f s | Kp = %.2f, Ki = %.2f, Kd = %.2f | LPF alpha = %.3f', ...
                    K_plant(1), tau_open(1), Kp_m(1), Ki_m(1), Kd_m(1), alpha_lpf(1));
            sprintf('     Left  Motor Model: K = %.2f, tau = %.3f s | Kp = %.2f, Ki = %.2f, Kd = %.2f | LPF alpha = %.3f', ...
                    K_plant(2), tau_open(2), Kp_m(2), Ki_m(2), Kd_m(2), alpha_lpf(2));
            sprintf('     Right Motor PWM  : Peak = %.2f%%, RMS = %.2f%%, Time at Limit = %.2f%%', ...
                    max(sim_c.pwmR), sqrt(mean(sim_c.pwmR.^2)), sat_R_pct);
            sprintf('     Left  Motor PWM  : Peak = %.2f%%, RMS = %.2f%%, Time at Limit = %.2f%%', ...
                    max(sim_c.pwmL), sqrt(mean(sim_c.pwmL.^2)), sat_L_pct)
        };
    end

    report_lines = [
        {
            '====================================================================================';
            sprintf('  ROBOT OUTER-LOOP DISCRETE ZOH LINE-TRACKING REPORT (%s)', fo_name);
            '====================================================================================';
            sprintf('  Geometry & Belt     : L = %.3f m, phi = %.3f m, i_belt = %.1f:1, d = %.3f m, v_M = %.2f m/s', ...
                    W_b, phi_w, i_belt, d_s, v_M);
            sprintf('  Route & Sampling    : %s | Ts_out = %.1f ms, Ts_in = %.1f ms | Skip Motor TF = %d', ...
                    string(r_name), Ts_out*1e3, Ts_in*1e3, is_skip_motor);
            sprintf('  1. STEERING (Motor RPM*) [PD-%s | Kp = %.2f (%.2f SI), Ki = %.2f, Kd = %.2f (%.2f SI), tau_f = %.4f s]', ...
                    string(pd_m), Kp_w, Kp_w*k_rpm2w, Ki_w, Kd_w, Kd_w*k_rpm2w, tau_f);
            sprintf('     Start Segment    : Ts = %.3f s, OS = %.2f%% | Duration = %.3f s | Peak |e2| = %.2f mm', ...
                    Ts_st, OS_st, T_sim, e2_peak);
            sprintf('     Full Route Stats : Min = %+.2f mm, Max = %+.2f mm, Mean = %+.2f mm, MAE = %.2f mm, RMSE = %.2f mm', ...
                    e2_min, e2_max, e2_mean, e2_mae, e2_rmse);
            sprintf('     Error Indices    : IAE = %.2f mm*s | ISE = %.2f mm^2*s | ITAE = %.2f mm*s^2', ...
                    e2_iae, e2_ise, e2_itae);
            sprintf('     R500 Curve       : Min = %+.2f mm, Max = %+.2f mm, MAE = %.2f mm, RMSE = %.2f mm | End |e2| = %.2f mm, e3 = %.2f deg, Max |dRPM*| = %.2f RPM', ...
                    min(e2_500), max(e2_500), mae_500, rmse_500, abs(e2_500(end)), e3_500(end), max(abs(sim_c.drpm(i500))));
            sprintf('     R800 Curve       : Min = %+.2f mm, Max = %+.2f mm, MAE = %.2f mm, RMSE = %.2f mm | End |e2| = %.2f mm, e3 = %.2f deg, Max |dRPM*| = %.2f RPM', ...
                    min(e2_800), max(e2_800), mae_800, rmse_800, abs(e2_800(end)), e3_800(end), max(abs(sim_c.drpm(i800))));
            '------------------------------------------------------------------------------------'
        };
        drive_lines;
        {
            '------------------------------------------------------------------------------------'
        };
        motor_lines;
        {
            '===================================================================================='
        }
    ];

    for idx = 1:length(report_lines)
        fprintf('%s\n', report_lines{idx});
    end

    fid = fopen(fullfile(folder, 'robot_discrete_response.txt'), 'w');
    if fid ~= -1
        for idx = 1:length(report_lines)
            fprintf(fid, '%s\n', report_lines{idx});
        end
        fclose(fid);
    end
end

% 2. Multi-rate discrete ZOH line-tracking simulation engine
function sim_res = run_disc_sim(route, c, e2_0, e3_0, y_ref, d_brk, sim_mode)
    dt           = c.dt_phys;
    t_extra      = c.has_brake * 3.0 + (~c.has_brake) * 0.4;
    t            = (0 : dt : (route.s_total / c.v_M + t_extra))';
    N            = numel(t);
    is_physical  = strcmp(sim_mode, 'PHYSICAL');
    is_kinematic = strcmp(sim_mode, 'KINEMATIC');
    bypass_motor = is_kinematic || c.skip_motor_tf;
    clmp_o       = is_physical && c.use_aw_out;

    n_out  = max(1, round(c.Ts_out / dt));
    n_in   = max(1, round(c.Ts_in  / dt));
    dt_out = n_out * dt;
    dt_in  = n_in  * dt;

    k_v2rpm = (60.0 * c.i_belt) / (pi * c.Phi_wheel);
    k_rpm2v = (pi * c.Phi_wheel) / (60.0 * c.i_belt);
    k_rpm2w = (pi * c.Phi_wheel) / (30.0 * c.i_belt * c.Width);

    s_travelled    = 0;
    e2             = e2_0;
    e3             = e3_0;
    de2_0          = c.v_M * sin(e3_0);
    d_steer_0      = e2_0 - (~c.is_2dof) * y_ref;
    d_steer_prev   = d_steer_0 - dt_out * de2_0;
    d_in_steer     = c.Kd_w * de2_0;
    integral_steer = 0;
    integral_drive = 0;
    e1_prev        = route.s_total;
    brk            = false;
    t_brk          = NaN;
    k_end          = N;

    rpm0         = c.v_M * k_v2rpm;
    motor_rpm    = [rpm0, rpm0];
    motor_lpf    = [rpm0, rpm0];
    ref_filtered = [rpm0, rpm0];
    rpm_sp_prev  = [rpm0, rpm0];
    err_m_prev   = [0, 0];
    db_eff       = (is_physical && ~c.skip_motor_tf) * c.u_deadband;
    u_ff0        = (is_physical && ~c.skip_motor_tf && c.use_ff_m) * c.u_deadband;
    if bypass_motor
        u_pwm      = [0, 0];
        integral_m = [0, 0];
    else
        u_pwm      = min(max(rpm0 ./ c.K_plant + db_eff, c.u_pwm_min), c.u_pwm_max);
        integral_m = (u_pwm - u_ff0) ./ max(c.Ki_m, 1e-6);
    end

    rpm_drive   = rpm0;
    vs          = c.v_M;
    d_rpm       = 0;
    rpm_steer   = 0;
    omega_M     = 0;
    d_omega     = 0;
    omega_steer = 0;

    Y_log = zeros(N, 14);

    for k = 1:N
        idx = discretize(min(max(s_travelled, 0), route.s_total), route.line_seg);
        kap = route.kappa(idx);
        e1  = route.s_total - s_travelled;

        if ~bypass_motor && k > 1
            u_eff                = zeros(1, 2);
            effective_pwm        = abs(u_pwm) > db_eff;
            u_eff(effective_pwm) = u_pwm(effective_pwm) - sign(u_pwm(effective_pwm)) .* db_eff(effective_pwm);
            motor_rpm            = (c.tau_open .* motor_rpm + c.K_plant .* dt .* u_eff) ./ (c.tau_open + dt);
        end

        if bypass_motor
            v_actual = vs;
        else
            v_wh     = motor_rpm * k_rpm2v;
            v_actual = 0.5 * (v_wh(1) + v_wh(2));
        end

        if mod(k - 1, n_out) == 0
            if c.has_brake && ~brk && e1 <= d_brk
                brk = true;  t_brk = t(k);  integral_drive = 0;  e1_prev = e1;
            end

            if ~c.has_brake
                if e1 <= 0
                    rpm_drive = 0;
                else
                    rpm_drive = c.v_M * k_v2rpm;
                end
            elseif ~brk
                rpm_drive = c.v_M * k_v2rpm;
            else
                if clmp_o && e1 <= 5e-4
                    integral_drive = 0;
                else
                    integral_drive = integral_drive + e1 * dt_out;
                end
                d_e1      = (e1 - e1_prev) / dt_out;
                e1_prev   = e1;
                rpm_drive = c.Kp_v * e1 + c.Ki_v * integral_drive + c.Kd_v * d_e1;
                if clmp_o && rpm_drive < 0
                    rpm_drive = 0;
                end
            end
            vs = rpm_drive * k_rpm2v;

            if bypass_motor
                v_actual = vs;
            end

            err_steer      = e2 - y_ref;
            error_in_steer = err_steer;
            if c.is_2dof
                error_in_steer = e2;
            end

            integral_steer = integral_steer + err_steer * dt_out;
            d_in_steer     = (c.tau_f * d_in_steer + c.Kd_w * (error_in_steer - d_steer_prev)) / (c.tau_f + dt_out);
            d_steer_prev   = error_in_steer;

            d_rpm       = c.Kp_w * err_steer + c.Ki_w * integral_steer + d_in_steer;
            omega_M     = v_actual * kap;
            rpm_M       = (0.5 * c.Width * omega_M) * k_v2rpm;
            rpm_steer   = rpm_M + d_rpm;
            d_omega     = d_rpm * k_rpm2w;
            omega_steer = omega_M + d_omega;
        end

        if bypass_motor
            wa        = omega_steer;
            motor_rpm = [rpm_drive + rpm_steer, rpm_drive - rpm_steer];
            v_wh      = motor_rpm * k_rpm2v;
            u_pwm     = [0, 0];
        else
            wa = (v_wh(1) - v_wh(2)) / c.Width;
            if mod(k - 1, n_in) == 0
                rpm_sp    = [rpm_drive + rpm_steer, rpm_drive - rpm_steer];
                motor_lpf = (c.tau_lpf_m .* motor_lpf + dt_in .* motor_rpm) ./ (c.tau_lpf_m + dt_in);

                for m = 1:2
                    if is_physical && abs(rpm_sp(m)) < c.rpm_gate
                        u_pwm(m) = 0;  ref_filtered(m) = 0;  integral_m(m) = 0;
                        rpm_sp_prev(m) = 0;  err_m_prev(m) = 0;
                    else
                        if c.use_prefilter(m)
                            ref_filtered(m) = ((2 - c.zc_m(m)*dt_in)*ref_filtered(m) + c.zc_m(m)*dt_in*(rpm_sp(m) + rpm_sp_prev(m))) / (2 + c.zc_m(m)*dt_in);
                        else
                            ref_filtered(m) = rpm_sp(m);
                        end
                        rpm_sp_prev(m) = rpm_sp(m);

                        err_m         = ref_filtered(m) - motor_lpf(m);
                        I_temp        = integral_m(m) + err_m * dt_in;
                        D_m           = c.Kd_m(m) * (err_m - err_m_prev(m)) / dt_in;
                        err_m_prev(m) = err_m;

                        u_ff    = (is_physical && c.use_ff_m) * c.u_deadband(m) * sign(rpm_sp(m));
                        u_unsat = c.Kp_m(m) * err_m + c.Ki_m(m) * I_temp + D_m + u_ff;
                        if is_physical
                            u_sat = min(max(u_unsat, c.u_pwm_min), c.u_pwm_max);
                        else
                            u_sat = u_unsat;
                        end
                        if ~is_physical || ~c.use_aw_m || ((u_unsat - u_sat) * err_m <= 0)
                            integral_m(m) = I_temp;
                        end
                        u_pwm(m) = u_sat;
                    end
                end
            end
        end

        Y_log(k, :) = [s_travelled, e2, e3, vs, v_actual, omega_steer, d_omega, wa, omega_M, v_wh(1), v_wh(2), u_pwm(1), u_pwm(2), d_rpm];

        if ~c.has_brake && e1 <= 0
            k_end = k;
            break;
        end

        ds          = (v_actual * cos(e3) + c.d_sensor * wa * sin(e3)) / max(0.15, 1 + kap * e2);
        s_travelled = s_travelled + ds * dt;
        e2          = e2          + (v_actual * sin(e3) - c.d_sensor * wa * cos(e3)) * dt;
        e3          = e3          + (kap * ds - wa) * dt;
    end

    t     = t(1:k_end);
    Y_log = Y_log(1:k_end, :);

    [XM, YM, theta_M, ~, seg] = route_xytheta(Y_log(:,1), route);
    theta_real = theta_M - Y_log(:,3);
    X_track    = XM + Y_log(:,2) .* sin(theta_M);          Y_track    = YM - Y_log(:,2) .* cos(theta_M);
    X_platform = X_track - c.d_sensor * cos(theta_real);   Y_platform = Y_track - c.d_sensor * sin(theta_real);

    t_in = nan(1, route.n);  t_out = nan(1, route.n);
    for m = 1:route.n
        h = find(seg == m);
        if ~isempty(h), t_in(m) = t(h(1)); t_out(m) = t(h(end)); end
    end

    sim_res = struct('t', t, 's_arc', Y_log(:,1), 'e1', route.s_total - Y_log(:,1), ...
                     'e2', Y_log(:,2), 'e3', Y_log(:,3), 'vs', Y_log(:,4), 'va', Y_log(:,5), ...
                     'ws', Y_log(:,6), 'dw', Y_log(:,7), 'wa', Y_log(:,8), 'wM', Y_log(:,9), ...
                     'vR', Y_log(:,10), 'vL', Y_log(:,11), 'pwmR', Y_log(:,12), 'pwmL', Y_log(:,13), ...
                     'drpm', Y_log(:,14), ...
                     'XM', XM, 'YM', YM, 'Xs', X_track, 'Ys', Y_track, 'Xc', X_platform, 'Yc', Y_platform, 'thR', theta_real, ...
                     't_in', t_in, 't_out', t_out, 't_brk', t_brk);
end

% 3. Clean, Non-Overlapping Discrete Report Plots (Vector PDF & SVG)
function [] = plot_response(rt_oth, sim_c, sim_k, has_brake, ...
                            v_M, d_s, L_b, W_b, phi_obs, ...
                            u_min, u_max, u_db, ...
                            Ts_in, Ts_out, is_skip_motor, r_name, pd_m, folder)

    if is_skip_motor
        phys_lbl = 'Discrete ZOH (Motor TF = 1)';
        tag_str  = ' (Motor TF = 1)';
    else
        phys_lbl = 'Discrete ZOH (Dual Motor)';
        tag_str  = '';
    end

    % Figure 1A: Whole Tracking Process - Tracking Point Dot
    fig1a = plot_map_dot(sim_c, rt_oth, phi_obs, ...
                         sprintf('Discrete Line-Tracking Trajectory - Tracking Point (%s)%s', strrep(char(r_name), '_', ' '), tag_str));
    save_report_formats(fig1a, folder, 'robot_discrete_trajectory_map_dot');

    % Figure 1B: Whole Tracking Process - Robot Chassis Rectangle
    fig1b = plot_map_rect(sim_c, rt_oth, phi_obs, L_b, W_b, ...
                          sprintf('Discrete Line-Tracking Trajectory - Robot Chassis (%s)%s', strrep(char(r_name), '_', ' '), tag_str));
    save_report_formats(fig1b, folder, 'robot_discrete_trajectory_map_rect');

    % Figure 2: Tracking Errors (and Braking Response if enabled)
    t = sim_c.t;
    if has_brake
        fig2 = figure('Name', 'Discrete Tracking Errors and Braking Response', 'Color', 'w', 'Renderer', 'painters', 'Position', [50, 70, 1120, 680]);
        tl2  = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    else
        fig2 = figure('Name', 'Discrete Line-Tracking Errors', 'Color', 'w', 'Renderer', 'painters', 'Position', [50, 90, 960, 560]);
        tl2  = tiledlayout(fig2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    end

    ax1 = nexttile(tl2); hold(ax1, 'on'); style_axes(ax1);
    yline(ax1, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    if is_skip_motor
        plot(ax1, t, sim_c.e2*1e3, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6);
    else
        plot(ax1, t, sim_k.e2*1e3, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
        plot(ax1, t, sim_c.e2*1e3, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6, 'DisplayName', phys_lbl);
        legend(ax1, 'Location', 'southeast', 'FontSize', 8.5);
    end
    xlim(ax1, [0, t(end)]); pad_ylim(ax1, 0.14, 0.24); mark_segs(ax1, sim_c, has_brake);
    xlabel(ax1, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax1, 'e_2 (mm)', 'FontWeight', 'bold');
    title(ax1, sprintf('Lateral Error e_2(t) [Ts_{out} = %.0f ms]', Ts_out*1e3), 'FontWeight', 'bold');

    ax2 = nexttile(tl2); hold(ax2, 'on'); style_axes(ax2);
    yline(ax2, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    if is_skip_motor
        plot(ax2, t, rad2deg(sim_c.e3), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6);
    else
        plot(ax2, t, rad2deg(sim_k.e3), 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
        plot(ax2, t, rad2deg(sim_c.e3), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', phys_lbl);
        legend(ax2, 'Location', 'southeast', 'FontSize', 8.5);
    end
    xlim(ax2, [0, t(end)]); pad_ylim(ax2, 0.14, 0.24); mark_segs(ax2, sim_c, has_brake);
    xlabel(ax2, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax2, 'e_3 (deg)', 'FontWeight', 'bold');
    title(ax2, sprintf('Heading Error e_3(t) [PD-%s]', string(pd_m)), 'FontWeight', 'bold');

    if has_brake
        idx_br = sim_c.t >= sim_c.t_brk;
        t_br   = sim_c.t(idx_br) - sim_c.t_brk;

        ax3 = nexttile(tl2); hold(ax3, 'on'); style_axes(ax3);
        yline(ax3, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
        if is_skip_motor
            plot(ax3, t_br, sim_c.e1(idx_br)*1e3, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6);
        else
            plot(ax3, t_br, sim_k.e1(idx_br)*1e3, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
            plot(ax3, t_br, sim_c.e1(idx_br)*1e3, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', phys_lbl);
            legend(ax3, 'Location', 'northeast', 'FontSize', 8.5);
        end
        xlim(ax3, [0, t_br(end)]); pad_ylim(ax3, 0.10, 0.15);
        xlabel(ax3, 't_{brake} (s)', 'FontWeight', 'bold'); ylabel(ax3, 'e_1 (mm)', 'FontWeight', 'bold');
        title(ax3, 'Braking Distance Error e_1(t)', 'FontWeight', 'bold');

        ax4 = nexttile(tl2); hold(ax4, 'on'); style_axes(ax4);
        yline(ax4, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
        if is_skip_motor
            stairs(ax4, t_br, sim_c.va(idx_br), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6);
        else
            stairs(ax4, t_br, sim_c.vs(idx_br), 'r--', 'LineWidth', 1.2, 'DisplayName', 'v^*[k]');
            plot(ax4, t_br, sim_c.va(idx_br), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', 'v(t)');
            legend(ax4, 'Location', 'northeast', 'FontSize', 8.5);
        end
        xlim(ax4, [0, t_br(end)]); pad_ylim(ax4, 0.10, 0.15);
        xlabel(ax4, 't_{brake} (s)', 'FontWeight', 'bold'); ylabel(ax4, 'v (m/s)', 'FontWeight', 'bold');
        title(ax4, 'Braking Velocity v(t)', 'FontWeight', 'bold');
    end
    save_report_formats(fig2, folder, 'robot_discrete_errors_and_braking');

    % Figure 3: Discrete Control Efforts & Wheel Speeds
    if has_brake
        fig3 = figure('Name', 'Discrete Control Efforts and Wheel Speeds', 'Color', 'w', 'Renderer', 'painters', 'Position', [80, 55, 1120, 660]);
        tl3  = tiledlayout(fig3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    else
        fig3 = figure('Name', 'Discrete Steering Effort and Wheel Speeds', 'Color', 'w', 'Renderer', 'painters', 'Position', [80, 55, 1120, 620]);
        tl3  = tiledlayout(fig3, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    end

    ax1 = nexttile(tl3); hold(ax1, 'on'); style_axes(ax1);
    plot(ax1, t, sim_c.wM, 'k:', 'LineWidth', 1.3, 'DisplayName', '\omega_M (ref)');
    if is_skip_motor
        stairs(ax1, t, sim_c.wa, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5, 'DisplayName', '\omega[k]');
    else
        stairs(ax1, t, sim_c.ws, 'r--', 'LineWidth', 1.2, 'DisplayName', '\omega^*[k]');
        plot(ax1, t, sim_c.wa, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', '\omega(t)');
    end
    xlim(ax1, [0, t(end)]); pad_ylim(ax1, 0.14, 0.24); mark_segs(ax1, sim_c, has_brake);
    xlabel(ax1, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax1, '\omega (rad/s)', 'FontWeight', 'bold');
    title(ax1, sprintf('Angular Velocity (Ts_{out} = %.0f ms)', Ts_out*1e3), 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southwest', 'FontSize', 8.5);

    ax2 = nexttile(tl3); hold(ax2, 'on'); style_axes(ax2);
    yline(ax2, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    if is_skip_motor
        stairs(ax2, t, sim_c.drpm, '-', 'Color', [0.49, 0.18, 0.56], 'LineWidth', 1.5);
    else
        plot(ax2, t, sim_k.drpm, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
        stairs(ax2, t, sim_c.drpm, '-', 'Color', [0.49, 0.18, 0.56], 'LineWidth', 1.5, 'DisplayName', phys_lbl);
        legend(ax2, 'Location', 'southeast', 'FontSize', 8.5);
    end
    xlim(ax2, [0, t(end)]); pad_ylim(ax2, 0.14, 0.24); mark_segs(ax2, sim_c, has_brake);
    xlabel(ax2, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax2, '\DeltaRPM^* (Motor RPM)', 'FontWeight', 'bold');
    title(ax2, 'Steering Effort \DeltaRPM^*[k]', 'FontWeight', 'bold');

    if has_brake
        ax3 = nexttile(tl3); hold(ax3, 'on'); style_axes(ax3);
        if is_skip_motor
            stairs(ax3, t, sim_c.va, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5);
        else
            stairs(ax3, t, sim_c.vs, 'r--', 'LineWidth', 1.2, 'DisplayName', 'v^*[k]');
            plot(ax3, t, sim_c.va, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', 'v(t)');
            legend(ax3, 'Location', 'southwest', 'FontSize', 8.5);
        end
        xlim(ax3, [0, t(end)]); pad_ylim(ax3, 0.14, 0.24); mark_segs(ax3, sim_c, has_brake);
        xlabel(ax3, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax3, 'v (m/s)', 'FontWeight', 'bold');
        title(ax3, 'Linear Velocity v(t)', 'FontWeight', 'bold');
    end

    ax4 = nexttile(tl3); hold(ax4, 'on'); style_axes(ax4);
    if is_skip_motor
        stairs(ax4, t, sim_c.vR, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.5, 'DisplayName', 'v_R[k]');
        stairs(ax4, t, sim_c.vL, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5, 'DisplayName', 'v_L[k]');
    else
        stairs(ax4, t, sim_c.vs + 0.5*W_b*sim_c.ws, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        stairs(ax4, t, sim_c.vs - 0.5*W_b*sim_c.ws, 'b--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax4, t, sim_c.vR, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6, 'DisplayName', 'v_R(t)');
        plot(ax4, t, sim_c.vL, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', 'v_L(t)');
    end
    xlim(ax4, [0, t(end)]); pad_ylim(ax4, 0.14, 0.24); mark_segs(ax4, sim_c, has_brake);
    xlabel(ax4, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax4, 'v_{wheel} (m/s)', 'FontWeight', 'bold');
    title(ax4, 'Right and Left Wheel Linear Speeds', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'southwest', 'FontSize', 8.5);
    save_report_formats(fig3, folder, 'robot_discrete_control_efforts');

    % Figure 4 & Figure 5: R500 and R800 Curve Details
    fig4 = plot_curve_disc(sim_c, sim_k, [2, 2], 0.500, v_M, d_s, L_b, W_b, ...
                           ['R500 Circular Arc Response (Discrete)' tag_str], phys_lbl, is_skip_motor);
    save_report_formats(fig4, folder, 'robot_discrete_curve_R500');

    fig5 = plot_curve_disc(sim_c, sim_k, [4, 5], 0.800, v_M, d_s, L_b, W_b, ...
                           ['R800 S-Curve Arc Response (Discrete)' tag_str], phys_lbl, is_skip_motor);
    save_report_formats(fig5, folder, 'robot_discrete_curve_R800');

    % Figure 6: Inner-Loop Motor Discrete ZOH PWM (only when motor TF is active)
    if ~is_skip_motor
        fig6 = figure('Name', 'Inner-Loop Motor Discrete ZOH PWM', 'Color', 'w', 'Renderer', 'painters', 'Position', [110, 95, 1020, 400]);
        ax6  = axes(fig6); hold(ax6, 'on'); style_axes(ax6);
        yline(ax6, u_max, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        yline(ax6, u_min, 'k:',  'LineWidth', 0.9, 'HandleVisibility', 'off');
        pR = stairs(ax6, t, sim_c.pwmR, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.5);
        pL = stairs(ax6, t, sim_c.pwmL, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5);
        xlim(ax6, [0, t(end)]); ylim(ax6, [min(-5, u_min - 5), u_max + 14]);
        mark_segs(ax6, sim_c, has_brake);
        xlabel(ax6, 'Time (s)', 'FontWeight', 'bold'); ylabel(ax6, 'PWM Duty Cycle (%)', 'FontWeight', 'bold');
        title(ax6, sprintf('Inner-Loop ZOH Motor PWM (Ts_{in} = %.0f ms | Deadband: R = %.0f%%, L = %.0f%%)', ...
              Ts_in*1e3, u_db(1), u_db(2)), 'FontWeight', 'bold');
        legend(ax6, [pR, pL], {'Right Motor u_R[k]', 'Left Motor u_L[k]'}, ...
               'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 9.5);
        save_report_formats(fig6, folder, 'robot_discrete_inner_motor_pwm');
    end
end

function fig_h = plot_curve_disc(sc, sk, seg_range, R, v_M, d, Lb, Wb, fname, phys_lbl, is_skip_motor)
    fig_h = figure('Name', fname, 'Color', 'w', 'Renderer', 'painters', 'Position', [65, 40, 1140, 820]);
    tl    = tiledlayout(fig_h, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    t0    = sc.t_in(seg_range(1));
    tend  = sc.t_out(seg_range(2));
    td    = tend - t0;
    xlims = [-0.25, td + 0.25];

    mask_c = (sc.t >= t0 + xlims(1)) & (sc.t <= t0 + xlims(2));
    sc_sub = slice_sim_window(sc, mask_c);
    tr_c   = sc.t - t0;
    tr_k   = sk.t - sk.t_in(seg_range(1));

    ax0 = nexttile(tl, [1, 2]); hold(ax0, 'on'); style_axes(ax0); axis(ax0, 'equal');
    p_rect = draw_boxes(ax0, sc_sub, Lb, Wb, 6);
    p1 = plot(ax0, sc_sub.XM, sc_sub.YM, '-',  'Color', [0.00, 0.45, 0.74], 'LineWidth', 2.0);
    p3 = plot(ax0, sc_sub.Xs, sc_sub.Ys, '--', 'Color', [0.05, 0.58, 0.22], 'LineWidth', 1.6);
    pad_ylim(ax0, 0.14, 0.18);
    xlabel(ax0, 'X (m)', 'FontWeight', 'bold'); ylabel(ax0, 'Y (m)', 'FontWeight', 'bold');
    title(ax0, fname, 'FontWeight', 'bold', 'FontSize', 11.5);
    legend(ax0, [p1, p_rect, p3], {'Desired path', 'Robot chassis', 'Tracking path S'}, ...
           'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 9);

    ax1 = nexttile(tl); hold(ax1, 'on'); style_axes(ax1);
    yline(ax1, 0, 'k:', 'HandleVisibility', 'off');
    xline(ax1, 0, 'b:', 'HandleVisibility', 'off');
    xline(ax1, td, 'm:', 'HandleVisibility', 'off');
    if is_skip_motor
        plot(ax1, tr_c, sc.e2*1e3, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6);
    else
        plot(ax1, tr_k, sk.e2*1e3, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
        plot(ax1, tr_c, sc.e2*1e3, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6, 'DisplayName', phys_lbl);
        legend(ax1, 'Location', 'northeast', 'FontSize', 8.5);
    end
    xlim(ax1, xlims); pad_ylim(ax1, 0.12, 0.20);
    xlabel(ax1, 't_{curve} (s)', 'FontWeight', 'bold'); ylabel(ax1, 'e_2 (mm)', 'FontWeight', 'bold');
    title(ax1, 'Lateral Error e_2(t)', 'FontWeight', 'bold');

    ax2 = nexttile(tl); hold(ax2, 'on'); style_axes(ax2);
    yline(ax2,  rad2deg(d/R), 'r:', 'HandleVisibility', 'off');
    yline(ax2, -rad2deg(d/R), 'r:', 'HandleVisibility', 'off');
    xline(ax2, 0, 'b:', 'HandleVisibility', 'off');
    xline(ax2, td, 'm:', 'HandleVisibility', 'off');
    if is_skip_motor
        plot(ax2, tr_c, rad2deg(sc.e3), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6);
    else
        plot(ax2, tr_k, rad2deg(sk.e3), 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ideal (Kinematic)');
        plot(ax2, tr_c, rad2deg(sc.e3), '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', phys_lbl);
        legend(ax2, 'Location', 'northeast', 'FontSize', 8.5);
    end
    xlim(ax2, xlims); pad_ylim(ax2, 0.12, 0.20);
    xlabel(ax2, 't_{curve} (s)', 'FontWeight', 'bold'); ylabel(ax2, 'e_3 (deg)', 'FontWeight', 'bold');
    title(ax2, 'Heading Error e_3(t)', 'FontWeight', 'bold');

    ax3 = nexttile(tl); hold(ax3, 'on'); style_axes(ax3);
    xline(ax3, 0, 'b:', 'HandleVisibility', 'off');
    xline(ax3, td, 'm:', 'HandleVisibility', 'off');
    plot(ax3, tr_c, sc.wM, 'k:', 'LineWidth', 1.3, 'DisplayName', '\omega_M');
    if is_skip_motor
        stairs(ax3, tr_c, sc.wa, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5, 'DisplayName', '\omega[k]');
    else
        stairs(ax3, tr_c, sc.ws, 'r--', 'LineWidth', 1.2, 'DisplayName', '\omega^*[k]');
        plot(ax3, tr_c, sc.wa, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', '\omega(t)');
    end
    xlim(ax3, xlims); pad_ylim(ax3, 0.12, 0.20);
    xlabel(ax3, 't_{curve} (s)', 'FontWeight', 'bold'); ylabel(ax3, '\omega (rad/s)', 'FontWeight', 'bold');
    title(ax3, 'Angular Velocity', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'best', 'FontSize', 8.5);

    ax4 = nexttile(tl); hold(ax4, 'on'); style_axes(ax4);
    yline(ax4, v_M, 'k:', 'HandleVisibility', 'off');
    xline(ax4, 0, 'b:', 'HandleVisibility', 'off');
    xline(ax4, td, 'm:', 'HandleVisibility', 'off');
    if is_skip_motor
        stairs(ax4, tr_c, sc.vR, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.5, 'DisplayName', 'v_R[k]');
        stairs(ax4, tr_c, sc.vL, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.5, 'DisplayName', 'v_L[k]');
    else
        stairs(ax4, tr_c, sc.vs + 0.5*Wb*sc.ws, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        stairs(ax4, tr_c, sc.vs - 0.5*Wb*sc.ws, 'b--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax4, tr_c, sc.vR, '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 1.6, 'DisplayName', 'v_R(t)');
        plot(ax4, tr_c, sc.vL, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', 'v_L(t)');
    end
    xlim(ax4, xlims); pad_ylim(ax4, 0.12, 0.20);
    xlabel(ax4, 't_{curve} (s)', 'FontWeight', 'bold'); ylabel(ax4, 'v_{wheel} (m/s)', 'FontWeight', 'bold');
    title(ax4, 'Wheel Linear Speeds', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'best', 'FontSize', 8.5);
end

% Route builder function (CASE_1_RIGHT and CASE_2_LEFT)
function route = build_route(name, L1, L2, R1, R2)
    alpha_r2 = acos(1 - 0.5 / (2 * R2));
    Lf       = (L1 - L2) - 2 * R2 * sin(alpha_r2);
    switch name
        case 'CASE_1_RIGHT'
            L  = [L1, R1*pi, L2, R2*alpha_r2, R2*alpha_r2, Lf];
            k  = [0, -1/R1, 0, -1/R2,  1/R2, 0];
            lb = {'Str1','R500','Mid','R800_1','R800_2','Fin'};
            p0 = [0, 0, pi];
        case 'CASE_2_LEFT'
            L  = [L1, R1*pi, L2, R2*alpha_r2, R2*alpha_r2, Lf];
            k  = [0, -1/R1, 0,  1/R2, -1/R2, 0];
            lb = {'Str1','R500','Mid','R800_1','R800_2','Fin'};
            p0 = [0, 0, pi];
    end

    n                  = numel(L);
    continuous_segment = [0; cumsum(L(:))];
    X = zeros(n,1);  Y = zeros(n,1);  theta = zeros(n,1);
    X(1) = p0(1);    Y(1) = p0(2);    theta(1) = p0(3);

    for m = 1:n-1
        if abs(k(m)) < 1e-8
            X(m+1)     = X(m) + L(m)*cos(theta(m));
            Y(m+1)     = Y(m) + L(m)*sin(theta(m));
            theta(m+1) = theta(m);
        else
            delta_theta = k(m)*L(m);
            X(m+1)      = X(m) + (sin(theta(m)+delta_theta) - sin(theta(m))) / k(m);
            Y(m+1)      = Y(m) - (cos(theta(m)+delta_theta) - cos(theta(m))) / k(m);
            theta(m+1)  = theta(m) + delta_theta;
        end
    end
    route = struct('n', n, 'kappa', k(:), 'labels', {lb}, 'line_seg', continuous_segment, ...
                   's_total', continuous_segment(end), 'X0', X, 'Y0', Y, 'th0', theta);
end

function [XM, YM, thM, kap, idx] = route_xytheta(s_vec, rt)
    sc  = min(max(s_vec(:), 0), rt.s_total);
    idx = discretize(sc, rt.line_seg);
    ds  = sc - rt.line_seg(idx);
    kap = rt.kappa(idx);
    th  = rt.th0(idx);

    XM        = rt.X0(idx) + ds .* cos(th);
    YM        = rt.Y0(idx) + ds .* sin(th);
    curve     = abs(kap) >= 1e-9;
    XM(curve) = rt.X0(idx(curve)) + (sin(th(curve) + kap(curve).*ds(curve)) - sin(th(curve))) ./ kap(curve);
    YM(curve) = rt.Y0(idx(curve)) - (cos(th(curve) + kap(curve).*ds(curve)) - cos(th(curve))) ./ kap(curve);
    thM       = th + kap .* ds;
end

function [Ts, OS, ess_pct] = calc_metrics(t_v, y_v, y_ss, scale0)
    err = y_v - y_ss;  sc = max(scale0, max(abs(err)));
    if isempty(t_v) || sc < 1e-9, Ts = 0; OS = 0; ess_pct = 0; return; end
    sgn = sign(err(1));  if sgn == 0, sgn = 1; end
    OS  = max(0, (-min(sgn * err) / sc) * 100);
    ix  = find(abs(err) > 0.02 * sc, 1, 'last');
    Ts  = 0;  if ~isempty(ix), Ts = t_v(ix); end
    ess_pct = (abs(y_v(end)) / sc) * 100;
end

function style_axes(ax)
    set(ax, 'FontName', 'Helvetica', 'FontSize', 10, 'LineWidth', 0.8, ...
            'Box', 'on', 'GridAlpha', 0.18, 'Layer', 'top');
    grid(ax, 'on');
end

function pad_ylim(ax, pad_bot, pad_top)
    yl = ylim(ax);
    span = yl(2) - yl(1);
    if span < 1e-6
        span = max(1.0, abs(yl(1)) * 0.2);
    end
    ylim(ax, [yl(1) - pad_bot * span, yl(2) + pad_top * span]);
end

% Plot Type 1: Whole tracking process with a DOT representing tracking point S
function fig_h = plot_map_dot(sim, rt_oth, d_obs, fname)
    fig_h = figure('Name', fname, 'Color', 'w', 'Renderer', 'painters', 'Position', [70, 120, 960, 460]);
    ax = axes(fig_h); hold(ax, 'on'); style_axes(ax); axis(ax, 'equal');

    [Xo, Yo]   = route_xytheta(linspace(rt_oth.line_seg(4), rt_oth.s_total, 250), rt_oth);
    p_rem      = plot(ax, Xo, Yo, '-.', 'Color', [0.45, 0.45, 0.45], 'LineWidth', 1.3);
    [Xob, Yob] = route_xytheta(rt_oth.line_seg(5), rt_oth);  th = linspace(0, 2*pi, 60);
    plot(ax, Xob + 0.14*cos(th), Yob + 0.14*sin(th), ':', 'Color', [0.85, 0.25, 0.20], ...
         'LineWidth', 1.0, 'HandleVisibility', 'off');
    p_obs = fill(ax, Xob + 0.5*d_obs*cos(th), Yob + 0.5*d_obs*sin(th), [0.85, 0.20, 0.15], ...
                 'EdgeColor', [0.45, 0.05, 0.05], 'LineWidth', 0.8);

    p_ref = plot(ax, sim.XM, sim.YM, '-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 2.0);

    % Evenly spaced arc-length snapshots for dot markers (zero overlap)
    n_dots    = 28;
    s_targets = linspace(min(sim.s_arc), max(sim.s_arc), n_dots);
    idx_dot   = zeros(1, n_dots);
    for m = 1:n_dots, [~, idx_dot(m)] = min(abs(sim.s_arc - s_targets(m))); end
    idx_dot = unique(idx_dot);

    % Combined trajectory + dot markers in a single legend handle
    p_dot = plot(ax, sim.Xs, sim.Ys, '-o', 'Color', [0.05, 0.58, 0.22], 'LineWidth', 1.5, ...
                 'MarkerIndices', idx_dot, 'MarkerSize', 5.5, ...
                 'MarkerFaceColor', [0.92, 0.22, 0.16], 'MarkerEdgeColor', [0.15, 0.15, 0.15]);

    % Clean Start / End annotations (not cluttering legend)
    plot(ax, sim.Xs(1), sim.Ys(1), 's', 'MarkerSize', 8, 'MarkerFaceColor', [0.10, 0.72, 0.25], ...
         'MarkerEdgeColor', 'k', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    text(ax, sim.Xs(1) + 0.06, sim.Ys(1) - 0.10, 'Start', 'FontSize', 9, 'FontWeight', 'bold', ...
         'Color', [0.05, 0.45, 0.15]);

    plot(ax, sim.Xs(end), sim.Ys(end), 'p', 'MarkerSize', 11, 'MarkerFaceColor', [0.98, 0.78, 0.05], ...
         'MarkerEdgeColor', 'k', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    text(ax, sim.Xs(end) + 0.06, sim.Ys(end) + 0.08, 'End', 'FontSize', 9, 'FontWeight', 'bold', ...
         'Color', [0.55, 0.38, 0.00]);

    xlim(ax, [-3.35, 0.35]);
    ylim(ax, [-0.25, 1.72]);
    xlabel(ax, 'X (m)', 'FontWeight', 'bold');
    ylabel(ax, 'Y (m)', 'FontWeight', 'bold');
    title(ax, fname, 'FontWeight', 'bold', 'FontSize', 11.5);

    lgd = legend(ax, [p_ref, p_dot, p_rem, p_obs], ...
                 {'Desired path', 'Tracking point S', 'Blocked branch', 'Obstacle'}, ...
                 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 9.5);
    lgd.ItemTokenSize = [22, 12];
end

% Plot Type 2: Whole tracking process with a RECTANGLE representing the robot chassis
function fig_h = plot_map_rect(sim, rt_oth, d_obs, Lb, Wb, fname)
    fig_h = figure('Name', fname, 'Color', 'w', 'Renderer', 'painters', 'Position', [90, 80, 960, 460]);
    ax = axes(fig_h); hold(ax, 'on'); style_axes(ax); axis(ax, 'equal');

    [Xo, Yo]   = route_xytheta(linspace(rt_oth.line_seg(4), rt_oth.s_total, 250), rt_oth);
    plot(ax, Xo, Yo, '-.', 'Color', [0.50, 0.50, 0.50], 'LineWidth', 1.2, 'HandleVisibility', 'off');
    [Xob, Yob] = route_xytheta(rt_oth.line_seg(5), rt_oth);  th = linspace(0, 2*pi, 60);
    plot(ax, Xob + 0.14*cos(th), Yob + 0.14*sin(th), ':', 'Color', [0.85, 0.25, 0.20], ...
         'LineWidth', 1.0, 'HandleVisibility', 'off');
    p_obs = fill(ax, Xob + 0.5*d_obs*cos(th), Yob + 0.5*d_obs*sin(th), [0.85, 0.20, 0.15], ...
                 'EdgeColor', [0.45, 0.05, 0.05], 'LineWidth', 0.8);

    % 15 non-overlapping opaque-pastel chassis rectangles (guaranteed crisp vector PDF/SVG)
    p_rect = draw_boxes(ax, sim, Lb, Wb, 15);
    p_ref  = plot(ax, sim.XM, sim.YM, '-',  'Color', [0.00, 0.45, 0.74], 'LineWidth', 1.9);
    p_trk  = plot(ax, sim.Xs, sim.Ys, '--', 'Color', [0.05, 0.58, 0.22], 'LineWidth', 1.5);

    text(ax, sim.Xc(1) + 0.14, sim.Yc(1) - 0.12, 'Start', 'FontSize', 9, 'FontWeight', 'bold', ...
         'Color', [0.05, 0.45, 0.15]);
    text(ax, sim.Xc(end) + 0.14, sim.Yc(end) + 0.10, 'End', 'FontSize', 9, 'FontWeight', 'bold', ...
         'Color', [0.55, 0.38, 0.00]);

    xlim(ax, [-3.35, 0.35]);
    ylim(ax, [-0.25, 1.72]);
    xlabel(ax, 'X (m)', 'FontWeight', 'bold');
    ylabel(ax, 'Y (m)', 'FontWeight', 'bold');
    title(ax, fname, 'FontWeight', 'bold', 'FontSize', 11.5);

    lgd = legend(ax, [p_ref, p_rect, p_trk, p_obs], ...
                 {'Desired path', 'Robot chassis', 'Tracking path S', 'Obstacle'}, ...
                 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 9.5);
    lgd.ItemTokenSize = [22, 12];
end

function sub = slice_sim_window(sim, mask)
    sub = struct('s_arc', sim.s_arc(mask), 'XM', sim.XM(mask), 'YM', sim.YM(mask), ...
                 'Xc', sim.Xc(mask), 'Yc', sim.Yc(mask), 'Xs', sim.Xs(mask), 'Ys', sim.Ys(mask), ...
                 'thR', sim.thR(mask));
end

function p_leg = draw_boxes(ax, sim, Lb, Wb, n_box)
    s_targets = linspace(min(sim.s_arc), max(sim.s_arc), n_box);
    idx = zeros(1, n_box);
    for m = 1:n_box, [~, idx(m)] = min(abs(sim.s_arc - s_targets(m))); end
    idx = unique(idx);
    bx = [-0.5, 0.5, 0.5, -0.5]*Lb;  by = [-0.5, -0.5, 0.5, 0.5]*Wb;
    p_leg = [];
    for j = 1:numel(idx)
        k = idx(j);
        R = [cos(sim.thR(k)), -sin(sim.thR(k)); sin(sim.thR(k)), cos(sim.thR(k))];
        p = R * [bx; by];
        if j == 1
            p_leg = patch(ax, sim.Xc(k)+p(1,:), sim.Yc(k)+p(2,:), [0.99, 0.92, 0.90], ...
                          'EdgeColor', [0.20, 0.20, 0.20], 'LineWidth', 0.85);
        else
            patch(ax, sim.Xc(k)+p(1,:), sim.Yc(k)+p(2,:), [0.99, 0.92, 0.90], ...
                  'EdgeColor', [0.20, 0.20, 0.20], 'LineWidth', 0.85, 'HandleVisibility', 'off');
        end
        plot(ax, [sim.Xc(k), sim.Xs(k)], [sim.Yc(k), sim.Ys(k)], 'k-', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax, sim.Xs(k), sim.Ys(k), 'o', 'MarkerSize', 3.5, 'MarkerFaceColor', [0.05, 0.58, 0.22], ...
             'MarkerEdgeColor', 'k', 'LineWidth', 0.6, 'HandleVisibility', 'off');
    end
end

% Clean non-overlapping shaded region bands for R500, R800, and optional Brake marker
function mark_segs(ax, sim, has_brake)
    yl = ylim(ax);
    y_lbl = yl(2) - 0.04 * (yl(2) - yl(1));

    % R500 curve band (segment 2)
    if numel(sim.t_in) >= 2 && ~isnan(sim.t_in(2)) && ~isnan(sim.t_out(2))
        t1 = sim.t_in(2);  t2 = sim.t_out(2);
        h1 = patch(ax, [t1, t2, t2, t1], [yl(1), yl(1), yl(2), yl(2)], [0.91, 0.95, 1.00], ...
                   'EdgeColor', 'none', 'HandleVisibility', 'off');
        uistack(h1, 'bottom');
        text(ax, 0.5*(t1+t2), y_lbl, 'R500', 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'top', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.15, 0.35, 0.65]);
    end

    % R800 S-curve band (segments 4 to 5)
    if numel(sim.t_in) >= 5 && ~isnan(sim.t_in(4)) && ~isnan(sim.t_out(5))
        t1 = sim.t_in(4);  t2 = sim.t_out(5);
        h2 = patch(ax, [t1, t2, t2, t1], [yl(1), yl(1), yl(2), yl(2)], [1.00, 0.95, 0.89], ...
                   'EdgeColor', 'none', 'HandleVisibility', 'off');
        uistack(h2, 'bottom');
        text(ax, 0.5*(t1+t2), y_lbl, 'R800', 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'top', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.72, 0.35, 0.05]);
    end

    % Braking start marker (only if braking controller is enabled)
    if has_brake && ~isnan(sim.t_brk)
        xline(ax, sim.t_brk, '--', 'Color', [0.55, 0.15, 0.55], 'LineWidth', 1.0, 'HandleVisibility', 'off');
        text(ax, sim.t_brk + 0.06, y_lbl, 'Brake', 'HorizontalAlignment', 'left', ...
             'VerticalAlignment', 'top', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.55, 0.15, 0.55]);
    end
end

% Export crisp true-vector PDF & SVG for report (painters renderer, no toolbar, tight crop)
function [] = save_report_formats(fig_h, f_path, f_name)
    if ~exist(f_path, 'dir')
        mkdir(f_path);
    end

    set(fig_h, 'Renderer', 'painters', 'Color', 'w');
    ax_list = findall(fig_h, 'Type', 'axes');
    for k = 1:length(ax_list)
        if isprop(ax_list(k), 'Toolbar') && ~isempty(ax_list(k).Toolbar)
            ax_list(k).Toolbar.Visible = 'off';
        end
    end
    drawnow;

    pdf_file = fullfile(f_path, [f_name, '.pdf']);
    svg_file = fullfile(f_path, [f_name, '.svg']);

    % Vector PDF (prefer exportgraphics for clean tight crop)
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig_h, pdf_file, 'ContentType', 'vector', 'BackgroundColor', 'white');
    else
        set(fig_h, 'Units', 'inches');
        fig_pos = get(fig_h, 'Position');
        set(fig_h, 'PaperUnits', 'inches', ...
                   'PaperSize', [fig_pos(3), fig_pos(4)], ...
                   'PaperPosition', [0, 0, fig_pos(3), fig_pos(4)], ...
                   'PaperPositionMode', 'manual');
        print(fig_h, pdf_file, '-dpdf', '-painters');
    end

    % Vector SVG
    set(fig_h, 'Units', 'inches');
    fig_pos = get(fig_h, 'Position');
    set(fig_h, 'PaperUnits', 'inches', ...
               'PaperSize', [fig_pos(3), fig_pos(4)], ...
               'PaperPosition', [0, 0, fig_pos(3), fig_pos(4)], ...
               'PaperPositionMode', 'manual');
    print(fig_h, svg_file, '-dsvg', '-painters');
end