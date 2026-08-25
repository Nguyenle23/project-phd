function eng = pmp_ecms_engine(batt_matfile, n_grid, dt)
%PMP_ECMS_ENGINE  Khoi tao PMP/ECMS engine - port TRUNG THANH tu ecms_pmp.py.
%
%   eng = pmp_ecms_engine()
%   eng = pmp_ecms_engine(batt_matfile, n_grid, dt)
%
%   PORT tu class ECMS trong plant_py/ecms_pmp.py. Tra ve struct 'eng':
%     - Du lieu precompute: P_fc_grid, Pnet_grid, mH2_grid, ...
%     - Tham so FC (fc_params 'mirai2') va Battery (2D LUT Rint)
%     - Function handle (public API):
%         eng.control(soc, P_dem_W, s)
%             -> P_fc_gross_kW toi uu (cuc tieu Hamiltonian)
%         eng.run(cycle, s, soc0, stride)
%             -> struct ket qua closed-loop ECMS
%         eng.shooting(cycle, soc0, s_lo, s_hi, tol, n_iter)
%             -> s* charge-sustaining (bisection)
%
%   YEU CAU:
%     fc_params.m, fc_polcurve.m, fc_gas_ss.m, fc_psat.m  (tren MATLAB path)
%     2D_LUT_Bat_NCR20700B_80S8P.mat  (thu muc hien tai hoac PATH)
%
%   VD:
%     eng = pmp_ecms_engine();
%     d = load('plant_py/cycles/WLTC3.mat');
%     tg = (0:0.1:d.t(end))';
%     cycle.v = interp1(d.t, d.v_mps, tg, 'linear');
%     cycle.Pdem_W = interp1(d.t, d.P_demand_kW, tg, 'linear') * 1e3;
%     s_star = eng.shooting(cycle, 0.6, 1.0, 6.0, 2e-3, 24);
%     result = eng.run(cycle, s_star, 0.6, 1);
%
%   Xem them: ecms_pmp.py, evaluate_pmp.m, run_pmp_python.m

% --- Mac dinh ---
if nargin < 1 || isempty(batt_matfile)
    batt_matfile = '2D_LUT_Bat_NCR20700B_80S8P.mat';
end
if nargin < 2 || isempty(n_grid), n_grid = 130; end
if nargin < 3 || isempty(dt),     dt     = 0.1; end

% --- Kiem tra dependencies ---
assert(~isempty(which('fc_params')), ...
    'fc_params.m khong tim thay. Them thu muc RL-method vao MATLAB path.');
assert(exist(batt_matfile, 'file') == 2, ...
    'File battery "%s" khong ton tai. Kiem tra duong dan.', batt_matfile);

% =====================================================================
%  1. FC PARAMETERS + PRECOMPUTE GRIDS
% =====================================================================
eng.fc  = fc_params('mirai2');
eng.dt  = dt;
eng.LHV = eng.fc.LHV_H2;

% Tinh duong phan cuc tren luoi dong day du (2000 diem)
Igrid = linspace(0, eng.fc.I_max, 2000);
o = fc_polcurve(eng.fc, Igrid);

% P_fc gross [kW], don dieu hoa bang cummax (= Python np.maximum.accumulate)
Pg = cummax(o.P_W / 1e3);
eng.P_fc_max = max(Pg);

% Luoi ung vien P_fc gross (n_grid diem deu)
eng.P_fc_grid = linspace(0, eng.P_fc_max, n_grid)';      % [kW] column

% Noi suy nguoc: P_fc_gross -> I_fc
I_of_Pg = interp1(Pg(:), Igrid(:), eng.P_fc_grid, 'linear', 'extrap');

% Tinh lai polcurve tai cac diem ung vien -> precompute P_net, mH2, BOP, ...
og = fc_polcurve(eng.fc, I_of_Pg(:)');

eng.Pnet_grid      = og.P_net_W(:);        % [W] net (da tru BOP)
eng.mH2_grid       = og.mH2_gs(:);         % [g/s] H2
eng.Pcomp_grid     = og.P_comp_W(:);       % [W] may nen khi (BOP)
eng.I_fc_grid      = I_of_Pg(:);           % [A] dong stack
eng.V_fc_grid      = og.V_stack(:);        % [V] dien ap stack
eng.eta_stack_grid = og.eta_stack(:);       % [-] hieu suat stack (gross-basis)

% eta_system (net-basis) - tranh chia cho 0
denom_eta = eng.mH2_grid * 1e-3 * eng.LHV;
eng.eta_sys_grid = zeros(n_grid, 1);
valid_eta = denom_eta > 0;
eng.eta_sys_grid(valid_eta) = eng.Pnet_grid(valid_eta) ./ denom_eta(valid_eta);

% =====================================================================
%  2. BATTERY (2D LUT Rint - khop Python battery.py)
% =====================================================================
bat_raw = load(batt_matfile);
fn = fieldnames(bat_raw);
B = [];
for i = 1:numel(fn)
    if isstruct(bat_raw.(fn{i})), B = bat_raw.(fn{i}); break; end
end
assert(~isempty(B), ...
    'Khong tim thay struct battery trong %s.', batt_matfile);

eng.bat.Ns         = double(B.Specs.N_series);
eng.bat.Np         = double(B.Specs.N_parallel);
eng.bat.Qc         = double(B.Specs.Q_cell_Ah);
eng.bat.Q_pack_Ah  = eng.bat.Qc * eng.bat.Np;
eng.bat.kPack      = eng.bat.Ns / eng.bat.Np;

% Gioi han dong pack (khop Python: C_chg=0.5, C_dis=5.0)
eng.bat.C_chg      = 0.5;
eng.bat.C_dis      = 5.0;
eng.bat.I_chg_max  = eng.bat.C_chg * eng.bat.Q_pack_Ah;   % [A] sac (~16 A)
eng.bat.I_dis_max  = eng.bat.C_dis * eng.bat.Q_pack_Ah;   % [A] xa  (~160 A)

% Bang tra OCV (per-cell)
eng.bat.ocv_soc = double(B.OCV.SOC(:));
eng.bat.ocv_val = double(B.OCV.Val(:));

% Bang tra R_Dis, R_Chg (per-cell, 2D: [nSOC x nI])
eng.bat.d_SOC = double(B.R_Dis.SOC_2D(:));
eng.bat.d_I   = double(B.R_Dis.I_vec(:));
eng.bat.d_V   = double(B.R_Dis.Val_2D);
eng.bat.c_SOC = double(B.R_Chg.SOC_2D(:));
eng.bat.c_I   = double(B.R_Chg.I_vec(:));
eng.bat.c_V   = double(B.R_Chg.Val_2D);

% =====================================================================
%  3. FUNCTION HANDLES (PUBLIC API)
%  Luu y: eng bi capture theo gia tri (value) tai thoi diem tao handle,
%  cac impl function goi nhau truc tiep qua local function, KHONG can
%  di qua eng.control / eng.run.
% =====================================================================
eng.control  = @(soc, P_dem_W, s) ...
                  pmp_control_impl(eng, soc, P_dem_W, s);
eng.run      = @(cycle, s, soc0, stride) ...
                  pmp_run_impl(eng, cycle, s, soc0, stride);
eng.shooting = @(cycle, soc0, s_lo, s_hi, tol, n_iter) ...
                  pmp_shooting_impl(eng, cycle, soc0, s_lo, s_hi, tol, n_iter);

end  % pmp_ecms_engine


% #####################################################################
%  LOCAL FUNCTIONS
% #####################################################################

% =====================================================================
%  bat_Voc  --  OCV pack [V]  (= Python Battery.Voc)
%  Ns cell noi tiep, spline noi suy bang OCV per-cell
% =====================================================================
function V = bat_Voc(eng, soc)
    soc = min(max(soc, 0), 1);
    V   = eng.bat.Ns * interp1(eng.bat.ocv_soc, eng.bat.ocv_val, ...
                                soc, 'spline');
end


% =====================================================================
%  P_chg_max_W / P_dis_max_W  --  cong suat gioi han pin [W]
%  (= Python ECMS._P_chg_max_W / _P_dis_max_W)
% =====================================================================
function P = P_chg_max_W(eng, soc)
    P = eng.bat.I_chg_max * bat_Voc(eng, soc);      % ~16 A * V
end

function P = P_dis_max_W(eng, soc)
    P = eng.bat.I_dis_max * bat_Voc(eng, soc);      % ~160 A * V
end


% =====================================================================
%  bat_step  --  Battery step (power-driven)  (= Python Battery.step)
%
%  Giai I tu P_batt bang lap diem co dinh 4 lan (R phu thuoc |I|),
%  roi kep I vao [-I_chg_max, I_dis_max], cap nhat SOC coulomb counting.
%
%  Quy uoc: P_batt > 0 = XA (SOC giam), P_batt < 0 = SAC
%
%  OUTPUT: [soc_new, I_pack, V_terminal, R_pack]
% =====================================================================
function [soc_new, I, V_term, R] = bat_step(eng, soc, P_batt_W, dt)
    Voc      = bat_Voc(eng, soc);
    charging = P_batt_W < 0;
    I        = 0;
    R        = eng.bat.kPack * 0.01;       % gia tri khoi tao (se bi ghi de)
    soc_cl   = min(max(soc, 0), 1);

    for iter = 1:4                                              %#ok<FXUP>
        I_cell = abs(I) / eng.bat.Np;
        if charging
            Ic     = min(max(I_cell, min(eng.bat.c_I)), max(eng.bat.c_I));
            R_cell = interp2(eng.bat.c_I, eng.bat.c_SOC, eng.bat.c_V, ...
                             Ic, soc_cl, 'spline');
        else
            Ic     = min(max(I_cell, min(eng.bat.d_I)), max(eng.bat.d_I));
            R_cell = interp2(eng.bat.d_I, eng.bat.d_SOC, eng.bat.d_V, ...
                             Ic, soc_cl, 'spline');
        end
        R    = R_cell * eng.bat.kPack;
        disc = Voc^2 - 4*R*P_batt_W;
        disc = max(disc, 0);
        I    = (Voc - sqrt(disc)) / (2*R);
    end

    % Kep dong [-I_chg_max, I_dis_max]  (= Python np.clip)
    I = min(max(I, -eng.bat.I_chg_max), eng.bat.I_dis_max);

    % Coulomb counting
    soc_new = min(max(soc - I * dt / (3600 * eng.bat.Q_pack_Ah), 0), 1);
    V_term  = Voc - I * R;
end


% =====================================================================
%  pmp_control_impl  --  CUC TIEU HAMILTONIAN tuc thoi
%  (= Python ECMS.control)
%
%  equiv = mH2*1e-3  +  s * P_batt_eff / LHV
%  P_fc* = argmin(equiv)  tren luoi P_fc_grid
%
%  Tra ve: P_fc_gross_kW toi uu
% =====================================================================
function P_fc_opt = pmp_control_impl(eng, soc, P_dem_W, s)
    % P_batt cua TUNG ung vien P_fc
    P_batt     = P_dem_W - eng.Pnet_grid;                          % [W]

    % Kep vao gioi han pin (pin chi nhan/cap trong pham vi dong cho phep)
    P_batt_eff = min(max(P_batt, -P_chg_max_W(eng, soc)), ...
                     P_dis_max_W(eng, soc));

    % Equivalent fuel consumption (Hamiltonian)
    equiv = eng.mH2_grid * 1e-3 + s * P_batt_eff / eng.LHV;      % [kg/s]

    % Argmin
    [~, j]   = min(equiv);
    P_fc_opt = eng.P_fc_grid(j);
end


% =====================================================================
%  pmp_run_impl  --  Closed-loop ECMS voi s co dinh
%  (= Python ECMS.run)
%
%  cycle struct can co:  .v [m/s]  va  .Pdem_W [W]
%
%  OUTPUT struct (tat ca la column vector N x 1):
%    .s, .soc0, .soc_end, .H2_g, .H2_100, .H2_100_corr, .eta, .km
%    .dt, .N, .t, .v, .SOC, .Pfc_kW, .P_fc_net_W, .P_batt_W
%    .mH2_gs, .I_batt, .V_batt, .R_batt
%    .I_fc, .V_fc, .P_comp_W, .eta_stack, .eta_system
% =====================================================================
function result = pmp_run_impl(eng, cycle, s, soc0, stride)
    v  = cycle.v(1:stride:end);
    Pd = cycle.Pdem_W(1:stride:end);
    dt = eng.dt * stride;
    N  = numel(Pd);

    soc  = soc0;
    H2   = 0;
    SOCs = zeros(N, 1);
    Pfc  = zeros(N, 1);          % [kW] gross
    PfnV = zeros(N, 1);          % [W]  net
    PbV  = zeros(N, 1);          % [W]  battery (requested)
    mH2v = zeros(N, 1);          % [g/s]
    Ibv  = zeros(N, 1);          % [A]
    Vbv  = zeros(N, 1);          % [V]
    Rbv  = zeros(N, 1);          % [Ohm]
    etas = [];

    for k = 1:N
        SOCs(k) = soc;

        % --- ECMS: chon P_fc toi uu ---
        a = pmp_control_impl(eng, soc, Pd(k), s);

        % --- Noi suy P_net, mH2 tu bang precompute (nhanh, khong goi
        %     fc_polcurve moi buoc) ---
        pfn = interp1(eng.P_fc_grid, eng.Pnet_grid, a, 'linear', 'extrap');
        mh2 = interp1(eng.P_fc_grid, eng.mH2_grid,  a, 'linear', 'extrap');

        % --- Battery ---
        Pb = Pd(k) - pfn;
        [soc, Ib, Vb, Rb] = bat_step(eng, soc, Pb, dt);

        % --- Tich luy ---
        H2      = H2 + mh2 * dt;
        Pfc(k)  = a;              % P_fc gross [kW]
        PfnV(k) = pfn;            % P_fc net   [W]
        PbV(k)  = Pb;             % P_batt     [W]
        mH2v(k) = mh2;            % mH2        [g/s]
        Ibv(k)  = Ib;             % I_batt     [A]
        Vbv(k)  = Vb;             % V_batt     [V]
        Rbv(k)  = Rb;             % R_batt     [Ohm]

        % Hieu suat FC (chi khi FC hoat dong: P_net > 500 W)
        if pfn > 500
            etas(end+1) = pfn / max(mh2 * 1e-3 * eng.LHV, 1e-9); %#ok<AGROW>
        end
    end

    % --- Quang duong [km] ---
    km = trapz(max(v, 0)) * dt / 1000;

    % --- Hieu suat FC trung binh ---
    if ~isempty(etas)
        eon = mean(etas);
    else
        eon = 0.55;
    end

    % --- SOC correction (khop Python ECMS.run) ---
    Ep      = eng.bat.Q_pack_Ah * bat_Voc(eng, 0.5);
    dSOC    = soc - soc0;
    h2_corr = H2 - dSOC * Ep * 3600 / (max(eon, 0.3) * eng.LHV) * 1000;

    % --- FC detailed quantities (noi suy tu grid) ---
    I_fc       = interp1(eng.P_fc_grid, eng.I_fc_grid,       Pfc, ...
                         'linear', 'extrap');
    V_fc       = interp1(eng.P_fc_grid, eng.V_fc_grid,       Pfc, ...
                         'linear', 'extrap');
    P_comp_W   = interp1(eng.P_fc_grid, eng.Pcomp_grid,      Pfc, ...
                         'linear', 'extrap');
    eta_stack  = interp1(eng.P_fc_grid, eng.eta_stack_grid,   Pfc, ...
                         'linear', 'extrap');
    eta_system = interp1(eng.P_fc_grid, eng.eta_sys_grid,     Pfc, ...
                         'linear', 'extrap');

    % --- Ket qua ---
    result.s           = s;
    result.soc0        = soc0;
    result.soc_end     = soc;
    result.H2_g        = H2;
    result.H2_100      = H2 / (10 * km);
    result.H2_100_corr = h2_corr / (10 * km);
    result.eta         = eon;
    result.km          = km;
    result.dt          = dt;
    result.N           = N;
    result.t           = (0:N-1)' * dt;
    result.v           = v(:);
    result.SOC         = SOCs;
    result.Pfc_kW      = Pfc;
    result.P_fc_net_W  = PfnV;
    result.P_batt_W    = PbV;
    result.mH2_gs      = mH2v;
    result.I_batt      = Ibv;
    result.V_batt      = Vbv;
    result.R_batt      = Rbv;
    result.I_fc        = I_fc;
    result.V_fc        = V_fc;
    result.P_comp_W    = P_comp_W;
    result.eta_stack   = eta_stack;
    result.eta_system  = eta_system;
end


% =====================================================================
%  pmp_shooting_impl  --  Bisection tren s -> s*
%  (= Python ECMS.pmp_shooting)
%
%  Charge-sustaining: SOC_end ≈ soc0
%  Dung stride=10 de chay nhanh (dt_eff = 1 s), chi nham tim s*
% =====================================================================
function s_star = pmp_shooting_impl(eng, cycle, soc0, s_lo, s_hi, tol, n_iter)
    for i = 1:n_iter
        s_mid = 0.5 * (s_lo + s_hi);
        r     = pmp_run_impl(eng, cycle, s_mid, soc0, 10);    % stride=10
        d     = r.soc_end - soc0;

        if abs(d) < tol
            s_star = s_mid;
            fprintf('  [shooting] Hoi tu sau %d lan: s*=%.5f, drift=%.4f\n', i, s_mid, d);
            return;
        end

        if d > 0     % s lon -> FC nhieu -> SOC tang -> giam s
            s_hi = s_mid;
        else         % s nho -> FC it   -> SOC giam -> tang s
            s_lo = s_mid;
        end
    end

    s_star = 0.5 * (s_lo + s_hi);
    fprintf('  [shooting] Het %d vong, s*=%.5f, drift=%.4f\n', n_iter, s_star, d);
end
