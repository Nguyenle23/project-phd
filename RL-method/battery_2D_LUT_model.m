function out = battery_2D_LUT_model(Batt, t, I_pack, SOC_init, opts)
%BATTERY_2D_LUT_MODEL  Exact MATLAB replica of the "NCR2070B Battery Model"
%   2-D lookup-table (Rint / internal-resistance equivalent-circuit) subsystem
%   found in Copy_of_Batt_2D_LUT.slx.
%
%   This function reproduces the Simulink block diagram block-for-block for an
%   N_series x N_parallel pack of NCR20700B cells. It is configuration-agnostic:
%   change Batt.Specs.N_parallel to switch between 80S3P, 80S8P, etc.
%
%   USAGE
%     load('2D_LUT_Bat_NCR20700B_80S8P.mat');           % defines NCR2070B_Batt
%     t      = 0:0.1:60;                                 % s
%     I_pack = 100*ones(size(t));                        % A  (+ = discharge)
%     out    = battery_2D_LUT_model(NCR2070B_Batt, t, I_pack, 0.9);
%     plot(t, out.V_batt_V);
%
%   INPUTS
%     Batt      struct with fields Specs, OCV, R_Dis, R_Chg (see the .mat files).
%     t         time vector [s], monotonically increasing.
%     I_pack    pack current [A], same size as t. SIGN CONVENTION: + = discharge
%               (SOC decreases), - = charge (SOC increases).
%     SOC_init  initial state of charge, 0..1.
%     opts      (optional) struct:
%                 .InterpMethod   'spline' (default, matches Simulink "Cubic
%                                 spline") | 'linear'
%                 .BugCompat      false (default) = CORRECTED model, discharge
%                                 resistance scaled to pack like the charge path.
%                                 true = reproduce the ORIGINAL .slx exactly,
%                                 including the discharge-R scaling bug (use only
%                                 to cross-check against the un-fixed Simulink
%                                 model).
%                 .ClampCellCurrent true (default) = clamp cell current to the
%                                 table range before lookup, preventing
%                                 non-physical cubic-spline extrapolation.
%
%   OUTPUT (struct of column vectors, one row per time step)
%     out.SOC            state of charge [-]
%     out.I_cell_A       per-cell current magnitude [A]
%     out.R_batt_Ohm     pack internal resistance used [Ohm]
%     out.OCV_pack_V     pack open-circuit voltage [V]
%     out.V_batt_V       pack terminal voltage [V]
%     out.P_batt_W       delivered electrical power  V*I  [W]
%     out.P_loss_W       ohmic loss  I^2*R           [W]
%     out.charging       logical, true where charging
%
%   BLOCK-BY-BLOCK MAPPING (Simulink -> code)
%     Gain2  1/N_parallel .......... I_cell = |I_pack|/Np
%     SOC-OCV Table + Gain3 Ns ..... OCV_pack = Ns * interp(OCV.SOC, OCV.Val, SOC)
%     R_Dischg / R_Chg 2-D LUT ..... R_cell = interp2(I_vec, SOC_2D, Val_2D, ...)
%     R_Chg block *(Ns/Np) ......... pack scaling (charge)  -> R = R_cell*Ns/Np
%     [FIX] discharge *(Ns/Np) ..... pack scaling (discharge) applied identically
%     Switch Current2/3 ............ charge vs discharge R selected by sign(I)
%     Subtract ..................... V = OCV_pack - I_pack*R
%     Gain4 1/3600 & Gain5 ......... SOC = SOC_init - (1/(3600*Qcell*Np)) * INT(I) dt
%     Integrator ................... coulomb counting (state)
%     Product5 / Product3 .......... P_batt = V*I ,  P_loss = I^2*R

    if nargin < 5, opts = struct(); end
    if ~isfield(opts,'InterpMethod'),      opts.InterpMethod      = 'spline'; end
    if ~isfield(opts,'BugCompat'),         opts.BugCompat         = false;    end
    if ~isfield(opts,'ClampCellCurrent'),  opts.ClampCellCurrent  = true;     end

    t      = t(:);
    I_pack = I_pack(:);
    n      = numel(t);

    % ---- Pack specification ----
    Ns   = double(Batt.Specs.N_series);
    Np   = double(Batt.Specs.N_parallel);
    Qc   = double(Batt.Specs.Q_cell_Ah);     % Ah per cell
    kPack = Ns/Np;                            % series/parallel resistance scaling

    % ---- SOC by coulomb counting (mirrors Integrator + Gain4 + Gain5 + Add3) ----
    % dSOC/dt = -I_pack / (3600 * Qc * Np)
    charge_throughput = cumtrapz(t, I_pack);                 % A*s
    SOC = SOC_init - charge_throughput ./ (3600*Qc*Np);      % [-]
    SOC = min(max(SOC,0),1);                                 % keep within table domain

    % ---- Per-cell current magnitude (Abs1 -> Gain2) ----
    I_cell = abs(I_pack) ./ Np;

    % ---- Table axes ----
    ocvS = Batt.OCV.SOC(:);     ocvV = Batt.OCV.Val(:);
    dIv  = Batt.R_Dis.I_vec(:); dS   = Batt.R_Dis.SOC_2D(:); dV = Batt.R_Dis.Val_2D; % [SOC x I]
    cIv  = Batt.R_Chg.I_vec(:); cS   = Batt.R_Chg.SOC_2D(:); cV = Batt.R_Chg.Val_2D; % [SOC x I]

    charging = I_pack < 0;                                   % Switch criterion (u2>0 -> discharge)

    % ---- Cell current clamp (guards cubic-spline extrapolation) ----
    Icd = I_cell; Icc = I_cell;
    if opts.ClampCellCurrent
        Icd = min(max(I_cell, min(dIv)), max(dIv));
        Icc = min(max(I_cell, min(cIv)), max(cIv));
    end

    % ---- 2-D resistance lookups (per cell) ----
    % interp2(Xgrid=I_vec, Ygrid=SOC_2D, V=Val_2D[SOC x I], xq=Icell, yq=SOC)
    R_cell_dis = interp2(dIv, dS, dV, Icd, SOC, opts.InterpMethod);
    R_cell_chg = interp2(cIv, cS, cV, Icc, SOC, opts.InterpMethod);

    % ---- Pack scaling ----
    R_dis = R_cell_dis * kPack;                              % [FIX] discharge scaled to pack
    if opts.BugCompat
        R_dis = R_cell_dis;                                 % ORIGINAL .slx: per-cell (bug)
    end
    R_chg = R_cell_chg * kPack;                              % charge (matches R_Chg block)

    % ---- Select R by sign of current (Switch Current2/3) ----
    R = R_dis;
    R(charging) = R_chg(charging);

    % ---- Open-circuit and terminal voltage ----
    OCV_pack = Ns * interp1(ocvS, ocvV, SOC, opts.InterpMethod);
    V = OCV_pack - I_pack .* R;                              % Subtract block

    % ---- Power ----
    P_batt = V .* I_pack;                                    % Product5  (V*I)
    P_loss = (I_pack.^2) .* R;                               % Product3  (I^2*R)

    out = struct('t',t, 'SOC',SOC, 'I_cell_A',I_cell, 'R_batt_Ohm',R, ...
                 'OCV_pack_V',OCV_pack, 'V_batt_V',V, 'P_batt_W',P_batt, ...
                 'P_loss_W',P_loss, 'charging',charging, 'I_pack_A',I_pack);
end
