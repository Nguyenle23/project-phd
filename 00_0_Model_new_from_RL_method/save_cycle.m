function save_cycle(name, out, varargin)
%SAVE_CYCLE  Luu P_demand + van toc cua MOT chu trinh ra plant_py/cycles/<name>.mat
%
%   Quy trinh Phase 2.1 (lam thu cong tung chu trinh):
%     1) Trong Drive Cycle Source, chon chu trinh (vd 'FTP75').
%     2) Chay mo hinh xe -> co bien 'out'.
%     3) >> save_cycle('FTP75', out)
%     4) Lap lai cho ca 15 chu trinh (ten tuy y, khong dau cach).
%
%   Neu ten tin hieu khac mac dinh, ghi de:
%     save_cycle('FTP75', out, 'vel','Velocity_mps', 'pdem','P_elec_kW')
%
%   KHUON LUU (mot .mat / chu trinh - de them/thay tung cai, tu mo ta):
%     name          : ten chu trinh (char)
%     t    [s]      : vector thoi gian
%     dt   [s]      : buoc thoi gian trung binh
%     v_mps[m/s]    : van toc
%     a_mps2[m/s^2] : gia toc (dao ham van toc)
%     P_demand_kW   : cong suat keo bus DC (+ keo / - phanh tai sinh)
%
%   Vi sao chon khuon nay: (a) khop kien truc "P_demand tien-xuat" cua env RL;
%   (b) mot file/chu trinh de sau nay chia train/test va thay le tung cai;
%   (c) Python doc bang load_cycles.py rat nhanh.

    p = inputParser;
    addParameter(p, 'vel',  '');    % ten tin hieu van toc (auto neu rong)
    addParameter(p, 'pdem', '');    % ten tin hieu P_demand (auto neu rong)
    parse(p, varargin{:});

    % ---- lay van toc ----
    velCandidates = {p.Results.vel, 'Velocity_mps','Velocity_mps_1ms','Velocity','v_mps','vehicle_speed'};
    [t, v] = pick_ts(out, velCandidates, 'van toc');

    % ---- lay P_demand (bus DC) ----
    pdemCandidates = {p.Results.pdem, 'P_elec_kW','P_demand_kW','P_elec_DC_kW','P_bus_kW'};
    [tp, Pd] = pick_ts(out, pdemCandidates, 'P_demand');

    % ---- dong bo ve luoi thoi gian cua van toc ----
    if numel(tp) ~= numel(t) || max(abs(tp - t)) > 1e-6
        Pd = interp1(tp, Pd, t, 'linear', 'extrap');
    end

    t = t(:);  v = v(:);  Pd = Pd(:);
    dt = median(diff(t));
    a = [0; diff(v)./diff(t)];           % gia toc = dao ham van toc

    S.name        = name;
    S.t           = t;
    S.dt          = dt;
    S.v_mps       = v;
    S.a_mps2      = a;
    S.P_demand_kW = Pd;

    outdir = fullfile('plant_py','cycles');
    if ~exist(outdir,'dir'), mkdir(outdir); end
    fn = fullfile(outdir, [name '.mat']);
    save(fn, '-struct','S');
    fprintf('Da luu %s : %d mau, dt=%.4fs, v_max=%.1f m/s, P_demand [%.1f, %.1f] kW\n', ...
            fn, numel(t), dt, max(v), min(Pd), max(Pd));
end

% =====================================================================
function [t, x] = pick_ts(out, names, what)
%PICK_TS  Tim tin hieu dau tien ton tai trong 'out', tra ve (time, data).
    for i = 1:numel(names)
        nm = names{i};
        if isempty(nm), continue; end
        if isfield(out, nm) || (isobject(out) && isprop(out, nm))
            sig = out.(nm);
            if isa(sig,'timeseries')
                t = sig.Time(:);  x = squeeze(sig.Data); x = x(:);  return;
            elseif isstruct(sig) && isfield(sig,'Time') && isfield(sig,'Data')
                t = sig.Time(:);  x = sig.Data(:);  return;
            end
        end
    end
    error('save_cycle: khong tim thay tin hieu %s. Thu: %s\n(dat ten qua tham so ''vel''/''pdem'')', ...
          what, strjoin(names(~cellfun(@isempty,names)), ', '));
end
