% clearvars t_wall_total_s method_name          % xoá biến cũ, tránh lỗi "quên clear"
% 
% tic; out = sim('TestDP_Simulink'); t_wall_total_s = toc;
% 
% method_name = 'DP'; Ts_ems = 0.005; T_cycle_s = 1800;
% 
% % chạy mục lấy dữ liệu của eval (để có vector t) rồi:
% 
% Eval_Computational_v5

%% =========================================================================
%  COMPUTATIONAL METRICS v5  -  FAIR & CONSISTENT
%  Thay cho phan "Computational Burden / Time-per-step" trong
%  Code_danhgia_mophong_v4_FIXED. Sua 3 loi cua ban cu:
%   (1) Moi phuong phap chia tren mot dt khac nhau  -> ep dung CHUNG Ts_ems.
%   (2) Total burden cua RB/XGB gom ca chi phi mo phong plant (chiem phan
%       lon) -> tach ra bang baseline plant-only (tuy chon nhung nen lam).
%   (3) DP la offline (biet truoc ca chu trinh) -> danh dau, khong tron voi
%       do tre real-time cua RB/XGB.
%
%  ====================== CACH DUNG (LAM MOI LAN) =========================
%  Set cac bien SAU day TRUOC khi chay block nay. Luon set day du de tranh
%  dung bien cu (dung "clearvars" ben duoi cho chac).
%
%    method_name    : 'RB' | 'XGB' | 'DP (replay)'
%    t_wall_total_s : thoi gian wall-clock do duoc
%                       - RB/XGB:  tic; out=sim('TestDP_Simulink'); t_wall_total_s=toc;
%                       - DP    :  dan tay so t_DP_total_burden tu DP script (vd 129.345)
%    Ts_ems         : buoc thoi gian QUYET DINH THAT cua EMS [s].
%                     PHAI GIONG NHAU cho ca 3 phuong phap (vd 0.1).
%                     -> xac dinh bang sample time cua khoi EMS trong Simulink,
%                        KHONG phai buoc log 0.005 s.
%
%  Tuy chon (chi cho RB/XGB, de tach chi phi controller khoi plant):
%    t_plant_only_s : wall-clock cua mot lan sim "plant-only" (controller
%                     pass-through / lenh P_fc co dinh, plant y het).
%                     De trong / de rong [] cho DP.
%
%  Ket qua tich luy vao COMP_TABLE (base workspace) va tu in bang so sanh
%  moi lan chay. Chay du ca 3 phuong phap -> co ngay bang TABLE IV chuan.
% =========================================================================

%% ----- 0. KIEM TRA DAU VAO -----
assert(exist('method_name','var')==1,    'Thieu bien method_name.');
assert(exist('t_wall_total_s','var')==1, 'Thieu bien t_wall_total_s.');
assert(exist('Ts_ems','var')==1,         'Thieu bien Ts_ems (buoc quyet dinh EMS, VD 0.1).');

% Horizon chu trinh: uu tien lay tu vector thoi gian t (do eval sinh ra),
% neu khong co thi doi bien T_cycle_s.
if exist('t','var')==1 && numel(t) > 1
    T_horizon = t(end) - t(1);
elseif exist('T_cycle_s','var')==1
    T_horizon = T_cycle_s;
else
    error(['Khong xac dinh duoc do dai chu trinh. Chay muc lay du lieu (co ' ...
           'vector t) truoc, hoac dat T_cycle_s = <giay>.']);
end

is_offline = contains(method_name, 'DP', 'IgnoreCase', true);

%% ----- 1. TINH CHI SO -----
N_steps      = round(T_horizon / Ts_ems);            % SO buoc quyet dinh (chung cho ca 3)
tps_total_ms = t_wall_total_s / N_steps * 1000;      % ms/step - toan pipeline
burden_rate  = t_wall_total_s / T_horizon * 1000;    % ms tinh toan / 1 s lai xe (chuan hoa)

% Controller-isolated: chi ap dung cho phuong phap ONLINE co baseline plant-only
has_plant_baseline = exist('t_plant_only_s','var')==1 && ~isempty(t_plant_only_s) ...
                     && ~is_offline;
if has_plant_baseline
    t_ctrl_s    = t_wall_total_s - t_plant_only_s;   % chi phi RIENG cua thuat toan dieu khien
    tps_ctrl_ms = t_ctrl_s / N_steps * 1000;
    if t_ctrl_s < 0
        warning('t_plant_only_s > t_wall_total_s -> controller burden am. Kiem tra lai baseline.');
    end
else
    t_ctrl_s    = NaN;
    tps_ctrl_ms = NaN;
end

%% ----- 2. IN KET QUA TUNG PHUONG PHAP -----
fprintf('\n================ COMPUTATIONAL METRICS (%s) ================\n', method_name);
if is_offline
    fprintf(' [OFFLINE benchmark: DP can biet TRUOC ca chu trinh -> KHONG real-time.\n');
    fprintf('  Time/Step o day la chi phi offline khau hao, KHONG phai do tre moi quyet dinh.]\n');
end
fprintf(' Horizon T                  : %.1f s | Ts_ems = %.4f s | N_steps = %d\n', ...
        T_horizon, Ts_ems, N_steps);
fprintf(' Total Computational Burden : %.3f s\n', t_wall_total_s);
fprintf(' Time/Step (toan pipeline)  : %.5f ms\n', tps_total_ms);
if has_plant_baseline
    fprintf(' Controller-only burden     : %.3f s  (= total %.3f - plant_only %.3f)\n', ...
            t_ctrl_s, t_wall_total_s, t_plant_only_s);
    fprintf(' Controller Time/Step       : %.5f ms  <== chi so CONG BANG (loai chi phi plant)\n', ...
            tps_ctrl_ms);
else
    if ~is_offline
        fprintf(' [GOI Y] Dat t_plant_only_s (baseline plant-only) de tach chi phi controller.\n');
    end
end
fprintf(' Burden rate (chuan hoa)    : %.3f ms tinh toan / 1 s lai xe\n', burden_rate);

%% ----- 3. TICH LUY & IN BANG SO SANH -----
row = struct('method', method_name, 'T_horizon', T_horizon, 'Ts_ems', Ts_ems, ...
             'N_steps', N_steps, 'total_burden_s', t_wall_total_s, ...
             'tps_total_ms', tps_total_ms, 'ctrl_burden_s', t_ctrl_s, ...
             'tps_ctrl_ms', tps_ctrl_ms, 'burden_rate', burden_rate, ...
             'is_offline', is_offline);

if evalin('base', 'exist(''COMP_TABLE'',''var'')') == 1
    COMP_TABLE = evalin('base', 'COMP_TABLE');
else
    COMP_TABLE = struct([]);
end

% Cap nhat neu da co cung method, nguoc lai them moi
if ~isempty(COMP_TABLE) && isfield(COMP_TABLE, 'method')
    idx = find(strcmp({COMP_TABLE.method}, method_name), 1);
else
    idx = [];
end
if isempty(idx)
    if isempty(COMP_TABLE), COMP_TABLE = row; else, COMP_TABLE(end+1) = row; end
else
    COMP_TABLE(idx) = row;
end
assignin('base', 'COMP_TABLE', COMP_TABLE);

% Canh bao neu cac phuong phap dung Ts_ems khac nhau (se lam Time/Step lech chuan)
uniqTs = unique([COMP_TABLE.Ts_ems]);
if numel(uniqTs) > 1
    warning(['Cac phuong phap dang dung Ts_ems KHAC nhau (%s). Time/Step se ' ...
             'KHONG so sanh duoc. Hay dung CUNG mot Ts_ems cho ca 3.'], ...
             mat2str(uniqTs));
end

fprintf('\n===================== BANG SO SANH (computational) =====================\n');
fprintf('%-14s %8s %10s %12s %14s %13s\n', ...
        'Method', 'N_steps', 'Total(s)', 'Time/Step', 'CtrlStep(ms)', 'Burden rate');
fprintf('%-14s %8s %10s %12s %14s %13s\n', ...
        '', '', '', '(ms)', '(fair)', '(ms/s)');
fprintf('%s\n', repmat('-', 1, 74));
for i = 1:numel(COMP_TABLE)
    r = COMP_TABLE(i);
    if isnan(r.tps_ctrl_ms), cs = '      -      '; else, cs = sprintf('%13.5f', r.tps_ctrl_ms); end
    tag = ''; if r.is_offline, tag = ' *offline'; end
    fprintf('%-14s %8d %10.3f %12.5f %s %11.3f%s\n', ...
            r.method, r.N_steps, r.total_burden_s, r.tps_total_ms, cs, r.burden_rate, tag);
end
fprintf('%s\n', repmat('-', 1, 74));
fprintf('* offline = benchmark khong real-time (DP). Time/Step chi la chi phi khau hao.\n');
fprintf('CtrlStep = Time/Step sau khi tru chi phi mo phong plant (chi so cong bang nhat).\n');
