function R = eval_slmp_prediction(t_pred, V_pred, t_true, v_true, varargin)
%EVAL_SLMP_PREDICTION  Danh gia do chinh xac du bao van toc cua SLMP.
%
%   R = EVAL_SLMP_PREDICTION(t_pred, V_pred, t_true, v_true)
%   R = EVAL_SLMP_PREDICTION(..., 'dt_pred', 1.0, 'moveThresh', 0.5, 'plot', true)
%
%   Cho MOI buoc du bao k = 1..Hp, ham so sanh du bao lam tai thoi diem tp
%   voi van toc THAT tai tp + k*dt_pred (can chinh dung theo tam nhin), roi
%   tinh RMSE / MAE. Kem baseline "persistence" (gia dinh van toc giu nguyen)
%   de biet SLMP co thuc su hon du doan tam thuong hay khong.
%
%   -----------------------------------------------------------------
%   CACH LAY DU LIEU (log tu TestDP_Simulink.slx)
%   -----------------------------------------------------------------
%   1) Cho khoi fcn_SLMP_Predictor: noi v_pred_future (Hp x 1) qua mot
%      Mux/To Workspace -> bien 'V_pred' [N x Hp], luu ca thoi gian.
%   2) Log van toc THAT tu Drive Cycle Source -> 'v_true' [M x 1] + thoi gian.
%
%   Neu dung "To Workspace" (Format = Timeseries):
%       ts_p = out.V_pred;   ts_v = out.Velocity;   % vi du
%       R = eval_slmp_prediction(ts_p, ts_p, ts_v, ts_v);   % ham tu tach
%   Neu co san vector:
%       R = eval_slmp_prediction(tp, Vpred_Nx5, tv, vtrue);
%
%   INPUT
%     t_pred : vector thoi gian cua du bao [s]  (hoac timeseries -> tu tach)
%     V_pred : ma tran du bao [N x Hp]          (hoac timeseries)
%     t_true : vector thoi gian van toc that [s](hoac timeseries)
%     v_true : van toc that [M x 1]             (hoac timeseries)
%
%   NAME-VALUE
%     'dt_pred'    (1.0)  buoc du bao Markov [s] - PHAI khop DT_PRED trong khoi
%     'moveThresh' (0.5)  nguong [m/s] tach "dang chay" khoi "dung yen"
%     'plot'       (true) ve hinh
%
%   OUTPUT struct R:
%     R.k, R.horizon_s, R.rmse, R.rmse_move, R.mae,
%     R.rmse_persist, R.skill_pct  (=1 - rmse/rmse_persist, %)
%     R.pass_checkpoint0  (true neu rmse(1) < 1.5 m/s)

% ---- 0. Doc name-value ----
dt_pred = 1.0; moveThresh = 0.5; doPlot = true;
for i = 1:2:numel(varargin)
    switch lower(varargin{i})
        case 'dt_pred',    dt_pred    = varargin{i+1};
        case 'movethresh', moveThresh = varargin{i+1};
        case 'plot',       doPlot     = varargin{i+1};
    end
end

% ---- 1. Tach (time,data) tu moi dinh dang dau vao ----
[tp, Vp] = local_extract(t_pred, V_pred);
[tv, vt] = local_extract(t_true, v_true);
Vp = double(Vp);  vt = double(vt(:));  tp = double(tp(:));  tv = double(tv(:));
% interp1 doi sample-point tang dan & khong trung -> khu trung thoi diem
[tv, ia] = unique(tv, 'stable');  vt = vt(ia);
[tv, is] = sort(tv);              vt = vt(is);
Hp = size(Vp, 2);

% ---- 2. Vong qua tung buoc du bao ----
k        = (1:Hp).';
horizon  = k * dt_pred;
rmse     = nan(Hp,1);  rmse_move = nan(Hp,1);  mae = nan(Hp,1);
rmse_per = nan(Hp,1);  skill     = nan(Hp,1);

% van toc that noi suy tai thoi diem du bao (cho baseline persistence)
v_now = interp1(tv, vt, tp, 'linear', NaN);

for j = 1:Hp
    t_target = tp + horizon(j);                       % thoi diem can du bao
    v_target = interp1(tv, vt, t_target, 'linear', NaN);

    pred  = Vp(:,j);
    valid = ~isnan(v_target) & ~isnan(pred);          % bo phan tran bien

    e  = pred(valid) - v_target(valid);
    rmse(j) = sqrt(mean(e.^2));
    mae(j)  = mean(abs(e));

    % chi tinh khi xe dang chay (cong bang hon, khong duoc "cong diem" luc dung yen)
    mv = valid & (v_target > moveThresh);
    em = Vp(mv,j) - v_target(mv);
    rmse_move(j) = sqrt(mean(em.^2));

    % baseline persistence: du bao = van toc hien tai
    vp_per = v_now(valid);
    ep = vp_per - v_target(valid);
    rmse_per(j) = sqrt(mean(ep.^2));

    skill(j) = 100 * (1 - rmse(j)/rmse_per(j));       % >0 nghia la hon persistence
end

% ---- 3. Dong goi ket qua + in bang ----
R = struct('k',k,'horizon_s',horizon,'rmse',rmse,'rmse_move',rmse_move, ...
           'mae',mae,'rmse_persist',rmse_per,'skill_pct',skill, ...
           'pass_checkpoint0', rmse(1) < 1.5);

fprintf('\n===== SLMP PREDICTION ACCURACY (dt_pred = %.2f s) =====\n', dt_pred);
fprintf('%3s %8s %10s %12s %8s %12s %9s\n', ...
        'k','horiz(s)','RMSE','RMSE(move)','MAE','RMSE_persist','skill%');
for j = 1:Hp
    fprintf('%3d %8.1f %10.3f %12.3f %8.3f %12.3f %8.1f\n', ...
        k(j), horizon(j), rmse(j), rmse_move(j), mae(j), rmse_per(j), skill(j));
end
fprintf('-------------------------------------------------------------\n');
if R.pass_checkpoint0
    fprintf('CHECKPOINT 0: PASS  (RMSE 1-buoc = %.3f m/s < 1.5)\n\n', rmse(1));
else
    fprintf('CHECKPOINT 0: CHUA DAT (RMSE 1-buoc = %.3f m/s >= 1.5)\n\n', rmse(1));
end

% ---- 4. Ve hinh ----
if doPlot
    % (a) RMSE theo tam nhin: SLMP vs persistence
    figure('Name','SLMP prediction accuracy','Color','w');
    subplot(1,2,1);
    plot(horizon, rmse, '-o', 'LineWidth',1.8); hold on;
    plot(horizon, rmse_per, '--s', 'LineWidth',1.4);
    plot([horizon(1) horizon(end)], [1.5 1.5], ':k');   % nguong Checkpoint 0 (R2017a-safe)
    text(horizon(1), 1.55, 'Checkpoint 0 (1.5 m/s)');
    grid on; xlabel('Tam nhin [s]'); ylabel('RMSE [m/s]');
    legend('SLMP','Persistence','Location','northwest');
    title('RMSE theo tam nhin du bao');

    % (b) Overlay buoc 1: du bao (tre 1 buoc) vs van toc that
    subplot(1,2,2);
    tp_shift = tp + dt_pred;                 % dua du bao ve dung thoi diem no du bao
    plot(tv, vt, 'LineWidth',1.4); hold on;
    plot(tp_shift, Vp(:,1), 'LineWidth',1.0);
    grid on; xlabel('Thoi gian [s]'); ylabel('Van toc [m/s]');
    legend('Van toc that','Du bao 1 buoc (da can chinh)','Location','best');
    title('Can chinh dung: hai duong phai gan trung');
end
end

% =====================================================================
function [t, D] = local_extract(tin, Din)
%LOCAL_EXTRACT  Tra ve (time vector, data matrix) tu nhieu dinh dang.
if isa(Din, 'timeseries')
    t = Din.Time;  D = squeeze(Din.Data);
    if size(D,1) ~= numel(t) && size(D,2) == numel(t), D = D.'; end
elseif isstruct(Din) && isfield(Din,'time') && isfield(Din,'signals')
    t = Din.time;  D = Din.signals.values;                 % struct-with-time
elseif isstruct(Din) && isfield(Din,'Time') && isfield(Din,'Data')
    t = Din.Time;  D = Din.Data;
else
    % dang vector/ma tran tho: dung t_in lam thoi gian
    t = tin(:);  D = Din;
    if size(D,1) ~= numel(t) && size(D,2) == numel(t), D = D.'; end
end
end
