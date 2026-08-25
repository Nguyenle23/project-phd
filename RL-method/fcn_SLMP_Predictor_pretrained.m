function [v_pred_future, a_pred_future] = fcn_SLMP_Predictor_pretrained(v_current, a_current)
%FCN_SLMP_PREDICTOR_PRETRAINED  SLMP DUNG MA TRAN PRETRAIN & DONG BANG.
%
%   Khac fcn_SLMP_Predictor: nap ma tran da pretrain tu slmp_matrix_init.mat
%   va KHONG hoc online (dong bang) -> v_pred KHOP DUNG voi luc train actor L0
%   (o Phase 2/3, SLMP dung ma tran pretrain, learn=False). Dung khoi NAY khi
%   test actor trong Simulink de tai hien ket qua Python.
%
%   ================================================================
%   YEU CAU QUAN TRONG: dat Sample time cua khoi = 1.0 s  (KHONG ke thua!)
%   ================================================================
%   Neu de ke thua (0.005/0.1s), v_pred se ngoai suy qua da -> actor bom FC
%   qua muc -> ton nhien lieu. day la loi pho bien nhat.
%
%   INPUT  : v_current [m/s], a_current [m/s^2]  (vo huong)
%   OUTPUT : v_pred_future [Hp x 1], a_pred_future [Hp x 1]  (double)
%
%#codegen

Hp      = 5;
DT_PRED = 1.0;
N       = 21;
A_MIN   = -3.0;
A_STEP  = 0.3;
A_MAX   =  3.0;
Nd      = double(N);

state_values = A_MIN + A_STEP*(0:Nd-1);          % [-3 ... +3], double

v_pred_future = zeros(Hp, 1);
a_pred_future = zeros(Hp, 1);

% --- Nap ma tran pretrain MOT LAN (dong bang, khong hoc) ---
persistent Tmat
if isempty(Tmat)
    if coder.target('MATLAB')
        d = load('slmp_matrix_init.mat');        % [Simulation]
        Tmat = double(d.T);
    else
        d = coder.load('slmp_matrix_init.mat');  % [Codegen -> Flash]
        Tmat = coder.const(double(d.T));
    end
end

% --- Mapping gia toc hien tai -> index ---
a_clip = min(max(a_current(1), A_MIN), A_MAX);
ci = round((a_clip - A_MIN)/A_STEP) + 1;
ci = min(max(ci, 1), N);

% --- Rollout lan truyen phan bo (GIONG fcn_SLMP_Predictor, khong cap nhat) ---
p = zeros(1, Nd);
p(ci) = 1.0;
v_sim = double(v_current(1));
for t = 1:Hp
    p = p * Tmat;                                % [1xN]
    s = sum(p);
    if s > 0
        p = p / s;
    else
        p = ones(1, Nd)/Nd;
    end
    a_exp = sum(p .* state_values);
    a_pred_future(t) = a_exp;
    v_sim = max(v_sim + a_exp*DT_PRED, 0.0);
    v_pred_future(t) = v_sim;
end
end
