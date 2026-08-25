function [v_pred_future, a_pred_future, T_out, state_idx_out] = fcn_SLMP_Predictor(v_current, a_current)
%FCN_SLMP_PREDICTOR  Self-Learning Markov Predictor (SLMP) cho MARS-EMS.
%
%   [v_pred_future, a_pred_future, T_out, state_idx_out] = ...
%                       fcn_SLMP_Predictor(v_current, a_current)
%
%   Du bao van toc/gia toc Hp buoc toi bang chuoi Markov tu hoc cua gia toc
%   nguoi lai (theo Lin et al., IEEE TTE 2025). Khac ban goc: hai vai tro -
%     (1) v_pred_future : feature du bao van toc cho actor RL (L0)
%     (2) T_out         : ma tran chuyen tiep -> mo hinh noi tai cho Dyna (L2)
%
%   ================================================================
%   YEU CAU LAP LICH (QUAN TRONG - DAY LA CACH SUA LOI BUOC THOI GIAN)
%   ================================================================
%   Khoi NAY phai chay tren raster co chu ky = DT_PRED = 1.0 s.
%     - Trong Simulink: dat Sample time cua MATLAB Function block = 1.0
%       (hoac dat trong Triggered/Function-Call Subsystem kich 1 Hz).
%     - Trong MotoHawk: dat khoi vao task/raster 1 s (KHONG de ke thua
%       foreground 5 ms). Neu de 5 ms, ma tran hoc chuyen tiep trong 5 ms
%       (gan nhu ma tran don vi), Hp=5 chi nhin truoc 25 ms thay vi 5 s,
%       va phep cong van toc sai he so 200 lan.
%   v_pred_future duoc RL (chay 0.1 s) doc va giu nguyen giua hai lan cap
%   nhat 1 s - hoan toan hop le vi du bao van toc bien thien cham.
%
%   ================================================================
%   TUONG THICH R2017a / MotoHawk (Simulink Coder, MPC5554)
%   ================================================================
%     - Toan bo tinh toan o SINGLE (e200z6 chi co FPU single; double bi
%       emulate phan mem -> cham 20-50 lan).
%     - Kich thuoc CO DINH (fixed-size), khong cap phat dong.
%     - persistent khoi tao trong if isempty(...).
%     - Khong dung cu phap sau R2017a (khong string/arguments/cell dong).
%     - Ma tran 21x21 single = 1.76 kB -> vua EEPROM 32 kB de GIU QUA cac
%       lan khoa dien (self-learning tich luy theo doi xe).
%
%   INPUT
%     v_current : van toc hien tai [m/s]  (vo huong)
%     a_current : gia toc hien tai [m/s^2](vo huong)
%
%   OUTPUT (tat ca fixed-size)
%     v_pred_future : [Hp x 1] van toc du bao Hp buoc (1 s/buoc) [m/s]
%     a_pred_future : [Hp x 1] gia toc ky vong du bao [m/s^2]
%     T_out         : [N x N]  ma tran chuyen tiep hien tai (row-stochastic)
%     state_idx_out : chi so trang thai gia toc hien tai [1..N] (int)
%
%#codegen

% =====================================================================
% 1. THAM SO CO DINH  (dat cung de Coder hieu la hang so)
% =====================================================================
Hp        = int32(5);          % [buoc] nhin truoc 5 buoc
DT_PRED   = single(1.0);       % [s]  buoc du bao Markov = chu ky raster khoi
N         = int32(21);         % so trang thai gia toc (21 -> RAM 1.76 kB)
A_MIN     = single(-3.0);      % [m/s^2] bien duoi gia toc
A_STEP    = single(0.3);       % [m/s^2] buoc luoi (=> A_MAX = -3 + 20*0.3 = +3)
A_MAX     = single(3.0);       % [m/s^2] bien tren gia toc
PHI       = single(0.05);      % toc do hoc EMA cua ma tran (0..1)
Nd        = double(N);         % ban double de cap phat mang co dinh

% Vector gia tri gia toc cho tung trang thai [1 x N] (single)
state_values = A_MIN + A_STEP*single(0:Nd-1);   % [-3 ... +3]

% Khoi tao dau ra kich thuoc CO DINH ngay tu dau.
% Xuat DOUBLE de khop cac tin hieu double trong Simulink (Mux/obs). Noi bo van
% tinh single; actor (predict_L0_actor) tu cast obs ve single -> khong anh
% huong ECU (5 gia tri v_pred double la chi phi khong dang ke).
v_pred_future = zeros(double(Hp), 1);       % double
a_pred_future = zeros(double(Hp), 1);       % double

% =====================================================================
% 2. BO NHO TU HOC (persistent) - khoi tao UNIFORM (tong hang = 1)
% =====================================================================
persistent freq_matrix last_state_idx
if isempty(freq_matrix)
    % [SUA LOI 2] single 21x21 (1.76 kB) thay cho double 61x61 (29.8 kB).
    % [SUA LOI 3-init] khoi tao ones/N de MOI HANG tong = 1: phep cap nhat
    % row*(1-PHI) + PHI*e_j se BAO TOAN chuan hoa (row-stochastic) mai mai.
    freq_matrix    = ones(Nd, Nd, 'single') / single(Nd);
    last_state_idx = int32(ceil(Nd/2));    % index ung voi gia toc ~ 0
end

% =====================================================================
% 3. DAM BAO VO HUONG + MAPPING GIA TOC -> INDEX
% =====================================================================
v_curr = single(v_current(1));
a_curr = single(a_current(1));

a_clip = min(max(a_curr, A_MIN), A_MAX);
ci = int32(round((a_clip - A_MIN) / A_STEP)) + int32(1);
ci = min(max(ci, int32(1)), N);          % chan an toan [1..N]
current_state_idx = ci;

% =====================================================================
% 4. CAP NHAT MA TRAN TU HOC (EMA cua chuyen tiep last -> current)
%    Bao toan row-stochastic: (1-PHI)*1 + PHI = 1
% =====================================================================
li = last_state_idx;
freq_matrix(li, :) = freq_matrix(li, :) * (single(1.0) - PHI);
freq_matrix(li, ci) = freq_matrix(li, ci) + PHI;
last_state_idx = ci;

% =====================================================================
% 5. DU DOAN TUONG LAI - [SUA LOI 3] LAN TRUYEN CA PHAN BO XAC SUAT
%    p_{l+1} = p_l * T ; a_pred(l) = p_l . state_values ; v tich luy
%    (KHONG sup ve mot index don nhu ban cu -> khong con "gia toc = 0")
% =====================================================================
% p la phan bo hien tai tren N trang thai gia toc, khoi dau one-hot tai ci
p = zeros(1, Nd, 'single');
p(ci) = single(1.0);

v_sim = v_curr;
for t = 1:double(Hp)
    % Mot buoc Markov: phan bo gia toc buoc ke tiep
    p = p * freq_matrix;                 % [1 x N] = [1 x N]*[N x N]
    s = sum(p);
    if s > single(0)
        p = p / s;                       % chuan hoa phong drift so single
    else
        p = ones(1, Nd, 'single') / single(Nd);   % chong chia 0
    end

    % Ky vong gia toc va tich luy van toc (dung DT_PRED tuong minh)
    a_expected = sum(p .* state_values); % vo huong
    a_pred_future(t) = a_expected;

    v_sim = max(v_sim + a_expected * DT_PRED, single(0.0));
    v_pred_future(t) = v_sim;
end

% =====================================================================
% 6. DAU RA PHU cho L2/Dyna
% =====================================================================
T_out = double(freq_matrix);      % [N x N] mo hinh noi tai cho Dyna (double cho Simulink)
state_idx_out = double(current_state_idx);% [1..N]
end
