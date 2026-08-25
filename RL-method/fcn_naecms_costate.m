function s_eff = fcn_naecms_costate(v, a, Pdem_kW, vpred5, soc)
%FCN_NAECMS_COSTATE  Du bao costate s* bang NN + phan hoi SOC (khoi CHAM).
%
%   Bo nao thich nghi cua NA-ECMS. Moi 1 s:
%     1) day mau moi vao cua so lui 300 s (@1s) : v, Pdem_kW, vpred5
%     2) tinh 10 dac trung cua so (thong ke + du bao SLMP)
%     3) NN (10-8-1) -> s_hat  (costate du bao)
%     4) phan hoi SOC (A-ECMS): s_eff = clip(s_hat + Kp*(SOC_REF - soc), s_min, s_max)
%
%   ================================================================
%   Sample time cua khoi = 1.0 s (KHONG ke thua!). vpred5 lay tu khoi
%   fcn_SLMP_Predictor_pretrained (v_pred_future(5)), cung chay @1s.
%   Dau ra s_eff giu (ZOH) cho khoi ECMS @0.1s.
%   ================================================================
%
%   INPUT : v [m/s], a [m/s^2], Pdem_kW [kW], vpred5 [m/s] (du bao SLMP buoc 5),
%           soc [-]
%   OUTPUT: s_eff [-] costate hieu dung cho ECMS
%
%   RAM: 3 buffer x 300 x 8B ~ 7.2 kB. Dac trung khop phase_B (std population).
%
%#codegen

WIN     = 300;      % so mau cua so @1s (=300 s)
KP      = 3.0;      % he so phan hoi SOC (A-ECMS)
SOC_REF = 0.6;
S_MIN   = 1.2;
S_MAX   = 2.2;
WARMUP  = 50;       % du mau moi suy costate

% --- Nap NN + chuan hoa MOT LAN (dong bang -> Flash) ---
persistent W1 b1 W2 b2 fmu fsd ym ys
if isempty(W1)
    if coder.target('MATLAB')
        d = load('naecms_nn_deploy.mat');
    else
        d = coder.load('naecms_nn_deploy.mat');
    end
    W1  = double(d.W1);            % [10x8]
    b1  = double(d.b1(:)');        % [1x8]
    W2  = double(d.W2);            % [8x1]
    b2  = double(d.b2(:)');        % [1x1]
    fmu = double(d.feat_mu(:)');   % [1x10]
    fsd = double(d.feat_sd(:)');   % [1x10]
    ym  = double(d.y_mu);
    ys  = double(d.y_sd);
end

% --- Ring buffer (giu theo thu tu thoi gian, moi nhat o cuoi) ---
persistent bv bP bvp cnt s_hat
if isempty(bv)
    bv = zeros(1, WIN); bP = zeros(1, WIN); bvp = zeros(1, WIN);
    cnt = 0; s_hat = 1.6;   %#ok<NASGU>
end

% day mau moi vao (shift trai 1)
bv(1:WIN-1)  = bv(2:WIN);   bv(WIN)  = double(v);
bP(1:WIN-1)  = bP(2:WIN);   bP(WIN)  = double(Pdem_kW);
bvp(1:WIN-1) = bvp(2:WIN);  bvp(WIN) = double(vpred5);
cnt = cnt + 1;

m = min(cnt, WIN);
if m > WARMUP
    vw  = bv(WIN-m+1:WIN);       % cua so hop le, thu tu thoi gian
    Pw  = bP(WIN-m+1:WIN);
    vpw = bvp(WIN-m+1:WIN);

    % accel @1s tu diff(v), a(1)=0  (khop phase_B)
    aw = zeros(1, m);
    aw(2:m) = vw(2:m) - vw(1:m-1);

    f = [ mean(vw), std(vw,1), mean(vw < 0.5), mean(Pw), std(Pw,1), ...
          max(Pw), mean(max(aw,0)), mean(Pw < 0), mean(vpw), mean(vpw - vw) ];

    % --- NN forward: (f-mu)./sd -> relu(x*W1+b1) -> h*W2+b2 -> de-norm ---
    x  = (f - fmu) ./ fsd;                 % [1x10]
    h  = max(x * W1 + b1, 0);              % [1x8]
    yo = (h * W2 + b2);                    % [1x1]
    s_hat = double(yo) * ys + ym;
end

% --- Phan hoi SOC (A-ECMS) + kep ---
s_eff = s_hat + KP * (SOC_REF - double(soc));
s_eff = min(max(s_eff, S_MIN), S_MAX);
end
