%% =========================================================================
%  MEASURE_COMP_TIME_TESTDP.M
%  Do "computational time per step (ms)" va "total computational burden (s)"
%  cua chien luoc Rule-based (ems_rulebase_v12) trong TestDP_Simulink.slx,
%  bang phuong phap SAI KHAC A/B (A/B differencing).
%
%  Y TUONG (xem giai thich day du trong cau tra loi chat kem theo):
%  TestDP_Simulink.slx da san co 2 cau hinh loai tru lan nhau, dieu khien
%  boi thuoc tinh "Commented" cua cac block (da xac minh truc tiep tu XML
%  cua file .slx):
%    (A) "DP-replay" (MAC DINH hien tai)  : Goto4/Goto5 (tag batt_pwr_cmd_kw
%        / p_fc_cmd_kw) DANG BAT, doc lenh P_fc tu bien workspace "simin"
%        (khoi "From Workspace") - KHONG chay thuat toan quyet dinh nao ca,
%        chi la mot phep tru + doc bang co san => chi phi ~0, dai dien cho
%        "chi phi nen tang cua plant" (vehicle + battery + FC + solver).
%    (B) "Rule-based"  : SubSystem "Rule-based" (chua Stateflow chart
%        ems_rulebase_v12) + Goto19/Goto20 (CUNG 2 tag do) duoc BAT, con
%        Goto4/Goto5 bi TAT - EMS thuc su chay MOI BUOC GIAI (fixed step
%        0.005 s => 360000 lan tren chu ky 1800 s).
%
%  Vi CA HAI cau hinh chay TREN CUNG mot plant/mo hinh solver (chi khac
%  o cho co chay them logic quyet dinh hay khong), hieu so thoi gian
%  wall-clock giua (B) va (A) CO LAP duoc gan dung chi phi tinh toan
%  RIENG cua ban than thuat toan Rule-based (loai tru chi phi co dinh cua
%  Simulink engine/solver/logging, von giong het nhau o ca hai cau hinh).
%
%  LUU Y: day la phep do WALL-CLOCK (bao gom overhead goi ham/JIT cua ban
%  than MATLAB Function/Stateflow), khong phai chu ky CPU thuan tuy - danh
%  cho SO SANH TUONG DOI giua cac chien luoc chay tren CUNG mot may, KHONG
%  nen dung de suy ra thoi gian thuc thi tren ECU nhung (embedded target
%  se co code sinh ra qua Simulink Coder, thoi gian se rat khac).
% =========================================================================

clearvars; clc;
mdl = 'TestDP_Simulink';
N_REPEAT = 5;   % so lan chay lap lai moi cau hinh (lay median, giam nhieu OS)

load_system(mdl);

dt_model = str2double(get_param(mdl,'FixedStep'));   % = 0.005 s (theo configSet0.xml)
T_final  = str2double(get_param(mdl,'StopTime'));    % = 1800 s
N_steps  = round(T_final/dt_model);
fprintf('Model: %s | FixedStep=%.4f s | StopTime=%.0f s | N_steps=%d\n', ...
    mdl, dt_model, T_final, N_steps);

if ~evalin('base','exist(''simin'',''var'')')
    warning(['Bien "simin" (dung cho khoi From Workspace, cau hinh DP-replay) ' ...
        'chua co trong base workspace. Neu chua load, hay load ket qua DP ' ...
        '(vd tu DP_results.mat) va tao bien simin truoc khi chay script nay - ' ...
        'neu khong cau hinh (A) se loi khi sim().']);
end

% ---- Ten block CHINH XAC (da xac minh tu blockdiagram.xml cua .slx) ----
blk_ruleBased = [mdl '/Rule-based'];
blk_g19       = [mdl '/Goto19'];   % tag p_fc_cmd_kw    (nhanh Rule-based)
blk_g20       = [mdl '/Goto20'];   % tag batt_pwr_cmd_kw(nhanh Rule-based)
blk_g4        = [mdl '/Goto4'];    % tag batt_pwr_cmd_kw(nhanh DP-replay)
blk_g5        = [mdl '/Goto5'];    % tag p_fc_cmd_kw    (nhanh DP-replay)

all_blocks = {blk_ruleBased, blk_g19, blk_g20, blk_g4, blk_g5};

% Luu trang thai GOC de khoi phuc lai sau khi do xong (KHONG duoc lam
% thay doi vinh vien cau hinh hien tai cua model tren dia)
orig_state = cell(size(all_blocks));
for i = 1:numel(all_blocks)
    orig_state{i} = get_param(all_blocks{i}, 'Commented');
end
cleanupObj = onCleanup(@() restore_state(all_blocks, orig_state, mdl)); %#ok<NASGU>

set_mode_DP_replay   = @() set_mode(blk_ruleBased,'on',  blk_g19,'on',  blk_g20,'on',  blk_g4,'off', blk_g5,'off');
set_mode_RuleBased   = @() set_mode(blk_ruleBased,'off', blk_g19,'off', blk_g20,'off', blk_g4,'on',  blk_g5,'on');

%% ---- 1. Warm-up (compile + JIT), KHONG tinh vao thoi gian do ----
fprintf('\n[Warm-up] Bien dich model 1 lan (khong tinh gio)...\n');
set_mode_DP_replay();
sim(mdl);

%% ---- 2. Do cau hinh (A) DP-replay = "chi phi nen (plant + solver)" ----
fprintf('\n[A] Do cau hinh DP-replay (%d lan)...\n', N_REPEAT);
t_A = zeros(N_REPEAT,1);
set_mode_DP_replay();
for k = 1:N_REPEAT
    tic; sim(mdl); t_A(k) = toc;
    fprintf('    run %d/%d: %.3f s\n', k, N_REPEAT, t_A(k));
end
t_plant_only = median(t_A);

%% ---- 3. Do cau hinh (B) Rule-based = "chi phi nen + EMS" ----
fprintf('\n[B] Do cau hinh Rule-based (%d lan)...\n', N_REPEAT);
t_B = zeros(N_REPEAT,1);
set_mode_RuleBased();
for k = 1:N_REPEAT
    tic; sim(mdl); t_B(k) = toc;
    fprintf('    run %d/%d: %.3f s\n', k, N_REPEAT, t_B(k));
end
t_with_rulebased = median(t_B);

%% ---- 4. Ket qua ----
dt_wall = t_with_rulebased - t_plant_only;
per_step_ms = (dt_wall / N_steps) * 1000;
burden_rate_ms_per_s = (dt_wall / T_final) * 1000;  % ms tinh toan / 1s lai xe mo phong

fprintf('\n============================================================\n');
fprintf(' KET QUA DO COMPUTATIONAL TIME - Rule-based (ems_rulebase_v12)\n');
fprintf('============================================================\n');
fprintf(' Median wall-time (A) DP-replay [chi phi nen]  : %.3f s\n', t_plant_only);
fprintf(' Median wall-time (B) Rule-based [nen + EMS]    : %.3f s\n', t_with_rulebased);
fprintf(' --> Chi phi RIENG cua EMS (B - A)              : %.3f s  (= Total Computational Burden)\n', dt_wall);
fprintf(' --> Computational time per step                : %.5f ms/step  (N=%d buoc, dt=%.3fs)\n', per_step_ms, N_steps, dt_model);
fprintf(' --> Chuan hoa theo thoi gian mo phong           : %.5f ms tinh toan / 1s lai xe\n', burden_rate_ms_per_s);
fprintf('============================================================\n');
fprintf(' Neu (B-A) am hoac ~0: chenh lech nam trong nhieu do (noise) cua he\n');
fprintf(' dieu hanh - EMS nay qua nhe (mot vai phep so sanh/loc) de do duoc\n');
fprintf(' bang tic/toc wall-clock O QUY MO nay; neu can do chinh xac hon,\n');
fprintf(' dung Simulink Profiler (tab Analysis > Performance > Profile) de\n');
fprintf(' xem truc tiep self-time cua block "Rule-based" trong bao cao.\n');

results.method              = 'Rule-based (ems_rulebase_v12)';
results.N_steps              = N_steps;
results.dt_model_s           = dt_model;
results.t_plant_only_s       = t_plant_only;
results.t_with_algorithm_s   = t_with_rulebased;
results.total_comp_burden_s  = dt_wall;
results.comp_time_per_step_ms= per_step_ms;
results.burden_rate_ms_per_s = burden_rate_ms_per_s;
save('comp_time_RuleBased.mat','results');
fprintf('\nDa luu comp_time_RuleBased.mat\n');

%% ======================================================================
function set_mode(varargin)
    for i = 1:2:numel(varargin)
        set_param(varargin{i}, 'Commented', varargin{i+1});
    end
end

function restore_state(blocks, states, mdl)
    for i = 1:numel(blocks)
        try
            set_param(blocks{i}, 'Commented', states{i});
        catch
        end
    end
    fprintf('\n[Cleanup] Da khoi phuc trang thai Commented goc cho %s.\n', mdl);
end
