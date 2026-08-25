%% monitor_aging.m
%  LOG + MONITOR 4 tin hieu lao hoa tu Simulink 'out':
%     out.T_C_log  (nhiet do pin [degC])      <- log_T
%     out.SOH_Q    (SOH dung luong pin [-])   <- log SOH_Q
%     out.SOH_FC   (SOH fuel cell [-])        <- log_dU1
%     out.dU_log   (sut ap FC tich luy [V])   <- log_dU
%
%  Cach dung: chay SAU khi da co bien 'out' trong workspace
%     tic; out = sim('TestDP_Simulink'); t_wall=toc;
%     method_name = 'Rule-based';   % hoac 'DP (replay)'
%     monitor_aging            % <-- chay script nay
%
%   Tuy chon: neu co 2 ham standalone (batt_thermal_soh_fcn / fc_degradation_fcn)
%  va tin hieu P_fc/I_batt trong 'out', script se BOC TACH them 4 nguon suy giam FC
%  va tach Qcyc/Qcal cua pin de ve chi tiet (khong bat buoc).
% =========================================================================
if ~exist('out','var'); error('Chua co bien "out". Chay out = sim(...) truoc.'); end
if ~exist('method_name','var'); method_name = 'FCHEV'; end

% ---- Ten bien log (sua o day neu ban dat ten khac) ----
NAME_T    = 'T_C_log';
NAME_SOHQ = 'SOH_Q';
NAME_SOHF = 'SOH_FC';
NAME_DU   = 'dU_log';
% (tuy chon) tin hieu ngu canh de boc tach chi tiet
NAME_PFC  = 'P_fc_out_kW';
NAME_IBAT = 'I_batt_A';
NAME_SOC  = 'SOC_out';

% ---- Tham so dinh muc de tinh EOL (khop fc_degradation_fcn) ----
U_RATED   = 216;     % [V] dien ap stack dinh muc
EOL_DROP  = 0.10;    % FC het doi khi sut 10%
SOH_EOL_B = 0.80;    % pin het doi khi SOH = 0.8

%% ===================== 1) DOC 4 TIN HIEU =====================
[tT , T_C ] = local_getlog(out, NAME_T);
[tSQ, SOHq] = local_getlog(out, NAME_SOHQ);
[tSF, SOHf] = local_getlog(out, NAME_SOHF);
[tDU, dU  ] = local_getlog(out, NAME_DU);
if isempty(tT); error('Khong doc duoc "%s" tu out.', NAME_T); end

%% ===================== 2) BOC TACH CHI TIET (tuy chon) =====================
haveBreak = false;
try
    [tp, Pfc] = local_getlog(out, NAME_PFC);
    if exist('fc_degradation_fcn.m','file')
        Fd = fc_degradation_fcn(tp, Pfc);   % boc tach 4 nguon
        haveBreak = true;
    end
catch; end

haveBatt = false;
try
    [tb, Ib]  = local_getlog(out, NAME_IBAT);
    [ts, SOCr]= local_getlog(out, NAME_SOC);
    SOCn = SOCr; if max(SOCn)>1.5, SOCn = SOCn/100; end
    SOCn = interp1(ts, SOCn, tb, 'linear','extrap');
    if exist('batt_thermal_soh_fcn.m','file')
        Bd = batt_thermal_soh_fcn(tb, Ib, SOCn);  % tach Qcyc/Qcal
        haveBatt = true;
    end
catch; end

%% ===================== 3) KPI DO BEN (cho IEEE) =====================
hrs = max((tT(end)-tT(1))/3600, eps);
T_max   = max(T_C);
Qloss   = (1 - SOHq(end))*100;          % [%]
Qloss_h = Qloss/hrs;                     % [%/h]
dU_end  = dU(end);                       % [V]
dU_pct  = 100*dU_end/U_RATED;            % [%]
dU_1000h= 1e3*dU_end/hrs*1000;           % [mV/1000h]  (dU/h * 1000h, doi ra mV)
h_to_EOL_FC = (EOL_DROP*U_RATED) / max(dU_end/hrs, eps);     % [h] den sut 10%
% du bao pin: gia dinh throughput/aging tuyen tinh theo gio van hanh
yrs_to_EOL_B = (1-SOH_EOL_B)*100 / max(Qloss_h,eps) / 8760 * 1; % [nam] (theo gio LAI xe lien tuc)

fprintf('\n=========== MONITOR AGING (%s) ===========\n', method_name);
fprintf('Thoi luong        : %.3f h (%.0f s)\n', hrs, tT(end)-tT(1));
fprintf('BATTERY  T_max     : %.2f degC\n', T_max);
fprintf('BATTERY  SOH_Q     : %.6f  (Qloss %.5f%%, ~%.5f %%/h)\n', SOHq(end), Qloss, Qloss_h);
fprintf('FC       SOH_FC    : %.6f  (dU %.5f V = %.4f%% U_rated)\n', SOHf(end), dU_end, dU_pct);
fprintf('FC       dU rate   : %.3f mV/1000h  ->  ~%.0f h den EOL(10%%)\n', dU_1000h, h_to_EOL_FC);
if haveBreak
    fprintf('FC boc tach  [mV]  : load-chg %.3f | start-stop %.3f | high-pwr %.3f | idle %.3f\n', ...
        1e3*Fd.dU_lc(end), 1e3*Fd.dU_ss(end), 1e3*Fd.dU_hp(end), 1e3*Fd.dU_idle(end));
    fprintf('FC su kien         : n_lc=%d  n_ss=%d  t_hp=%.3fh  t_idle=%.3fh\n', ...
        Fd.n_lc, Fd.n_ss, Fd.t_hp_h, Fd.t_idle_h);
end
if haveBatt
    fprintf('BATTERY boc tach   : Qcyc %.5f%% | Qcal %.6f%%\n', Bd.Qcyc_pct(end), Bd.Qcal_pct(end));
end
fprintf('==============================================\n');

%% ===================== 4) DASHBOARD MONITOR =====================
figure('Name',sprintf('Aging Monitor - %s',method_name),'Position',[60 60 1180 720],'Color','w');
tl = tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
title(tl, sprintf('AGING / DURABILITY MONITOR  —  %s', method_name), 'FontWeight','bold');

% (1) Nhiet do pin
nexttile; plot(tT,T_C,'r','LineWidth',1.4); grid on; hold on;
yline(T_max,'r:','LineWidth',1);
xlabel('t [s]'); ylabel('T [\circC]'); title(sprintf('Pin: Nhiet do (max %.1f\\circC)',T_max));

% (2) SOH pin
nexttile; plot(tSQ,SOHq,'b','LineWidth',1.4); grid on;
xlabel('t [s]'); ylabel('SOH_Q'); title(sprintf('Pin: SOH (Qloss %.4f%%)',Qloss));

% (3) Boc tach Qcyc/Qcal (neu co)
nexttile;
if haveBatt
    plot(Bd.t, Bd.Qcyc_pct,'-', Bd.t, Bd.Qcal_pct,'-','LineWidth',1.3); grid on;
    legend('Q_{cycle}','Q_{calendar}','Location','northwest');
    xlabel('t [s]'); ylabel('Qloss [%]'); title('Pin: boc tach cycle vs calendar');
else
    axis off; text(0.1,0.5,{'(khong co I\_batt/SOC de boc tach',' cycle vs calendar)'},'FontSize',10);
end

% (4) SOH FC
nexttile; plot(tSF,SOHf,'Color',[0 0.5 0],'LineWidth',1.4); grid on;
xlabel('t [s]'); ylabel('SOH_{FC}'); title(sprintf('FC: SOH (dU %.3f%% U_{rated})',dU_pct));

% (5) dU tong + boc tach 4 nguon
nexttile; hold on; grid on;
if haveBreak
    plot(Fd.t,1e3*Fd.dU_lc, Fd.t,1e3*Fd.dU_ss, Fd.t,1e3*Fd.dU_hp, Fd.t,1e3*Fd.dU_idle,'LineWidth',1.1);
    plot(tDU,1e3*dU,'k--','LineWidth',1.6);
    legend('load-chg','start-stop','high-pwr','idle','TONG (log)','Location','northwest');
else
    plot(tDU,1e3*dU,'k-','LineWidth',1.6); legend('dU tong (log)','Location','northwest');
end
xlabel('t [s]'); ylabel('\DeltaU [mV]'); title('FC: sut ap tich luy');

% (6) Bang KPI dang text
nexttile; axis off;
kpi = {
 sprintf('\\bf%s', method_name)
 sprintf('T_{max} pin      : %.1f \\circC', T_max)
 sprintf('SOH_Q pin        : %.5f', SOHq(end))
 sprintf('Qloss/h          : %.5f %%/h', Qloss_h)
 sprintf('SOH_{FC}         : %.5f', SOHf(end))
 sprintf('dU               : %.4f %% U_{rated}', dU_pct)
 sprintf('dU rate          : %.1f mV/1000h', dU_1000h)
 sprintf('~ %.0f h den EOL FC (10%%)', h_to_EOL_FC)
 };
text(0.02,0.98,kpi,'VerticalAlignment','top','FontSize',11,'FontName','Consolas');

%% ===================== 5) (TUY CHON) SCOPE LIVE =====================
% De monitor TRUC TIEP luc chay mo phong (khong can script nay), them trong model:
%   - Scope da input: keo T_C, SOH_Q, SOH_FC, dU vao 1 Scope 4 kenh, hoac
%   - Dashboard block (Gauge/Display) tu thu vien Simulink > Dashboard.

%% ===================== HAM PHU: DOC LOG DA DINH DANG =====================
function [tt,yy] = local_getlog(out, name)
    tt=[]; yy=[];
    S=[];
    try, S = out.(name); catch
        try, S = get(out,name); catch, return; end
    end
    if isempty(S); return; end
    if isa(S,'timeseries')
        tt=S.Time(:); yy=squeeze(S.Data); yy=yy(:);
    elseif isa(S,'Simulink.SimulationData.Dataset')
        el=S{1}; tt=el.Values.Time(:); yy=squeeze(el.Values.Data); yy=yy(:);
    elseif isstruct(S) && isfield(S,'time') && isfield(S,'signals')
        tt=S.time(:); yy=squeeze(S.signals.values); yy=yy(:);
    elseif isstruct(S) && isfield(S,'Time') && isfield(S,'Data')
        tt=S.Time(:); yy=squeeze(S.Data); yy=yy(:);
    elseif isnumeric(S)
        yy=squeeze(S); yy=yy(:); tt=(1:numel(yy))';   % khong co truc thoi gian
    end
end
