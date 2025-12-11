function [Total_Fuel_g, SOC_end] = Gpt_RunOneDP(Cycle, Veh, w_batt, w_run, w_final)

DP.SOC_min  = 0.4;
DP.SOC_max  = 0.8;
DP.N_soc    = 81;
DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);

DP.P_fc_min  = 0;
DP.P_fc_max  = 113000;
DP.N_pfc     = 41;
DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);

DP.SOC_target = 0.6;

DP.w_batt_power = w_batt;
DP.w_soc_run    = w_run;
DP.w_soc_final  = w_final;

N  = Cycle.N;
dt = Cycle.dt;

Cost_Map   = Inf(DP.N_soc,N);
Policy_Map = zeros(DP.N_soc,N);

% Terminal cost
for i=1:DP.N_soc
    s = DP.SOC_grid(i);
    Cost_Map(i,N) = DP.w_soc_final*(s - DP.SOC_target)^2;
end

% BACKWARD DP
for k=N-1:-1:1
    v_k = Cycle.v(k);
    a_k = Cycle.a(k);
    g_k = Cycle.grade(k);
    dt_k = dt(k);

    SOC_mat = repmat(DP.SOC_grid',1,DP.N_pfc);
    Pfc_mat = repmat(DP.P_fc_grid,DP.N_soc,1);

    [SOC_next, Fuel, ~, P_batt] = Gpt_New_Func_plant_model_DP( ...
        SOC_mat, Pfc_mat, v_k, a_k, g_k, Veh, dt_k);

    Fuel_step = Fuel*dt_k;
    Batt_cost = DP.w_batt_power*abs(P_batt);
    SOC_dev = SOC_mat - DP.SOC_target;
    SOC_run_cost = DP.w_soc_run*(SOC_dev.^2);

    Cost_inst = Fuel_step + Batt_cost + SOC_run_cost;
    Cost_fut  = interp1(DP.SOC_grid,Cost_Map(:,k+1),SOC_next,'linear','extrap');

    Cost_tot = Cost_inst + Cost_fut;

    [min_cost, idx] = min(Cost_tot,[],2);
    Cost_Map(:,k)   = min_cost;
    Policy_Map(:,k) = idx;
end

% FORWARD
SOC = DP.SOC_target;
Total_Fuel_g = 0;

for k=1:N-1
    v_k = Cycle.v(k);
    a_k = Cycle.a(k);
    g_k = Cycle.grade(k);
    dt_k = dt(k);

    [~,idx_soc] = min(abs(DP.SOC_grid - SOC));
    idx_pfc = Policy_Map(idx_soc,k);
    P_fc    = DP.P_fc_grid(idx_pfc);

    [SOC, fuel, ~, ~] = Gpt_New_Func_plant_model_DP( ...
        SOC, P_fc, v_k, a_k, g_k, Veh, dt_k);

    Total_Fuel_g = Total_Fuel_g + fuel*dt_k;
end

SOC_end = SOC;
end
