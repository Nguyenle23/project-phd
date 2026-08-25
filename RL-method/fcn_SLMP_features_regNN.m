function [vpred5_mps, vtrend_mps] = fcn_SLMP_features_regNN(v, a)
%FCN_SLMP_FEATURES_REGNN  2 dac trung SLMP (vpred5_mps, vtrend_mps) cho khoi
%   NN 6-feature (fchev_nn_regression_slmp.m / fchev_nn_classifier_slmp.m,
%   sinh boi FCHEV_PMP_ShallowNN_MotoHawk_SLMP.ipynb), dung DUNG cong thuc va
%   nhip cap nhat nhu luc sinh dataset (run_PMPmoi_2DBatt_SLMP.mlx, STEP 2):
%
%     - Goi fcn_SLMP_Predictor_pretrained (ma tran 21x21 PRETRAIN & DONG
%       BANG, learn=False) -> v_pred_future [5x1].
%     - vpred5_mps = v_pred_future(5)  (du bao van toc t+5s).
%     - vtrend_mps = vpred5_mps - v    (TRU NGAY TAI DAY, cung mau 1 Hz nay,
%       TRUOC khi tin hieu duoc ZOH sang raster nhanh hon). KHONG duoc tru
%       vpred5_mps voi mot tin hieu v "song" o raster nhanh ben ngoai khoi
%       nay -- lam vay se cho vtrend_mps troi trong moi cua so 1s, khac voi
%       du lieu train (luc train, ca vp5_hold LAN vtr_hold deu duoc tinh 1
%       lan/1s roi giu nguyen -- xem run_PMPmoi_2DBatt_SLMP.mlx).
%
%   ================================================================
%   YEU CAU BAT BUOC: dat Sample time cua KHOI NAY (MATLAB Function block)
%   = 1.0 s, KHONG duoc de ke thua (-1)! Giong het quy uoc da dung cho
%   fcn_SLMP_Predictor_pretrained / fcn_naecms_costate trong du an nay (xem
%   NAECMS_Simulink_Wiring.md, bang "Sample time - BAT BUOC dat thu cong").
%   Neu de ke thua theo raster nhanh (0.1s / 5ms MotoHawk), Markov rollout
%   se ngoai suy qua da -> vpred5_mps/vtrend_mps sai, NN se cho lenh FC sai.
%   ================================================================
%
%   Dau ra vpred5_mps/vtrend_mps la tin hieu roi rac 1 Hz; khi noi thang vao
%   khoi NN chay o raster nhanh hon (fchev_nn_regression_slmp @ Ts nhanh),
%   Simulink TU giu (zero-order hold) gia tri giua 2 lan cap nhat -- KHONG
%   can them khoi Rate Transition, dung nhu s_eff -> naecms_ecms trong
%   NAECMS_Simulink_Wiring.md. Chi them Rate Transition NEU Simulink bao loi
%   rate mismatch khi Update Diagram / Build.
%
%   INPUT  : v [m/s], a [m/s^2]  -- CUNG tin hieu v/a da dung cho khoi SLMP
%            o nhanh NA-ECMS neu model cua ban da co (dung lai, dung tao
%            them mot instance SLMP thu 2); neu chua co, lay dung nguon
%            toc do da dung de tinh P_demand_kW (vd Omega_motor_radps *
%            R_wheel_m / gear_ratio, giong run_PMPmoi_2DBatt_SLMP.mlx),
%            va a = dao ham roi rac cua v tai raster NHANH (0.1s), giong
%            het a_mps2 = [0; diff(v_mps)./dt] trong .mlx.
%   OUTPUT : vpred5_mps [m/s], vtrend_mps [m/s] -- noi truc tiep vao 2 cong
%            "vpred5_mps"/"vtrend_mps" cua fchev_nn_regression_slmp /
%            fchev_nn_classifier_slmp (dung thu tu, dung don vi).
%
%#codegen

[v_pred_future, ~] = fcn_SLMP_Predictor_pretrained(v(1), a(1));
vpred5_mps = v_pred_future(5);
vtrend_mps = vpred5_mps - double(v(1));
end
