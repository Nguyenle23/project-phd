# Bàn giao tri thức & tài nguyên — Dự án EMS cho FCHEV (thư mục `RL-method`)

*Tài liệu tổng hợp toàn bộ những gì đã đạt được — mô hình, logic, dữ liệu, kết quả, cạm bẫy — để khởi tạo một project mới và mở một hướng nghiên cứu mới trên nền tài sản này.*

Ngày tổng hợp: 2026-08-19 · Nền tảng: FCHEV power-split (Toyota Mirai II) · Đích triển khai: Woodward MotoHawk **ECM-5554** (MPC5554, 80 MHz, 64 kB RAM, 2 MB Flash) · HIL: dSPACE MicroLabBox 1202 (CAN) · Công cụ: MATLAB/Simulink 2026a → codegen R2017a; plant Python (NumPy) để train nhanh.

---

## 0. Bài toán gốc (bất biến qua mọi hướng)

Xe có hai nguồn ở bus DC: pin nhiên liệu (FC) và pin lithium. EMS phải chia công suất:

$$P_{dem}(t) = P_{fc}(t) + P_{batt}(t)$$

Mục tiêu: **tối thiểu hydro** giữ **charge-sustaining**:

$$\min\ J=\int_0^T \dot m_{H_2}(P_{fc})\,dt \quad \text{s.t.}\quad SOC(T)=SOC(0),\ SOC\in[0.3,0.8],\ P_{batt}\in[-5,31]\,\text{kW}$$

**Cái khó cốt lõi:** charge-sustaining là ràng buộc *toàn cục* → lời giải tối ưu tại thời điểm $t$ phụ thuộc *toàn bộ demand tương lai*. Mọi phương pháp là các cách khác nhau để xử lý mâu thuẫn "cần biết tương lai" vs "phải chạy nhân quả real-time trên ECU".

**Kết quả then chốt của PMP:** lời giải tối ưu **hoàn toàn được quyết bởi một đại lượng vô hướng** — costate/hệ số tương đương $s^*(=-\lambda^*)$ — vốn *mã hoá cả tương lai vào một con số*. Đây là "hạt nhân" mà cả dự án xoay quanh.

---

## 1. Hai hướng đã đi (và vì sao chuyển hướng)

### Hướng 1 — RL "MARS-EMS" (Markov-Assisted Residual & Shielded EMS)
Kiến trúc 4 lớp: **L0** actor MLP đóng băng (10→32→32→1) + **L1** SLMP (Markov tự học, dự báo tốc độ) + **L2** residual học online (tile-coding, |Δ|≤5 kW) + **L3** shield an toàn. Ý tưởng novelty: ma trận Markov dùng *hai vai* — vừa làm feature dự báo, vừa làm mô hình nội tại cho Dyna để học online lọt vào 64 kB RAM.

**Trạng thái:** Phase 3 (train L0 bằng TD3) **HOÀN TẤT, Checkpoint 3 PASS** — L0 charge-sustaining được trên cả 3 chu trình giữ-riêng. **Dừng ở đây.** Lý do dừng: RL không vượt được rule-based đã tinh chỉnh tay một cách thuyết phục; train dễ phân kỳ (critic bùng nổ); điểm vận hành FC dao động (hại độ bền). Phase 4 (L2/L3 online) *thiết kế xong trên giấy nhưng chưa code*.

### Hướng 2 — NA-ECMS (Neural-Adaptive ECMS) ← hướng "chín" nhất hiện tại
Thay vì học cả policy, **học ánh xạ đặc trưng-điều-kiện-lái → costate $s^*$** (offline, PMP làm giáo viên), lúc chạy chỉ đánh giá một NN nhỏ + hiệu chỉnh SOC nhẹ kiểu A-ECMS.

- **Offline:** cắt cửa sổ lái → PMP shooting tìm $s^*$ (charge-sustaining) → nhãn liên tục.
- **Học:** NN nhỏ **10→8→1** hồi quy $s^*$ từ (thống kê tải + dự báo SLMP).
- **Online:** mỗi **1 s** NN → $\hat s$, rồi $s_{eff}=\text{clip}(\hat s+K_p(SOC_{ref}-SOC),1.2,2.2)$; mỗi **0.1 s** cực tiểu Hamiltonian tức thời $\arg\min_j[\dot m_{H_2}(j)+s_{eff}P_{batt}(j)/LHV]$ (kẹp giới hạn sạc 16 A) → $P_{fc}$.

**Ba trụ novelty:** (T1) costate **liên tục** học bằng DL, thắng rời rạc 4-lớp (PMP-DCR); (T2) predictor **SLMP siêu nhẹ** 21×21 = 1.76 kB thay LSTM/GRU; (T3) **deploy được trên ECU sản xuất 64 kB** với RAM/Flash/WCET đo thật.

**Trạng thái:** Phase A→E **đã chạy xong trong Python và đã kiểm chứng trên Simulink đầy đủ (WLTC3)**. Còn lại: deploy R2017a → **HIL thật** (khoá claim T3) và Phase F (bảng so sánh cho bài báo).

---

## 2. Tài sản MÔ HÌNH VẬT LÝ (plant) — đã kiểm chứng, dùng lại được cho mọi hướng

Đây là tài sản giá trị nhất và tốn công nhất: **một plant kép MATLAB↔Python đã đối chiếu chặt**.

### 2.1 Fuel cell (Mirai II, 330 cell)
- MATLAB: `fc_polcurve.m`, `fc_gas_ss.m`, `fc_psat.m`, `fc_params.m` (đường phân cực, η_stack, công suất máy nén, $\dot m_{H_2}$). Bảng tra ngược `FC_InverseLookup_N330.mat` (gross power → current).
- Python: `plant_py/fc_model.py` (port variant `mirai2`). **Đã verify: sai lệch dòng max 0.0023 A, rel-err ~1e-16** trên lưới.
- Quy ước: lệnh FC = **gross stack power [kW]**; Net = gross − máy nén − bơm.

### 2.2 Battery 2D-LUT (NCR20700B, cấu hình 80S8P)
- MATLAB tham chiếu: **`Battery2D_Model.slx`** + struct `NCR2070B_Batt` trong `2D_LUT_Bat_NCR20700B_80S8P.mat`. Script: `battery_2D_LUT_model.m`, `batt_params.m`.
- Python: `plant_py/battery.py` (hai chế độ: `step_current` sao chép chính xác `.m` để verify; `step` power-driven cho môi trường, giải P→I bằng lặp điểm cố định).
- Vật lý (đã ghi vào memory `battery_2d_model.md`): nội trở **2-D** $R_{cell}(SOC,|I_{cell}|)$ spline cubic *chỉ ảnh hưởng terminal voltage/loss*; **SOC và optimum PMP lại do inversion R 1-D lái**; OCV linear; **coulomb-counting thuần, KHÔNG Peukert**; $Q_{nom}=3600\times4\times8=115200$ C; $dSOC/dt=-I_{pack}/(3600\,Q_c\,N_p)$.
- **Bài học sống-còn (memory `pmp_replay_mismatch.md`):** thiếu **giới hạn dòng sạc 16 A (0.5C)** từng làm SOC lệch ~25% giữa Python và Simulink. Đã kẹp $I\in[-16,+160]$ A; phần FC dư **bị đổ bỏ, không cất vào pin**. Sau khi sửa: sai lệch closed-loop < 2%.

### 2.3 Mô hình xe & truyền động
- `PhysicVeh_Motor_Mdl.slx` (mô hình xe sinh $P_{demand}$), `Veh_Data.mat` (3.2 MB thông số xe).
- Kiểm chứng plant: `plant_py/verify_plant.py`, `plant_py/export_for_pyverify.m` → `plant_py/plant_ref.mat` (7.4 MB, dữ liệu đối chiếu).

### 2.4 Harness Simulink
- `TestDP_Simulink.slx` (chứa Battery 2D subsystem SID 7254), `TestRL_Simulink.slx`, `DP_2DBatt.mlx`.
- **Lưu ý wiring (memory):** `batt_pwr_cmd_kw` có nhiều Goto writer (rule-based DP + nhánh PMP) → một switch chọn controller; phải đảm bảo đúng nhánh active. Đừng replay $P_{fc}^*$ open-loop (SOC là integrator không phản hồi → trôi).

---

## 3. DỮ LIỆU

### 3.1 15 chu trình lái (đã xuất, chuẩn hoá) — `plant_py/cycles/*.mat`
UDDS, NYCC, LA92, JC08, SC03, HWFET, ArtMotorway, EUDC, FTP75, NEDC, CLTC-P, ArtemisRuralRoad, ArtUrb, US06, WLTC3.
**Split cố định:** Train = 12 chu trình · **Test giữ-riêng = ArtUrb / US06 / WLTC3** (mỗi chế độ một chu trình: đô thị / cao tốc / hỗn hợp). Giữ nguyên split này qua mọi hướng để so sánh công bằng.

### 3.2 Dataset PMP-shooting 6 đặc trưng — `6fea_pmpShooting_dataset/*.csv` (~130 file)
Đặt tên `{CYCLE}_{SOC0}.csv`, quét SOC0 = 30…75%. Schema 6-feature + target (memory `pmp_slmp_dataset.md`):
`SOC_pct, P_load_kW, Pfc_avg_kW, dmH2_dPfc_gps_per_kW, SLMP_vpred5_mps, SLMP_vtrend_mps → fc_output_cmd_kW`.
Sinh bởi `run_PMPmoi_2DBatt_SLMP.mlx` (biến thể của `run_PMPmoi_2DBatt.mlx`, thêm 2 đặc trưng dự báo SLMP — nhân quả, không leakage). Đây là dataset cho NN học **lệnh $P_{fc}^*$ trực tiếp** (khác với dataset học costate $s^*$ của NA-ECMS).

### 3.3 Nhãn costate & bảng tra (NA-ECMS)
- `naecms_dataset.npz` / `plant_py/naecms_dataset.npz` — 105 mẫu $(đặc trưng, s^*)$, $s^*\in[1.51,1.96]$.
- `dmH2dP_LUT.mat` (đạo hàm $\partial\dot m_{H_2}/\partial P_{fc}$), `ecms_tables.mat` (lưới $P_{fc}$/Pnet/mH2 + Voc(SOC) + giới hạn 16 A), `AECMS_params.mat`.

### 3.4 SLMP (Self-Learning Markov Predictor)
- `slmp_matrix_init.mat` — ma trận 21×21 pretrain (1.76 kB, single), RMSE dự đoán 1 bước ~0.147 m/s.
- `fcn_SLMP_Predictor.m` (bản online, học), `fcn_SLMP_Predictor_pretrained.m` (frozen, deploy), `fcn_SLMP_features_regNN.m`, `eval_slmp_prediction.m`.
- **3 lỗi đã sửa** (memory/concept note): bước thời gian (phải đặt Ts=1.0 tường minh), RAM (61×61 double → 21×21 single), rollout suy biến (phải lan truyền cả phân bố $p_{l+1}=p_l T$, không lấy kỳ vọng rồi lượng tử lại). Khởi tạo `ones(N,N)/N`.

---

## 4. LOGIC THUẬT TOÁN — trạng thái từng phương pháp

| Phương pháp | Công thức lõi | Vai trò / trạng thái | File |
|---|---|---|---|
| **DP** (chuẩn vàng) | Bellman lùi $J_k^*(SOC)=\min_{P_{fc}}[\dot m_{H_2}\Delta t+J_{k+1}^*(SOC')]$ | Cận trên tối ưu, phi nhân quả, rất nặng (141.6 s) | `DP_2DBatt.mlx`, `evaluate_DP_Sim.m`, `DP_measure_comp_time_TestDP.m` |
| **PMP** | $\arg\min_{P_{fc}}H$, $H=\dot m_{H_2}+\lambda f$; shooting trên $\lambda(0)$ | Nguồn **nhãn $s^*$**, offline | `run_PMP_1DBatt.mlx`, `run_PMPcu_2DBatt.mlx`, `run_PMPmoi_2DBatt.mlx`, `run_PMPmoi_2DBatt_SLMP.mlx`, `evaluate_pmp.m`, `pmp_ecms_engine.m` |
| **ECMS / A-ECMS** | $\arg\min[\dot m_{H_2}+s\,P_{batt}/LHV]$; A-ECMS: $s=s_0+K_p(SOC_{ref}-SOC)$ | Baseline nhân quả | `fcn_naecms_ecms.m`, `AECMS_params.mat` |
| **MPC** | Tối ưu trên chân trời trượt mỗi bước | Baseline; **nặng ~14 ms/bước (~50× RB)** | `run_MPC_2DBatt.mlx`, `fcn_mpc_ems.m`, `kq_MPC.mlx` |
| **RL / TD3** | Actor 10→32→32→1; reward $-w_{fuel}\dot m_{H_2}dt-w_{soc}[\max(|SOC-SOC_{ref}|-db,0)]^2$ | Hướng 1, Phase 3 xong | `plant_py/td3.py`, `env_fchev.py`, `train_td3.py` |
| **NA-ECMS** | NN 10→8→1 → $\hat s$ + A-ECMS feedback + argmin H tức thời | **Hướng 2, đã verify Simulink** | `plant_py/ecms_pmp.py`, `phase_B..E_*.py`, `fcn_naecms_costate.m`, `fcn_naecms_ecms.m` |

**Reward design — bài học lớn nhất (memory + Phase3 log):** reward kiểu ECMS $-(\dot m_{H_2}+sP_{batt}/LHV)$ có **vách dao tại $s=1/\eta_{fc}\approx1.67$** ($s<1.67$ xả cạn pin; $s>1.67$ farm reward bằng sạc lên SOC=1.0), cực nhạy (±15% lật hành vi) → **bỏ hẳn**. Thay bằng phạt SOC bình phương đối xứng (nhân tử Lagrange ≈ costate PMP, không vách dao). Bốn biện pháp ổn định TD3: Huber loss, grad clip (≤5), bounded penalty (`dev_cap`), phạt SOC-sau-bước.

---

## 5. KẾT QUẢ SỐ then chốt (chu trình WLTC3, plant đầy đủ Simulink)

Thứ tự nhiên liệu (kg H₂/100km, thấp = tốt): **DP 0.77 < PMP 0.7766 < NA-ECMS 0.7892 < MPC 0.7986 < Rule-based 0.8486**.

**NA-ECMS (Simulink, Phase E):** H₂ raw **0.756**, SOC-corrected **0.777**; SOC 60% → 59.05%; ~**2.83 L xăng-tđ/100km**, MPGe 83.15; η_FC net/gross 59.7%/63.2%. **Thắng rule-based ~10%** (SOC-corrected) và charge-sustaining. **Chi phí 0.419 ms/bước** (dt_algo 5 ms) → dư margin lớn. FC: 55 lần khởi động, ON 74% thời gian, **82.15% mẫu FC-ON ở vùng η_system>60%**.

**RL/L0 (Phase 3, `mars_L0_weights_best.mat` snapshot ~40k):** cả 15 chu trình SOC cuối ∈ [0.5,0.7]; test ArtUrb 0.659 / US06 1.033 / WLTC3 0.740 (H₂ SOC-corr); η_sys 0.60–0.63.

**Bóc tách tổn hao (sizing):** FC 80.7% · Motor 10.8% · Inverter 3.8% · Battery 2.6% · BOP 2.1%; hiệu suất DC→cơ 92.5%, phanh tái sinh 93.4%.

Bộ đánh giá dùng chung: `Eval_Computational_v5.m`, `Danhgia_mophong.mlx`, `count_fc_onoff.m`, `plot_fc_power_dist_eff.m`, `monitor_aging.m`, `danhgia_aging.mlx`, `plant_py/eval_saved.py`.

---

## 6. TÀI SẢN DEPLOY (ECU) — 3 khối MATLAB Function sẵn sàng R2017a

| File | Vai trò | Ts |
|---|---|---|
| `fcn_SLMP_Predictor_pretrained.m` | dự báo tốc độ → vpred5 | 1.0 s |
| `fcn_naecms_costate.m` | cửa sổ → NN → $\hat s$ + phản hồi SOC | 1.0 s |
| `fcn_naecms_ecms.m` | argmin Hamiltonian → $P_{fc}$ | 0.1 s |
| + `naecms_nn_deploy.mat`, `ecms_tables.mat`, `slmp_matrix_init.mat` | trọng số/bảng (Flash qua `coder.load`+`coder.const`) | — |

**Ngân sách ECU (ước lượng):** < 8 kB RAM / < 8 kB Flash (buffer cửa sổ 3×300 double ~7.2 kB RAM; NN+bảng+SLMP ~8 kB Flash). WCET nhẹ hơn actor RL (0.34 ms/bước đã đo). Hướng dẫn ghép nối: `NAECMS_Simulink_Wiring.md`; tự-kiểm: `test_naecms_blocks.m` (kỳ vọng WLTC3 soc_end 0.583, H2/100 0.783). Ràng buộc R2017a: toàn bộ `single`, `persistent` cho biến online, vòng lặp tĩnh, không `string`/`arguments`/cell động.

---

## 7. Bản đồ FILE đầy đủ (theo nhóm, bỏ qua cache `slprj/`)

**Tài liệu định hướng:** `MARS_EMS_ConceptNote.md` (thiết kế RL 4 lớp + 19 tham chiếu), `MARS_EMS_Roadmap.md`, `MARS_EMS_Phase3_Log.md`, `NAECMS_Plan.md` (khảo sát literature + kế hoạch), `NAECMS_Summary.md`, `NAECMS_Simulink_Wiring.md`, `MODEL_VALIDATION_NOTES.md` (31 kB), `TOM_TAT_PHIEN_LAM_VIEC_computational_metrics.md`, `Note.md`, `plant_py/README.md`.

**Mô hình vật lý:** `Battery2D_Model.slx`, `battery_2D_LUT_model.m`, `batt_params.m`, `2D_LUT_Bat_NCR20700B_80S8P.mat`; `fc_polcurve.m`, `fc_gas_ss.m`, `fc_psat.m`, `fc_params.m`, `FC_InverseLookup_N330.mat`; `PhysicVeh_Motor_Mdl.slx`, `Veh_Data.mat`.

**Plant Python (`plant_py/`):** `fc_model.py`, `battery.py`, `env_fchev.py`, `td3.py`, `train_td3.py`, `plot_training.py`, `slmp_py.py`, `ecms_pmp.py`, `phase_B_dataset.py`, `phase_C_train.py`, `phase_D_controller.py`, `phase_E_verify.py`, `verify_plant.py`, `load_cycles.py`, `plot_slmp_matrix_evolution.py`; dữ liệu `naecms_dataset.npz`, `naecms_nn.npz`, `plant_ref.mat`, `cycles/*.mat` (15); hình `fig_*.png/pdf` (training curves, policy, NA-ECMS online, SLMP evolution, FC distribution, ablation).

**PMP/DP/MPC (MATLAB live scripts):** `run_PMP_1DBatt.mlx`, `run_PMPcu_2DBatt.mlx`, `run_PMPmoi_2DBatt.mlx`, `run_PMPmoi_2DBatt_SLMP.mlx`, `DP_2DBatt.mlx`, `run_MPC_2DBatt.mlx`, `kq_MPC.mlx`, `evaluate_pmp.m`, `evaluate_DP_Sim.m`, `pmp_ecms_engine.m`, `fcn_mpc_ems.m`.

**Deploy/NA-ECMS:** `fcn_naecms_costate.m`, `fcn_naecms_ecms.m`, `fcn_SLMP_Predictor*.m`, `naecms_nn_deploy.mat`, `ecms_tables.mat`, `AECMS_params.mat`, `dmH2dP_LUT.mat`.

**RL huấn luyện xong:** `plant_py/mars_L0_weights_best.mat` (DÙNG), `mars_L0_weights.mat` (đã trôi, KHÔNG dùng).

**Dataset & đánh giá:** `6fea_pmpShooting_dataset/*.csv` (~130), `FCHEV_PMP_ShallowNN_MotoHawk_SLMP.ipynb` (train NN 6-feature GPU-aware), `Eval_Computational_v5.m`, `Danhgia_mophong.mlx`, `count_fc_onoff.m`, `plot_fc_power_dist_eff.m`, `monitor_aging.m`, `danhgia_aging.mlx`.

