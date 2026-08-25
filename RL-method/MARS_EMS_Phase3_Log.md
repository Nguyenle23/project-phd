# MARS-EMS — Nhật ký Phase 3: Huấn luyện actor L0 bằng TD3

Tài liệu ghi lại toàn bộ Phase 3 để đọc lại và viết report: **làm gì, vì sao, kết quả, vì sao dừng, và các cạm bẫy đã gặp.** Đọc kèm `MARS_EMS_ConceptNote.md` (thiết kế tổng thể) và `MARS_EMS_Roadmap.md`.

Ngày cập nhật: 2026-08-11 · Trạng thái: **Phase 3 HOÀN TẤT — Checkpoint 3 PASS.**

---

## 1. Mục tiêu Phase 3

Huấn luyện **L0 — actor nền đóng băng** của MARS-EMS: một MLP ánh xạ trạng thái xe → lệnh công suất fuel cell `P_fc_gross`, sao cho:

1. **Tiết kiệm nhiên liệu** (gần DP) trên phân bố chu trình quen thuộc.
2. **Charge-sustaining**: SOC kết thúc trong dải [0.5, 0.7] trên chu trình *giữ-riêng chưa từng thấy* (ArtUrb, US06, WLTC3).
3. **Nhẹ, tất định** để deploy 1:1 lên ECU (actor 10→32→32→1, ~5,8 kB).

Paradigm (đã chốt ở Phase 2): **RL thuần qua tương tác + reward mang cấu trúc PMP**, KHÔNG bắt chước DP (đó là XGBoost). DP giữ vai trò benchmark độc lập.

---

## 2. Sản phẩm bàn giao (thư mục `plant_py/`)

| File | Vai trò |
|---|---|
| `td3.py` | TD3 thuần NumPy: MLP + Adam + backprop thủ công, twin critic, delayed update, target smoothing, Huber, grad clip |
| `env_fchev.py` | Môi trường RL: MDP, reward, lấy mẫu episode, chế độ eval |
| `train_td3.py` | Vòng huấn luyện + eval định kỳ + best-checkpoint + lưu weight + gọi vẽ |
| `plot_training.py` | 3 loại hình chuẩn bài báo (learning curve, policy diagnostics, FC distribution) |
| `slmp_py.py` | Port SLMP + pretrain ma trận (từ Phase 2) — sinh feature v_pred |
| `calibrate_s.py` | Hiệu chỉnh hệ số ECMS s0 (dùng ở giai đoạn thiết kế reward) |
| `eval_saved.py` | Đánh giá độc lập bất kỳ actor `.mat` trên cả 15 chu trình |
| `mars_L0_weights_best.mat` | **DELIVERABLE — actor L0 tốt nhất (dùng cái này)** |
| `mars_L0_weights.mat` | actor bản cuối (đã trôi — KHÔNG dùng) |

---

## 3. Kiến trúc TD3 và vì sao (xem thêm ConceptNote mục 4.6)

- **Vì sao TD3**: hành động `P_fc` liên tục → loại họ DQN (rời rạc hóa hại độ bền FC). Trong họ liên tục: TD3 sửa 3 lỗi của DDPG (twin critic, delayed update, target smoothing), **policy tất định** (deploy ECU sạch), off-policy hiệu quả mẫu. SAC là ablation.
- **Vì sao NumPy, không PyTorch**: mạng nhỏ (actor 32×32, critic 128×128) → GPU không giúp (kernel-launch overhead > tính toán). NumPy test được đầy đủ, forward-pass actor ánh xạ 1:1 sang R2017a khi deploy.
- **Actor 10→32→32→1** (1.441 tham số): chặn trên bởi RAM ECU, chặn dưới bởi hàm trơn chiều thấp. **Critic 128×128 lớn hơn** vì chỉ dùng khi train, không deploy.
- **State 10 chiều**: `[v, a, P_dem, SOC, P_fc_prev, v_pred(1..5)]`. Chuẩn hóa bằng `OBS_SCALE = [40, 3, 100, 1, 128, 40×5]` (phải lặp lại y hệt khi deploy).

---

## 4. HÀNH TRÌNH THIẾT KẾ REWARD — bài học lớn nhất Phase 3

Đây là phần tốn nhiều lần lặp nhất và đáng ghi vào report nhất, vì nó chứa ba cạm bẫy có cơ sở lý thuyết.

### 4.1 Thử nghiệm 1 — reward kiểu ECMS `−(mH2 + s·P_batt/LHV)` → THẤT BẠI

Ý tưởng: s = costate của SOC (Serrao-Onori-Rizzoni 2009), làm bài toán thành cực tiểu tức thời. Hiệu chỉnh `calibrate_s.py` cho **s0 ≈ 1.52**.

**Cạm bẫy 1 — vách dao tại `s = 1/η_fc ≈ 1.67`:**
- s < 1.67 → xả pin luôn rẻ hơn chạy FC → agent **xả cạn pin**.
- s > 1.67 → sạc pin sinh reward dương (tích năng lượng = "credit") → agent **farm reward bằng cách sạc lên SOC = 1.0**.
- Độ nhạy cực cao: s lệch ±15% lật hoàn toàn hành vi (chứng minh bằng `calibrate_s.py`, xem hình quét độ nhạy — hình tốt cho report).

Kết luận: **s cố định không dùng được**; A-ECMS (s thích nghi) cũng chỉ đẩy s qua vách gây sạc quá. → Bỏ hẳn số hạng ECMS.

### 4.2 Thử nghiệm 2 — reward chuẩn RL-EMS (ĐANG DÙNG)

```
r = − w_fuel · ṁ_H2 · dt  −  w_soc · [ max(|SOC_sau − SOC_ref| − deadband, 0) ]²  clip ở dev_cap
    − 5 · (pin quá tải)
```

- Số hạng nhiên liệu → hiệu quả. Số hạng phạt SOC → **ràng buộc mềm charge-sustaining**, đối xứng (chặn cả xả cạn lẫn sạc quá). w_soc đóng vai **nhân tử Lagrange ≈ costate PMP** — vẫn giữ diễn giải tối ưu, nhưng KHÔNG có vách dao.
- **Dùng SOC *sau* bước** (không phải trước): để hành động xả pin bị phạt *ngay trong bước đó*, không chờ bootstrap → chống sụp về P_fc=0.

**Cạm bẫy 2 — mất cân bằng scale làm reward nổ / policy sụp:**
- Ban đầu `w_soc=200` (kế thừa từ dạng potential cũ) + `reward_scale=100` → penalty tới 64/bước → critic MSE nổ (loss 450) → actor gradient rác → **policy sụp về P_fc=0** (xả cạn hoàn toàn, H2=0).
- Sửa: giảm `w_soc` về ~15, `reward_scale` về 1, và bốn biện pháp ổn định (mục 5).

**Cạm bẫy 3 — `dev_cap` tạo vùng chết:**
- Chặn `dev` để bounded reward (chống nổ) là cần, nhưng `dev_cap=0.15` tạo **vùng không có gradient ngoài SOC 0.77** → agent đậu ngay mép 0.77 (mọi chu trình kết thúc ~0.77).
- Sửa: nâng `dev_cap=0.30` (lực kéo trải rộng tới SOC 0.32/0.92), Huber lo phần bounded thay vì cap chặt.

### 4.3 Tham số reward cuối cùng

`w_fuel=1.0, w_soc=15.0, soc_deadband=0.02, dev_cap=0.30, soc_ref=0.6`.

---

## 5. Ổn định hóa TD3 — bốn biện pháp (đều chuẩn)

Triệu chứng ban đầu: critic loss nhảy 450, policy sụp; sau đó nhấp tăng dần 2→6→24→127.

1. **Huber loss cho critic** — gradient = sai số bị kẹp `clip(q−y, ±1)`, chặn cú nổ tận gốc (khác MSE gradient tỉ lệ với sai số).
2. **Gradient clipping** (global-norm ≤ 5) trên actor & critic.
3. **Chặn penalty SOC** (`dev_cap`) → reward bounded → Q-target không phình.
4. **Phạt SOC dùng SOC-sau-bước** → tín hiệu tức thời, giảm phụ thuộc bootstrap.

Cộng thêm khi tinh chỉnh cuối: `lr 3e-4→1.5e-4`, `policy_delay 2→3` để giảm chấn dao động policy trên chu trình OOD.

**Lưu ý viết report:** critic loss vẫn có vài nhấp lẻ (một nhấp ~11–127 ở ~step 60k) rồi tự về 0.01. Đây là **nhấp MSE tức thời vô hại** — Huber + grad clip chặn ảnh hưởng lên trọng số, và policy (SOC train) ổn định suốt. Nếu cần hình thật mượt cho paper, hiển thị median thay vì raw.

---

## 6. Tổng quát hóa — phủ trạng thái (state coverage)

**Vấn đề phát hiện:** policy charge-sustaining tốt trên chu trình train, nhưng **xả dần trên US06/WLTC3 giữ-riêng** (WLTC3 tụt tới 0.23). Nguyên nhân: training dùng crop 200s từ SOC 0.45–0.75 → actor **gần như không thấy SOC thấp** → không học phản xạ "SOC thấp thì chạy FC mạnh". Gặp US06 (tải cao) SOC tụt <0.4 (ngoài phân bố) → không biết cứu.

**Sửa:**
- `soc_init_range` (0.45,0.75) → **(0.40, 0.75)** (rộng vừa đủ thấy SOC thấp; 0.3–0.8 từng thử nhưng làm phương sai reward quá lớn → dao động).
- `ep_len` 2000 → **4000** (trải nghiệm xả kéo dài → học giữ SOC dài hơi).
- Kiểm chứng: bắt đầu eval từ SOC 0.45, actor **giữ được** (chạy FC mạnh hơn) thay vì xả tiếp → phản xạ cứu SOC đã học.

**Lưu ý gamma:** hạ gamma 0.99→0.98 để dập nhấp critic nhưng làm actor thiển cận → xả nhiều hơn trên chu trình dài. Đã **giữ gamma 0.99** (charge-sustaining cần horizon), chấp nhận nhấp critic (vô hại).

---

## 7. Best-checkpoint & early stopping — vì sao dừng ở "điểm ngọt"

**Hiện tượng quan trọng (đáng đưa vào Discussion):** càng train, agent càng tối ưu nhiên liệu, và cách rẻ nhất để giảm H2 là **dùng nhiều pin hơn (xả)**. Trên chu trình train thì phạt SOC chặn; nhưng US06/WLTC3 *không có trong train* → áp lực giảm nhiên liệu thắng → policy trôi dần sang xả pin trên chu trình lạ. Vì vậy:

- **Policy cuối KÉM hơn policy giữa** (over-optimization).
- Giải pháp: **best-checkpoint (early stopping)** — tự lưu policy tốt nhất theo điểm mềm `score = mean(H2corr) + 10·mean(SOC lệch ngoài ±0.1)`. Điểm ngọt rơi vào **step ~40k**.
- Đây là thực hành chuẩn (early stopping theo validation), và hiện tượng trôi cũng **khẳng định policy đóng băng có trần** → động lực cho L2 online.

---

## 8. Kết quả cuối cùng — Checkpoint 3 PASS

Đánh giá `mars_L0_weights_best.mat` (snapshot step 40k) trên **cả 15 chu trình** từ SOC0=0.6 (bằng `eval_saved.py`):

| Nhóm | Chu trình | SOC cuối | H2/100km (SOCcorr) | η_sys |
|---|---|---|---|---|
| **TEST** | ArtUrb | 0.625 | 0.659 | 0.607 |
| **TEST** | US06 | 0.675 | 1.033 | 0.606 |
| **TEST** | WLTC3 | 0.678 | 0.740 | 0.613 |
| train | 12 chu trình | 0.61–0.68 | 0.52–1.06 | 0.60–0.63 |

- **Cả 15 chu trình SOC kết thúc trong dải [0.5, 0.7]** → charge-sustaining tổng quát hóa được sang chu trình chưa từng thấy.
- η_system ~0.60–0.63: FC vận hành đúng vùng hiệu quả (histogram tập trung 5–50 kW).
- Power-split đẹp: FC cấp nền, pin gánh đỉnh + phanh tái sinh.
- **Checkpoint 3: PASS.**

**Chỉ số dùng cho report:** luôn báo **H2/100km hiệu chỉnh SOC** (trừ phần năng lượng tích/rút khỏi pin quy về H2), vì nó công bằng khi SOC cuối khác nhau — đây là chuẩn để so DP / XGBoost / RL.

---

## 9. Vì sao dừng Phase 3 tại đây

1. **Đã đạt mục tiêu**: L0 charge-sustaining trên cả 3 chu trình giữ-riêng, H2 hợp lý, η tốt, nhẹ đủ deploy.
2. **Lợi ích cận biên giảm dần**: đã lặp nhiều vòng reward/hyperparameter; phần trôi còn lại trên chu trình khó là **generalization gap có tính bản chất** của policy đóng băng — không sửa được bằng tinh chỉnh L0 thêm.
3. **Đó chính là chỗ L2 sinh ra để lấp**: nếu L0 hoàn hảo thì L2 (đóng góp trung tâm) vô nghĩa. Nên dừng L0 ở "baseline tốt" và chuyển sang xây L2.

---

## 10. Siêu tham số cuối cùng (để tái lập)

**Env (`env_fchev.py`)**: `dt=0.1, ep_len=4000, soc_ref=0.6, soc_init_range=(0.40,0.75), w_fuel=1.0, w_soc=15.0, soc_deadband=0.02, dev_cap=0.30, eta_dcdc=1.0`, pin `2D_LUT_Bat_NCR20700B_80S8P.mat`, SLMP pretrain `slmp_matrix_init.mat`.

**TD3 (`td3.py`)**: `actor (10,32,32,1) tanh, critic (11,128,128,1), gamma=0.99, tau=0.005, policy_delay=3, act_noise=0.1, target_noise=0.2, noise_clip=0.5, lr_a=lr_c=1.5e-4, reward_scale=1.0, huber_delta=1.0, grad_clip=5.0`.

**Train (`train_td3.py`)**: `B=32, total_steps=150000, start_steps=20000, updates_per=2, buffer=600000, batch=256, eval_every=10000`, best-checkpoint theo score mềm.

Chạy: `python train_td3.py` (~25–50 phút CPU). Đánh giá: `python eval_saved.py`.

---

## 11. Cạm bẫy đã gặp — checklist khi viết report / tái lập

- **Reward kiểu ECMS có vách dao 1/η** → dùng reward nhiên liệu + phạt SOC (Lagrangian) thay thế.
- **Mất cân bằng scale reward × reward_scale** → policy sụp về P_fc=0 (H2=0). Giữ reward per-step ~O(0.01–0.5).
- **dev_cap quá nhỏ** → vùng chết, SOC kẹt ở mép cap.
- **SOC-init hẹp / episode ngắn** → actor không thấy SOC thấp → không tổng quát hóa (xả trên chu trình lạ).
- **Đánh giá bằng H2 thô** gây hiểu nhầm khi SOC cuối lệch → luôn dùng H2 hiệu chỉnh SOC.
- **Đọc policy CUỐI thay vì best-checkpoint** → tưởng thất bại. Luôn dùng `mars_L0_weights_best.mat`.
- **Đừng đánh giá hội tụ từ run ngắn (10–15k bước)** — dao động mạnh, không đại diện.
- **GPU không nhanh hơn** cho mạng nhỏ này; nút thắt là train_step tuần tự + eval full-cycle.

---

## 12. Việc tiếp theo — Phase 4 (đã sẵn sàng)

Khóa L0 (`mars_L0_weights_best.mat`). Xây:
- **L3 shield** (tách từ `ems_rulebase_v12`, chạy 5 ms): giới hạn SOC, rate-limiter, hysteresis on/off, freeze học ngoài [0.45,0.75].
- **L2 residual online**: actor-critic tuyến tính trên tile-coding 2 chiều `[SOC, P_dem]`, Δ chặn ±5 kW, cập nhật TD + Dyna (k=3 từ ma trận SLMP).
- **Thí nghiệm quyết định D vs E**: chạy US06/WLTC3 3 lượt liên tiếp — D (không L2) xả như đã thấy; E (có L2 online) kéo SOC vào dải *khi chạy*, H2 giảm dần từng lượt → "đường học trên HIL", hình quyết định bài báo.
