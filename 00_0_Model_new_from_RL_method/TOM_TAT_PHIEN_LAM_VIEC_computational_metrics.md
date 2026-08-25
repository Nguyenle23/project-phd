# TÓM TẮT PHIÊN LÀM VIỆC — Đánh giá Computational Metrics & So sánh DP / Rule-based / XGBoost
(Dự án: fc_tun — FCHEV Power-Split, DP + Simulink + ML. Cập nhật: 2026-08-03)

## 1) BỐI CẢNH (từ các phiên trước, tóm tắt)
- Pipeline gồm: mô hình Simulink `Full_FCHEV_PwrSplit.slx` (vật lý FC/battery đã validate), pipeline DP độc lập (`DP_plant/DP_new_FIXED_v3.mlx`), và model `TestDP_Simulink.slx` (chứa cả logic Rule-based EMS lẫn cấu hình "replay" tín hiệu DP offline chạy ngược qua Simulink).
- Đã sửa 2 lỗi lớn trước phiên này: Peukert `Iref1` sai đơn vị trong Battery Model 80S8P, và lỗi báo cáo `Avg_Sys_Regen_Eff` (38.66% sai → ~93.5% đúng). Sau fix, ΔSOC giữa DP và Simulink khớp gần nhau (~0.1 điểm % lệch), hiệu suất truyền động (kéo/phanh) khớp gần tuyệt đối giữa DP và Simulink.
- Mục tiêu cuối: dùng DP làm benchmark tối ưu (non-causal) để huấn luyện các mô hình ML causal (XGBoost, Random Forest) điều khiển power-split, và so sánh mọi phương pháp trên cùng một "sân chơi" (cùng plant vật lý, cùng bộ chỉ số đánh giá).

## 2) MỤC TIÊU CỦA PHIÊN NÀY
Xây dựng bộ chỉ số đánh giá bổ sung để so sánh công bằng giữa các chiến lược điều khiển (Rule-based, DP, XGBoost, và sau này Random Forest):
1. Computational time per step (ms)
2. Total computational burden (s)
3. Fuel cell on/off counting
4. Biểu đồ phân bố xác suất công suất FC + đường hiệu suất hệ thống (eta_system), highlight vùng hiệu suất cao
5. Gộp tất cả vào một quy trình đánh giá đơn giản, dùng lại được cho mọi thuật toán tương lai.

## 3) CÁC QUYẾT ĐỊNH QUAN TRỌNG & LÝ DO
- **Không nhúng logic đánh giá vào .slx** — giữ toàn bộ logic tính KPI/metrics trong MỘT script MATLAB dùng chung (`Code_danhgia_mophong_vX_FIXED.mlx`), không viết riêng cho từng thuật toán. Lý do: DP-replay và Rule-based đều chạy qua CÙNG một Simulink model (`TestDP_Simulink.slx`) nên `out` luôn cùng schema (`out.P_fc_out_kW`, `out.eta_system`, ... không có hậu tố `_1ms` như bản `evaluate_DP_Sim.m` cũ) — không cần 2 nhánh code.
- **eta_system (NET, hệ thống) được chọn thay vì eta_stack (GROSS, chỉ stack)** làm trục hiệu suất trong mọi biểu đồ/so sánh — vì eta_system đã trừ tổn hao BOP (máy nén khí), phản ánh đúng số km đi được trên 1kg H2 thật, đúng mục đích "chỉ ra vùng công suất nên ưu tiên vận hành FC để tiết kiệm nhiên liệu".
- **FC on/off đếm bằng ngưỡng trễ (Schmitt trigger, 2 ngưỡng P_on/P_off)** trên tín hiệu công suất FC ĐÃ LOG (`P_fc_kW`), KHÔNG dựa vào biến trạng thái nội bộ của từng thuật toán — vì không phải thuật toán nào (XGB, RF...) cũng có biến on/off riêng. Đây là điều kiện để đếm được công bằng giữa mọi phương pháp.
- **Quy ước đo Computational Time**: dùng 1 biến duy nhất `t_wall_total_s` (đặt thủ công trước khi chạy eval script) làm "Total Computational Burden". Với Rule-based: `tic; out = sim('TestDP_Simulink'); t_wall_total_s = toc;`. Với DP: chép số "Backward pass done in .. s" mà `DP_new_FIXED_v3.mlx` in ra, gán tay.
- **Lỗi đã phát hiện và sửa**: `Computational time/step` ban đầu luôn chia cho `N` (số mẫu log từ Simulink, dt=0.005s → 360001 mẫu) — ĐÚNG cho Rule-based (chạy đúng 1 lần/mẫu) nhưng SAI cho DP (DP chỉ ra quyết định trên lưới riêng dt=0.1s → 18000 bước, không phải 360001) — làm số ms/step của DP bị chia sai và bị thu nhỏ ~20 lần. Đã sửa bằng biến `dt_algo_s` (đặt `dt_algo_s = 0.1;` trước khi chạy eval cho DP; không cần đặt gì cho Rule-based, mặc định dùng `dt_mean`).
- **Đã chứng minh bằng lý luận thuật toán**: chi phí backward-pass của DP mỗi bước ~O(N_SOC × N_u) = 201×129, KHÔNG phụ thuộc dt — nên đổi dt của DP để "khớp" dt của Rule-based KHÔNG làm 2 số ms/step trở nên so sánh được (ms/step của DP gần như hằng số bất kể dt, chỉ Total Burden tỉ lệ nghịch với dt). Chỉ số công bằng thật sự là **Burden rate = Total Burden / T_final** (ms tính toán / 1s lái xe mô phỏng) — bất biến theo dt, đã thêm vào script.
- **Không dùng phương pháp A/B differencing phức tạp** (script `measure_comp_time_TestDP.m` đã viết nhưng KHÔNG dùng trong workflow hiện tại) — người dùng chọn đơn giản hóa bằng `tic/toc` đơn giản quanh `sim()`, chấp nhận đánh đổi: con số Rule-based là TOÀN BỘ thời gian mô phỏng vật lý Simulink (không tách riêng được phần thuật toán EMS thuần túy) — đã ghi chú rõ giới hạn này trong code.
- **Quy ước file .mlx**: luôn giao file mới (không ghi đè) do rủi ro MATLAB Live Editor mở tab cũ đè lại bản vá. Đã vá bằng cách sửa trực tiếp XML bên trong .mlx (giải nén → sửa CDATA code → nén lại), xác minh từng lần bằng cách so khớp phần không đổi (byte-for-byte) và đếm số lần xuất hiện đoạn mã mới (đúng 1 lần).

## 4) FILE ĐÃ GIAO TRONG PHIÊN NÀY (đều trong `DP_plant/`)
- `count_fc_onoff.m` — đếm số lần FC bật (OFF→ON), dùng chung cho mọi phương pháp.
- `plot_fc_power_dist_eff.m` — vẽ histogram phân bố công suất FC (trái, %) + đường eta_system lý thuyết từ `fc_polcurve.m` (phải) + highlight vùng hiệu suất cao. Đã sửa lỗi `h.Values` read-only (đổi sang tự tính `histcounts`+`bar` thay vì sửa thuộc tính của đối tượng `Histogram`). Style gọn theo yêu cầu, màu: teal (cột) / cam cháy (đường) / xanh bạc hà (vùng highlight).
- `Code_danhgia_mophong_v4_FIXED.mlx` — **bản đang dùng hiện tại**, kế thừa từ `Code_danhgia_mophong_v2_FIXED.mlx` gốc + thêm "BƯỚC 5" tính đủ 4 chỉ số mới. Đọc `method_name`, `t_wall_total_s`, `dt_algo_s` (optional) từ workspace.
- `DP_new_FIXED_v4.mlx` — **KHÔNG dùng trong workflow hiện tại** (đã bị thay bằng cách tích hợp mọi thứ vào Code_danhgia thay vì vào DP script). Có thể bỏ qua/xoá nếu muốn dọn dẹp.
- `measure_comp_time_TestDP.m` — **KHÔNG dùng trong workflow hiện tại** (phương pháp A/B differencing, bị thay bằng tic/toc đơn giản). Giữ lại phòng khi cần đo chính xác hơn sau này.

## 5) QUY TRÌNH CHẠY CHUẨN (workflow hiện tại, đã đơn giản hóa)
1. Chạy `DP_new_FIXED_v3.mlx` (bản GỐC, không sửa) → có kết quả DP + in ra "Backward pass done in .. s".
2. Chạy `export_Pfc_simple.m` → tạo biến `simin`.
3. Chạy `TestDP_Simulink.slx` ở chế độ DP-replay (mặc định) → có `out`.
4. Trong Command Window: `method_name = 'DP (replay)'; t_wall_total_s = <số bước 1 in ra>; dt_algo_s = 0.1;`
5. Chạy `Code_danhgia_mophong_v4_FIXED.mlx` → ra đầy đủ báo cáo + 4 chỉ số mới + hình.
6. Bật lại subsystem `Rule-based` trong `TestDP_Simulink.slx` (tắt nhánh DP-replay).
7. `method_name = 'Rule-based'; tic; out = sim('TestDP_Simulink'); t_wall_total_s = toc;` (không cần đặt `dt_algo_s`).
8. Chạy lại `Code_danhgia_mophong_v4_FIXED.mlx`.
9. Với XGBoost/RF: tương tự — cần `out` cùng schema (từ replay qua Simulink hoặc tự đóng gói cùng field names), đặt `method_name`, `t_wall_total_s`, `dt_algo_s` phù hợp với bước quyết định thật của thuật toán đó rồi chạy lại cùng 1 script.

## 6) KẾT QUẢ ĐÃ CÓ (WLTC_60Benc, T=1800s) — cần verify lại nếu code/data đổi
| Chỉ số | DP | Rule-based | XGBoost |
|---|---|---|---|
| SOC end (Δ) | 59.67% (−0.33%) | 60.13% (+0.13%) | 59.54% (−0.46%) |
| eta_system TB | 59.74% | 60.56% | 57.97% |
| H2 raw (kg/100km) | 0.7684 | 0.9729 | 0.7714 |
| H2 EQ (kg/100km) | 0.7756 | 0.9702 | 0.7819 |
| FC on/off (số lần) | 132 | 12 | 54 |
| Total Comp. Burden | 12.8 s | 58.2 s | 253.1 s (NGHI VẤN — xem mục 7) |
| Burden rate (ms/s lái) | 7.12 | 32.35 | 140.6 (NGHI VẤN) |

**Nhận định chính**: XGBoost đạt fuel economy gần sát DP (chênh ~0.4-0.8% sau hiệu chỉnh SOC) — vượt trội hẳn Rule-based (kém DP ~25%). Nguyên nhân Rule-based tốn nhiên liệu hơn không phải do hiệu suất FC tức thời thấp hơn (thực ra eta_system trung bình của RB cao nhất trong 3), mà do RB cần FC phát ra nhiều điện hơn hẳn (4.52 kWh so với ~3.55 kWh của DP/XGB) — dư thừa năng lượng phải đi vòng qua pin (sạc rồi xả lại), gây tổn hao kép. FC on/off của XGB (54 lần) nằm giữa DP (132, dao động mạnh do tối ưu tham lam không phạt cycling) và Rule-based (12, rất mượt nhờ hysteresis cố ý) — một điểm cân bằng tốt giữa hiệu quả nhiên liệu và độ bền FC, đáng đưa vào phần bàn luận luận án.

Đã đối chiếu với bài báo Moghaddam et al. 2025 ("Predictive Health-Conscious EMS... Hybrid Multi-Stack FCHEV", Table IX: DP 370ms/step & 709s, PHC-EMS 70ms/step & 135s, ECMS 37ms/step & 71s trên chu kỳ INRETS 1925s, dt≈1s cho cả 3 phương pháp). Kết luận: DP của mình nhanh hơn DP của paper ~55 lần — khả năng do bài báo dùng multi-stack (nhiều biến điều khiển, độ phức tạp tăng theo cấp số nhân) trong khi mình chỉ 1 stack, cộng thêm cách cài đặt backward-pass đã vector hóa. Quan trọng: DP "không khả thi real-time" là do bản chất PHI NHÂN QUẢ (cần biết trước cả chu kỳ), KHÔNG phải vì tốc độ tính toán chậm — đúng ở cả 2 nghiên cứu, không mâu thuẫn dù tốc độ tuyệt đối khác nhau nhiều.

## 7) VẤN ĐỀ ĐANG MỞ / CẦN LÀM TIẾP
1. **Nghi vấn Computational Burden của XGBoost (253.1s, 140.6 ms/s)** — cao bất thường so với DP (7.12) và Rule-based (32.35), trong khi suy luận (inference) của XGBoost thường chỉ mất micro-giây/mẫu. Nghi ngờ: (a) `t_wall_total_s` đang gộp cả thời gian HUẤN LUYỆN mô hình (không nên tính vào burden của bộ điều khiển online), hoặc (b) đang gọi model từng bước qua cầu nối MATLAB↔Python (overhead marshaling mỗi lần gọi) thay vì dự đoán vector hóa 1 lần cho cả 18000 mẫu. **Cần hỏi lại người dùng cách đo `t_wall_total_s` cho XGB, rồi đo lại cho đúng.**
2. **Ngưỡng highlight hiệu suất không đồng nhất**: DP/Rule-based đang dùng `EtaHighlight=0.50` (ra 100% cả hai — không phân biệt được), XGB dùng `0.60` (ra 82.23%) — 3 số này KHÔNG so sánh trực tiếp được. Cần chạy lại `plot_fc_power_dist_eff` cho cả 3 phương pháp ở CÙNG một ngưỡng (khuyến nghị 0.60) trước khi đưa vào báo cáo/luận án.
3. Cân nhắc thêm một chiến lược "trung gian" (ECMS hoặc MPC ngắn hạn) để có đủ 3+ điểm dựng đường trade-off (giống Fig.9/Table IX của paper tham chiếu) — làm luận án mạnh hơn khi đối chiếu.
4. Sau khi khóa được bộ chỉ số đánh giá ổn định, quay lại mục tiêu gốc: dùng DP làm nhãn/benchmark để hoàn thiện huấn luyện XGBoost/Random Forest chính thức, đảm bảo chỉ dùng feature nhân quả (velocity/accel/P_demand/SOC hiện tại & quá khứ — KHÔNG dùng dữ liệu tương lai) để tránh leakage, như đã ghi chú trong `DP_new_FIXED_v3.mlx` STEP 8.
5. Dọn dẹp: `DP_new_FIXED_v4.mlx` và `measure_comp_time_TestDP.m` không còn dùng trong workflow hiện tại — có thể xóa nếu muốn gọn thư mục (không bắt buộc).
