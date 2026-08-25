# NA-ECMS — Ghép khối Simulink & deploy MotoHawk (Phase E)

Bộ điều khiển NA-ECMS gồm **3 khối MATLAB Function** thay cho actor RL. Chạy được
nguyên trạng trên Simulink 2026a, và chuyển thẳng sang R2017a để codegen lên
MotoHawk ECM-5554 (MPC5554, 64 KB RAM, 2 MB Flash).

## File cần có (cùng thư mục model)
| File | Vai trò |
|---|---|
| `fcn_SLMP_Predictor_pretrained.m` | dự báo tốc độ (đã có) — cấp `vpred5` |
| `fcn_naecms_costate.m` | **khối chậm 1 s**: cửa sổ → NN → ŝ + phản hồi SOC |
| `fcn_naecms_ecms.m` | **khối nhanh 0.1 s**: argmin Hamiltonian → P_fc |
| `slmp_matrix_init.mat` | ma trận SLMP (1.76 kB) |
| `naecms_nn_deploy.mat` | trọng số NN 10-8-1 + chuẩn hoá (1.5 kB) |
| `ecms_tables.mat` | lưới P_fc/Pnet/mH2 + Voc(soc) + giới hạn 16A (4.8 kB) |

## Sơ đồ tín hiệu
```
 v ──┬─────────────────────────────► [SLMP_pretrained] ─ vpred5(=v_pred_future(5)) ─┐
     │                                     (Ts = 1 s)                                │
 a ──┼───────────────────────────────────────────────────────────────────────────┐ │
     │                                                                            ▼ ▼
 Pdem_kW ───────────────────────────────────────────────────►[fcn_naecms_costate]──► s_eff
 SOC ──────────────────────────────────────────────────────►      (Ts = 1 s)         │
                                                                                      │ (ZOH giữ)
 SOC ────────────────────────┐                                                        ▼
 Pdem_W ─────────────────────┼──────────────────────────────►[fcn_naecms_ecms]──► P_fc_gross_kW ─► PLANT
 s_eff ──────────────────────┘                                   (Ts = 0.1 s)
```

### Cổng vào/ra
- **costate** (1 s): `v[m/s], a[m/s²], Pdem_kW[kW], vpred5[m/s], SOC[-]` → `s_eff[-]`
- **ecms** (0.1 s): `SOC[-], Pdem_W[W], s_eff[-]` → `P_fc_gross_kW[kW]`

> `Pdem_kW` và `Pdem_W` cùng một tín hiệu công suất yêu cầu tại bus, chỉ khác đơn vị
> (chia/nhân 1000 bằng khối Gain). `P_fc_gross_kW` là lệnh **GROSS stack power** — nối
> đúng vào cổng lệnh FC hiện tại của plant (thay cho ngõ ra actor RL cũ).

## Sample time — BẮT BUỘC đặt thủ công
| Khối | Sample time | Lý do |
|---|---|---|
| SLMP_pretrained | **1.0** | sai → vpred5 ngoại suy quá đà |
| naecms_costate | **1.0** | cửa sổ đặc trưng đồng bộ SLMP |
| naecms_ecms | **0.1** | luật điều khiển real-time |

s_eff từ khối 1 s tự giữ (ZOH) sang khối 0.1 s — không cần khối Rate Transition,
nhưng nếu Simulink báo rate mismatch thì chèn **Rate Transition** (giữ mặc định).

## Kiểm chứng trước khi ghép (chạy trong MATLAB)
```matlab
>> test_naecms_blocks
```
Kỳ vọng: `PASS` với `max|s_eff-Python|≈0`, `max|P_fc-Python|≈0`, và tham chiếu
WLTC3 `soc_end=0.583, H2/100=0.783`. Nếu PASS → khối đúng, ghép Simulink an toàn.

## Ngân sách bộ nhớ (ECU)
| Mục | RAM | Flash |
|---|---|---|
| Buffer cửa sổ (3×300 double) | ~7.2 kB | — |
| NN + bảng ECMS + SLMP (const) | — | ~8 kB |
| **Tổng** | **< 8 kB / 64 kB** | **< 8 kB / 2 MB** |

WCET/bước: NN là 10→8→1 (≈170 MAC) + tìm min trên 130 điểm — nhẹ hơn actor RL
(0.34 ms/bước đã đo), thừa margin cho khung foreground 5 ms.

## Chuyển sang R2017a (deploy MotoHawk)
1. Copy nguyên 3 khối `.m` + 3 `.mat` sang project R2017a. Cú pháp đã tương thích
   R2017a (`coder.load`/`coder.const`/`coder.target`, không dùng hàm mới).
2. Nếu cấu hình codegen là **single precision**: đổi `double(...)` → `single(...)`
   khi nạp `.mat` trong hai khối (giữ nguyên logic). Sai số single ~1e-6, không đáng kể.
3. `coder.load` đặt các `.mat` vào **Flash** (hằng số) — đã dùng đúng mẫu như khối SLMP.
4. Buffer `persistent` (bv/bP/bvp) là **static RAM**, khởi tạo 0 ở lần gọi đầu.
5. Build MotoHawk → nạp ECU → HIL (dSPACE MicroLabBox 1202 qua CAN).

## Bước tiếp theo
- Ghép 3 khối, chạy WLTC3 trên Simulink 2026a → so `soc_end/H2` với `0.583/0.783`.
- Sang R2017a, lặp lại, rồi HIL. Sau đó **Phase F**: bảng so sánh DP/PMP/NA-ECMS/
  A-ECMS/const-s/PMP-DCR/Rule-based/RL cho bài báo.
