# Báo cáo Day 25 · Planning & Control · Nhánh AV

- Họ tên: Nguyễn Đình Trường
- MSSV: 2A202603837
- Repo: `https://github.com/ngdinhtruong28/K5-L3-Track4-DAY25-NguyenDinhTruong-2A202603837-AV.git`

## 0. Dự đoán và kết quả

| TN | Dự đoán | Kết quả | Đánh giá |
|---|---|---|---|
| C | Cả 3 bãi có thể tìm đường; tăng margin an toàn hơn nhưng dễ làm A* hết đường; bo góc giúp bám đường nhưng làm đường dài hơn. | Cả 3 lượt đều tới đích, không va chạm; độ dài 33,46–40,93 m. | Đúng về xu hướng; tuy nhiên các đường đều vượt giới hạn curvature 0,40 1/m. |
| A | Pure Pursuit hỏng trước Stanley ở 30 m/s, trễ 0,3 s vì xe đi thêm khoảng 9 m trong thời gian trễ. | Ở 30 m/s, cả hai đều hỏng tại trễ 0,3 s; Stanley hỏng thêm từ 23 m/s, trễ 0,2 s. | Đúng một phần; Stanley không luôn tốt hơn khi trễ lớn. |
| B | Tham số tối ưu ở trễ 0,1 s kém hơn ở 0,2 s vì lệnh lái đến muộn, làm tăng CTE và dao động. | Ở trễ 0,0–0,2 s, controller hoàn thành 4/4; trễ 0,3 s không hoàn thành. | Đúng về cơ chế và xu hướng ở trễ lớn. |

## 1. Động học và đỗ xe (TN C)

Với `L = 2,8 m` và `δ_max = 0,55 rad`:

```text
R = L / tan(δ_max) = 2,8 / tan(0,55) ≈ 4,65 m
κ_max = 1/R ≈ 0,215 1/m
```

Bán kính fillet mặc định là 3 m, tương ứng curvature khoảng `0,333 1/m`, nhỏ hơn giới hạn quay lý thuyết của xe nhưng vẫn cần kiểm tra footprint thực tế.

| Seed | Hợp lệ | Không va chạm | Tới đích | Độ cong lớn nhất (1/m) | Độ dài (m) | CTE max (m) |
|---:|---:|---:|---:|---:|---:|---:|
| 1894480345373571219 | Có | Có | Có | 0,582289 | 33,4576 | 0,351867 |
| 15862758548726571911 | Có | Có | Có | 0,595926 | 37,3852 | 0,346955 |
| 17864546425355582481 | Có | Có | Có | 0,591814 | 40,9324 | 0,344597 |

Cả 3 bãi đều đạt `valid`, `reached` và không collision. Tuy nhiên `curvature_ok = 0` vì độ cong lớn nhất khoảng `0,582–0,596 1/m`, cao hơn ngưỡng `0,40 1/m`; đây là giới hạn của đường lưới sau khi bo góc và cần nêu rõ trong kết luận.

## 2. Trễ actuator (TN A)

Trong thời gian trễ, quãng đường xe đi thêm là `vτ`. Ví dụ ở `v = 30 m/s`, `τ = 0,3 s`:

```text
vτ = 30 × 0,3 = 9 m
```

Pure Pursuit dùng look-ahead `l_d = max(4, 0,5v)`, nên ở 30 m/s là `15 m`. Khi xe đi thêm 9 m trước khi lệnh mới có hiệu lực, khoảng nhìn còn lại bị giảm đáng kể. Stanley dùng sai số ngang tại cầu trước và sai số hướng, nhưng với trễ lớn nó cũng có thể hiệu chỉnh quá muộn và gây dao động.

Độ êm được so bằng `jerk_max_settled`, không dùng `jerk_max`, vì các bước đầu của hàng đợi trễ tạo ra một bước nhảy lệnh khởi động nhân tạo.

Kết quả nổi bật từ `delay_sweep.csv`:

- Pure Pursuit hoàn thành ở 15 và 23 m/s đến trễ 0,2 s; ở 30 m/s cũng hoàn thành đến 0,2 s nhưng hỏng ở 0,3 s.
- Stanley hoàn thành ở 15 m/s đến trễ 0,2 s; ở 23 và 30 m/s hỏng từ trễ 0,2 s.
- Ở 30 m/s, trễ 0,3 s, Pure Pursuit có `CTE rms ≈ 0,505 m`, còn Stanley hỏng sớm hơn với `CTE rms ≈ 0,364 m` nhưng không hoàn thành. Vì vậy CTE riêng lẻ không đủ để kết luận; cần xét cả `completed`, `cte_max`, `lat_acc_max` và điều kiện tốc độ/trễ.

## 3. Controller cao tốc (TN B)

Tuning được thực hiện trên seed tuning ở trễ `0,1 s`, không dùng seed eval để chọn tham số. Tham số được chọn là:

```text
k_lat = 2,5
k_soft = 1,0
```

Ở trễ 0, seed eval:

| Metric | Kết quả trung vị | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0,2477 | ≤ 0,30 | Có |
| `jerk_max_settled` (m/s³) | 6,0946 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1,0136 | ≤ 3,0 | Có |
| Thời gian hoàn thành (s) | 51,75 | — | — |

Giá trị gốc tại trễ 0: `cte_rms = 0.2477 m` (làm tròn `0.248 m`), `jerk_max_settled = 6.0946 m/s^3` (làm tròn `6.095 m/s^3`), `lat_acc_max = 1.0136 m/s^2` (làm tròn `1.014 m/s^2`); cả ba đều đạt ngưỡng.

Ở trễ 0,1 và 0,2 s, controller vẫn hoàn thành cả 4/4 seed và các metric còn trong vùng ổn định. Ở trễ 0,3 s, các lượt eval không hoàn thành và bị `off_road`. Cơ chế là xe tiếp tục di chuyển trong khoảng `vτ` trước khi góc lái mới có hiệu lực; khi sai số ngang đã lớn, lệnh hiệu chỉnh bị áp dụng muộn, làm tăng mạnh jerk và gia tốc ngang.

## 4. Giới hạn

1. Đây là mô phỏng AV-SIM, không bao gồm đầy đủ nhiễu cảm biến, động lực học lốp, giới hạn actuator và điều kiện mặt đường thực tế.
2. TN A dùng một seed đường cố định, nên không đại diện cho mọi hình học đường và mọi phân bố nhiễu.
3. Kết quả phụ thuộc vào các seed và bộ tham số rời rạc đã cho; controller đạt tốt ở trễ 0–0,2 s nhưng chưa bền vững ở 0,3 s.

Diffusion planner có thể sinh quỹ đạo tốt hơn từ dữ liệu, nhưng vẫn cần controller để biến quỹ đạo thành lệnh lái/tốc độ và xử lý trễ actuator. Vì vậy việc thay planner không làm mất ảnh hưởng của trễ trong TN A; kết quả vẫn phụ thuộc vào khả năng bám quỹ đạo của controller.

## 5. Bonus

Đã triển khai và chạy test cho `mpc_step` và `safety_filter`.

### MPC

MPC không bù trễ hoàn thành tốt ở trễ 0 và 0,1 s, nhưng bị `off_road` từ trễ 0,2 s trong cả ba tốc độ. Ví dụ ở 23 m/s, MPC có `CTE rms = 0,013 m`, `jerk_max_settled = 7,9 m/s³` ở trễ 0; ở trễ 0,2 s bị `off_road`, `CTE rms = 0,341 m` và jerk khoảng `241,4 m/s³`.

Khi bật bù trễ, MPC hoàn thành các lượt được báo cáo ở tốc độ 15, 23 và 30 m/s trong các mức trễ 0,1–0,3 s. Ở 30 m/s, CTE lần lượt khoảng `0,020`, `0,025`, `0,030 m` tại trễ 0,1, 0,2, 0,3 s; `jerk_max_settled` lần lượt khoảng `8,4`, `9,9`, `10,9 m/s³`. Bù trễ giúp MPC dự đoán trạng thái tương lai trước khi tối ưu nên ổn định hơn đáng kể.

### Safety filter

Safety filter giới hạn góc lái theo điều kiện:

```text
v² tan(δ) / L ≤ a_lat_max
```

và giảm tốc khi TTC nhỏ hơn `ttc_min`. Kết quả controller có safety filter:

| Trễ (s) | Hoàn thành | CTE rms trung vị (m) | Jerk settled (m/s³) | Gia tốc ngang (m/s²) |
|---:|---:|---:|---:|---:|
| 0,0 | 4/4 | 0,255 | 43,5 | 1,02 |
| 0,1 | 4/4 | 0,254 | 8,4 | 1,03 |
| 0,2 | 4/4 | 0,257 | 54,0 | 3,00 |
| 0,3 | 4/4 | 0,328 | 29,2 | 3,33 |

Filter giúp xe hoàn thành cả 4/4 seed ở trễ 0,3 s, trong khi controller gốc chỉ hoàn thành 0/4. Đổi lại, filter không thể loại bỏ hoàn toàn jerk do hàng đợi trễ và ở trễ 0,3 s CTE/gia tốc ngang vẫn vượt ngưỡng chất lượng chuẩn. Vì vậy safety filter cải thiện tính an toàn và khả năng hoàn thành, nhưng không thay thế được controller có bù trễ.

