# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Mình dự đoán sai số hiệu chuẩn hoặc lắp đặt giữa LiDAR và camera, vì robot đứng yên nên độ trễ thời gian không gây ra độ lệch này. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Mình dự đoán timestamp của hai cảm biến không khớp hoặc có độ trễ xử lý; khi robot di chuyển, mỗi cảm biến ghi nhận vật tại một pose khác nhau. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Mình dự đoán lệch tịnh tiến tạo sai số pixel lớn hơn ở vật gần và giảm khi vật ở xa; lệch xoay tạo độ lệch pixel gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Mình dự đoán lệch do thời gian tăng theo vận tốc: robot chạy nhanh hơn thì trong cùng khoảng trễ sẽ đi xa hơn và điểm lệch nhiều hơn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Mình dự đoán S3 (quay 90°/s), vì chuyển động quay tạo thay đổi hướng rõ theo thời gian nên độ trễ dễ nhận ra. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Mình dự đoán encoder đáng tin nhất trong ba lựa chọn: giữ nguyên GNSS không cập nhật vị trí, còn tích phân IMU có thể tích luỹ sai số theo thời gian. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,012 | 2 khoảng: 6,340 s (66,60 ms), 9,240 s (66,78 ms) | — |
| LiDAR | 9,999 | Không có | 85,69 |
| odom | 100,000 | Không có | 9,85 |
| GNSS | 10,000 | 11,950 s (3,100 s) | 2052,03 |

Sai số vị trí sau 30 s mất GNSS (m): IMU **21,147**, encoder **0,611**, giữ mẫu GNSS cuối **45,000**.

Vì sao sai số vị trí của IMU tăng theo t²: bias gia tốc được tích phân một lần thành sai số vận tốc tỷ lệ với thời gian, rồi tích phân lần hai thành sai số vị trí xấp xỉ `½·bias·t²`.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch trung bình khoảng 22,42 px theo phương ngang | Sai số extrinsic LiDAR–camera gồm xoay và tịnh tiến ngang | So `du` ở các cọc gần/xa và fit `du = a + b/Z`; thành phần gần hằng cho thấy xoay, thành phần theo `1/Z` cho thấy tịnh tiến | θ = 1,445°, d = 2,239 cm; RMS trước/sau hiệu chỉnh: 22,466 / 0,055 px | Ước lượng lại yaw và vị trí ngang của LiDAR | `starter/extrinsics.py`, ghi extrinsic hiệu chỉnh vào `results/calib_corrected.json` |
| Khi chạy: sai lệch tương đương khoảng 0,114 m ở 1,5 m/s với τ=75 ms | Timestamp LiDAR trễ so với thời điểm quét thật | So dịch ở S1/S2 và đường cost theo τ ở S0–S3; tốc độ S1 gần gấp đôi S2 nên dịch cũng gần gấp đôi | τ = 75 ms; ở τ=0, dịch S1/S2 = 0,113 / 0,057 m; RMS pixel S3 giảm 123,711 → 1,086 khi dùng τ ước lượng | Đồng bộ timestamp và đưa điểm về pose đúng thời điểm đo | Driver timestamp LiDAR và bước nội suy/deskew trong pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Phép chiếu chỉ ràng buộc tích/chuỗi biến đổi tương đối giữa camera và LiDAR, tức ᶜT_L = (ᴮT_C)⁻¹ᴮT_L. Nhiều cặp ᴮT_C và ᴮT_L có thể tạo cùng ᶜT_L, nên không thể quy lỗi riêng cho một cảm biến nếu không có mốc độc lập trong {B} hoặc {W}.
2. Ở S0 robot đứng yên nên thay đổi τ hầu như không đổi pose giữa hai cảm biến; đường cost gần phẳng (RMS khoảng 0,89–1,02 px). S2 chạy chậm nên tín hiệu theo τ yếu và đáy thoải (RMS khoảng 0,91–1,39 px). S3 quay nhanh làm sai thời điểm đổi hướng chiếu rõ rệt, nên cost có đáy nhọn (RMS giảm từ khoảng 207 px ở τ=−50 ms xuống khoảng 1,09 px gần τ=75 ms). S1 cũng có đáy rõ; các số là từ `curves.S0`–`curves.S3` và `rms_px_by_segment_tau_est`.
3. Log đứng yên cho phép hiệu chỉnh hình học tương đối (xoay/tịnh tiến extrinsic), nhưng không nhận dạng được τ vì pose không đổi theo thời gian. Hiệu chuẩn lại nên có cọc/vật tĩnh nhìn thấy ở nhiều khoảng cách, đoạn chạy thẳng ở ít nhất hai vận tốc và đoạn quay tại chỗ; dùng chuyển động quay để tăng khả năng nhận dạng thời gian.
4. τ theo calib ban đầu là **55,5 ms**; chênh lệch ban đầu trừ đã sửa là **−19,5 ms** (τ sau hiệu chỉnh là 75 ms). Calib sai làm phép ghép hình học theo thời gian bị nhiễu và làm cực tiểu cost dịch đi; sau khi hiệu chỉnh extrinsic, ước lượng τ tăng khoảng 19,5 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Ví dụ pixel (720, 400) không chuẩn hoá thành (0,1; 0,05) | Đổi nhầm cx/cy giữa hàng x và y trong K | Dùng `cx=K[0,2]`, `cy=K[1,2]` |
| B2 `frames.chain` | `chain(A,B)` không bằng `A @ B` | Nhân theo thứ tự đảo, áp dụng phép bên trái trước | Tích luỹ `out = out @ T`; phép bên phải được áp dụng trước lên điểm |
| B3 `frames.R_B_from_C` | Điểm (1; 0,5; 10) trong camera không thành (10; −1; −0,5) trong body | Sai dấu ở trục y_B | Dùng hàng ma trận tương ứng x_B=z_C, y_B=−x_C, z_B=−y_C |
| B4 `timing.camera_time` | Ghép camera lệch thêm 30 ms | Dùng `t_recv` thay vì thời điểm giữa phơi sáng `t_meas` | Trả về `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng:** ở S0 độ trễ không gây lệch; lệch ban đầu có RMS 22,466 px và giảm còn 0,055 px sau hiệu chỉnh extrinsic.
2. **Đúng:** sau hiệu chỉnh, cost khớp chuyển động đạt τ=75 ms; độ dời khi giả sử τ=0 là 0,113 m ở S1 và 0,057 m ở S2, cùng chiều với chuyển động.
3. **Đúng:** Δu giảm từ 25,13 px ở cọc Z=5,67 m xuống khoảng 21,26 px ở Z≈29,61 m; fit cho thành phần xoay θ≈1,445° và tịnh tiến d≈2,24 cm.
4. **Đúng:** ở τ=0, dịch S1/S2 là 0,113/0,057 m, tỷ số 1,98; tốc độ trung bình tương ứng 1,524/0,805 m/s.
5. **Đúng:** S3 cho đáy cost rõ nhất; tại τ ước lượng, RMS S3 khoảng 1,086 px, trong khi đường cost S0 gần phẳng.
6. **Đúng:** sau 30 s mất GNSS, encoder sai 0,611 m, IMU sai 21,147 m, còn giữ vị trí GNSS cuối sai 45 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: **0,1396 / 0,0167 m** (`results/cp5_deskew.json`, trung vị trên 32 scan S3).

Deskew bù méo do robot chuyển động trong cùng một vòng quét bằng cách đưa từng điểm về pose tại đầu scan; ở đây RMS tường giảm khoảng 88%. Nó không sửa sai extrinsic, sai timestamp toàn cục, sai số odometry hoặc chuyển động của vật thể; cũng không thể thay thế dữ liệu quét/chuyển động ngoài khoảng thời gian scan.

## 8. Giới hạn

Log là mô phỏng với cọc/tường tĩnh, nhãn LiDAR đã phân đoạn sẵn và odometry được coi là pose chuẩn (chỉ có nhiễu nhỏ). Robot thật có vật chuyển động, che khuất và phản xạ phức tạp, nhiễu/độ trôi odometry, rung và biến thiên trễ theo tải. Vì vậy các số θ, d, τ ở đây minh hoạ cách chẩn đoán; trên robot thật cần kiểm chứng bằng mốc độc lập, đồng hồ/timestamp phần cứng và nhiều lượt chạy.
