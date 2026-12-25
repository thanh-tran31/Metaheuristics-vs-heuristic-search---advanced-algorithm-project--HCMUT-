# So sánh A*, Basic Theta* và ACO

## 1. Tổng quan

ACO dùng phiên bản của Thiên tại `origin/feat/aco@1d36106`. Các số đo ACO được chạy lại. A* và Theta* dùng các lượt đã lưu. TC06 và TC07 được bỏ do solver mới đã bỏ giới hạn bước; toàn bộ record hành lang vẫn thuộc tập Custom.

Cấu trúc OPEN của A* trong các lượt đã đo: Custom dùng `BinaryMinHeap`, MovingAI dùng `BinaryMinHeap`.

Đo trên 37 ca Custom (1840 lượt, gồm sweep) và 18550 record MovingAI (55650 lượt). Custom có 0 lần trả None; MovingAI có 55650 đường hợp lệ.

Mỗi ca dùng một start và một goal trên lưới nhị phân, cấm cắt góc. A* (octile, weight 1) và ACO đi 8 hướng. Basic Theta* nối các tâm ô nhìn thấy nhau. Đo trực tiếp solver gốc, giữ nguyên đường trả về; tổng độ dài Euclid tính sau khi kiểm định.

Custom dùng 5 lượt cho mỗi heuristic và 30 seed ghép cho ACO (12 kiến, 15 vòng, α=1, β=32, ρ=0,2, q=10, elite_weight=0). MovingAI dùng một lượt/thuật toán, ACO seed 0. Thời gian trung bình và tỷ lệ thành công tính trên mọi lượt; độ dài, best và SD mẫu chỉ dùng đường hợp lệ. Gap dùng tối ưu lưới G cho A*/ACO, tối ưu qua tâm ô V cho Theta* khi có oracle.

## 2. Mười ca tĩnh đại diện

### TC01 · Đường thẳng trên bản đồ mở

So đường qua tâm ô nhìn thấy nhau với đường tối ưu 8 hướng.

`v2-open-32:0` · 32×32 · (2, 2) → (29, 16) · cản 0.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC01-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 32.799 | 0.249 |
| Theta* | 5/5 | 30.414 | 1.306 |
| ACO | 30/30 | 32.952 | 48.379 |

![Đường thẳng trên bản đồ mở](figures/TC01-metrics.svg)

Theta* đạt 30.41 ô, bằng đoạn thẳng V. A* cần 32.80 ô vì hướng đi bị giới hạn. **Kết luận.** Trên bản đồ mở này, LOS giúp giảm độ dài.

### TC02 · Theta* bỏ lỡ đường nhìn trực tiếp

Kiểm tra liệu Theta* có chọn đoạn thẳng ngắn nhất khi đích nhìn thấy được.

`theta-direct-los-32:0` · 32×32 · (23, 17) → (21, 8) · cản 0.2%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC02-paths.svg)

![LOS trực tiếp, hai ô cản và waypoint của Theta*](figures/TC02-zoom.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Gap tới oracle (%) |
| --- | --- | --- | --- |
| A* | 5/5 | 10.414 | 0.000 |
| Theta* | 5/5 | 9.954 | 7.967 |
| ACO | 30/30 | 10.414 | 0.000 |

![Theta* bỏ lỡ đường nhìn trực tiếp](figures/TC02-metrics.svg)

Đoạn trực tiếp dài √85 = 9.220 ô; nét đứt tím nối hai đầu mút. Theta* đi qua (24,13), tránh hai ô cản (23,14) và (22,16), dài 9.954 ô. **Kết luận.** Đường trả về hợp lệ nhưng dài hơn đoạn trực tiếp 7.97%.

### TC03 · Khoảng cách đến tối ưu any-angle

Đo sai khác với đường tối ưu trên đồ thị các tâm ô nhìn thấy nhau.

`v2-theta-gap-32:0` · 32×32 · (20, 27) → (23, 15) · cản 21.6%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC03-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Gap tới oracle (%) |
| --- | --- | --- | --- |
| A* | 5/5 | 13.243 | 0.000 |
| Theta* | 5/5 | 12.621 | 1.454 |
| ACO | 30/30 | 13.538 | 2.233 |

![Khoảng cách đến tối ưu any-angle](figures/TC03-metrics.svg)

Đường tím đứt là nghiệm oracle dài 12.440 ô. Theta* dài 12.621 ô, chênh 1.45%. **Kết luận.** Basic Theta* có thể bỏ lỡ đường tối ưu qua tâm ô.

### TC04 · Hành lang hẹp

Kiểm tra liệu nối các waypoint có làm ngắn đường trong hành lang.

`v2-corridor-32:0` · 32×32 · (2, 2) → (29, 26) · cản 79.1%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC04-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 213.000 | 0.349 |
| Theta* | 5/5 | 213.000 | 1.255 |
| ACO | 30/30 | 213.000 | 136.249 |

![Hành lang hẹp](figures/TC04-metrics.svg)

A* và Theta* cùng đi 213.0 ô. Các đoạn nối dài nằm dọc hành lang nên tiết kiệm waypoint mà không tiết kiệm quãng đường. **Kết luận.** Lợi thế độ dài của Theta* phụ thuộc hình học.

### TC05 · Thời gian tìm đường giữa các vách chắn

So thời gian của hai heuristic khi đường đi phải tránh nhiều vách chắn.

`v2-barriers-32:0` · 32×32 · (1, 16) → (30, 16) · cản 11.3%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC05-paths.svg)

| Cấu hình | Hợp lệ/lượt | Thời gian TB (ms) | Độ dài TB (ô) |
| --- | --- | --- | --- |
| A* | 5/5 | 2.849 | 108.698 |
| Theta* | 5/5 | 5.921 | 102.935 |
| ACO | 30/30 | 519.766 | 223.176 |

![Thời gian tìm đường giữa các vách chắn](figures/TC05-metrics.svg)

A* mất 2.85 ms mỗi lượt; Theta* mất 5.92 ms. Theta* đạt đường ngắn hơn trên map này. **Kết luận.** Phép đo toàn bộ solve cho thấy đánh đổi thời gian và độ dài; chi phí riêng của LOS chưa được đo.

### TC08 · Tăng số vòng lặp trên Clutter

Giữ nguyên 30 seed, so sánh 15 và 50 vòng cho mỗi lần solve.

`v2-clutter-64:0` · 64×64 · (60, 61) → (16, 10) · cản 21.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC08-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | SD độ dài (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 79.184 | 0.000 | 0.032 |
| Theta* | 5/5 | 74.840 | 0.000 | 0.041 |
| ACO | 30/30 | 112.489 | 4.372 | 5.983 |
| ACO rounds50 | 30/30 | 107.548 | 3.045 | 19.944 |

![Tăng số vòng lặp trên Clutter](figures/TC08-metrics.svg)

Khi tăng lên 50 vòng, độ dài trung bình đổi từ 112.49 thành 107.55 ô. Tổng chi phí tăng từ 5.98 lên 19.94 giây. **Kết luận.** Hai cấu hình dùng cùng 30 seed.

### TC09 · Nhánh rẽ và đường vòng

Đo độ dài và tỷ lệ thành công trên đường có nhánh rẽ.

`v2-branching-64:0` · 64×64 · (2, 32) → (61, 32) · cản 85.6%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC09-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 67.000 | 0.399 |
| Theta* | 5/5 | 67.000 | 1.017 |
| ACO | 30/30 | 67.000 | 81.564 |

![Nhánh rẽ và đường vòng](figures/TC09-metrics.svg)

Trên record có nhánh rẽ, ACO đạt 30/30 nghiệm, dài trung bình 67.00 ô. **Kết luận.** Độ dài tối ưu trên lưới là 67.00 ô.

### TC10 · Chọn nghiệm tốt nhất trong 30 seed

So nghiệm ACO tốt nhất với trung bình 30 seed và hai heuristic.

`theta-direct-los-32:0` · 32×32 · (23, 17) → (21, 8) · cản 0.2%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC10-paths.svg)

| Cấu hình | Hợp lệ/lượt | Tốt nhất (ô) | Độ dài TB (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 10.414 | 10.414 | 0.001 |
| Theta* | 5/5 | 9.954 | 9.954 | 0.001 |
| ACO | 30/30 | 10.414 | 10.414 | 0.523 |

![Chọn nghiệm tốt nhất trong 30 seed](figures/TC10-metrics.svg)

Qua 30 seed, ACO trung bình 10.414 ô, tốt nhất 10.414 ô. Mốc so sánh là G = 10.414 ô và Theta* (9.954 ô). **Kết luận.** Chi phí để chọn nghiệm đó là 0.52 giây cho toàn bộ 30 seed.

### TC11 · Ảnh hưởng của số kiến

Giữ nguyên 15 vòng, so 12, 24 và 48 kiến.

`v2-clutter-32:0` · 32×32 · (20, 5) → (2, 25) · cản 23.3%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC11-paths.svg)

| Cấu hình | Hợp lệ/lượt | Tốt nhất (ô) | Độ dài TB (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 31.556 | 31.556 | 0.003 |
| Theta* | 5/5 | 30.043 | 30.043 | 0.004 |
| ACO | 30/30 | 31.556 | 32.821 | 1.259 |
| ACO ants24 | 30/30 | 31.556 | 32.668 | 2.463 |
| ACO ants48 | 30/30 | 31.556 | 32.543 | 4.620 |

![Ảnh hưởng của số kiến](figures/TC11-metrics.svg)

Độ dài trung bình đổi từ 32.82 thành 32.54 ô khi tăng từ 12 lên 48 kiến. Tổng thời gian tăng từ 1.26 lên 4.62 giây. **Kết luận.** Best-of-30 ở 24 và 48 kiến lần lượt là 31.56 và 31.56 ô; nhiều kiến hơn không bảo đảm best tốt hơn.

### TC12 · Kích thước và mật độ vật cản

So hai cỡ lưới và ba mức mật độ trên hai layout mỗi tổ hợp.

`density-64-1-30:0` · 64×64 · (0, 0) → (63, 63) · cản 30.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC12-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 111.355 | 4.307 |
| Theta* | 5/5 | 107.344 | 5.742 |
| ACO | 30/30 | 181.074 | 634.008 |

![Kích thước và mật độ vật cản](figures/TC12-metrics.svg)

Ở layout minh họa, ACO giải được 30/30 lượt. Biểu đồ gộp hai layout cho mỗi cỡ và mật độ, với tập vật cản lồng nhau từ 10% lên 30%. **Kết luận.** Khi mật độ thay đổi, độ dài đường khả thi cũng đổi; hai layout mỗi nhóm chưa đủ để suy ra một quy luật chung.

## 3. Toàn bộ Custom

Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.

| Nhóm / solver | Ca ghép/tổng | Hợp lệ/lượt | TB ô | TB ms | So A* (%) |
| --- | --- | --- | --- | --- | --- |
| Custom · A* | 37/37 | 185/185 | 125.105 | 2.186 | 0.000 |
| Custom · Theta* | 37/37 | 185/185 | 122.309 | 4.942 | -3.322 |
| Custom · ACO | 37/37 | 1110/1110 | 206.407 | 328.625 | 32.837 |

![So sánh Custom](figures/overall_custom_algorithms.svg)

ACO có nghiệm trên 37/37 ca ghép. Tỷ lệ thành công mặc định 100.00%.

## 4. Full MovingAI

Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.

| Nhóm / solver | Ca ghép/tổng | Hợp lệ/lượt | TB ô | TB ms | So A* (%) |
| --- | --- | --- | --- | --- | --- |
| random · A* | 10225/10225 | 10225/10225 | 19.535 | 0.316 | 0.000 |
| random · Theta* | 10225/10225 | 10225/10225 | 18.706 | 0.551 | -4.093 |
| random · ACO | 10225/10225 | 10225/10225 | 20.686 | 27.833 | 5.237 |
| maze · A* | 8325/8325 | 8325/8325 | 49.986 | 0.825 | 0.000 |
| maze · Theta* | 8325/8325 | 8325/8325 | 48.459 | 1.446 | -3.030 |
| maze · ACO | 8325/8325 | 8325/8325 | 70.781 | 196.892 | 32.323 |

![So sánh MovingAI](figures/overall_movingai_algorithms.svg)

Cả ba giải đủ Random và Maze. A* nhanh nhất trung bình ở cả hai họ; Theta* cho đường ngắn nhất trung bình.

## 5. Heuristic và metaheuristic

![Hai heuristic và một metaheuristic trên cùng các record](figures/heuristic_vs_metaheuristic.svg)

| Phương pháp | Bằng chứng | Đánh đổi |
| --- | --- | --- |
| A* · heuristic | Đạt G; TC04 cùng độ dài với Theta*. | Nhanh trên Random và Maze; chỉ dùng cạnh lưới. |
| Basic Theta* · heuristic | TC01 đạt đoạn thẳng; TC02–03 còn gap so với V. | Đường ngắn hơn trung bình trên MovingAI; thời gian trung bình lớn hơn A*. |
| ACO · metaheuristic | TC08 đo hiệu ứng tăng số vòng trên cùng 30 seed. | Phụ thuộc seed và ngân sách. TC10 cho thấy chi phí của việc chọn nghiệm tốt nhất. |

Hai heuristic cho kết quả xác định trên cùng ca. Phân tán độ dài của ACO trong TC08 và chênh lệch giữa best và mean trong TC10 phản ánh biến động giữa seed. Chi phí chọn nghiệm là tổng thời gian của mọi seed.

## 6. Kết luận

Trên các phép đo này, A* phù hợp khi cần tối ưu lưới và thời gian thấp. Theta* tận dụng LOS để giảm quãng đường, với chi phí thời gian và khả năng bỏ lỡ đường tốt hơn. TC08 và TC11 đo mức thay đổi độ dài khi tăng số vòng và số kiến; kết quả không cho thấy lợi thế độ dài so với hai heuristic trên hai bản đồ MovingAI.

## 7. Giới hạn

ACO dùng cùng đồ thị với A* tối ưu nên không thể ngắn hơn G. Basic Theta* không bảo đảm tối ưu any-angle; V chỉ được chứng nhận ở một số ca và chỉ cho waypoint tại tâm ô. Custom được chọn có chủ đích. MovingAI có hai raster 32×32, ACO chỉ một seed/record. Thời gian phụ thuộc máy và thứ tự đo. Bài toán chỉ có một cặp đầu cuối.

[Hướng dẫn và nguồn dữ liệu](../README.md) · [Bảng tổng hợp](comparison.csv)

## TC13 · Tìm đường trong môi trường động

Đổi vật cản hoặc đích giữa các lần lập kế hoạch. Các bảng TC13 so sánh cả Adaptive ACO.

[Kết quả trên Random và Maze](dynamic/representative/benchmark_report.md)
