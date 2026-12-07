# So sánh A*, Basic Theta* và ACO

## 1. Tổng quan

Đo trên 37 ca Custom (2020 lượt, gồm sweep) và 18550 record MovingAI (55650 lượt). Custom có 93 lần trả None; MovingAI có 55650 đường hợp lệ.

Mỗi ca dùng một start và một goal trên lưới nhị phân, cấm cắt góc. A* (octile, weight 1) và ACO đi 8 hướng. Basic Theta* nối các tâm ô nhìn thấy nhau. Đo trực tiếp solver gốc, giữ nguyên đường trả về; tổng độ dài Euclid tính sau khi kiểm định.

Custom dùng 5 lượt cho mỗi heuristic và 30 seed ghép cho ACO (12 kiến, 15 vòng, budget 512, α=1, β=2, ρ=0, q=10). MovingAI dùng một lượt/thuật toán, ACO seed 0. Thời gian trung bình và tỷ lệ thành công tính trên mọi lượt; độ dài, best và SD mẫu chỉ dùng đường hợp lệ. Gap dùng tối ưu lưới G cho A*/ACO, tối ưu qua tâm ô V cho Theta* khi có oracle.

## 2. Mười hai ca đại diện

### TC01 · Đường thẳng trên bản đồ mở

So đường qua tâm ô nhìn thấy nhau với đường tối ưu 8 hướng.

`v2-open-32:0` · 32×32 · (2, 2) → (29, 16) · cản 0.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC01-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 32.799 | 0.178 |
| Theta* | 5/5 | 30.414 | 0.882 |
| ACO | 30/30 | 69.227 | 242.174 |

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
| ACO | 30/30 | 11.951 | 14.758 |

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
| ACO | 30/30 | 18.901 | 42.732 |

![Khoảng cách đến tối ưu any-angle](figures/TC03-metrics.svg)

Đường tím đứt là nghiệm oracle dài 12.440 ô. Theta* dài 12.621 ô, chênh 1.45%. **Kết luận.** Basic Theta* có thể bỏ lỡ đường tối ưu qua tâm ô.

### TC04 · Hành lang hẹp

Kiểm tra liệu nối các waypoint có làm ngắn đường trong hành lang.

`v2-corridor-32:0` · 32×32 · (2, 2) → (29, 26) · cản 79.1%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC04-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 213.000 | 0.315 |
| Theta* | 5/5 | 213.000 | 0.695 |
| ACO | 30/30 | 213.000 | 112.179 |

![Hành lang hẹp](figures/TC04-metrics.svg)

A* và Theta* cùng đi 213.0 ô. Các đoạn nối dài nằm dọc hành lang nên tiết kiệm waypoint mà không tiết kiệm quãng đường. **Kết luận.** Lợi thế độ dài của Theta* phụ thuộc hình học.

### TC05 · Thời gian tìm đường giữa các vách chắn

So thời gian của hai heuristic khi đường đi phải tránh nhiều vách chắn.

`v2-barriers-32:0` · 32×32 · (1, 16) → (30, 16) · cản 11.3%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC05-paths.svg)

| Cấu hình | Hợp lệ/lượt | Thời gian TB (ms) | Độ dài TB (ô) |
| --- | --- | --- | --- |
| A* | 5/5 | 1.848 | 108.698 |
| Theta* | 5/5 | 5.087 | 102.935 |
| ACO | 30/30 | 393.066 | 353.029 |

![Thời gian tìm đường giữa các vách chắn](figures/TC05-metrics.svg)

A* mất 1.85 ms mỗi lượt; Theta* mất 5.09 ms. Theta* đạt đường ngắn hơn trên map này. **Kết luận.** Phép đo toàn bộ solve cho thấy đánh đổi thời gian và độ dài; chi phí riêng của LOS chưa được đo.

### TC06 · Giới hạn ngân sách của kiến

Đối chiếu số bước tối thiểu với ngân sách 512 thao tác của mỗi kiến.

`v2-corridor-64:0` · 64×64 · (2, 2) → (61, 58) · cản 77.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC06-paths.svg)

| Cấu hình | Hợp lệ/lượt | Thành công (%) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 100.000 | 1.244 |
| Theta* | 5/5 | 100.000 | 4.240 |
| ACO | 0/30 | 0.000 | 225.713 |

![Giới hạn ngân sách của kiến](figures/TC06-metrics.svg)

BFS độc lập đếm 941 bước tiến tối thiểu. Budget 512 nhỏ hơn cận này và ACO trả None ở cả 30 lượt. **Kết luận.** A* và Theta* đều tìm được đường; thất bại của kiến xuất phát từ giới hạn ngân sách.

### TC07 · Khôi phục lời giải bằng ngân sách lớn hơn

Giữ nguyên seed, số kiến và số vòng; tăng budget từ 512 lên 1.024.

`v2-corridor-64:0` · 64×64 · (2, 2) → (61, 58) · cản 77.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC07-paths.svg)

| Cấu hình | Hợp lệ/lượt | Thành công (%) | Tổng thời gian (s) |
| --- | --- | --- | --- |
| A* | 5/5 | 100.000 | 0.006 |
| Theta* | 5/5 | 100.000 | 0.021 |
| ACO | 0/30 | 0.000 | 6.771 |
| ACO budget1024 | 30/30 | 100.000 | 14.612 |

![Khôi phục lời giải bằng ngân sách lớn hơn](figures/TC07-metrics.svg)

BFS độc lập đếm 941 bước tiến tối thiểu. Budget 512 nhỏ hơn cận này và ACO trả None ở cả 30 lượt. **Kết luận.** Với budget 1.024, 30/30 lượt tìm được đường dài 941 ô.

### TC08 · Tăng số vòng lặp trên Clutter

Giữ nguyên 30 seed, so sánh 15 và 50 vòng cho mỗi lần solve.

`v2-clutter-64:0` · 64×64 · (60, 61) → (16, 10) · cản 21.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC08-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | SD độ dài (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 79.184 | 0.000 | 0.012 |
| Theta* | 5/5 | 74.840 | 0.000 | 0.024 |
| ACO | 30/30 | 265.555 | 31.453 | 11.367 |
| ACO rounds50 | 30/30 | 236.986 | 23.027 | 38.626 |

![Tăng số vòng lặp trên Clutter](figures/TC08-metrics.svg)

Khi tăng lên 50 vòng, độ dài trung bình đổi từ 265.55 thành 236.99 ô. Tổng chi phí tăng từ 11.37 lên 38.63 giây. **Kết luận.** Các lần chạy nhiều vòng cải thiện chất lượng trung bình với chi phí đo được cao hơn.

### TC09 · Nhánh rẽ và đường vòng

Kiểm tra tác động của nhánh rẽ và budget 2.048 trên cùng hình học.

`v2-branching-64:0` · 64×64 · (2, 32) → (61, 32) · cản 85.6%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC09-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 67.000 | 0.172 |
| Theta* | 5/5 | 67.000 | 0.464 |
| ACO | 30/30 | 67.000 | 78.819 |
| ACO budget2048 | 30/30 | 67.000 | 78.256 |

![Nhánh rẽ và đường vòng](figures/TC09-metrics.svg)

Ở record này, cả ba thuật toán đạt 67 ô. Tăng budget cho ACO cho trung bình 67 ô. **Kết luận.** Hình học nhiều nhánh không đủ để kết luận ACO sẽ trả đường dài hơn ở mọi cặp đầu cuối.

### TC10 · Chọn nghiệm tốt nhất trong 30 seed

So nghiệm ACO tốt nhất với trung bình 30 seed và hai heuristic.

`theta-direct-los-32:0` · 32×32 · (23, 17) → (21, 8) · cản 0.2%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC10-paths.svg)

| Cấu hình | Hợp lệ/lượt | Tốt nhất (ô) | Độ dài TB (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 10.414 | 10.414 | 0.000 |
| Theta* | 5/5 | 9.954 | 9.954 | 0.001 |
| ACO | 30/30 | 10.414 | 11.951 | 2.612 |

![Chọn nghiệm tốt nhất trong 30 seed](figures/TC10-metrics.svg)

Qua 30 seed, ACO trung bình 11.951 ô, tốt nhất 10.414 ô. Nghiệm tốt nhất đạt G nhưng vẫn dài hơn Theta* (9.954 ô). **Kết luận.** Chi phí để chọn nghiệm đó là 2.61 giây cho toàn bộ 30 seed.

### TC11 · Ảnh hưởng của số kiến

Giữ nguyên 15 vòng, budget 512; so 12, 24 và 48 kiến.

`v2-clutter-32:0` · 32×32 · (20, 5) → (2, 25) · cản 23.3%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC11-paths.svg)

| Cấu hình | Hợp lệ/lượt | Tốt nhất (ô) | Độ dài TB (ô) | Tổng thời gian (s) |
| --- | --- | --- | --- | --- |
| A* | 5/5 | 31.556 | 31.556 | 0.001 |
| Theta* | 5/5 | 30.043 | 30.043 | 0.002 |
| ACO | 30/30 | 48.042 | 60.783 | 6.561 |
| ACO ants24 | 30/30 | 39.213 | 54.382 | 12.838 |
| ACO ants48 | 30/30 | 44.971 | 51.982 | 24.937 |

![Ảnh hưởng của số kiến](figures/TC11-metrics.svg)

Độ dài trung bình giảm từ 60.78 xuống 51.98 ô khi tăng từ 12 lên 48 kiến. Tổng thời gian tăng từ 6.56 lên 24.94 giây. **Kết luận.** Best-of-30 ở 24 và 48 kiến lần lượt là 39.21 và 44.97 ô; nhiều kiến hơn không bảo đảm best tốt hơn.

### TC12 · Kích thước và mật độ vật cản

So hai cỡ lưới và ba mức mật độ trên hai layout mỗi tổ hợp.

`density-64-1-30:0` · 64×64 · (0, 0) → (63, 63) · cản 30.0%.

![Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình](figures/TC12-paths.svg)

| Cấu hình | Hợp lệ/lượt | Độ dài TB (ô) | Thời gian TB (ms) |
| --- | --- | --- | --- |
| A* | 5/5 | 111.355 | 2.936 |
| Theta* | 5/5 | 107.344 | 5.942 |
| ACO | 29/30 | 297.958 | 323.485 |

![Kích thước và mật độ vật cản](figures/TC12-metrics.svg)

Ở layout minh họa, ACO giải được 29/30 lượt. Biểu đồ gộp hai layout cho mỗi cỡ và mật độ, với tập vật cản lồng nhau từ 10% lên 30%. **Kết luận.** Khi mật độ thay đổi, độ dài đường khả thi cũng đổi; hai layout mỗi nhóm chưa đủ để suy ra một quy luật chung.

## 3. Toàn bộ Custom

Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.

| Nhóm / solver | Ca ghép/tổng | Hợp lệ/lượt | TB ô | TB ms | So A* (%) |
| --- | --- | --- | --- | --- | --- |
| Custom · A* | 34/37 | 185/185 | 75.397 | 1.451 | 0.000 |
| Custom · Theta* | 34/37 | 185/185 | 73.229 | 4.644 | -3.459 |
| Custom · ACO | 34/37 | 1017/1110 | 164.572 | 263.521 | 116.826 |

![So sánh Custom](figures/overall_custom_algorithms.svg)

ACO có nghiệm trên 34/37 ca ghép. Tỷ lệ thành công mặc định 91.62% tính cả các lần hết ngân sách.

## 4. Full MovingAI

Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.

| Nhóm / solver | Ca ghép/tổng | Hợp lệ/lượt | TB ô | TB ms | So A* (%) |
| --- | --- | --- | --- | --- | --- |
| random · A* | 10225/10225 | 10225/10225 | 19.535 | 0.210 | 0.000 |
| random · Theta* | 10225/10225 | 10225/10225 | 18.706 | 0.423 | -4.093 |
| random · ACO | 10225/10225 | 10225/10225 | 32.123 | 153.210 | 48.759 |
| maze · A* | 8325/8325 | 8325/8325 | 49.986 | 0.533 | 0.000 |
| maze · Theta* | 8325/8325 | 8325/8325 | 48.459 | 1.130 | -3.030 |
| maze · ACO | 8325/8325 | 8325/8325 | 84.337 | 178.426 | 55.969 |

![So sánh MovingAI](figures/overall_movingai_algorithms.svg)

Cả ba giải đủ Random và Maze. A* nhanh nhất trung bình ở cả hai họ; Theta* cho đường ngắn nhất trung bình.

## 5. Heuristic và metaheuristic

![Hai heuristic và một metaheuristic trên cùng các record](figures/heuristic_vs_metaheuristic.svg)

| Phương pháp | Bằng chứng | Đánh đổi |
| --- | --- | --- |
| A* · heuristic | Đạt G; TC04 cùng độ dài với Theta*. | Nhanh trên Random và Maze; chỉ dùng cạnh lưới. |
| Basic Theta* · heuristic | TC01 đạt đoạn thẳng; TC02–03 còn gap so với V. | Đường ngắn hơn trung bình trên MovingAI; thời gian trung bình lớn hơn A*. |
| ACO · metaheuristic | TC07 tăng budget khôi phục lời giải; TC08 giảm độ dài trung bình khi tăng rounds. | Phụ thuộc seed và ngân sách. TC10 cho thấy chi phí của việc chọn nghiệm tốt nhất. |

Hai heuristic cho kết quả xác định trên cùng ca. Phân tán độ dài của ACO trong TC08 và chênh lệch giữa best và mean trong TC10 phản ánh biến động giữa seed. Chi phí chọn nghiệm là tổng thời gian của mọi seed.

## 6. Kết luận

Trên các phép đo này, A* phù hợp khi cần tối ưu lưới và thời gian thấp. Theta* tận dụng LOS để giảm quãng đường, với chi phí thời gian và khả năng bỏ lỡ đường tốt hơn. ACO cải thiện được nghiệm hoặc tỷ lệ thành công khi tăng tài nguyên ở một số ca; kết quả không cho thấy lợi thế độ dài so với hai heuristic trên hai bản đồ MovingAI.

## 7. Giới hạn

ACO dùng cùng đồ thị với A* tối ưu nên không thể ngắn hơn G. Basic Theta* không bảo đảm tối ưu any-angle; V chỉ được chứng nhận ở một số ca và chỉ cho waypoint tại tâm ô. Custom được chọn có chủ đích. MovingAI có hai raster 32×32, ACO chỉ một seed/record. Thời gian phụ thuộc máy và thứ tự đo. Bài toán chỉ có một cặp đầu cuối.

[Hướng dẫn và nguồn dữ liệu](../README.md) · [Bảng tổng hợp](comparison.csv)
