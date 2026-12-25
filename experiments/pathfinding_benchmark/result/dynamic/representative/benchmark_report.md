# TC13 · Đường đi động · representative

696 episode; 1680 lần xác nhận kế hoạch gồm cả lần đầu. Thời gian tính bằng ms. Xem README về lịch sự kiện, baseline, oracle và giới hạn.

## A · Replay cùng grid, vị trí và goal

Mọi sự kiện đều gọi solver. Thống kê phản hồi thành công tách khỏi thời gian tới thất bại.

| Solver | N hợp lệ / sự kiện | Mean | Median | SD mẫu | p90 | Σ thành công | N lỗi | TB tới lỗi | TB solve mọi lần |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A* | 54/60 | 0.260 | 0.224 | 0.104 | 0.402 | 14.021 | 6 | 1.361 | 0.194 |
| Theta* | 54/60 | 0.308 | 0.252 | 0.174 | 0.489 | 16.613 | 6 | 2.107 | 0.316 |
| Standard ACO | 54/60 | 14.028 | 11.962 | 7.873 | 23.728 | 757.489 | 6 | 85.624 | 21.011 |
| Adaptive ACO | 54/60 | 16.005 | 14.106 | 10.913 | 26.737 | 864.258 | 6 | 87.701 | 22.991 |

### Ngân sách tái lập kế hoạch · lần đầu luôn 8 vòng

Thời gian và độ dài dưới đây cùng dùng 54 snapshot-seed hợp lệ chung. Cột thành công dùng toàn bộ lần thử của từng cấu hình.

| Cấu hình | TB solve ghép | TB ô ghép | Hợp lệ/lượt |
| --- | --- | --- | --- |
| A* | 0.083 | 11.359 | 54/60 |
| Theta* | 0.135 | 11.063 | 54/60 |
| Standard ACO R8 | 13.850 | 15.139 | 54/60 |
| Standard ACO R4 | 7.842 | 17.856 | 54/60 |
| Standard ACO R2 | 3.951 | 20.445 | 54/60 |
| Adaptive ACO R8 | 15.819 | 15.289 | 54/60 |
| Adaptive ACO R4 | 8.650 | 17.406 | 54/60 |
| Adaptive ACO R2 | 4.533 | 19.500 | 54/60 |

### Kế thừa ở cùng ngân sách

| Ca | Cặp hợp lệ | Adaptive ngắn hơn | Bằng | Dài hơn | TB Δ ô |
| --- | --- | --- | --- | --- | --- |
| D01 | 6 | 1 | 3 | 2 | 0.179 |
| D02 | 6 | 1 | 4 | 1 | 0.138 |
| D03 | 6 | 2 | 3 | 1 | -0.121 |
| D04 | 18 | 3 | 11 | 4 | -0.019 |
| D05 | 6 | 2 | 1 | 3 | 1.179 |
| D06 | 6 | 3 | 1 | 2 | -0.252 |
| D07 | 6 | 1 | 3 | 2 | 0.293 |

Trên 54 cặp sự kiện có nghiệm ở cả hai bản ACO, kế thừa cho đường ngắn hơn ở 13 cặp và dài hơn ở 15 cặp. Dấu của Δ là độ dài Adaptive trừ Standard. Các seed trên cùng bản đồ dùng chung hình học.

Khi chuyển từ Standard 8 vòng sang Adaptive 2 vòng, thời gian solve trung bình trên giao ca đổi từ 13.850 sang 4.533 ms và độ dài từ 15.139 sang 19.500 ô. Hai hàng Standard/Adaptive cùng số vòng ở bảng ngân sách tách tác động của kế thừa khỏi tác động giảm tài nguyên.

**D05 · giữ bonus khi đổi đích**

| Retention | Hợp lệ/lượt | N ghép | TB ô ghép |
| --- | --- | --- | --- |
| 0.000 | 6/6 | 6 | 13.185 |
| 0.500 | 6/6 | 6 | 14.364 |
| 1.000 | 6/6 | 6 | 14.307 |

**D06 · giữ bonus khi đổi đích**

| Retention | Hợp lệ/lượt | N ghép | TB ô ghép |
| --- | --- | --- | --- |
| 0.000 | 6/6 | 6 | 46.632 |
| 0.500 | 6/6 | 6 | 46.380 |
| 1.000 | 6/6 | 6 | 45.397 |

## B · Robot đi theo đường riêng

Sau thay đổi, mọi solver cùng dùng chính sách reuse hoặc always. Các robot có thể ở vị trí khác nhau; quãng đường dưới đây chỉ gồm các đoạn đã thực đi.

| Solver | Chính sách | Episode | Đến đích | Event chưa xử lý | Gọi lại | Tránh gọi | Reuse % | TB ô đi | Va chạm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A* | reuse | 42 | 42 | 0 | 42 | 18 | 30.000 | 13.175 | 0 |
| Theta* | reuse | 42 | 42 | 0 | 36 | 24 | 40.000 | 12.793 | 0 |
| Standard ACO | reuse | 42 | 42 | 0 | 40 | 20 | 33.333 | 18.520 | 0 |
| Adaptive ACO | reuse | 42 | 42 | 0 | 40 | 20 | 33.333 | 18.447 | 0 |
| A* | always | 42 | 42 | 0 | 60 | 0 | 0.000 | 12.939 | 0 |
| Theta* | always | 42 | 42 | 0 | 60 | 0 | 0.000 | 12.793 | 0 |
| Standard ACO | always | 42 | 42 | 0 | 60 | 0 | 0.000 | 18.545 | 0 |
| Adaptive ACO | always | 42 | 42 | 0 | 60 | 0 | 0.000 | 18.312 | 0 |

| Solver | Chính sách | N phản hồi thành công | TB phản hồi (ms) | N thất bại | TB tới lỗi (ms) |
| --- | --- | --- | --- | --- | --- |
| A* | reuse | 54 | 0.213 | 6 | 1.484 |
| Theta* | reuse | 54 | 0.248 | 6 | 2.104 |
| Standard ACO | reuse | 54 | 10.043 | 6 | 85.782 |
| Adaptive ACO | reuse | 54 | 10.943 | 6 | 87.594 |
| A* | always | 54 | 0.258 | 6 | 1.575 |
| Theta* | always | 54 | 0.285 | 6 | 2.648 |
| Standard ACO | always | 54 | 13.980 | 6 | 88.742 |
| Adaptive ACO | always | 54 | 15.168 | 6 | 89.807 |

## Hình từ các lần đo

![01-obstacle](figures/01-obstacle.svg)

![02-goal](figures/02-goal.svg)

![03-response](figures/03-response.svg)

![04-cumulative](figures/04-cumulative.svg)

![05-quality](figures/05-quality.svg)

![06-tradeoff](figures/06-tradeoff.svg)

![07-reuse](figures/07-reuse.svg)

![08-pheromone](figures/08-pheromone.svg)

## Giới hạn

A* và Theta* khởi động lại. Cả bốn solver có quyền dùng lại đường ở chính sách reuse. ACO thích nghi giữ bonus giữa lần gọi; ký ức có thể hữu ích hoặc gây lệch tìm kiếm. D* Lite và LPA* nằm ngoài phép so sánh. Hai layout cố định, các ca có chủ đích và số seed hữu hạn giới hạn khả năng suy rộng. Kết quả trên ACO chạy lại không chứng minh ưu thế trước heuristic gia tăng. Thời điểm checkpoint trong B phụ thuộc quỹ đạo.

[Lượt đo](event_results.csv) · [Episode](benchmark_results.csv) · [Thống kê thời gian](summary.csv) · [Thiết kế](../../../README.md#thực-nghiệm-động)
