# Tìm đường trên lưới 2D · A*, Basic Theta* và ACO

**Giải thuật Nâng cao · Chủ đề 4 · Trường Đại học Bách khoa, ĐHQG-HCM**

Trên cùng một bản đồ, thuật toán nào tìm được đường nhanh nhất? Cho phép đi thẳng qua nhiều ô giúp rút ngắn đường bao nhiêu? Khi vật cản di chuyển, robot có thể dùng lại đường đã tìm hay phải lập kế hoạch lại?

Nhóm đo ba thuật toán trên **37 ca Custom** và **18.550 cặp điểm đầu–đích MovingAI**. Phần mở rộng TC13 so sánh thêm Adaptive ACO trên bản đồ động. Thầy có thể xem hình ngay trên GitHub hoặc chạy thử 10 ca từ cửa sổ dòng lệnh.

[Chạy thử](#chay-thu) · [Đọc kết quả](#ket-qua) · [Chạy toàn bộ MovingAI](#movingai) · [Demo bản đồ động](#tc13) · [Tái lập báo cáo](#tai-lap) · [Xử lý lỗi](#loi)

![Đường đi của A*, Basic Theta* và ACO trên cùng bản đồ mở](experiments/pathfinding_benchmark/result/figures/TC01-paths.svg)

*TC01 · Cùng điểm đầu và đích. Basic Theta\* nối trực tiếp hai điểm, cho đường dài 30,414 ô. A\* đi theo tám hướng, cho đường dài 32,799 ô.*

<a id="chay-thu"></a>
## 1. Chạy thử từ máy mới

Các lệnh dưới đây dùng **Windows CMD**, chạy tại thư mục gốc của repo. Bộ dữ liệu, cấu hình và hình minh họa đã có trong repo. Các lệnh kiểm thử và benchmark dùng thư viện chuẩn Python.

### Bước 1 · Kiểm tra môi trường

Cài [Python 3.10 trở lên](https://www.python.org/downloads/) và [Git](https://git-scm.com/downloads). Trên Windows, chọn thêm Python vào PATH trong lúc cài. Mở CMD và kiểm tra phiên bản.

```cmd
python --version
git --version
```

Nhóm đã thử các lệnh với Python 3.12.2 trên Windows 11. Nếu máy dùng Python Launcher, có thể thay `python` bằng `py -3` trong các lệnh dưới đây.

### Bước 2 · Lấy mã nguồn

```cmd
git clone https://github.com/thanh-tran31/Metaheuristics-vs-heuristic-search---advanced-algorithm-project--HCMUT-.git pathfinding
cd pathfinding
```

Nếu đã tải ZIP từ GitHub, giải nén và mở CMD tại thư mục chứa `README.md`, `scripts`, `src` và `experiments`. Trên Windows, có thể mở thư mục đó trong File Explorer, gõ `cmd` vào thanh địa chỉ rồi nhấn Enter.

### Bước 3 · So sánh ba thuật toán trên 10 ca

```cmd
python scripts/run_movingai.py --map random --limit 10
```

Mỗi ca dùng chung bản đồ, điểm đầu và đích cho cả ba thuật toán. Chương trình đo thời gian giải, kiểm tra từng đường trả về và in bảng ngay trên CMD. Ví dụ từ một lần chạy tại máy nhóm:

```text
MovingAI random: 10/10225 records, ACO seed 0
Completed 10/10 records

RANDOM | 10 records solved by all three
Algorithm       Valid/total    Success     Length      vs A*    Solve ms
A*                    10/10    100.00%     17.457     +0.00%       0.259
Theta*                10/10    100.00%     16.836     -3.01%       0.304
ACO                   10/10    100.00%     19.105     +6.73%      25.284
```

**Cách đọc bảng**

| Cột | Ý nghĩa |
|---|---|
| `Valid/total` | Số lượt trả đường hợp lệ trên tổng lượt chạy. |
| `Success` | Tỷ lệ đường hợp lệ, tính theo phần trăm. |
| `Length` | Độ dài Euclid trung bình, theo đơn vị cạnh ô, trên các ca mà cả ba cùng giải được. |
| `vs A*` | Trung bình của 100 × (độ dài thuật toán / độ dài A* − 1) theo từng ca có mốc A* dương. Số âm nghĩa là đường ngắn hơn A*. |
| `Solve ms` | Thời gian trung bình mỗi lần gọi solver trên mọi lượt, gồm cả lượt thất bại. Thời gian phụ thuộc máy. |

Trong ví dụ, Theta* rút ngắn đường trung bình 3,01% so với A*. A* và ACO đi theo cạnh lưới 8 hướng, còn Theta* có thể nối hai tâm ô cách nhau nhiều ô khi đoạn thẳng đi qua vùng tự do. Vì vậy một đường Theta* ngắn hơn A* vẫn phù hợp với tính tối ưu của A* trên đồ thị 8 hướng.

### Bước 4 · Kiểm tra tính đúng và dữ liệu

```cmd
python scripts/run_tests.py
python -B -m unittest discover -s experiments/pathfinding_benchmark/tests
python -B -m scripts.verify_parser --map random --scen 1 --index 0
python -B -m experiments.pathfinding_benchmark --verify-data
```

- Lệnh 1 kiểm tra A*, Theta*, ACO và tích hợp. Kết quả mong đợi là `62` bài đạt và `Status: PASS`. Thêm `--verbose` để xem từng bài.
- Lệnh 2 chạy 7 bài kiểm thử riêng cho lịch đo, kiểm định kết quả, hình minh họa và khả năng tiếp tục benchmark.
- Lệnh 3 đọc record đầu tiên của scenario 1, in lưới nhị phân 32×32 và kết thúc bằng `Validation: PASSED`. Chọn `--scen` từ 1 đến 25. Chỉ số `--index` bắt đầu từ 0.
- Lệnh 4 đối chiếu dữ liệu với mốc tham chiếu. Kết quả mong đợi là `custom 37 verified` và `movingai 18550 verified`.

<a id="ket-qua"></a>
## 2. Xem kết quả đã đo

Bảng dưới trích từ [comparison.csv](experiments/pathfinding_benchmark/result/comparison.csv). Cả ba thuật toán trả đường hợp lệ trên tất cả record MovingAI của lần đo này.

| Bản đồ | Thuật toán | Đường hợp lệ | Độ dài TB (ô) | So với A* | Thời gian TB (ms) |
|---|---|---:|---:|---:|---:|
| Random | A* | 10.225/10.225 | 19,535 | 0,00% | 0,316 |
| Random | Basic Theta* | 10.225/10.225 | 18,706 | −4,09% | 0,551 |
| Random | ACO | 10.225/10.225 | 20,686 | +5,24% | 27,833 |
| Maze | A* | 8.325/8.325 | 49,986 | 0,00% | 0,825 |
| Maze | Basic Theta* | 8.325/8.325 | 48,459 | −3,03% | 1,446 |
| Maze | ACO | 8.325/8.325 | 70,781 | +32,32% | 196,892 |

Trên hai bản đồ này, A\* có thời gian trung bình thấp nhất và Basic Theta* có độ dài trung bình nhỏ nhất. ACO chênh lệch nhiều hơn so với A* trên Maze. Các lượt ACO tĩnh dùng phiên bản của Thiên tại `1d36106`. Số đo A* và Theta* tĩnh lấy từ đợt đo trước. TC13 đo lại cả bốn solver trong cùng đợt.

**Phạm vi kết luận.** Mỗi họ MovingAI trong repo có một bản đồ 32×32 với nhiều cặp đầu–đích. ACO dùng một seed mỗi record MovingAI. Yêu cầu 30 lượt mỗi instance cho thuật toán ngẫu nhiên trong đề đã được áp dụng ở Custom. MovingAI cần thêm lượt lặp để đánh giá biến thiên theo seed.

| Câu hỏi | Kết quả để mở |
|---|---|
| Ba thuật toán khác nhau thế nào trên Random và Maze? | [Biểu đồ MovingAI](experiments/pathfinding_benchmark/result/figures/overall_movingai_algorithms.svg) |
| Khi nào Theta* bỏ lỡ đoạn thẳng hợp lệ? | [Phản ví dụ TC02](experiments/pathfinding_benchmark/result/figures/TC02-zoom.svg) |
| Tăng số vòng hoặc số kiến ảnh hưởng thế nào? | [TC08 · số vòng](experiments/pathfinding_benchmark/result/figures/TC08-metrics.svg) · [TC11 · số kiến](experiments/pathfinding_benchmark/result/figures/TC11-metrics.svg) |
| Robot có thể dùng lại đường sau khi bản đồ đổi không? | [Số liệu TC13 theo thuật toán và chính sách](experiments/pathfinding_benchmark/result/dynamic/representative/summary.csv) |

<a id="movingai"></a>
## 3. Chạy toàn bộ MovingAI trên CMD

Chọn lệnh theo bản đồ cần chấm. Mỗi lệnh đọc cả **25 tệp scenario** của bản đồ đó, chạy lần lượt A*, Basic Theta* và ACO trên từng record rồi in bảng tổng hợp. Lệnh này chỉ in ra màn hình. Để lưu từng lượt đo và sinh biểu đồ, xem [mục 5](#tai-lap).

```cmd
python scripts/run_movingai.py --map random
python scripts/run_movingai.py --map maze
```

| Tham số | Random | Maze |
|---|---|---|
| Bản đồ | [random-32-32-20.map](data/movingai/random/map/random-32-32-20.map) | [maze-32-32-2.map](data/movingai/maze/map/maze-32-32-2.map) |
| Danh sách đầu–đích | [Random scenarios](data/movingai/random/scenarios/) | [Maze scenarios](data/movingai/maze/scenarios/) |
| Record × 3 solver | 10.225 × 3 = 30.675 lượt | 8.325 × 3 = 24.975 lượt |
| Thời gian ước tính từ tổng thời gian solver đã đo | Khoảng 5 phút | Khoảng 28 phút |

CMD cập nhật sau mỗi 100 record và khi hoàn tất. Ước tính trên chưa tính đọc dữ liệu và kiểm tra đường. Dùng `--limit 10` để chạy 10 record đầu theo thứ tự tệp. Các ca đầu có thể dễ hơn mặt bằng chung.

<a id="tc13"></a>
## 4. Demo bản đồ động · TC13

![Robot lập lại kế hoạch sau khi xuất hiện vật cản trên đường đi](experiments/pathfinding_benchmark/result/dynamic/representative/figures/01-obstacle.svg)

*D02 · So sánh đường trước và sau khi chặn một ô trên đường trực tiếp tới đích.*

Chạy kịch bản trong hình trên cả Random và Maze. Thư mục `demo_out` sẽ được tạo ở gốc repo.

```cmd
python -B -m experiments.pathfinding_benchmark --case-id TC13 --case D02 --output-dir demo_out
```

Mở `demo_out/dynamic/representative-D02/benchmark_report.md` bằng Markdown Preview trong VS Code (`Ctrl+Shift+V`). Có thể mở trực tiếp `figures/01-obstacle.svg` trong thư mục đó bằng trình duyệt.

Để chạy đủ bảy kịch bản D01–D07, dùng lệnh sau:

```cmd
python -B -m experiments.pathfinding_benchmark --case-id TC13 --output-dir demo_out
```

Kết quả nằm trong `demo_out/dynamic/representative/`. Lịch gồm **696 episode** trên hai bản đồ và ba seed (0, 1, 2). Trong D07, vật cản bao quanh đích rồi được gỡ bỏ. Hãy xem cột `failure` trong `event_results.csv` để nhận biết thời điểm đích mất liên thông.

- **Giao thức A** phát lại cùng vị trí, bản đồ và đích cho từng solver. Dùng để so thời gian lập kế hoạch và độ dài trên cùng đầu vào.
- **Giao thức B** cho robot đi theo đường riêng. So sánh luôn gọi lại solver với dùng lại đoạn đường còn hợp lệ. Theo dõi số lần đến đích, độ dài thực đi và va chạm.

[Lịch sự kiện](experiments/pathfinding_benchmark/cases/dynamic_scenarios.json) · [Kết quả từng episode](experiments/pathfinding_benchmark/result/dynamic/representative/benchmark_results.csv) · [Kết quả từng sự kiện](experiments/pathfinding_benchmark/result/dynamic/representative/event_results.csv)

<a id="tai-lap"></a>
## 5. Tái lập toàn bộ bảng và biểu đồ từ máy sạch

Dùng mục này để đo mới Custom, MovingAI và TC13. Tất cả lệnh bên dưới dùng chung thư mục đầu ra `benchmark_out` để tiện đối chiếu với [kết quả đã lưu](experiments/pathfinding_benchmark/result/). Chọn tên thư mục mới nếu đã có một lần đo trước.

**Bước 1. Xem lịch chạy** bằng `--dry-run`.

```cmd
python -B -m experiments.pathfinding_benchmark --full --dry-run
```

```text
custom 1840 planned
movingai 55650 planned
TC13 696 episodes planned
```

**Bước 2. Đo toàn bộ** bằng một lệnh. Dành thời gian cho phép đo này, đặc biệt là ACO trên Maze. Benchmark tĩnh in tổng số lượt khi hoàn thành từng tập.

```cmd
python -B -m experiments.pathfinding_benchmark --full --output-dir benchmark_out
```

Nếu quá trình bị gián đoạn, dùng lệnh dưới đây với đúng thư mục cũ. Runner kiểm tra seed và cấu hình các lượt tĩnh đã lưu, chạy tiếp phần thiếu rồi chạy lại TC13.

```cmd
python -B -m experiments.pathfinding_benchmark --full --resume --output-dir benchmark_out
```

**Bước 3. Sinh báo cáo tổng hợp** sau khi Custom và MovingAI đã đo đủ. Lệnh đọc hai cơ sở dữ liệu SQLite cục bộ. Báo cáo sẽ liên kết đến TC13 khi đã có kết quả representative trong cùng thư mục.

```cmd
python -B -m experiments.pathfinding_benchmark --report-only --output-dir benchmark_out
```

**Bước 4. Mở kết quả** trong `benchmark_out/`.

| Tệp hoặc thư mục | Nội dung |
|---|---|
| `report_benchmark.md` | Báo cáo tổng hợp, bảng so sánh và liên kết TC13. Mở bằng trình xem Markdown hỗ trợ SVG. |
| `comparison.csv` | Bảng cấu hình mặc định của ba thuật toán trên Custom, Random và Maze. |
| `figures/` | Bản đồ đường đi, biểu đồ từng ca và biểu đồ tổng hợp. |
| `custom/ledger.sqlite`, `movingai/ledger.sqlite` | Từng lượt tĩnh, gồm seed, cấu hình, thời gian và đường trả về. Git bỏ qua hai tệp này. |
| `dynamic/representative/benchmark_report.md` | Kết quả môi trường động, kèm hình và bảng CSV trong cùng thư mục. |

### Cấu hình để đối chiếu

- **Tĩnh:** A* dùng heap nhị phân và octile. ACO mặc định dùng 12 kiến, 15 vòng, α = 1, β = 32, ρ = 0,2, q = 10 và trọng số elite bằng 0.
- **Custom:** mỗi ca dùng 5 lượt A*, 5 lượt Theta* và 30 seed ACO (0–29) mỗi cấu hình. Có 1.480 lượt mặc định và 360 lượt quét tham số. TC06 và TC07 từng kiểm tra giới hạn bước của ACO. Phiên bản mới đã bỏ giới hạn này, nên nhóm giữ các bản đồ hành lang trong tập đo chung và giữ nguyên mã các ca còn lại.
- **TC13:** hai bản ACO cùng khởi đầu với 4 kiến, 8 vòng, α = 1, β = 2, ρ = 0,2 và q = 10. Khi lập lại kế hoạch, giao thức A còn so 2, 4 và 8 vòng.

[Ca Custom](experiments/pathfinding_benchmark/cases/custom_cases.json) · [Seed và cấu hình quét](experiments/pathfinding_benchmark/cases/sweep_plan.json) · [Thông tin máy đo TC13](experiments/pathfinding_benchmark/result/dynamic/representative/metadata.json)

## 6. Tra cứu mã nguồn

| Thành phần | Tệp nên đọc |
|---|---|
| Chạy từ CMD | [Kiểm thử](scripts/run_tests.py) · [So sánh MovingAI](scripts/run_movingai.py) · [Kiểm tra parser](scripts/verify_parser.py) |
| Thuật toán | [A*](src/astar/solver.py) · [Heap](src/astar/heap.py) · [Basic Theta*](src/theta_star/theta_star.py) · [ACO](src/aco/solver.py) · [Adaptive ACO](src/aco/adaptive_solver.py) |
| Dữ liệu và kiểm tra đường | [Parser MovingAI](src/common/parser.py) · [Validator](src/common/validation.py) · [Bộ dữ liệu Custom](experiments/pathfinding_benchmark/data/custom/) |
| Đo và xuất kết quả | [benchmark.py](experiments/pathfinding_benchmark/benchmark.py) · `schedule` tạo lịch, `attempt` đo và kiểm định một lượt, `generate` xuất báo cáo tĩnh, `run_dynamic` chạy TC13. |
| Kiểm thử | [Các bài kiểm thử lõi và tích hợp](tests/) · [Kiểm thử benchmark](experiments/pathfinding_benchmark/tests/test_framework.py) |

<a id="loi"></a>
## 7. Xử lý lỗi thường gặp

| Thông báo hoặc hiện tượng | Cách xử lý |
|---|---|
| `python is not recognized` | Thử `py -3 --version`. Nếu máy thiếu Python, cài Python rồi mở lại CMD. |
| `No module named src` hoặc `No module named experiments` | Chuyển về thư mục gốc có `scripts/` và `src/`. Chạy parser bằng `python -B -m scripts.verify_parser --map random --scen 1 --index 0`. |
| `already exists` | Thêm `--resume` vào lệnh đo tĩnh hoặc chọn thư mục đầu ra mới bằng `--output-dir`. |
| `unable to open database file` khi xuất báo cáo | Kiểm tra hai tệp `ledger.sqlite` và dùng cùng `--output-dir` ở bước đo và bước xuất. Khi vừa clone, bắt đầu từ bước 1 của mục 5. |
| Đường dẫn báo cáo có hình bị lỗi | Giữ tệp Markdown và thư mục `figures/` cùng vị trí tương đối. Có thể mở từng SVG trực tiếp bằng trình duyệt. |

## 8. Nguồn dữ liệu và tài liệu

- N. R. Sturtevant (2012). *Benchmarks for Grid-Based Pathfinding*. [MovingAI Grid Benchmarks](https://movingai.com/benchmarks/grids.html)
- K. Daniel, A. Nash, S. Koenig và A. Felner (2010). *Theta\*: Any-Angle Path Planning on Grids*. [Bài báo](https://doi.org/10.1613/jair.2994)
- M. Dorigo, V. Maniezzo và A. Colorni (1996). *Ant System: Optimization by a Colony of Cooperating Agents*. [Bài báo](https://doi.org/10.1109/3477.484436)
