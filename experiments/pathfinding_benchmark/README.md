# Thực nghiệm tìm đường trên lưới

Đọc [báo cáo TC01–TC13](result/report_benchmark.md) để xem kết luận; đọc tài liệu này để chạy hoặc thay đổi thực nghiệm. Framework đo A*, Basic Theta* và ACO qua API có sẵn. Solver, parser MovingAI, bộ kiểm tra đường đi và raster MovingAI gốc nằm ngoài gói. TC01–TC05 và TC08–TC12 dùng bản đồ tĩnh. TC06 và TC07 đã bỏ vì ACO mới duyệt đến khi tìm ra đích hoặc duyệt hết miền đi được. TC13 thay đổi vật cản hoặc đích giữa các lần lập kế hoạch và đo thêm Adaptive ACO.

## Cấu trúc hoạt động

```text
experiments/
├── Test_experiment.md                 ví dụ lịch sử
└── pathfinding_benchmark/
    ├── README.md
    ├── __init__.py, __main__.py
    ├── benchmark.py
    ├── cases/{custom_cases.json,sweep_plan.json,dynamic_scenarios.json}
    ├── data/custom/                  25 cặp .map và .scen
    ├── tests/test_framework.py
    └── result/
        ├── custom/ledger.sqlite      1.840 lượt gồm sweep
        ├── movingai/ledger.sqlite    55.650 lượt
        ├── dynamic/                  TC13 trên Random và Maze
        ├── comparison.csv
        ├── figures/                  SVG của báo cáo
        └── report_benchmark.md
```

## Muốn hiểu cách chạy, mở tệp nào trước?

Đọc [benchmark.py](benchmark.py) theo thứ tự `main → run → attempt` để theo dõi một lượt đo. Mở `records` trong benchmark.py khi muốn biết lượt đó lấy bản đồ và cặp đầu cuối ở đâu. Sau khi đã có kết quả, đọc `comparison` trong benchmark.py để hiểu con số rồi `generate` trong benchmark.py để thấy con số xuất hiện ở mục nào của báo cáo.

| Tệp | Việc cụ thể tệp thực hiện | Khi nào mở tệp này? |
|---|---|---|
| [__init__.py](__init__.py) | Chứa dòng mô tả gói Python. | Khi tìm điểm khai báo của package. |
| [__main__.py](__main__.py) | Khi chạy `python -m experiments.pathfinding_benchmark`, Python thực thi tệp này và tệp gọi `benchmark.main()`. | Khi lần theo một lệnh từ terminal vào mã nguồn. |
| [benchmark.py](benchmark.py) | `main` đọc cờ CLI. `schedule` sinh từng tổ hợp ca, thuật toán, cấu hình, lần lặp và seed. `run` kiểm tra lượt đã lưu, mở parser và ghi từng hàng SQLite. `attempt` lấy grid/start/goal, gọi solver, đo thời gian rồi gọi validator. | Muốn biết vì sao một ca có 5 lượt A* nhưng có 30 lượt ACO, thời gian bao gồm phần nào, hoặc resume bỏ qua hàng nào. |
| `records` trong benchmark.py | `records` dùng khai báo Custom hoặc duyệt 50 file scenario MovingAI. `describe` gọi parser để lấy S/G và độ dài tham chiếu, sau đó thêm ID, họ bản đồ và thông tin oracle cho Custom. | Muốn biết một ID ứng với file và dòng scenario nào. Phần chuyển ký tự bản đồ thành grid nằm trong [parser gốc](../../src/common/parser.py). |
| `grid_references` trong benchmark.py | `grid_graph` tạo các cạnh 8 hướng hợp lệ. `grid_references` dùng Dijkstra tính độ dài tối ưu lưới và BFS đếm số bước ít nhất. `visible` kiểm tra đoạn thẳng với ô cản; `visibility_reference` tính độ dài tối ưu qua các tâm ô trên những ca được khai báo. | Muốn kiểm tra cơ sở của mốc 941 bước trên hành lang dài hoặc đường tím tham chiếu ở TC03. Đường thực tế do ba solver trả về được kiểm tra riêng bằng [validator gốc](../../src/common/validation.py). |
| `comparison` trong benchmark.py | `summarize` tính số liệu của một nhóm lượt. `group_cases` nhóm theo ca, thuật toán và cấu hình. `comparison` ghép các ca mà cả ba thuật toán có nghiệm để so độ dài, đồng thời dùng mọi lượt để tính thời gian và thành công. | Muốn biết một lần ACO trả `None` đi vào mẫu số nào. |
| `generate` trong benchmark.py | `load_run` đọc hai ledger theo từng tập và đối chiếu lịch. `targeted` chọn record đại diện, bảng và hình cho mười ca tĩnh. `generate` ghép các phần, ghi Markdown và CSV, gọi hàm vẽ. | Muốn đổi câu hỏi, lời giải thích, chỉ số trong bảng hoặc cách chọn đường đại diện. Nội dung sửa trực tiếp trong báo cáo sẽ được sinh lại khi chạy `--report-only`. |
| `route_figure` trong benchmark.py | `route_figure` biến ô cản, start, goal và waypoint thành hình bản đồ SVG. `chart` nhận dãy giá trị đã tính để vẽ biểu đồ có nhãn và đơn vị. | Muốn đổi màu đường, nhãn điểm trung gian ở TC02, kích thước hình hoặc trục biểu đồ. |
| [tests/test_framework.py](tests/test_framework.py) | Bảy test kiểm tra lịch và sweep, độ phủ MovingAI, waypoint TC02, hành lang dài, hình đường đi, cách xử lý độ dài thiếu và khả năng resume. Test resume tạo SQLite tạm rồi bỏ một lượt để kiểm tra runner chỉ bù đúng lượt đó. | Muốn xem ví dụ kiểm chứng cụ thể hoặc xác định phần framework vừa sửa cần chạy test nào. |

## Các tệp JSON dùng khi nào?

[dynamic_scenarios.json](cases/dynamic_scenarios.json) khai báo chuỗi sự kiện D01–D07 cho TC13.

**[custom_cases.json](cases/custom_cases.json)** do `records("custom")` đọc. Mỗi phần tử khai báo một record thực. Ví dụ TC02 dùng `id="theta-direct-los-32:0"`, `scenario_index=0` và `representative_for=["TC02","TC10"]`.

| Trường | Ý nghĩa |
|---|---|
| `id` | Khóa ổn định để lưu lượt đo và ghép cấu hình |
| `family` | Họ hình học; ví dụ `open`, `corridor`, `density` |
| `map_path`, `scenario_path` | Tên file tương đối trong `data/custom/` |
| `scenario_index` | Record đánh số từ 0 trong file scenario |
| `representative_for` | Những TC dùng record này trong phần trình bày; mảng rỗng vẫn được chạy full |
| `visibility_witness` | Danh sách waypoint khả thi làm cận trên khi tính V, hoặc null. Oracle kiểm tra hình học và tính lại V. |

Chỉnh file này khi thêm ca, thay đầu vào hoặc đổi đại diện. Mỗi ca tĩnh đang dùng cần đúng một đại diện. Đổi đại diện chỉ cần xuất báo cáo lại nếu record đã đo. Đổi nội dung bài toán phải dùng bộ kết quả mới. Tên, câu hỏi và diễn giải tiếng Việt của TC nằm trong `benchmark.py`. Hai tọa độ đầu cuối lấy từ scenario.

**[sweep_plan.json](cases/sweep_plan.json)** do `benchmark.schedule()` đọc, báo cáo dùng cùng lịch. `seeds` là danh sách seed thực cho ACO Custom, mặc định 0–29. `configs` là danh sách cấu hình bổ sung. Mỗi mục có `id` (tên lưu trong SQLite), `applies_to` (ID record áp dụng) và `parameters` (tham số ghi đè của ACOSolver). `ants24`, `ants48` đổi số kiến; `rounds50` đổi số vòng. Điều khiển `default` chạy một lần theo lịch nền và được dùng lại cho các TC. Sửa JSON này khi thay thiết kế sweep; thay seed hoặc giá trị tham số tạo thiết kế đo mới.

## Dữ liệu và luồng chạy

1. CLI chọn tập và bộ lọc. Custom đọc khai báo. MovingAI đọc trực tiếp 25 file scenario mỗi họ trong `data/movingai/` ở gốc repo. ID MovingAI gồm đường dẫn scenario và index, nên record có cùng đầu cuối vẫn được đếm riêng.
2. File **.map** chứa kích thước và raster địa hình; file **.scen** chứa bản đồ, kích thước, tọa độ và độ dài tối ưu lưới của từng record. `MovingAIParser.get_input(index)` trả grid, start, goal. Custom gồm 24 record V2, một record LOS trực tiếp và 12 record mật độ. Chuỗi mật độ dùng hai layout mỗi cỡ, seed 8000 + 10 × kích thước + layout (1 hoặc 2), chừa hàng trên và cột phải, chặn các tiền tố lồng nhau 10/20/30%.
3. Mỗi lượt dùng input mới; ACO tạo solver mới với seed và cấu hình tương ứng. Đồng hồ `perf_counter_ns` chỉ bao quanh `solve`. Sau đó kiểm tra grid có bị sửa, tính hợp lệ và chiều dài đường. Dijkstra cung cấp G trên lưới, BFS đếm số bước; V chỉ có ở ca có chứng nhận LOS/đồ thị nhìn thấy.
4. **ledger.sqlite** là dữ liệu chi tiết duy nhất cho mỗi tập. Bảng `attempts` lưu `case_id, algorithm, config, rep, seed, outcome, length, ms, route, error, settings`. Khóa chính gồm bốn cột đầu; `rep` từ 1. `route` lưu toàn bộ waypoint theo thứ tự. `none` giữ độ dài NULL và thời gian thực đo. Mỗi hàng được ghi xong trước lượt tiếp theo. Hai ledger cục bộ được Git bỏ qua; để dựng báo cáo trên máy khác, sao chép cả hai vào các vị trí trong cây trên.
5. Report-only đối chiếu khóa lượt, seed và cấu hình với lịch full, đọc ledger ở chế độ chỉ đọc, tính metrics và xuất **comparison.csv**, **figures/*.svg**, **report_benchmark.md**. CSV có một hàng cho mỗi thuật toán trong Custom, Random và Maze. `n/valid` là tổng lượt/số nghiệm; `matched/cases` là số ca ghép/tổng ca. `length` là trung bình độ dài trên ca ghép, `relative` là trung bình phần trăm chênh theo từng ca so với A*. `ms` và `success` tính trên mọi lượt cấu hình mặc định. Ba biểu đồ tổng hợp dùng cùng các số này.

**Ví dụ TC02.** Parser mở `data/custom/theta-direct-los-32.map` và `theta-direct-los-32.scen`, record 0: S=(23,17), G=(21,8). Runner gọi `astar.solve(grid,s,t)`, `theta_star.solve(grid,s,t)` và `ACOSolver(seed=...).solve(grid,s,t)`. Validator cộng độ dài Euclid các đoạn liên tiếp. Kiểm tra độc lập cho thấy đoạn trực tiếp có LOS và dài √85 ≈ 9,220 ô. Theta* thực trả S → (24,13) → G, dài 9,954 ô. Report-only lấy waypoint thực từ ledger cho hình zoom và tính gap 7,97% so với V. Số liệu ACO trong bảng gộp 30 seed, hình minh họa dùng seed 0; riêng TC10 vẽ thêm seed tốt nhất.

## Tra cứu tệp đầu vào và kết quả

### Các cặp bản đồ và scenario trong data/custom

Mỗi hàng là một bản đồ thật. Mở **.map** để xem vị trí ô cản, mở **.scen** để xem những cặp start/goal được chạy trên chính bản đồ đó. Cột cuối cho biết record nào được chọn để trình bày. Các record còn lại vẫn có lượt đo trong ledger Custom.

| Bản đồ | Scenario | Công dụng | Record đại diện trong báo cáo |
|---|---|---|---|
| [density-32-1-10.map](data/custom/density-32-1-10.map) | [density-32-1-10.scen](data/custom/density-32-1-10.scen) | Lưới 32×32, layout 1, mật độ mục tiêu 10%. | Chỉ dùng trong số liệu toàn tập |
| [density-32-1-20.map](data/custom/density-32-1-20.map) | [density-32-1-20.scen](data/custom/density-32-1-20.scen) | Lưới 32×32, layout 1, mật độ mục tiêu 20%. | Chỉ dùng trong số liệu toàn tập |
| [density-32-1-30.map](data/custom/density-32-1-30.map) | [density-32-1-30.scen](data/custom/density-32-1-30.scen) | Lưới 32×32, layout 1, mật độ mục tiêu 30%. | Chỉ dùng trong số liệu toàn tập |
| [density-32-2-10.map](data/custom/density-32-2-10.map) | [density-32-2-10.scen](data/custom/density-32-2-10.scen) | Lưới 32×32, layout 2, mật độ mục tiêu 10%. | Chỉ dùng trong số liệu toàn tập |
| [density-32-2-20.map](data/custom/density-32-2-20.map) | [density-32-2-20.scen](data/custom/density-32-2-20.scen) | Lưới 32×32, layout 2, mật độ mục tiêu 20%. | Chỉ dùng trong số liệu toàn tập |
| [density-32-2-30.map](data/custom/density-32-2-30.map) | [density-32-2-30.scen](data/custom/density-32-2-30.scen) | Lưới 32×32, layout 2, mật độ mục tiêu 30%. | Chỉ dùng trong số liệu toàn tập |
| [density-64-1-10.map](data/custom/density-64-1-10.map) | [density-64-1-10.scen](data/custom/density-64-1-10.scen) | Lưới 64×64, layout 1, mật độ mục tiêu 10%. | Chỉ dùng trong số liệu toàn tập |
| [density-64-1-20.map](data/custom/density-64-1-20.map) | [density-64-1-20.scen](data/custom/density-64-1-20.scen) | Lưới 64×64, layout 1, mật độ mục tiêu 20%. | Chỉ dùng trong số liệu toàn tập |
| [density-64-1-30.map](data/custom/density-64-1-30.map) | [density-64-1-30.scen](data/custom/density-64-1-30.scen) | Lưới 64×64, layout 1, mật độ mục tiêu 30%. | TC12 (index 0) |
| [density-64-2-10.map](data/custom/density-64-2-10.map) | [density-64-2-10.scen](data/custom/density-64-2-10.scen) | Lưới 64×64, layout 2, mật độ mục tiêu 10%. | Chỉ dùng trong số liệu toàn tập |
| [density-64-2-20.map](data/custom/density-64-2-20.map) | [density-64-2-20.scen](data/custom/density-64-2-20.scen) | Lưới 64×64, layout 2, mật độ mục tiêu 20%. | Chỉ dùng trong số liệu toàn tập |
| [density-64-2-30.map](data/custom/density-64-2-30.map) | [density-64-2-30.scen](data/custom/density-64-2-30.scen) | Lưới 64×64, layout 2, mật độ mục tiêu 30%. | Chỉ dùng trong số liệu toàn tập |
| [theta-direct-los-32.map](data/custom/theta-direct-los-32.map) | [theta-direct-los-32.scen](data/custom/theta-direct-los-32.scen) | Kiểm tra đoạn nối trực tiếp giữa start và goal. | TC02 (index 0), TC10 (index 0) |
| [v2-barriers-32.map](data/custom/v2-barriers-32.map) | [v2-barriers-32.scen](data/custom/v2-barriers-32.scen) | Các vách chắn buộc đường đi đổi hướng. | TC05 (index 0) |
| [v2-barriers-64.map](data/custom/v2-barriers-64.map) | [v2-barriers-64.scen](data/custom/v2-barriers-64.scen) | Các vách chắn buộc đường đi đổi hướng. | Chỉ dùng trong số liệu toàn tập |
| [v2-branching-32.map](data/custom/v2-branching-32.map) | [v2-branching-32.scen](data/custom/v2-branching-32.scen) | Các lối rẽ dùng để khảo sát hành vi khám phá của ACO. | Chỉ dùng trong số liệu toàn tập |
| [v2-branching-64.map](data/custom/v2-branching-64.map) | [v2-branching-64.scen](data/custom/v2-branching-64.scen) | Các lối rẽ dùng để khảo sát hành vi khám phá của ACO. | TC09 (index 0) |
| [v2-clutter-32.map](data/custom/v2-clutter-32.map) | [v2-clutter-32.scen](data/custom/v2-clutter-32.scen) | Vật cản phân bố rải rác để so cấu hình ACO. | TC11 (index 0) |
| [v2-clutter-64.map](data/custom/v2-clutter-64.map) | [v2-clutter-64.scen](data/custom/v2-clutter-64.scen) | Vật cản phân bố rải rác để so cấu hình ACO. | TC08 (index 0) |
| [v2-corridor-32.map](data/custom/v2-corridor-32.map) | [v2-corridor-32.scen](data/custom/v2-corridor-32.scen) | Hành lang dài có 941 bước ở record 0. | TC04 (index 0) |
| [v2-corridor-64.map](data/custom/v2-corridor-64.map) | [v2-corridor-64.scen](data/custom/v2-corridor-64.scen) | Hành lang dài có 941 bước ở record 0. | Chỉ dùng trong số liệu toàn tập |
| [v2-open-32.map](data/custom/v2-open-32.map) | [v2-open-32.scen](data/custom/v2-open-32.scen) | Khoảng trống để kiểm tra đường nhìn trực tiếp. | TC01 (index 0) |
| [v2-open-64.map](data/custom/v2-open-64.map) | [v2-open-64.scen](data/custom/v2-open-64.scen) | Khoảng trống để kiểm tra đường nhìn trực tiếp. | Chỉ dùng trong số liệu toàn tập |
| [v2-theta-gap-32.map](data/custom/v2-theta-gap-32.map) | [v2-theta-gap-32.scen](data/custom/v2-theta-gap-32.scen) | So đường Theta* với đường tham chiếu qua tâm ô. | TC03 (index 0) |
| [v2-theta-gap-64.map](data/custom/v2-theta-gap-64.map) | [v2-theta-gap-64.scen](data/custom/v2-theta-gap-64.scen) | So đường Theta* với đường tham chiếu qua tâm ô. | Chỉ dùng trong số liệu toàn tập |

### Tệp nào giữ số liệu, tệp nào dùng để trình bày?

| Tệp | Đơn vị dữ liệu và mục đích |
|---|---|
| [result/custom/ledger.sqlite](result/custom/ledger.sqlite) | Một hàng là một lần gọi solver trên Custom. Có 1.480 lượt mặc định (37 ca × 40 lượt) và 360 lượt quét tham số ACO. Tra tệp này khi cần seed, thời gian hoặc danh sách waypoint của một lần chạy cụ thể. |
| [result/movingai/ledger.sqlite](result/movingai/ledger.sqlite) | Cùng cấu trúc bảng, chứa 55.650 lượt trên 18.550 record MovingAI. Mỗi record có một lượt A*, một lượt Theta* và một lượt ACO seed 0. |
| [result/comparison.csv](result/comparison.csv) | Chín hàng tổng hợp: ba thuật toán × ba nhóm Custom, Random và Maze. Dùng để tra hoặc vẽ lại các so sánh mặc định trong bảng tổng thể. |
| [result/report_benchmark.md](result/report_benchmark.md) | Bản để đọc và trình bày, gồm câu hỏi, số liệu, hình và kết luận. Các đường dẫn hình bên trong trỏ sang `result/figures/`. |

Trong bảng dưới, **đường đi** hiển thị grid và waypoint của lượt được chọn; **biểu đồ** hiển thị thống kê gộp các lượt. Vì vậy độ dài của đường ACO trên hình có thể khác độ dài trung bình trong biểu đồ.

| Ca | Nội dung cần đọc | Đường đi | Biểu đồ |
|---|---|---|---|
| TC01 | Lợi ích của LOS trên bản đồ mở | [TC01-paths.svg](result/figures/TC01-paths.svg) | [TC01-metrics.svg](result/figures/TC01-metrics.svg) |
| TC02 | Bỏ lỡ LOS trực tiếp | [TC02-paths.svg](result/figures/TC02-paths.svg) | [TC02-metrics.svg](result/figures/TC02-metrics.svg) |
| TC03 | So với đường tối ưu qua tâm ô | [TC03-paths.svg](result/figures/TC03-paths.svg) | [TC03-metrics.svg](result/figures/TC03-metrics.svg) |
| TC04 | Độ dài trong hành lang | [TC04-paths.svg](result/figures/TC04-paths.svg) | [TC04-metrics.svg](result/figures/TC04-metrics.svg) |
| TC05 | Thời gian trên bản đồ có vách chắn | [TC05-paths.svg](result/figures/TC05-paths.svg) | [TC05-metrics.svg](result/figures/TC05-metrics.svg) |
| TC08 | 15 so với 50 vòng | [TC08-paths.svg](result/figures/TC08-paths.svg) | [TC08-metrics.svg](result/figures/TC08-metrics.svg) |
| TC09 | Độ dài đường trên bản đồ có nhánh rẽ | [TC09-paths.svg](result/figures/TC09-paths.svg) | [TC09-metrics.svg](result/figures/TC09-metrics.svg) |
| TC10 | Best-of-30 so với trung bình | [TC10-paths.svg](result/figures/TC10-paths.svg) | [TC10-metrics.svg](result/figures/TC10-metrics.svg) |
| TC11 | 12, 24 và 48 kiến | [TC11-paths.svg](result/figures/TC11-paths.svg) | [TC11-metrics.svg](result/figures/TC11-metrics.svg) |
| TC12 | Cỡ lưới và mật độ vật cản | [TC12-paths.svg](result/figures/TC12-paths.svg) | [TC12-metrics.svg](result/figures/TC12-metrics.svg) |
| TC13 | Lập lại đường khi vật cản hoặc đích thay đổi | [Đường trước và sau](result/dynamic/representative/figures/01-obstacle.svg) | [Báo cáo TC13](result/dynamic/representative/benchmark_report.md) |

Bốn hình còn lại phục vụ các câu hỏi sau:

- [TC02-zoom.svg](result/figures/TC02-zoom.svg) phóng to đường thực của Theta*, waypoint (24,13), hai ô cản và đoạn LOS trực tiếp.
- [overall_custom_algorithms.svg](result/figures/overall_custom_algorithms.svg) so ba thuật toán trên toàn bộ Custom ở cấu hình mặc định.
- [overall_movingai_algorithms.svg](result/figures/overall_movingai_algorithms.svg) so ba thuật toán, tách riêng hai bản đồ Random và Maze.
- [heuristic_vs_metaheuristic.svg](result/figures/heuristic_vs_metaheuristic.svg) đặt A*, Theta* và ACO cạnh nhau theo nhóm phương pháp để so độ dài tương đối, thời gian và tỷ lệ thành công.

## Chạy từ gốc repository

Chỉ cần Python 3.10+ và thư viện chuẩn. Kết quả tĩnh trong `result/` dùng lại lượt A* (BinaryMinHeap) và Theta* từ đợt trước. Mọi lượt ACO được đo lại với `origin/feat/aco@1d36106`. TC13 đo lại cả bốn solver trong cùng đợt. Các solver chạy tuần tự, không warm-up. Lệnh đầu xuất lại báo cáo từ hai ledger, lệnh thứ hai hiển thị số lượt theo kế hoạch.

```sh
python -B -m experiments.pathfinding_benchmark --report-only
python -B -m experiments.pathfinding_benchmark --full --dry-run
python -B scripts/run_tests.py --verbose
python -B -m unittest discover -s experiments/pathfinding_benchmark/tests -v
python -B -m experiments.pathfinding_benchmark --verify-data
```

Chạy chẩn đoán vào thư mục kết quả riêng; ví dụ thứ hai chỉ chạy 30 seed cho cấu hình được chọn:

```sh
python -B -m experiments.pathfinding_benchmark --dataset custom --case-id theta-direct-los-32:0 --output-dir experiments/pathfinding_benchmark/result/trial-los
python -B -m experiments.pathfinding_benchmark --dataset custom --case-id v2-clutter-64:0 --algorithm aco --config rounds50 --output-dir experiments/pathfinding_benchmark/result/trial-rounds
```

Benchmark gọi A* với `open_list="heap"`. Để tiếp tục các lượt còn thiếu và xuất báo cáo chính vào `result/report_benchmark.md`, dùng thư mục kết quả mặc định:

```sh
python -B -m experiments.pathfinding_benchmark --dataset custom --full --resume
python -B -m experiments.pathfinding_benchmark --dataset movingai --full --resume
python -B -m experiments.pathfinding_benchmark --case-id TC13
python -B -m experiments.pathfinding_benchmark --report-only
```

Runner bỏ qua từng lượt đã ghi với cùng khóa, seed và tham số. Nếu đã có ledger mà thiếu `--resume`, runner dừng để tránh ghi chồng. Khi thay raster, scenario, solver hoặc máy đo, chọn `--output-dir` mới để giữ riêng kết quả. Report-only cần đủ hai lịch full trong cùng thư mục đầu ra. Có thể đếm các lần solver trả về `None` bằng SQL:

```sql
SELECT case_id, config, COUNT(*) AS no_path
FROM attempts WHERE outcome = 'none'
GROUP BY case_id, config;
```

## Thêm ca

Tạo cặp .map/.scen trong `data/custom/`, khai báo ID và index trong `custom_cases.json`; thêm ID vào `applies_to` nếu cần sweep. Chạy `--verify-data --dataset custom`, rồi kiểm tra quy mô bằng `--full --dry-run`. Với ca mới có ID mới, `--full --resume` sẽ đo phần thiếu. Nếu thêm câu hỏi trình bày mới, cập nhật mục tiêu, đại diện, phép so sánh và hình tương ứng trong `benchmark.py`, rồi xuất lại bằng `--report-only`.


## Thực nghiệm động

TC13 dùng một cấu hình representative trên hai bản đồ Random và Maze với seed 0, 1, 2. Lệnh riêng là `--case-id TC13`. Lịch chung cũng chạy cấu hình này sau Custom và MovingAI, kể cả khi dùng `--full` hoặc `--resume`.

[Báo cáo so sánh trên Random và Maze](result/dynamic/representative/benchmark_report.md)

Câu hỏi thực nghiệm là liệu kiến thức từ lần tìm đường trước có giúp robot lập kế hoạch lại. Có hai cơ chế độc lập: **controller dùng lại phần đường còn hợp lệ** (cả bốn thuật toán đều được hưởng) và **Adaptive ACO giữ pheromone để định hướng lần tìm kiếm mới** (chỉ tác động khi thực sự gọi solver).

### Thuật toán và nguồn học thuật

Baseline là `src/aco/solver.py` từ `origin/feat/aco@1d36106` của Thiên. Mỗi kiến dùng RNG riêng theo seed, vòng và chỉ số kiến. Cả hai phiên bản chạy tuần tự. A* dùng `open_list="heap"` (BinaryMinHeap hiện có trong worktree); Basic Theta* dùng API hiện tại. Cả hai đều tìm lại từ đầu khi controller yêu cầu.

Xiong, Zhou, Yang, Xiang và Ma (2021) dùng kế thừa thông tin đàn kiến trong tái lập đường và một cơ chế time-taboo dự đoán ô bị chiếm trong môi trường động. Mavrovouniotis và Yang (2013) nghiên cứu thay đổi tốc độ bay hơi để quên dấu vết sai lệch sau biến động trong bài toán routing. Ở đây robot được cung cấp snapshot sau sự kiện; mô hình giữ bonus trên cạnh hợp lệ và dùng tốc độ bay hơi cố định. Hệ số giữ bonus khi đổi đích là thiết kế của dự án, với 0,5 là mức thử ban đầu. [Xiong et al., Frontiers in Neurorobotics 15:642733](https://doi.org/10.3389/fnbot.2021.642733) · [Mavrovouniotis & Yang, *Adapting the Pheromone Evaporation Rate in Dynamic Routing Problems*](https://mavrovouniotis.github.io/Papers/EVOSTOC13.pdf)

```python
from src.aco.adaptive_solver import AdaptiveACOSolver

planner = AdaptiveACOSolver(seed=0, goal_retention=0.5)
path = planner.solve(grid, start, goal)
path = planner.solve(updated_grid, current_position, updated_goal)
planner.reset()  # episode hoặc bản đồ độc lập tiếp theo
```

Mỗi episode có instance riêng. Lần đầu bonus rỗng, RNG, thứ tự kiến và công thức giống Standard. Tại lần gọi sau, solver kiểm tra hai đầu cạnh và điều kiện tránh cắt góc trên grid mới. Cạnh mới mở có pheromone nền 1. Đổi kích thước xóa toàn bộ cạnh cũ; đổi đích nhân riêng bonus với 0, 0,5 hoặc 1. Best, cost, tập đã thăm và đường của từng kiến đều được tạo lại. Giữa hai thế giới khác nhau cùng kích thước cần gọi `reset()`. Solver chỉ quan sát những snapshot được truyền vào `solve`; một ô đóng rồi mở lại hoàn toàn giữa hai lần gọi sẽ không được quan sát. Lớp con dùng lại validator, sinh láng giềng, heuristic, xây đường, cost và bay hơi/rải dấu của lớp cha. Vòng điều phối đàn được viết riêng vì phương thức gốc sở hữu một Counter cục bộ.

### Thiết kế và lịch sự kiện

Hai raster MovingAI 32×32 được đọc bằng parser gốc rồi sao chép trong bộ nhớ. Tọa độ đầu cuối trong thí nghiệm do config quy định; mọi tham chiếu được tính lại. Ở mỗi map chọn trước một đoạn ngang trống 10 bước, chặn hoặc mở các ô theo hình học, độc lập kết quả solver. Chỉ cần một bản mô tả lịch dùng chung cho tất cả cấu hình.

| Ca | Sự kiện | Câu hỏi |
|---|---|---|
| D01 | Thêm ô cản lệch đoạn trực tiếp | Đường còn hợp lệ có thể dùng tiếp bao nhiêu lần? |
| D02 | Chặn ô nằm giữa đoạn trực tiếp, còn đường vòng | Giữ lại cạnh nào và tái lập đường nhanh/chính xác ra sao? |
| D03 | Khởi đầu với ô giữa bị chặn, sau đó mở ô | Dùng lại đường vòng hay chủ động tìm đường ngắn hơn? |
| D04 | Thêm cản, di chuyển cản bằng một giao dịch xóa/thêm, rồi gỡ cản | Chi phí tích lũy khi môi trường thay đổi nhiều lần? |
| D05 | Dời goal một ô | Hướng tìm kiếm cũ còn giúp ích khi đích gần? |
| D06 | Dời goal tới vùng xa | Giữ nhiều bonus cũ có làm lệch tìm kiếm? |
| D07 | Chặn toàn bộ ô tự do kề goal, rồi mở lại | Có nhận ra lúc đích mất liên thông và tìm đường lại khi đích mở? |

**A · Replay có kiểm soát.** Vị trí robot ở từng sự kiện được kê trước trong JSON. D01 và D05 chỉ thay môi trường hoặc đích tại cùng vị trí; các ca khác có vị trí tiến lên. Mọi solver nhận cùng grid, position, goal theo thứ tự và luôn replanning. Đây là giao thức chính để so chất lượng trên cùng yêu cầu.

**B · Robot tự đi.** Mỗi robot đi theo chính đường vừa tìm. Ngưỡng sự kiện tính bằng tổng độ dài Euclid đã thực đi. Trên đoạn có độ lệch `dx,dy`, chia đoạn thành `gcd(abs(dx),abs(dy))` phần để dừng đúng các tâm ô thẳng hàng. Đoạn nguyên tố cùng nhau có thể vượt quá ngưỡng trước khi gặp tâm ô kế tiếp. Mỗi bước được kiểm định trước khi cộng quãng đường. File lượt đo ghi cả ngưỡng và khoảng cách lúc áp dụng. Với `reuse`, controller đối chiếu vị trí, goal và toàn bộ phần đường còn lại (bao gồm LOS của Theta*). Với `always`, cả đường hợp lệ cũng được tính lại. Vật cản trùng vị trí robot bị từ chối và ghi lý do. Nếu robot đến đích sớm hoặc dừng trước ngưỡng tiếp theo, số sự kiện chưa áp dụng vẫn nằm trong bảng episode. Hai sự kiện D07 dùng cùng ngưỡng theo thứ tự: có thể phục hồi ngay tại checkpoint đang chờ; thí nghiệm không mô hình hóa thời gian vật lý chờ vật cản biến mất.

**Ngân sách.** 4 kiến, 8 vòng ban đầu, alpha=1, beta=2, rho=0,2, q=10, một luồng. Thí nghiệm chính giữ 8 vòng khi replanning cho cả hai bản ACO. Replay còn thử 4 hoặc 2 vòng cho **cả hai**. D05/D06 so retention 0/0,5/1 ở 8 vòng, dùng chung mức 0,5 của lịch chính. Các tỷ lệ vòng là mức tài nguyên cấu hình; thời gian thực còn phụ thuộc đường đi, ngõ cụt, số cạnh đã học. Với hai heuristic, các lượt theo seed là phép đo lặp trên cùng input xác định.

### Chạy từ gốc repository

Python 3.10+ và thư viện chuẩn. Kết quả thuộc thư mục riêng `experiments/pathfinding_benchmark/result/dynamic/representative[-bộ-lọc]/`. Chạy lại cùng cấu hình sẽ xuất lại các tệp của cấu hình đó.

```sh
python -B -m experiments.pathfinding_benchmark --case-id TC13
python -B -m experiments.pathfinding_benchmark --case-id TC13 --protocol A --category goal
python -B -m experiments.pathfinding_benchmark --case-id TC13 --protocol B --case D03 --algorithm adaptive
python -B -m unittest tests.test_adaptive_aco tests.test_dynamic_pathfinding -v
python -B scripts/run_tests.py
python -B -m unittest discover -s experiments/pathfinding_benchmark/tests -v
```

Lịch đại diện chạy cả bảy kịch bản D01–D07. Cờ `--algorithm` nhận `astar/theta_star/aco/adaptive`; `--protocol` nhận `A/B`; `--category` nhận `obstacles/goal`; `--case` nhận D01–D07. Biểu đồ phụ thuộc các ca/thuật toán có trong bộ lọc. Bản demo đầy đủ hình nằm ở profile representative.

### Đọc số liệu và hình

- **Event Response Time** là khoảng từ trước cập nhật sự kiện đến lúc xác nhận kết quả, đo bằng `perf_counter_ns`. Bao gồm áp dụng update/snapshot, kiểm tra đường còn lại, chạy solver khi cần (gồm chuẩn bị pheromone), kiểm tra đường mới và chi phí điều phối. Lượt reuse ghi solve bằng 0 nhưng vẫn có response thực đo. Thời gian ban đầu ghi ở index 0; thống kê sự kiện dùng index ≥1. Dijkstra, baseline A* ngoại tuyến, chẩn đoán và vẽ nằm ngoài đồng hồ.
- `summary.csv` tách protocol, policy, solver, nhóm thí nghiệm, số vòng và retention. Có số mẫu, mean, median, SD mẫu, p90 nội suy, tổng cho **phản hồi thành công** và **thời gian tới thất bại** riêng. SD cần ít nhất hai quan sát. `total_event_ms` gồm cả hai nhóm; `mean_replan_ms` dùng mọi lần thực sự gọi lại. `initial_ms` đo solve đầu; `planning_ms` cộng mọi solve, kể cả thất bại.
- Tỷ lệ reuse = số lần dùng lại / sự kiện đã xử lý; thành công replanning = đường hợp lệ / lượt gọi lại; hoàn thành = số episode đến đích / mọi episode robot trong nhóm. Travel cộng đoạn đã đi, collision đếm vi phạm trên các đoạn đã thi hành. Với replay, các chỉ số chuyển động để trống.
- `length` chỉ ghi cho đường hợp lệ. `relative_pct` so độ dài với A* trên cùng snapshot, `gap_pct` so với Dijkstra độc lập trên lưới cho A*/ACO. Theta* có LOS nên có thể ngắn hơn G; gap tối ưu any-angle để trống. Mẫu số 0 hoặc thiếu có kết quả N/A. `none` trên grid mất liên thông phân loại `unreachable`; trên grid có đường ghi `unsolved` và cần kiểm tra nếu số kiến và số vòng đều dương. `invalid`, `error`, `rejected` có chẩn đoán riêng.
- `retained` đếm cạnh còn bonus từ lần trước sau khi lọc và xử lý đổi đích; `invalidated` đếm cạnh loại do hình học/kích thước. Cạnh xóa vì retention bằng 0 thuộc `solver.forgotten`. Đây là chỉ số nội bộ của Adaptive. Trong các solver khác hoặc sự kiện reuse, cột dành riêng cho Adaptive để trống.
- Hình 01/02 đặt kế hoạch trước và sau cạnh nhau; 03 so độ trễ thành công theo ca; 04 cộng cả chi phí thất bại theo chỉ số sự kiện D04; 05 so chiều dài trên giao snapshot hợp lệ; 06 đặt latency và độ dài cùng giao snapshot-seed ở từng cấu hình, tỷ lệ thành công dùng **mọi** lần thử trong bảng đi kèm. Hình 07 ghi số lần thực sự gọi lại, số lần tránh gọi và phần trăm reuse. Hình 08 vẽ bonus trước và sau bước chuẩn bị, trước vòng kiến mới; màu đỏ là cạnh bị vô hiệu hóa, độ dày theo trọng số. Hình 01, 02, 08 có dữ liệu tọa độ nguồn trong phần metadata SVG. Đối với 08, trạng thái sau lọc được dựng lại ngoài đồng hồ từ Counter thực trước sự kiện bằng đúng hàm chuẩn bị và đối chiếu số cạnh với lượt thực đo.

### Chi phí theo triển khai

Gọi N là số ô, A số kiến, R số vòng, E số cạnh lưu bonus. Mỗi kiến thăm mỗi ô tối đa một lần và quay lui tối đa một lần trên mỗi ô. Tính cost và deposit tốn O(N) trong trường hợp xấu nhất. Mỗi vòng bay hơi trên O(E) cạnh. Trên grid tám hướng E = O(N), nên thời gian một lần solve là O(N + R·(A·N + E)). Adaptive kiểm tra thêm O(E cũ) cạnh trước khi tìm lại.

Mỗi kiến chạy tuần tự, workspace gồm đường hiện hành, seen và best O(N), cộng bản đồ bonus và deposit O(E) (kể cả cạnh mới trong vòng). Adaptive còn giữ O(E) qua các lần gọi, cùng kích thước và goal trước; danh sách cạnh tạm để lọc cũng O(E). Standard giải phóng trạng thái tìm kiếm khi trả kết quả. Cả hai lưu thêm lịch sử best-cost O(R) và chạy tuần tự. Snapshot cho controller tốn O(N). Validator quét grid và bước đi/đoạn LOS; Dijkstra và A* ngoại tuyến làm tăng thời gian chạy chương trình nhưng không nằm trong Event Response Time.

### Tệp trong phần mở rộng

| Tệp | Trách nhiệm |
|---|---|
| `src/aco/adaptive_solver.py` | Lớp Adaptive, reset, lọc cạnh và giữ bonus |
| `cases/dynamic_scenarios.json` | Theo map: start/goal, cản ban đầu, lịch D01–D07, vị trí replay, ngưỡng khoảng cách, thay đổi add/remove/goal/ring |
| `benchmark.py` | Môi trường, điều khiển robot, CLI, ngân sách/seed, oracle, xuất CSV, báo cáo Markdown và tám hình SVG |
| `tests/test_adaptive_aco.py` | Test trạng thái, reset, cạnh chéo, goal-retention và thất bại |
| `tests/test_dynamic_pathfinding.py` | Test môi trường, controller, đồng hồ giả, di chuyển, dùng lại và phục hồi D07 |
| `result/dynamic/*/benchmark_results.csv` | Mỗi hàng một episode, gồm cả dừng sớm |
| `result/dynamic/*/event_results.csv` | Mỗi hàng một lần xác nhận kế hoạch, ID, vị trí, version, ngưỡng dự kiến và quãng đường thực, kết quả và các thành phần thời gian |
| `result/dynamic/*/summary.csv`, `metadata.json` | Thống kê tổng hợp; tham số, profile, seed, máy và lệnh chạy |
| `result/dynamic/*/benchmark_report.md`, `figures/*.svg` | Báo cáo và hình từ lần đo tương ứng |

Hai raster cố định, ít seed ở bản đại diện, thứ tự chạy cố định và thời gian máy là giới hạn của kết luận. Cần dùng thêm layout/seed và đặt trước ngưỡng chất lượng chấp nhận được trước khi tuyên bố hai ngân sách tương đương. Benchmark này so với hai heuristic khởi động lại; các thuật toán incremental như D* Lite/LPA* là một câu hỏi khác.
