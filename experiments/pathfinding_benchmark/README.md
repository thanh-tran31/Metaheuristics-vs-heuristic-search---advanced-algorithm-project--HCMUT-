# Thực nghiệm tìm đường trên lưới

Đọc [báo cáo và 12 ca minh họa](result/report_benchmark.md) để xem kết luận; đọc tài liệu này để chạy hoặc thay đổi thực nghiệm. Framework đo A*, Basic Theta* và ACO qua API có sẵn. Solver, parser MovingAI, bộ kiểm tra đường đi và raster MovingAI gốc nằm ngoài gói. Mỗi lần đo giữ nguyên lưới nhị phân, cặp đầu cuối, luật tránh chạm góc và đường do solver trả về.

## Cấu trúc hoạt động

```text
experiments/
├── Test_experiment.md                 ví dụ lịch sử
└── pathfinding_benchmark/
    ├── README.md
    ├── CHANGES_TEST009.md             danh mục chuyển đổi
    ├── __init__.py, __main__.py
    ├── benchmark.py, dataset.py, oracles.py
    ├── metrics.py, reporting.py, plotting.py
    ├── cases/{custom_cases.json,sweep_plan.json}
    ├── data/custom/                  25 cặp .map và .scen
    ├── tests/test_framework.py
    └── result/
        ├── custom/ledger.sqlite      2.020 lượt gồm sweep
        ├── movingai/ledger.sqlite    55.650 lượt
        ├── comparison.csv
        ├── figures/                  SVG của báo cáo
        └── report_benchmark.md
```

## Muốn hiểu cách chạy, mở tệp nào trước?

Đọc [benchmark.py](benchmark.py) theo thứ tự `main → run → attempt` để theo dõi một lượt đo. Mở [dataset.py](dataset.py) khi muốn biết lượt đó lấy bản đồ và cặp đầu cuối ở đâu. Sau khi đã có kết quả, đọc [metrics.py](metrics.py) để hiểu con số rồi [reporting.py](reporting.py) để thấy con số xuất hiện ở mục nào của báo cáo.

| Tệp | Việc cụ thể tệp thực hiện | Khi nào mở tệp này? |
|---|---|---|
| [__init__.py](__init__.py) | Chứa dòng mô tả gói Python. | Khi tìm điểm khai báo của package. |
| [__main__.py](__main__.py) | Khi chạy `python -m experiments.pathfinding_benchmark`, Python thực thi tệp này và tệp gọi `benchmark.main()`. | Khi lần theo một lệnh từ terminal vào mã nguồn. |
| [benchmark.py](benchmark.py) | `main` đọc cờ CLI. `schedule` sinh từng tổ hợp ca, thuật toán, cấu hình, lần lặp và seed. `run` kiểm tra lượt đã lưu, mở parser và ghi từng hàng SQLite. `attempt` lấy grid/start/goal, gọi solver, đo thời gian rồi gọi validator. | Muốn biết vì sao một ca có 5 lượt A* nhưng có 30 lượt ACO, thời gian bao gồm phần nào, hoặc resume bỏ qua hàng nào. |
| [dataset.py](dataset.py) | `records` dùng khai báo Custom hoặc duyệt 50 file scenario MovingAI. `describe` gọi parser để lấy S/G và độ dài tham chiếu, sau đó thêm ID, họ bản đồ và thông tin oracle cho Custom. | Muốn biết một ID ứng với file và dòng scenario nào. Phần chuyển ký tự bản đồ thành grid nằm trong [parser gốc](../../src/common/parser.py). |
| [oracles.py](oracles.py) | `grid_graph` tạo các cạnh 8 hướng hợp lệ. `grid_references` dùng Dijkstra tính độ dài tối ưu lưới và BFS đếm số bước ít nhất. `visible` kiểm tra đoạn thẳng với ô cản; `visibility_reference` tính độ dài tối ưu qua các tâm ô trên những ca được khai báo. | Muốn kiểm tra cơ sở của mốc 941 bước ở TC06 hoặc đường tím tham chiếu ở TC03. Đường thực tế do ba solver trả về được kiểm tra riêng bằng [validator gốc](../../src/common/validation.py). |
| [metrics.py](metrics.py) | `summarize` tính số liệu của một nhóm lượt. `group_cases` nhóm theo ca, thuật toán và cấu hình. `comparison` ghép các ca mà cả ba thuật toán có nghiệm để so độ dài, đồng thời dùng mọi lượt để tính thời gian và thành công. | Muốn biết một lần ACO trả `None` đi vào mẫu số nào. |
| [reporting.py](reporting.py) | `load_run` đọc hai ledger theo từng tập và đối chiếu lịch. `targeted` chọn record đại diện, bảng và hình cho TC01–TC12. `generate` ghép các phần, ghi Markdown và CSV, gọi hàm vẽ. | Muốn đổi câu hỏi, lời giải thích, chỉ số trong bảng hoặc cách chọn đường đại diện. Nội dung sửa trực tiếp trong báo cáo sẽ được sinh lại khi chạy `--report-only`. |
| [plotting.py](plotting.py) | `route_figure` biến ô cản, start, goal và waypoint thành hình bản đồ SVG. `chart` nhận dãy giá trị đã tính để vẽ biểu đồ có nhãn và đơn vị. | Muốn đổi màu đường, nhãn điểm trung gian ở TC02, kích thước hình hoặc trục biểu đồ. |
| [tests/test_framework.py](tests/test_framework.py) | Bảy test kiểm tra lịch và sweep, độ phủ MovingAI, waypoint TC02, ngưỡng budget, hình đường đi, cách xử lý độ dài thiếu và khả năng resume. Test resume tạo SQLite tạm rồi bỏ một lượt để kiểm tra runner chỉ bù đúng lượt đó. | Muốn xem ví dụ kiểm chứng cụ thể hoặc xác định phần framework vừa sửa cần chạy test nào. |
| [README.md](README.md) và [CHANGES_TEST009.md](CHANGES_TEST009.md) | README hướng dẫn sử dụng phiên bản hiện tại. Danh mục TEST-009 ghi lịch sử chuyển đổi, các tệp giữ lại và các tệp đã dọn. | Mở README để chạy thực nghiệm; mở danh mục nếu đang tìm một tệp của phiên bản cũ. |

## Hai tệp JSON dùng khi nào?

**[custom_cases.json](cases/custom_cases.json)** do `dataset.records("custom")` đọc. Mỗi phần tử khai báo một record thực. Ví dụ TC02 dùng `id="theta-direct-los-32:0"`, `scenario_index=0` và `representative_for=["TC02","TC10"]`.

| Trường | Ý nghĩa |
|---|---|
| `id` | Khóa ổn định để lưu lượt đo và ghép cấu hình |
| `family` | Họ hình học; ví dụ `open`, `corridor`, `density` |
| `map_path`, `scenario_path` | Tên file tương đối trong `data/custom/` |
| `scenario_index` | Record đánh số từ 0 trong file scenario |
| `representative_for` | Những TC dùng record này trong phần trình bày; mảng rỗng vẫn được chạy full |
| `visibility_witness` | Danh sách waypoint khả thi làm cận trên khi tính V, hoặc null. Oracle kiểm tra hình học và tính lại V. |

Chỉnh file này khi thêm ca, thay đầu vào hoặc đổi đại diện. Mỗi TC01–TC12 cần đúng một đại diện. Đổi đại diện chỉ cần xuất báo cáo lại nếu record đã đo. Đổi nội dung bài toán phải dùng bộ kết quả mới. Tên, câu hỏi và diễn giải tiếng Việt của TC nằm trong `reporting.py`. Hai tọa độ đầu cuối lấy từ scenario.

**[sweep_plan.json](cases/sweep_plan.json)** do `benchmark.schedule()` đọc, báo cáo dùng cùng lịch. `seeds` là danh sách seed thực cho ACO Custom, mặc định 0–29. `configs` là danh sách cấu hình bổ sung. Mỗi mục có `id` (tên lưu trong SQLite), `applies_to` (ID record áp dụng) và `parameters` (tham số ghi đè của ACOSolver). Ví dụ `budget1024` ghi đè `{"budget":1024}` cho hai record hành lang 64. `ants24`, `ants48`, `rounds50` và `budget2048` lần lượt thay số kiến, số vòng hoặc ngân sách. Điều khiển `default` chạy một lần theo lịch nền và được dùng lại cho các TC. Sửa JSON này khi thay thiết kế sweep; thay seed hoặc giá trị tham số tạo thiết kế đo mới.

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
| [v2-corridor-32.map](data/custom/v2-corridor-32.map) | [v2-corridor-32.scen](data/custom/v2-corridor-32.scen) | Hành lang hẹp để so độ dài và giới hạn số bước. | TC04 (index 0) |
| [v2-corridor-64.map](data/custom/v2-corridor-64.map) | [v2-corridor-64.scen](data/custom/v2-corridor-64.scen) | Hành lang hẹp để so độ dài và giới hạn số bước. | TC06 (index 0), TC07 (index 0) |
| [v2-open-32.map](data/custom/v2-open-32.map) | [v2-open-32.scen](data/custom/v2-open-32.scen) | Khoảng trống để kiểm tra đường nhìn trực tiếp. | TC01 (index 0) |
| [v2-open-64.map](data/custom/v2-open-64.map) | [v2-open-64.scen](data/custom/v2-open-64.scen) | Khoảng trống để kiểm tra đường nhìn trực tiếp. | Chỉ dùng trong số liệu toàn tập |
| [v2-theta-gap-32.map](data/custom/v2-theta-gap-32.map) | [v2-theta-gap-32.scen](data/custom/v2-theta-gap-32.scen) | So đường Theta* với đường tham chiếu qua tâm ô. | TC03 (index 0) |
| [v2-theta-gap-64.map](data/custom/v2-theta-gap-64.map) | [v2-theta-gap-64.scen](data/custom/v2-theta-gap-64.scen) | So đường Theta* với đường tham chiếu qua tâm ô. | Chỉ dùng trong số liệu toàn tập |

### Tệp nào giữ số liệu, tệp nào dùng để trình bày?

| Tệp | Đơn vị dữ liệu và mục đích |
|---|---|
| [result/custom/ledger.sqlite](result/custom/ledger.sqlite) | Một hàng là một lần gọi solver trên Custom. Có 1.480 lượt mặc định (37 ca × 40 lượt) và 540 lượt quét tham số ACO. Tra tệp này khi cần seed, thời gian hoặc danh sách waypoint của một lần chạy cụ thể. |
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
| TC06 | Budget 512 và hành lang 941 bước | [TC06-paths.svg](result/figures/TC06-paths.svg) | [TC06-metrics.svg](result/figures/TC06-metrics.svg) |
| TC07 | Budget 512 so với 1.024 | [TC07-paths.svg](result/figures/TC07-paths.svg) | [TC07-metrics.svg](result/figures/TC07-metrics.svg) |
| TC08 | 15 so với 50 vòng | [TC08-paths.svg](result/figures/TC08-paths.svg) | [TC08-metrics.svg](result/figures/TC08-metrics.svg) |
| TC09 | Ảnh hưởng của nhánh rẽ và budget | [TC09-paths.svg](result/figures/TC09-paths.svg) | [TC09-metrics.svg](result/figures/TC09-metrics.svg) |
| TC10 | Best-of-30 so với trung bình | [TC10-paths.svg](result/figures/TC10-paths.svg) | [TC10-metrics.svg](result/figures/TC10-metrics.svg) |
| TC11 | 12, 24 và 48 kiến | [TC11-paths.svg](result/figures/TC11-paths.svg) | [TC11-metrics.svg](result/figures/TC11-metrics.svg) |
| TC12 | Cỡ lưới và mật độ vật cản | [TC12-paths.svg](result/figures/TC12-paths.svg) | [TC12-metrics.svg](result/figures/TC12-metrics.svg) |

Bốn hình còn lại phục vụ các câu hỏi sau:

- [TC02-zoom.svg](result/figures/TC02-zoom.svg) phóng to đường thực của Theta*, waypoint (24,13), hai ô cản và đoạn LOS trực tiếp.
- [overall_custom_algorithms.svg](result/figures/overall_custom_algorithms.svg) so ba thuật toán trên toàn bộ Custom ở cấu hình mặc định.
- [overall_movingai_algorithms.svg](result/figures/overall_movingai_algorithms.svg) so ba thuật toán, tách riêng hai bản đồ Random và Maze.
- [heuristic_vs_metaheuristic.svg](result/figures/heuristic_vs_metaheuristic.svg) đặt A*, Theta* và ACO cạnh nhau theo nhóm phương pháp để so độ dài tương đối, thời gian và tỷ lệ thành công.

## Chạy từ gốc repository

Chỉ cần Python 3.10+ và thư viện chuẩn. Kết quả TEST-008 giao kèm được đo ngày 29/11/2026 trên Windows 11, Python 3.12.2, Intel Family 6 Model 191; HEAD `900f560`. Các solver chạy tuần tự, không warm-up. Dùng hai lệnh đầu để xem lại kết quả cũ mà không chạy thêm lượt nào.

```sh
python -B -m experiments.pathfinding_benchmark --report-only
python -B -m experiments.pathfinding_benchmark --full --dry-run
python -B run_tests.py --verbose
python -B -m unittest discover -s experiments/pathfinding_benchmark/tests -v
python -B -m experiments.pathfinding_benchmark --verify-data
```

Chạy chẩn đoán vào thư mục kết quả riêng; ví dụ thứ hai chỉ chạy 30 seed cho cấu hình được chọn:

```sh
python -B -m experiments.pathfinding_benchmark --dataset custom --case-id theta-direct-los-32:0 --output-dir experiments/pathfinding_benchmark/result/trial-los
python -B -m experiments.pathfinding_benchmark --dataset custom --case-id v2-clutter-64:0 --algorithm aco --config rounds50 --output-dir experiments/pathfinding_benchmark/result/trial-rounds
```

Đo full trên máy mới, hoặc tiếp tục checkpoint hiện có bằng cùng lệnh. Có thể chọn riêng từng tập:

```sh
python -B -m experiments.pathfinding_benchmark --dataset custom --full --resume
python -B -m experiments.pathfinding_benchmark --dataset movingai --full --resume
python -B -m experiments.pathfinding_benchmark --full --resume
```

Runner bỏ qua từng lượt đã ghi với cùng khóa, seed và tham số. Nếu đã có ledger mà thiếu `--resume`, runner dừng để tránh ghi chồng. Khi thay raster, scenario, solver hoặc máy đo, chọn `--output-dir` mới để giữ riêng kết quả. Report-only cần đủ hai lịch full trong cùng thư mục đầu ra. Có thể tra trực tiếp các lỗi ngân sách bằng SQL:

```sql
SELECT case_id, config, COUNT(*) AS no_path
FROM attempts WHERE outcome = 'none'
GROUP BY case_id, config;
```

## Thêm ca

Tạo cặp .map/.scen trong `data/custom/`, khai báo ID và index trong `custom_cases.json`; thêm ID vào `applies_to` nếu cần sweep. Chạy `--verify-data --dataset custom`, rồi kiểm tra quy mô bằng `--full --dry-run`. Với ca mới có ID mới, `--full --resume` sẽ đo phần thiếu. Nếu thêm câu hỏi trình bày mới, cập nhật mục tiêu, đại diện, phép so sánh và hình tương ứng trong `reporting.py`, rồi xuất lại bằng `--report-only`.

[Danh mục thay đổi và lý do giữ hoặc loại tệp của TEST-009](CHANGES_TEST009.md)
