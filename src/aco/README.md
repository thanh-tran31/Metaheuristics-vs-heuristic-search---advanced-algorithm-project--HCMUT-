# Module ACO (`src/aco`)

Cài đặt thuật toán **Ant Colony Optimization (ACO)** tìm đường trên lưới **8 hướng (8-connected)** với heuristic **Octile** và quy tắc chống cắt góc vật cản (**no corner-cutting**), theo bản quy ước chung của nhóm (`IO_of_Algo_and_Repo_Format.md`).

## 1. Cách sử dụng theo Project Contract

```python
from src.aco import solve

grid = [
    [0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
]
start = (0, 0)
goal = (4, 4)

path = solve(grid, start, goal)
print(path)  # list[tuple[int, int]] | None
```

- Tọa độ `(x, y)` = `(cột, hàng)`, truy cập bằng `grid[y][x]`.
- `0` = ô đi được, `1` = vật cản; `grid` không bị sửa đổi.
- Bước ngang/dọc có chi phí `1`, bước chéo có chi phí `sqrt(2)`.
- `start == goal`: trả `[start]`.
- Input hoặc cấu hình không hợp lệ: báo `ValueError`.
- Với số kiến và số vòng đều dương, `None` nghĩa là không thể đi từ điểm đầu tới đích. Với hai điểm khác nhau, đặt một trong hai tham số bằng 0 cũng trả `None`.

## 2. Cấu hình thuật toán (Phục vụ Benchmark & Ablation Study)

```python
from src.aco import ACOSolver

solver = ACOSolver(
    seed=7,       # Hạt giống để tái lập kết quả
    ants=12,      # Số kiến mỗi vòng
    rounds=15,    # Số vòng cập nhật pheromone
    alpha=1,      # Mức ảnh hưởng pheromone
    beta=32,      # Mức ảnh hưởng heuristic
    rho=0.2,      # Tỉ lệ bay hơi bonus pheromone
    q=10.0,       # Lượng rải cơ sở: mỗi cạnh nhận q / path_cost
    elite_weight=0,  # 0 dùng ACO cơ bản, số dương tăng pheromone trên đường tốt nhất
)

path = solver.solve(grid, start, goal)
print(solver.metrics)
```

`ants` và `rounds` là số nguyên từ 0 đến 1.000.000. `alpha` thuộc `[0, 8]`, `beta` thuộc `[0, 128]`, và `rho` thuộc `[0, 1]`. `q` và `elite_weight` nhận 0 hoặc giá trị trong `[1e-12, 1e6]`.

Mỗi kiến dừng khi tới đích hoặc khi stack đường đi rỗng. Với `V` là số ô có thể tới từ điểm đầu, mỗi kiến tiến tối đa `V - 1` lần và quay lui tối đa `V` lần vì mỗi ô chỉ được thêm vào stack một lần. Tổng số lượt xử lý tối đa là `2V - 1`.

Các kiến chạy tuần tự và đọc cùng pheromone trong một vòng. Sau khi chấm mọi đường tới đích, solver bay hơi pheromone cũ và cộng lượng rải mới. Với `elite_weight > 0`, đường tốt nhất từ đầu còn được rải thêm `elite_weight * q / best_cost` trên mỗi cạnh. Đặt `alpha=0` để chạy ablation chỉ dùng heuristic. Trường hợp này bỏ qua việc cập nhật pheromone.

Mỗi lần gọi `solver.solve()` khởi tạo lại pheromone và tạo bộ sinh số ngẫu nhiên cho từng kiến theo `seed`, số vòng và số thứ tự của kiến. Heuristic dùng trong chọn bước là `(1 + h(u)) / (1 + h(v))`. Nhân mọi trọng số với cùng một hệ số giữ nguyên phân phối trong số học chính xác. Sai số dấu phẩy động có thể đổi đường giữa hai phiên bản ở cùng seed.

Hai ô kề chênh khoảng cách octile tối đa √2, nên tỉ số heuristic nằm trong khoảng an toàn `[1/3, 3]`. Với miền tham số trên, một cạnh nhận tổng bonus tối đa `2e18`, kể cả phần rải thêm của elite. Do đó trọng số dương tối thiểu `3**(-128)`, còn tổng tối đa của tám trọng số nhỏ hơn `1e210`. Cả hai nằm trong miền số chuẩn của float 64 bit. Sau bay hơi, solver bỏ bonus nếu cộng vào 1 vẫn làm tròn thành 1, giúp tránh tích lũy số quá nhỏ. Xác suất cực thấp vẫn chịu giới hạn độ phân giải của bộ lấy mẫu float.

## 3. Metric và benchmark

Các trường trong `solver.metrics` được reset đầu mỗi lần gọi `solve()`.

| Trường | Ý nghĩa |
|---|---|
| `solution_evaluations` | Số đường tới đích được tính chi phí, gồm cả các đường trùng nhau |
| `node_expansions` | Số lượt xét danh sách ô kề, gồm những lượt dẫn đến quay lui |
| `candidate_evaluations` | Số ô kề chưa thăm được tính trọng số |
| `backtracks` | Số lượt lấy một ô ra khỏi stack |
| `best_cost_history` | Chi phí tốt nhất từ đầu sau mỗi vòng. Dùng `None` khi chưa có nghiệm và danh sách rỗng khi không chạy vòng nào |
| `runtime_ms` | Thời gian lời gọi `solve()`, gồm kiểm tra đầu vào |

`solution_evaluations` đếm đường hoàn chỉnh, còn `node_expansions` đếm lượt xét ô trong quá trình dựng đường. Chạy benchmark từ gốc repo bằng `python -m experiments.aco_benchmark`. Runner sàng lọc `elite_weight` trên nhóm ca riêng, rồi đo ACO cơ bản, Elitist ACO và `alpha=0` trên hai họ MovingAI với 30 seed mỗi ca. Dữ liệu từng lượt, thống kê và đường hội tụ lưu trong `output/aco-benchmark/results.json`.

## 4. Các hàm và phương thức chính (`solver.py`)

| Hàm / Phương thức | Chức năng |
|---|---|
| `validate_input(grid, start, goal)` | Kiểm tra grid và tọa độ đầu vào |
| `octile(a, b)` | Khoảng cách Octile, bỏ qua vật cản |
| `heuristic(v, goal)` | Độ hấp dẫn `1 / (1 + octile(v, goal))` |
| `neighbors(grid, u)` | Sinh ô lân cận hợp lệ, không cắt góc |
| `edge(a, b)` | Tạo khóa chung cho hai chiều của cạnh |
| `path_cost(path)` | Tính chi phí đường đi đã hợp lệ |
| `ACOSolver.construct_ant(...)` | Một kiến chọn bước theo trọng số và quay lui |
| `ACOSolver.evaporate_and_deposit(...)` | Bay hơi bonus và cộng lượng pheromone rải trong vòng |
| `ACOSolver.solve(grid, start, goal)` | Tìm đường với cấu hình của đối tượng |
| `solve(grid, start, goal)` | Giao diện chung, dùng `ACOSolver` mặc định |

## 5. Chạy Unit Tests

Chạy từ thư mục gốc dự án:

```bash
python -m unittest discover -s tests -v
```
