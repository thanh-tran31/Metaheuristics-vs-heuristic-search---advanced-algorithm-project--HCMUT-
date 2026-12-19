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
    workers=10,   # Số luồng worker tối đa
)

path = solver.solve(grid, start, goal)
```

`ants` và `rounds` là số nguyên không âm. `alpha`, `beta` và `q` hữu hạn và không âm. `rho` thuộc `[0, 1]`.

Mỗi kiến dừng khi tới đích hoặc khi stack đường đi rỗng. Với `V` là số ô có thể tới từ điểm đầu, mỗi kiến tiến tối đa `V - 1` lần và quay lui tối đa `V` lần vì mỗi ô chỉ được thêm vào stack một lần. Tổng số lượt xử lý tối đa là `2V - 1`.

`workers` là số nguyên dương, mặc định là `10`. Đặt `workers=1` để chạy tuần tự. Số luồng worker tối đa bằng số kiến trong một vòng.

Mỗi lần gọi `solver.solve()` khởi tạo lại pheromone và tạo một bộ sinh số ngẫu nhiên cho từng kiến theo `seed`, số vòng và số thứ tự của kiến. Với cùng đầu vào và các tham số tìm kiếm, thay đổi `workers` vẫn cho cùng kết quả trong cùng môi trường chạy.

Khi benchmark ACO, chạy tối thiểu 30 lần cho mỗi instance với các seed được ghi lại:

```python
for seed in range(30):
    path = ACOSolver(seed=seed).solve(grid, start, goal)
    # Kiểm tra đường hợp lệ, tính lại cost và đo runtime trong benchmark chung.
```

ACO không bảo đảm đường đi tối ưu. Phiên bản hiện tại trả đường đi, chưa cung cấp số lần đánh giá trạng thái hoặc lịch sử hội tụ.

## 3. Các hàm và phương thức chính (`solver.py`)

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

## 4. Chạy Unit Tests

Chạy từ thư mục gốc dự án:

```bash
python -m unittest discover -s tests -v
```
