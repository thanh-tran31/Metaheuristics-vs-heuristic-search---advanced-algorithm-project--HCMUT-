# Module A* (`src/astar`)

Cài đặt thuật toán tìm kiếm **A\* 8 hướng (8-connected)** với khoảng cách **Octile**, quy tắc chống cắt góc vật cản (**no corner-cutting**) và **cấu trúc 1-Based Binary Min-Heap tự cài đặt hoàn toàn** (không dùng `heapq`), tuân thủ đầy đủ quy ước chung của nhóm ([IO_of_Algo_and_Repo_Format.md](../../docs/IO_of_Algo_and_Repo_Format.md)).

> Xem sơ đồ luồng tổng thể và flowchart chi tiết từng function tại: **[FLOWCHARTS.md](./FLOWCHARTS.md)**.

---

## 1. Cấu trúc thư mục

```text
src/astar/
├── __init__.py       # Xuất toàn bộ hàm & lớp công khai cho người test và benchmark
├── solver.py         # Lõi thuật toán A*, AStarSolver, compare_open_lists, validate_inputs
├── heap.py           # 1-Based Min-Heap (BinaryMinHeap, FastIntMinHeap, IndexedMinHeap) & ListPriorityQueue
├── heuristics.py     # Octile/Euclidean/Chebyshev/Manhattan, iter_neighbors_8, kiểm chứng Admissible/Consistent
├── FLOWCHARTS.md     # Flowchart tổng & flowchart chi tiết từng function
└── README.md         # Tài liệu hướng dẫn sử dụng & kiểm thử module
```

---

## 2. Flowchart tổng toàn bộ module

```mermaid
flowchart TD
    IN(["Input: grid, start, goal, heuristic, weight, tie_breaking, heap_mode"]) --> ENTRY["solve() / solve_with_stats() / AStarSolver"]
    ENTRY --> VAL["validate_inputs(grid, start, goal)"]
    VAL -->|"Không hợp lệ"| RET_NONE(["Trả path=None, lưu _STATE.last_stats"])
    VAL -->|"Hợp lệ"| EQ{"start == goal?"}
    EQ -->|"Có"| RET_ZERO(["Trả path=[start], cost=0.0"])
    EQ -->|"Không"| MODE{"Chọn chế độ Open List (heap_mode)"}

    MODE -->|"'fast' (mặc định)"| FAST["_run_astar_fast() - FastIntMinHeap + hot_stack"]
    MODE -->|"'decrease_key'"| DEC["_run_astar_decrease_key() - IndexedMinHeap"]
    MODE -->|"'lazy_tuple'"| LAZY["_run_astar_lazy_tuple() - BinaryMinHeap"]
    MODE -->|"'list_pq'"| LPQ["_run_astar_lazy_tuple(use_list_pq=True) - ListPriorityQueue"]

    FAST --> LOOP["Mở rộng nút, sinh 8 láng giềng qua iter_neighbors_8(), tính h(v)"]
    DEC --> LOOP
    LAZY --> LOOP
    LPQ --> LOOP

    LOOP --> FOUND{"Tìm thấy goal?"}
    FOUND -->|"Có"| RECON["_reconstruct_path(parent, start_idx, goal_idx)"]
    FOUND -->|"OPEN rỗng"| NO_PATH(["Trả path=None, cost=inf"])
    RECON --> SAVE["Lưu _STATE.last_stats"]
    NO_PATH --> SAVE
    SAVE --> OUT(["Output: list[(x, y)] | None hoặc AStarResult"])
```

---

## 3. Quy ước Input / Output (Project Contract)

* **Input:**
  * `grid: list[list[int]]`: ma trận hình chữ nhật `H × W`, `0` = ô trống, `1` = vật cản (không bị chỉnh sửa trong quá trình chạy).
  * `start: tuple[int, int]`, `goal: tuple[int, int]`: tọa độ `(x, y) = (cột, hàng)`, truy cập qua `grid[y][x]`.
  * Di chuyển 8 hướng: bước thẳng chi phí `1.0`, bước chéo chi phí `√2` (chỉ đi chéo khi cả 2 ô kề góc vuông đều bằng `0`).
* **Output:**
  * `solve(grid, start, goal)` trả về `list[tuple[int, int]] | None` (`[(x, y)]` nếu `start == goal`, `None` nếu vô nghiệm hoặc input sai).
  * `solve_with_stats(...)` trả về `AStarResult(path, cost, expanded_nodes, evaluated_nodes, generated_nodes, runtime_ms, peak_open_size, stale_pops, heap_ops)`.

---

## 4. Open List: Queue vs Priority Queue vs 1-Based Binary Min-Heap

| Cấu trúc | Bản chất | Thứ tự `pop` | Chi phí `push / pop` | Vai trò trong `src/astar` |
| :--- | :--- | :--- | :---: | :--- |
| **Queue (FIFO)** | Hàng đợi vào trước – ra trước | Không xét `f(n)` | `O(1) / O(1)` | **Không dùng cho A\*** (chỉ là BFS, sai tối ưu với bước chéo `√2`). |
| **Priority Queue (ADT)** | Hành vi rút khóa `(f, tie)` nhỏ nhất | Luôn lấy `min(f, tie)` | Mảng thường: `O(1) / O(N)` | Cài đặt đối chứng qua `ListPriorityQueue` (`heap_mode="list_pq"`). |
| **1-Based Binary Min-Heap** | Cây nhị phân trên `H[1..size]` (`parent = i // 2`, `left = 2*i`, `right = 2*i + 1`) | Gốc `H[1]` luôn nhỏ nhất | `O(log N) / O(log N)` | Cài đặt chuẩn qua `BinaryMinHeap`, `IndexedMinHeap`, `FastIntMinHeap`. |

* **Kiểm tra cấu trúc Heap:** Cả 3 lớp Heap đều có phương thức `.is_valid()` kiểm tra bất biến thứ tự đống `H[i // 2] <= H[i]` (và ánh xạ `pos[nodes[i]] == i` ở `IndexedMinHeap`), đồng thời `FastIntMinHeap` / `IndexedMinHeap` chặn khóa âm `key < 0` để bảo vệ lính canh `data[0] = -1`.

---

## 5. Admissible & Consistent trong Open List

Open List luôn xếp đỉnh theo khóa tăng dần `f(n) = g(n) + h(n)` (nén bit qua `pack_priority_key`, tách hòa mặc định `high_g` ưu tiên `g` lớn hơn):

* **Admissible (`0 <= h(u) <= h*(u)`):** Mọi đỉnh trên đường tối ưu trong `OPEN` luôn có `f(v) <= C*`, nên **luôn xếp trên** mọi nhánh đích kém tối ưu (`f = C > C*`) và không để `goal` bị `pop` sớm.
* **Consistent (`h(u) <= c(u, v) + h(v)` hay `Δf >= 0`):** Chuỗi `f` rút ra từ gốc `H[1]` đơn điệu không giảm → ngay lần `pop` đầu tiên đạt `g(u) = g*(u)`, đóng `closed[u] = 1` vĩnh viễn không cần mở lại, và cho phép các bước `Δf = 0` đi tắt qua ngăn xếp `hot_stack` trong `O(1)`.

---

## 6. Danh sách hàm công khai cho người test (`from src.astar import ...`)

| Hàm / Lớp | Tệp nguồn | Mục đích |
| :--- | :--- | :--- |
| `solve(grid, start, goal, ...)` | [solver.py](./solver.py) | Hàm chuẩn Project Contract (dùng bởi `run_tests.py`, `benchmark.py`). |
| `solve_with_stats(...)` | [solver.py](./solver.py) | Chạy A\* và trả đầy đủ thống kê `AStarResult`. |
| `get_last_stats()` / `AStarSolver` | [solver.py](./solver.py) | Lấy thống kê thread-local của lần gọi `solve()` gần nhất / lớp bọc solver. |
| `compare_open_lists(grid, start, goal)` | [solver.py](./solver.py) | Chạy đối chiếu đồng thời 4 chế độ: `fast`, `decrease_key`, `lazy_tuple`, `list_pq`. |
| `BinaryMinHeap`, `FastIntMinHeap`, `IndexedMinHeap`, `ListPriorityQueue` | [heap.py](./heap.py) | Kiểm thử trực tiếp cấu trúc Open List và bất biến `.is_valid()`. |
| `check_admissibility_and_consistency()` / `analyze_heuristic_properties()` | [heuristics.py](./heuristics.py) | Kiểm chứng vét cạn tính Admissible, Consistent và độ chặt `h/h*`. |
| `compute_heuristic_matrix(grid, goal, mode)` | [heuristics.py](./heuristics.py) | Tạo ma trận khoảng cách `octile` / `exact` (phục vụ Hybrid ACO-A\*). |

---

## 7. Hướng dẫn chạy thử nhanh

### 7.1. Chạy tìm đường cơ bản (Input / Output)

```bash
python3 - << 'EOF'
from src.astar import solve, solve_with_stats

grid = [[0, 0, 0, 0], [0, 1, 1, 0], [0, 0, 0, 0]]
path = solve(grid, (0, 0), (3, 2))
res = solve_with_stats(grid, (0, 0), (3, 2))
print("Path:", path)
print("Cost:", res.cost, "| Expanded:", res.expanded_nodes, "| HeapOps:", res.heap_ops)
EOF
```

### 7.2. So sánh 4 cấu trúc Open List (`list_pq` vs 3 bản 1-based Heap)

```bash
python3 - << 'EOF'
from src.astar import compare_open_lists
from src.common.parser import MovingAIParser

p = MovingAIParser(
    "data/movingai/random/map/random-32-32-20.map",
    "data/movingai/random/scenarios/random-32-32-20-random-1.scen",
)
grid, start, goal = p.get_input(100)
for mode, r in compare_open_lists(grid, start, goal).items():
    print(f"{mode:12} -> cost={r.cost:.6f} | ops={r.heap_ops:4d} | peak={r.peak_open_size:2d} | stale={r.stale_pops}")
EOF
```

### 7.3. Kiểm tra Admissible & Consistent kèm đường đi đầu ra

```bash
python3 - << 'EOF'
from src.astar import check_admissibility_and_consistency, solve_with_stats

grid = [
    [0, 0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
]
for h in ("octile", "euclidean", "manhattan"):
    admis, consis = check_admissibility_and_consistency(grid, (5, 5), heuristic=h)
    r = solve_with_stats(grid, (0, 0), (5, 5), heuristic=h)
    print(f"{h:9} -> Admis={admis}, Consis={consis} | cost={r.cost:.2f} | path={r.path}")
EOF
```

### 7.4. Chạy bộ Unit Tests

```bash
python3 -m unittest discover -s tests -v
```
