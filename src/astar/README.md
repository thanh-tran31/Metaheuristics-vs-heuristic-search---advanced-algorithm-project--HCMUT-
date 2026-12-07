# Module A* (`src/astar`)

Cài đặt gọn nhẹ thuật toán **A\* 8 hướng (8-connected)** với duy nhất khoảng cách **Octile**, quy tắc chống cắt góc vật cản (**no corner-cutting**) và **1-Based Binary Min-Heap tự cài đặt** (không dùng `heapq`), tuân thủ đầy đủ Project Contract ([IO_of_Algo_and_Repo_Format.md](../../docs/IO_of_Algo_and_Repo_Format.md)).

> Xem sơ đồ luồng tổng thể và flowchart từng function tại: **[FLOWCHARTS.md](./FLOWCHARTS.md)**.

---

## 1. Cấu trúc thư mục

```text
src/astar/
├── __init__.py       # Xuất toàn bộ hàm & lớp công khai cho người test và benchmark
├── solver.py         # 1 vòng lặp A* duy nhất (_run_astar), solve, solve_with_stats, AStarSolver
├── heap.py           # 1-Based BinaryMinHeap (O(log N)) và ListPriorityQueue đối chứng (O(N))
├── heuristics.py     # octile_distance, iter_neighbors_8, kiểm chứng Admissible/Consistent, ma trận heuristic
├── FLOWCHARTS.md     # Flowchart tổng & flowchart từng function
└── README.md         # Tài liệu hướng dẫn sử dụng & chạy thử nhanh
```

---

## 2. Flowchart tổng

```mermaid
flowchart TD
    IN(["Input: grid, start, goal, open_list='heap'"]) --> ENTRY["solve() / solve_with_stats() / AStarSolver"]
    ENTRY --> VAL["validate_inputs(grid, start, goal)"]
    VAL -->|"Không hợp lệ"| RET_NONE(["Trả path=None, lưu _STATE.last_stats"])
    VAL -->|"Hợp lệ"| EQ{"start == goal?"}
    EQ -->|"Có"| RET_ZERO(["Trả path=[start], cost=0.0"])
    EQ -->|"Không"| RUN["_run_astar()"]

    RUN --> PQ{"open_list?"}
    PQ -->|"'heap' (mặc định)"| H1["1-Based BinaryMinHeap - O(log N)"]
    PQ -->|"'list_pq' (đối chứng)"| H2["ListPriorityQueue - O(N)"]

    H1 --> LOOP["Lặp: pop min (f, -g) -> closed[u]=1 -> iter_neighbors_8() + octile_distance()"]
    H2 --> LOOP

    LOOP --> FOUND{"u == goal?"}
    FOUND -->|"Có"| RECON["_reconstruct_path(parent, start_idx, goal_idx)"]
    FOUND -->|"OPEN rỗng"| NO_PATH(["Trả path=None, cost=inf"])
    RECON --> SAVE["Lưu _STATE.last_stats"]
    NO_PATH --> SAVE
    SAVE --> OUT(["Output: list[(x, y)] | None hoặc AStarResult"])
```

---

## 3. Quy ước Input / Output

* **Input:** `grid: list[list[int]]` (`0` = ô trống, `1` = vật cản; không bị thay đổi), `start = (x, y)`, `goal = (x, y)` với `(x, y) = (cột, hàng)` truy cập qua `grid[y][x]`.
* **Di chuyển:** 8 hướng (thẳng = `1.0`, chéo = `√2`, cấm cắt góc vật cản).
* **Output:**
  * `solve(grid, start, goal)` → `list[tuple[int, int]] | None` (`[start]` nếu `start == goal`, `None` nếu vô nghiệm hoặc đầu vào sai).
  * `solve_with_stats(...)` → `AStarResult(path, cost, expanded_nodes, evaluated_nodes, generated_nodes, runtime_ms, peak_open_size, stale_pops, heap_ops)`.

---

## 4. Open List (`Queue` vs `Priority Queue` vs `1-Based Binary Min-Heap`)

| Cấu trúc | Bản chất | Chi phí `push / pop` | Dùng trong `src/astar` |
| :--- | :--- | :---: | :--- |
| **Queue (FIFO)** | Vào trước – ra trước, không xét `f(n)` | `O(1) / O(1)` | **Không dùng** (chỉ là BFS, sai độ dài trên lưới có bước chéo `√2`). |
| **Priority Queue (mảng thường)** | Rút khóa `(f, -g)` nhỏ nhất bằng quét tuyến tính | `O(1) / O(N)` | `ListPriorityQueue` (`open_list="list_pq"`, dùng đối chứng). |
| **1-Based Binary Min-Heap** | Cây nhị phân trên `H[1..size]` (`parent=i//2`, `left=2*i`, `right=2*i+1`) | `O(log N) / O(log N)` | **`BinaryMinHeap`** (`open_list="heap"`, mặc định, có `.is_valid()`). |

---

## 5. Octile Heuristic: Admissible & Consistent trong Open List

Open List luôn xếp đỉnh theo bộ khóa `(f(n), -g(n), push_order)` với `f(n) = g(n) + h_octile(n)` (tách hòa `high_g` ưu tiên đỉnh có `g` lớn hơn khi bằng `f`):

* **Admissible (`0 <= h_octile(u) <= h*(u)`):** Mọi đỉnh trên đường tối ưu trong `OPEN` luôn có `f(v) <= C*`, nên luôn **xếp trên** mọi bản ghi đích kém tối ưu (`f = C > C*`) và không bị `pop` sau nhánh xấu.
* **Consistent (`h_octile(u) <= c(u, v) + h_octile(v)`):** Giá trị `f` rút ra từ gốc `H[1]` đơn điệu không giảm → ngay lần `pop` đầu tiên đạt `g(u) = g*(u)`, đóng `closed[u] = 1` vĩnh viễn và mỗi đỉnh mở rộng tối đa 1 lần.

---

## 6. Hàm công khai cho người test (`from src.astar import ...`)

| Hàm / Lớp | Tệp nguồn | Mục đích |
| :--- | :--- | :--- |
| `solve(grid, start, goal, open_list="heap")` | [solver.py](./solver.py) | Hàm chuẩn Project Contract (dùng bởi `run_tests.py`, `benchmark.py`). |
| `solve_with_stats(...)` / `get_last_stats()` | [solver.py](./solver.py) | Trả `AStarResult` trực tiếp hoặc thống kê lần gọi `solve()` gần nhất. |
| `AStarSolver` | [solver.py](./solver.py) | Lớp bọc tương thích bộ integration test của nhóm. |
| `compare_open_lists(grid, start, goal)` | [solver.py](./solver.py) | Đối chiếu trực tiếp `"heap"` (`BinaryMinHeap`) và `"list_pq"` (`ListPriorityQueue`). |
| `BinaryMinHeap`, `ListPriorityQueue` | [heap.py](./heap.py) | Kiểm thử trực tiếp cấu trúc 1-based Heap và `.is_valid()`. |
| `octile_distance`, `check_admissibility_and_consistency`, `analyze_heuristic_properties` | [heuristics.py](./heuristics.py) | Tính khoảng cách Octile và kiểm chứng vét cạn Admissible/Consistent. |
| `compute_heuristic_matrix(grid, goal, mode)` | [heuristics.py](./heuristics.py) | Tạo ma trận khoảng cách `octile` hoặc `exact` (Hybrid ACO-A\*). |

---

## 7. Lệnh chạy thử nhanh

### 7.1. Đầu vào / Đầu ra cơ bản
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

### 7.2. So sánh Open List (`BinaryMinHeap` vs `ListPriorityQueue`) & kiểm tra 1-based Heap
```bash
python3 - << 'EOF'
from src.astar import BinaryMinHeap, compare_open_lists
from src.common.parser import MovingAIParser

h = BinaryMinHeap()
for x in [0, 1, 3, 4, 6, 7, 8, 10, 12, 20, 24, 13, 9, 11, 21]:
    h.push(x)
print("1-based Heap valid:", h.is_valid(), "| root H[1]:", h.peek())

p = MovingAIParser(
    "data/movingai/random/map/random-32-32-20.map",
    "data/movingai/random/scenarios/random-32-32-20-random-1.scen",
)
grid, start, goal = p.get_input(100)
for mode, r in compare_open_lists(grid, start, goal).items():
    print(f"{mode:7} -> cost={r.cost:.6f} | ops={r.heap_ops:4d} | peak={r.peak_open_size:2d} | ms={r.runtime_ms:.3f}")
EOF
```

### 7.3. Kiểm tra Admissible & Consistent của Octile
```bash
python3 - << 'EOF'
from src.astar import analyze_heuristic_properties, solve_with_stats

grid = [
    [0, 0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
]
rep = analyze_heuristic_properties(grid, (5, 5))
res = solve_with_stats(grid, (0, 0), (5, 5))
print(f"Octile -> Admissible={rep.is_admissible}, Consistent={rep.is_consistent}, h/h*={rep.mean_tightness_ratio:.3f}")
print(f"Cost={res.cost:.2f} | Expanded={res.expanded_nodes} | Path={res.path}")
EOF
```

### 7.4. Chạy Unit Tests
```bash
python3 -m unittest discover -s tests -v
```
