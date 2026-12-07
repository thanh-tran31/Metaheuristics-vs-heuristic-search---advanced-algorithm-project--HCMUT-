# Flowchart Tổng & Flowchart Từng Function — Module A* (`src/astar`)

Tài liệu mô tả luồng điều khiển tổng thể và flowchart cho từng function trong phiên bản rút gọn của module `src/astar` (chỉ dùng **Octile heuristic** và **1-Based `BinaryMinHeap`** kèm `ListPriorityQueue` đối chứng).

---

## 1. Flowchart Tổng Toàn Bộ Module `src/astar`

```mermaid
flowchart TD
    CALL(["Caller: benchmark / test / user"]) --> API{"Hàm gọi vào"}
    API -->|"solve() / AStarSolver.solve()"| SWS["solve_with_stats()"]
    API -->|"solve_with_stats()"| SWS
    API -->|"compare_open_lists()"| CMP["Lặp ('heap', 'list_pq') -> gọi solve_with_stats()"]
    API -->|"check_admissibility_and_consistency()"| ANA["analyze_heuristic_properties()"]
    API -->|"compute_heuristic_matrix()"| MAT["Tính ma trận H[y][x] ('octile' hoặc 'exact')"]

    SWS --> VAL["validate_inputs(grid, start, goal)"]
    VAL -->|"Sai đầu vào"| FAIL_RES["AStarResult(path=None, cost=inf)"]
    VAL -->|"Hợp lệ"| SAME{"start == goal?"}
    SAME -->|"Có"| ZERO_RES["AStarResult(path=[start], cost=0.0)"]
    SAME -->|"Không"| RUN["_run_astar(open_list, heuristic_fn=octile_distance)"]

    RUN --> PQ{"open_list?"}
    PQ -->|"'heap'"| H1["BinaryMinHeap (1-based, O(log N))"]
    PQ -->|"'list_pq'"| H2["ListPriorityQueue (mảng thường, O(N))"]

    H1 --> CORE["iter_neighbors_8() + octile_distance() + _reconstruct_path()"]
    H2 --> CORE

    CORE --> STORE["Lưu _STATE.last_stats = res"]
    FAIL_RES --> STORE
    ZERO_RES --> STORE
    STORE --> RET(["Trả về AStarResult hoặc res.path"])
```

---

## 2. Flowchart Từng Function trong `src/astar/solver.py`

### 2.1. `validate_inputs(grid, start, goal)`

```mermaid
flowchart TD
    S(["Start: grid, start, goal"]) --> C1{"grid là list 2D chữ nhật khác rỗng?"}
    C1 -->|"Không"| F(["Return False, 0, 0"])
    C1 -->|"Có"| C2{"start và goal là tuple 2 phần tử kiểu int (không phải bool)?"}
    C2 -->|"Không"| F2(["Return False, W, H"])
    C2 -->|"Có"| C3{"start và goal nằm trong biên [0..W-1] x [0..H-1]?"}
    C3 -->|"Không"| F2
    C3 -->|"Có"| C4{"grid[sy][sx] == 0 và grid[gy][gx] == 0 (kiểu int)?"}
    C4 -->|"Không"| F2
    C4 -->|"Có"| T(["Return True, W, H"])
```

### 2.2. `_run_astar(grid, start, goal, width, height, open_list, heuristic_fn, t0)`

```mermaid
flowchart TD
    S(["Start"]) --> INIT["g_score=[inf]*N, parent=[-1]*N, closed=bytearray(N); g_score[start]=0"]
    INIT --> PICK{"open_list == 'list_pq'?"}
    PICK -->|"Có"| DS1["open_pq = ListPriorityQueue()"]
    PICK -->|"Không"| DS2["open_pq = BinaryMinHeap()"]
    DS1 --> P0["open_pq.push((round(h(start), 12), 0.0, 0, start_idx, 0.0))"]
    DS2 --> P0
    P0 --> LOOP{"open_pq khác rỗng?"}
    LOOP -->|"Không"| NONE(["Return AStarResult(path=None, cost=inf)"])
    LOOP -->|"Có"| POP["_, _, _, u_idx, g_u = open_pq.pop()"]
    POP --> CL{"closed[u_idx] == 1?"}
    CL -->|"Có"| STALE["stale_pops += 1; bỏ bản sao cũ"] --> LOOP
    CL -->|"Không"| MARK["closed[u_idx] = 1"]
    MARK --> GOAL{"u_idx == goal_idx?"}
    GOAL -->|"Có"| REC["_reconstruct_path() -> Return AStarResult(path, cost=g_u)"]
    GOAL -->|"Không"| EXP["expanded_nodes += 1; duyệt (vx, vy, step_cost) từ iter_neighbors_8()"]
    EXP --> NB{"Còn láng giềng v chưa closed?"}
    NB -->|"Hết"| LOOP
    NB -->|"Còn v"| REL{"tentative_g + EPS < g_score[v]?"}
    REL -->|"Không"| NB
    REL -->|"Có"| UPD["g_score[v]=tentative_g; parent[v]=u_idx; f_v=tentative_g+h(v)"]
    UPD --> PUSH["open_pq.push((round(f_v, 12), -tentative_g, push_order, v_idx, tentative_g))"] --> NB
```

### 2.3. `_reconstruct_path()`, `is_valid_grid_path()`, `compare_open_lists()`, `AStarSolver`

```mermaid
flowchart LR
    subgraph RECON ["_reconstruct_path()"]
        R1["curr = goal_idx; path = []"] --> R2{"curr != -1?"}
        R2 -->|"Có"| R3["path.append((curr % W, curr // W))"]
        R3 --> R4{"curr == start_idx?"}
        R4 -->|"Có"| R5["path.reverse() -> Return path"]
        R4 -->|"Không"| R6["curr = parent[curr]"] --> R2
        R2 -->|"Không"| R5
    end

    subgraph VALID ["is_valid_grid_path()"]
        V1["validate_inputs() + khớp start/goal"] --> V2["Mọi ô nằm trong biên và == 0"]
        V2 --> V3["Mọi bước là 8 hướng hợp lệ, không cắt góc"] --> V4(["Return True / False"])
    end

    subgraph WRAP ["compare_open_lists() & AStarSolver"]
        W1["compare_open_lists() gọi solve_with_stats cho 'heap' và 'list_pq'"] --> W2(["Return dict['heap', 'list_pq']"])
        W3["AStarSolver ủy quyền tới solve_with_stats() và lưu _STATE.last_stats"]
    end
```

---

## 3. Flowchart Từng Function trong `src/astar/heap.py`

### 3.1. `BinaryMinHeap.push(item)`, `BinaryMinHeap.pop()` & `is_valid()` (1-Based `H[1..size]`)

```mermaid
flowchart TD
    subgraph PUSH ["BinaryMinHeap.push(item) - O(log N)"]
        BP1(["Start: item"]) --> BP2["data.append(item); i = len(data) - 1; heap_ops += 1"]
        BP2 --> BP3{"i > 1?"}
        BP3 -->|"Không"| BP_END(["Done"])
        BP3 -->|"Có"| BP4["p_idx = i // 2"]
        BP4 --> BP5{"data[i] < data[p_idx]?"}
        BP5 -->|"Có"| BP6["Đổi chỗ data[i] và data[p_idx]; i = p_idx"] --> BP3
        BP5 -->|"Không"| BP_END
    end

    subgraph POP ["BinaryMinHeap.pop() - O(log N)"]
        BO1(["Start"]) --> BO2{"size <= 0?"}
        BO2 -->|"Có"| BO_ERR(["Raise IndexError"])
        BO2 -->|"Không"| BO3["min_item = data[1]; last_item = data.pop(); size -= 1"]
        BO3 --> BO4{"size > 0?"}
        BO4 -->|"Không"| BO_RET(["Return min_item"])
        BO4 -->|"Có"| BO5["data[1] = last_item; i = 1"]
        BO5 --> BO6{"left_idx = 2*i <= size?"}
        BO6 -->|"Không"| BO_RET
        BO6 -->|"Có"| BO7["Chọn smallest_idx nhỏ hơn giữa 2*i và 2*i + 1"]
        BO7 --> BO8{"data[smallest_idx] < data[i]?"}
        BO8 -->|"Có"| BO9["Đổi chỗ data[i] và data[smallest_idx]; i = smallest_idx"] --> BO6
        BO8 -->|"Không"| BO_RET
    end
```

### 3.2. `ListPriorityQueue.push()` & `pop()` (Đối chứng $O(N)$)

```mermaid
flowchart LR
    L1(["push(item)"]) --> L2["data.append(item); heap_ops += 1 - O(1)"]
    P1(["pop()"]) --> P2{"data rỗng?"}
    P2 -->|"Có"| P3(["Raise IndexError"])
    P2 -->|"Không"| P4["Quét 0..N-1 tìm best_idx nhỏ nhất - O(N)"]
    P4 --> P5["heap_ops += N; data[best_idx] = data[-1]; data.pop()"] --> P6(["Return best_item"])
```

---

## 4. Flowchart Từng Function trong `src/astar/heuristics.py`

### 4.1. `iter_neighbors_8()` & `octile_distance()`

```mermaid
flowchart TD
    subgraph NB8 ["iter_neighbors_8(grid, x, y, width, height)"]
        N0(["Start"]) --> N1["Kiểm tra 4 hướng thẳng: R, L, D, U"]
        N1 --> N2["Yield bước thẳng hợp lệ (cost = 1.0)"]
        N2 --> N3{"Mỗi hướng chéo: cả 2 ô kề góc và ô chéo đều == 0?"}
        N3 -->|"Có"| N4["Yield bước chéo (cost = sqrt(2))"]
        N3 -->|"Không"| N5["Bỏ qua (No Corner-Cutting)"]
    end

    subgraph OCT ["octile_distance(a, b)"]
        O1(["a=(ax,ay), b=(bx,by)"]) --> O2["dx = |ax - bx|, dy = |ay - by|"]
        O2 --> O3{"dx >= dy?"}
        O3 -->|"Có"| O4(["Return (dx - dy) + sqrt(2) * dy"])
        O3 -->|"Không"| O5(["Return (dy - dx) + sqrt(2) * dx"])
    end
```

### 4.2. `compute_heuristic_matrix()` & `analyze_heuristic_properties()`

```mermaid
flowchart TD
    subgraph MAT ["compute_heuristic_matrix(grid, goal, mode)"]
        M0(["Start"]) --> M1{"grid và goal hợp lệ?"}
        M1 -->|"Không"| M_INF(["Return [] hoặc ma trận inf"])
        M1 -->|"Có"| M2{"mode?"}
        M2 -->|"'octile'"| M3["Gán H[y][x] = octile_distance((x, y), goal) cho mọi ô trống"] --> M_OUT(["Return matrix"])
        M2 -->|"'exact'"| M4["Dijkstra ngược từ goal dùng 1-based BinaryMinHeap"] --> M_OUT
    end

    subgraph ANA ["analyze_heuristic_properties(grid, goal, heuristic_fn=octile_distance)"]
        A0(["Start"]) --> A1["Tính h*(u) qua compute_heuristic_matrix(grid, goal, mode='exact')"]
        A1 --> A2["Duyệt mọi ô trống u: kiểm tra h(u) <= h*(u) (Admissible) và độ chặt h/h*"]
        A2 --> A3["Duyệt mọi cạnh (u, v): kiểm tra h(u) <= c(u,v) + h(v) (Consistent)"]
        A3 --> A4(["Return HeuristicAnalysisReport; check_admissibility_and_consistency() trả (admis, consis)"])
    end
```
