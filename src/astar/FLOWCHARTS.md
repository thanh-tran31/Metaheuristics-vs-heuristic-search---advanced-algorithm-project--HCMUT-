# Flowchart Tổng & Flowchart Từng Function — Module A* (`src/astar`)

Tài liệu mô tả đầy đủ luồng điều khiển tổng thể của module `src/astar` và sơ đồ khối (flowchart) cho từng hàm/lớp cốt lõi trong `solver.py`, `heap.py` và `heuristics.py`.

---

## 1. Flowchart Tổng Toàn Bộ Module `src/astar`

```mermaid
flowchart TD
    CALL(["Caller: benchmark / test / user"]) --> API{"Hàm gọi vào"}
    API -->|"solve() / AStarSolver.solve()"| SWS["solve_with_stats()"]
    API -->|"solve_with_stats()"| SWS
    API -->|"compare_open_lists()"| CMP["Lặp 4 chế độ OPEN_LIST_MODES -> gọi solve_with_stats()"]
    API -->|"check_admissibility_and_consistency()"| ANA["analyze_heuristic_properties()"]
    API -->|"compute_heuristic_matrix()"| MAT["Tính ma trận H[y][x] theo mode"]

    SWS --> CHK_PARAM["Kiểm tra weight, tie_breaking, heap_mode và lấy h_fn"]
    CHK_PARAM --> VAL["validate_inputs(grid, start, goal)"]
    VAL -->|"Sai đầu vào"| FAIL_RES["Tạo AStarResult(path=None, cost=inf)"]
    VAL -->|"Hợp lệ"| SAME{"start == goal?"}
    SAME -->|"Có"| ZERO_RES["Tạo AStarResult(path=[start], cost=0.0)"]
    SAME -->|"Không"| DISP{"Phân nhánh theo heap_mode"}

    DISP -->|"'fast'"| F1["_run_astar_fast() - FastIntMinHeap + hot_stack"]
    DISP -->|"'decrease_key'"| F2["_run_astar_decrease_key() - IndexedMinHeap"]
    DISP -->|"'lazy_tuple'"| F3["_run_astar_lazy_tuple(use_list_pq=False) - BinaryMinHeap"]
    DISP -->|"'list_pq'"| F4["_run_astar_lazy_tuple(use_list_pq=True) - ListPriorityQueue"]

    F1 --> CORE["Dùng iter_neighbors_8() + h_fn + _reconstruct_path()"]
    F2 --> CORE
    F3 --> CORE
    F4 --> CORE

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
    S(["Start: grid, start, goal"]) --> C1{"grid là list 2D khác rỗng?"}
    C1 -->|"Không"| F(["Return False, 0, 0"])
    C1 -->|"Có"| C2{"Mọi hàng đều là list cùng độ rộng W?"}
    C2 -->|"Không"| F
    C2 -->|"Có"| C3{"start và goal là tuple độ dài 2?"}
    C3 -->|"Không"| F2(["Return False, W, H"])
    C3 -->|"Có"| C4{"sx, sy, gx, gy đều có type là int (không phải bool)?"}
    C4 -->|"Không"| F2
    C4 -->|"Có"| C5{"0 <= x < W và 0 <= y < H cho cả start, goal?"}
    C5 -->|"Không"| F2
    C5 -->|"Có"| C6{"grid[sy][sx] == 0 và grid[gy][gx] == 0 (kiểu int)?"}
    C6 -->|"Không"| F2
    C6 -->|"Có"| T(["Return True, W, H"])
```

### 2.2. `_run_astar_fast(...)` — 1-Based `FastIntMinHeap` + Đường tắt `hot_stack` (`Δf = 0`)

```mermaid
flowchart TD
    S(["Start: grid, start, goal, h_fn, use_plateau_bypass"]) --> INIT["Khởi tạo g_score=inf, parent=-1, closed=0; g_score[start]=0"]
    INIT --> PUSH0["Đóng gói start bằng pack_priority_key() và đẩy vào FastIntMinHeap; hot_stack = []"]
    PUSH0 --> LOOP{"hot_stack khác rỗng HOẶC open_heap khác rỗng?"}
    LOOP -->|"Không"| NONE(["Return AStarResult(path=None, cost=inf)"])
    LOOP -->|"Có"| PICK{"hot_stack khác rỗng?"}
    PICK -->|"Có"| POP_S["u_idx = hot_stack.pop() - O(1)"]
    PICK -->|"Không"| POP_H["entry = open_heap.pop(); tách u_idx và cur_f_int - O(log N)"]
    POP_S --> CL{"closed[u_idx] == 1?"}
    POP_H --> CL
    CL -->|"Có"| STALE["stale_pops += 1; bỏ qua bản cũ"] --> LOOP
    CL -->|"Không"| MARK["closed[u_idx] = 1"]
    MARK --> GOAL{"u_idx == goal_idx?"}
    GOAL -->|"Có"| REC["_reconstruct_path() -> Return AStarResult(path, cost=g_score[u])"]
    GOAL -->|"Không"| EXP["expanded_nodes += 1; duyệt (vx, vy, step_cost) từ iter_neighbors_8()"]
    EXP --> NB{"Còn láng giềng v chưa closed?"}
    NB -->|"Hết"| LOOP
    NB -->|"Còn v"| REL{"tentative_g + EPS < g_score[v]?"}
    REL -->|"Không"| NB
    REL -->|"Có"| UPD["Cập nhật g_score[v], parent[v]; tính f_v_int"]
    UPD --> PLAT{"use_plateau_bypass và f_v_int <= cur_f_int + 1?"}
    PLAT -->|"Có (Δf = 0)"| HS["hot_stack.append(v_idx) - O(1)"] --> NB
    PLAT -->|"Không (Δf > 0)"| HP["Đóng gói khóa nguyên -> open_heap.push(key) - O(log N)"] --> NB
```

### 2.3. `_run_astar_decrease_key(...)` — 1-Based `IndexedMinHeap` (`stale_pops = 0`)

```mermaid
flowchart TD
    S(["Start: grid, start, goal, h_fn"]) --> INIT["Khởi tạo g_score, parent, closed và open_heap = IndexedMinHeap(W*H)"]
    INIT --> PUSH0["open_heap.push_or_decrease(start_idx, start_key)"]
    PUSH0 --> LOOP{"open_heap khác rỗng?"}
    LOOP -->|"Không"| NONE(["Return AStarResult(path=None, stale_pops=0)"])
    LOOP -->|"Có"| POP["u_idx, _ = open_heap.pop_min(); closed[u_idx] = 1"]
    POP --> GOAL{"u_idx == goal_idx?"}
    GOAL -->|"Có"| REC["_reconstruct_path() -> Return AStarResult(stale_pops=0)"]
    GOAL -->|"Không"| EXP["expanded_nodes += 1; duyệt láng giềng từ iter_neighbors_8()"]
    EXP --> NB{"Còn láng giềng v chưa closed?"}
    NB -->|"Hết"| LOOP
    NB -->|"Còn v"| REL{"tentative_g + EPS < g_score[v]?"}
    REL -->|"Không"| NB
    REL -->|"Có"| DEC["Cập nhật g_score[v], parent[v]; open_heap.push_or_decrease(v_idx, key)"] --> NB
```

### 2.4. `_run_astar_lazy_tuple(...)` — `BinaryMinHeap` hoặc `ListPriorityQueue`

```mermaid
flowchart TD
    S(["Start: use_list_pq"]) --> PICK_DS{"use_list_pq == True?"}
    PICK_DS -->|"Có"| DS1["open_heap = ListPriorityQueue() - O(N) pop"]
    PICK_DS -->|"Không"| DS2["open_heap = BinaryMinHeap() - O(log N) pop"]
    DS1 --> PUSH0["push tuple (round(f,12), 0.0, 0, start_idx, 0.0)"]
    DS2 --> PUSH0
    PUSH0 --> LOOP{"open_heap khác rỗng?"}
    LOOP -->|"Không"| NONE(["Return AStarResult(path=None)"])
    LOOP -->|"Có"| POP["Pop tuple cực tiểu lấy u_idx, g_u"]
    POP --> CL{"closed[u_idx] == 1?"}
    CL -->|"Có"| STALE["stale_pops += 1"] --> LOOP
    CL -->|"Không"| MARK["closed[u_idx] = 1"]
    MARK --> GOAL{"u_idx == goal_idx?"}
    GOAL -->|"Có"| REC["_reconstruct_path() -> Return AStarResult"]
    GOAL -->|"Không"| NB["Duyệt iter_neighbors_8(): nếu tentative_g + EPS < g_score[v] thì cập nhật và push tuple mới"] --> LOOP
```

### 2.5. `_reconstruct_path()`, `compute_path_cost()`, `is_valid_grid_path()`

```mermaid
flowchart LR
    subgraph RECON ["_reconstruct_path(parent, start_idx, goal_idx, width)"]
        R1["curr = goal_idx; path = []"] --> R2{"curr != -1?"}
        R2 -->|"Có"| R3["path.append((curr % width, curr // width))"]
        R3 --> R4{"curr == start_idx?"}
        R4 -->|"Có"| R5["path.reverse() -> Return path"]
        R4 -->|"Không"| R6["curr = parent[curr]"] --> R2
        R2 -->|"Không"| R5
    end

    subgraph VALID ["is_valid_grid_path(grid, path, start, goal)"]
        V1["Kiểm tra path khác rỗng, validate_inputs(), đầu/cuối khớp start/goal"] --> V2["Mọi (x, y) nằm trong biên và grid[y][x] == 0"]
        V2 --> V3["Mọi bước liên tiếp có max(|dx|,|dy|)==1; nếu bước chéo thì 2 ô kề góc phải bằng 0"]
        V3 --> V4(["Return True / False"])
    end
```

### 2.6. `compare_open_lists()`, `AStarSolver`, `get_last_stats()`

```mermaid
flowchart LR
    C1(["compare_open_lists(grid, start, goal)"]) --> C2["Lặp mode trong ('fast', 'decrease_key', 'lazy_tuple', 'list_pq')"]
    C2 --> C3["Gọi solve_with_stats(..., heap_mode=mode)"]
    C3 --> C4(["Trả dict[mode -> AStarResult]"])

    A1(["AStarSolver(heuristic, weight, tie_breaking, heap_mode)"]) --> A2["solve() / solve_with_stats() gọi ủy quyền tới solve_with_stats()"]
    A2 --> A3["Ghi _STATE.last_stats (thread-local)"]
    A3 --> A4(["get_last_stats() đọc lại _STATE.last_stats"])
```

---

## 3. Flowchart Từng Function trong `src/astar/heap.py`

### 3.1. `compute_packing_params()` & `pack_priority_key()`

```mermaid
flowchart TD
    P0(["Input: f_int, g_val, push_order, node_idx, tie_mode"]) --> P1["compute_packing_params: idx_bits = max(20, num_cells.bit_length()), f_shift = idx_bits + 40"]
    P1 --> M{"tie_mode là gì?"}
    M -->|"'high_g'"| T1["g_scaled = round(g_val * 10^7); tie_int = MAX_TIE_INT - g_scaled"]
    M -->|"'low_g'"| T2["g_scaled = round(g_val * 10^7); tie_int = g_scaled"]
    M -->|"'fifo'"| T3["tie_int = push_order"]
    T1 --> PACK["key = (f_int << f_shift) | (tie_int << idx_bits) | node_idx"]
    T2 --> PACK
    T3 --> PACK
    PACK --> RET(["Return non-negative int key"])
```

### 3.2. `BinaryMinHeap.push(item)` & `BinaryMinHeap.pop()` (1-Based Chuẩn)

```mermaid
flowchart TD
    subgraph PUSH ["BinaryMinHeap.push(item) - O(log N)"]
        BP1(["Start: item"]) --> BP2["data.append(item); i = len(data) - 1; heap_ops += 1"]
        BP2 --> BP3{"i > 1?"}
        BP3 -->|"Không"| BP_END(["Done"])
        BP3 -->|"Có"| BP4["p_idx = i // 2"]
        BP4 --> BP5{"data[i] < data[p_idx]?"}
        BP5 -->|"Có"| BP6["Hoán vị data[i] <-> data[p_idx]; i = p_idx"] --> BP3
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
        BO6 -->|"Có"| BO7["Chọn smallest_idx giữa 2*i và 2*i + 1 (nếu tồn tại)"]
        BO7 --> BO8{"data[smallest_idx] < data[i]?"}
        BO8 -->|"Có"| BO9["Hoán vị data[i] <-> data[smallest_idx]; i = smallest_idx"] --> BO6
        BO8 -->|"Không"| BO_RET
    end
```

### 3.3. `FastIntMinHeap.push(key)` & `FastIntMinHeap.pop()` (Lính canh `data[0] = -1` & Hole-Sifting)

```mermaid
flowchart TD
    subgraph FPUSH ["FastIntMinHeap.push(key) - Sentinel Sift-Up"]
        F1(["Start: key"]) --> F2{"key < 0?"}
        F2 -->|"Có"| F_ERR(["Raise ValueError - chặn lặp vô hạn sentinel"])
        F2 -->|"Không"| F3["i = len(data); data.append(key); heap_ops += 1"]
        F3 --> F4{"key < data[p_idx := i // 2]? (dừng tự động tại data[0] = -1)"}
        F4 -->|"Có"| F5["data[i] = data[p_idx]; i = p_idx (1 phép gán)"] --> F4
        F4 -->|"Không"| F6["data[i] = key"] --> F_END(["Done"])
    end

    subgraph FPOP ["FastIntMinHeap.pop() - Floyd Hole-Sifting"]
        G1(["Start"]) --> G2{"size <= 0?"}
        G2 -->|"Có"| G_ERR(["Raise IndexError"])
        G2 -->|"Không"| G3["min_key = data[1]; last_key = data.pop(); size -= 1"]
        G3 --> G4{"size > 0?"}
        G4 -->|"Không"| G_RET(["Return min_key"])
        G4 -->|"Có"| G5["i = 1; half = size // 2"]
        G5 --> G6{"i <= half?"}
        G6 -->|"Không"| G9["data[i] = last_key"] --> G_RET
        G6 -->|"Có"| G7["Chọn con nhỏ hơn child_idx trong {2*i, 2*i + 1}"]
        G7 --> G8{"child_key < last_key?"}
        G8 -->|"Có"| G10["data[i] = child_key; i = child_idx"] --> G6
        G8 -->|"Không"| G9
    end
```

### 3.4. `IndexedMinHeap`: `push_or_decrease()`, `pop_min()`, `_sift_up()`, `_sift_down()`, `is_valid()`

```mermaid
flowchart TD
    subgraph IDEC ["IndexedMinHeap.push_or_decrease(node_idx, key)"]
        I1(["Start: node_idx, key"]) --> I2{"key >= 0 và 0 <= node_idx < len(pos)?"}
        I2 -->|"Không"| I_ERR(["Raise ValueError / IndexError"])
        I2 -->|"Có"| I3["existing = pos[node_idx]"]
        I3 --> I4{"existing == 0 (chưa có trong OPEN)?"}
        I4 -->|"Có"| I5["Append vào keys, nodes; gọi _sift_up(idx, node_idx, key); heap_ops += 1"] --> I_T(["Return True"])
        I4 -->|"Không"| I6{"key < keys[existing]?"}
        I6 -->|"Có"| I7["Gọi _sift_up(existing, node_idx, key); decrease_key_count += 1"] --> I_T
        I6 -->|"Không"| I_F(["Return False (giữ nguyên)"])
    end

    subgraph IPOP ["IndexedMinHeap.pop_min()"]
        J1(["Start"]) --> J2{"size <= 0?"}
        J2 -->|"Có"| J_ERR(["Raise IndexError"])
        J2 -->|"Không"| J3["Lấy min_node=nodes[1], min_key=keys[1]; đặt pos[min_node]=0"]
        J3 --> J4["Pop phần tử cuối last_node, last_key; size -= 1"]
        J4 --> J5{"size > 0?"}
        J5 -->|"Có"| J6["Gọi _sift_down(1, last_node, last_key, size) đồng bộ mảng pos[]"] --> J7(["Return min_node, min_key"])
        J5 -->|"Không"| J7
    end
```

### 3.5. `ListPriorityQueue.push()` & `ListPriorityQueue.pop()` (Đối chứng $O(N)$)

```mermaid
flowchart LR
    L1(["push(item)"]) --> L2["data.append(item); heap_ops += 1 - O(1)"]
    P1(["pop()"]) --> P2{"data rỗng?"}
    P2 -->|"Có"| P3(["Raise IndexError"])
    P2 -->|"Không"| P4["Duyệt tuyến tính 0..N-1 tìm best_idx nhỏ nhất - O(N)"]
    P4 --> P5["heap_ops += N; thay data[best_idx] = data[-1]; data.pop()"] --> P6(["Return best_item"])
```

---

## 4. Flowchart Từng Function trong `src/astar/heuristics.py`

### 4.1. `iter_neighbors_8(grid, x, y, width, height)` — Quy tắc chống cắt góc

```mermaid
flowchart TD
    N0(["Start: grid, x, y, width, height"]) --> N1["Kiểm tra 4 ô kề thẳng: free_right, free_left, free_down, free_up"]
    N1 --> N2["Yield các hướng thẳng hợp lệ (cost = 1.0) TRƯỚC"]
    N2 --> N3{"free_right AND free_down AND grid[y+1][x+1] == 0?"}
    N3 -->|"Có"| Y1["Yield (x+1, y+1, sqrt(2))"]
    N3 -->|"Không"| N4{"Tương tự cho 3 góc chéo còn lại (RU, LD, LU)"}
    Y1 --> N4
    N4 -->|"Cả 2 ô kề góc và ô chéo đều = 0"| Y2["Yield ô chéo (cost = sqrt(2))"]
    N4 -->|"Có ô kề bị chặn = 1"| SKIP["Bỏ qua (No Corner-Cutting)"]
    Y2 --> END(["Kết thúc generator"])
    SKIP --> END
```

### 4.2. `octile_distance(a, b)` & `get_heuristic_fn(heuristic)`

```mermaid
flowchart LR
    subgraph OCT ["octile_distance(a, b)"]
        O1(["a=(ax,ay), b=(bx,by)"]) --> O2["dx = |ax - bx|, dy = |ay - by|"]
        O2 --> O3{"dx >= dy?"}
        O3 -->|"Có"| O4(["Return (dx - dy) + sqrt(2) * dy"])
        O3 -->|"Không"| O5(["Return (dy - dx) + sqrt(2) * dx"])
    end

    subgraph GET ["get_heuristic_fn(heuristic)"]
        G1{"heuristic là callable?"} -->|"Có"| G2(["Return chính hàm đó"])
        G1 -->|"Không"| G3["Tra HEURISTIC_REGISTRY[name.lower()]"]
        G3 -->|"Tìm thấy"| G4(["Return hàm tương ứng"])
        G3 -->|"Không thấy"| G5(["Raise ValueError"])
    end
```

### 4.3. `analyze_heuristic_properties(grid, goal, heuristic)` & `check_admissibility_and_consistency()`

```mermaid
flowchart TD
    A0(["Start: grid, goal, heuristic"]) --> A1["Tính khoảng cách thực h*(u) bằng compute_heuristic_matrix(grid, goal, mode='exact')"]
    A1 --> A2["Kiểm tra điều kiện biên h(goal, goal) == 0"]
    A2 --> A3["Duyệt mọi ô trống u = (x, y) trên grid"]
    A3 --> A4{"h*(u) hữu hạn?"}
    A4 -->|"Có"| A5["Kiểm tra Admissible: over = h(u) - h*(u); nếu over > EPS tăng admissibility_violations; cộng dồn h(u)/h*(u)"]
    A4 -->|"Không"| A6["Duyệt mọi cạnh (u, v, cost) từ iter_neighbors_8()"]
    A5 --> A6
    A6 --> A7["Kiểm tra Consistent: diff = h(u) - (cost + h(v)); nếu diff > EPS tăng consistency_violations"]
    A7 --> A8{"Còn ô trống chưa duyệt?"}
    A8 -->|"Có"| A3
    A8 -->|"Không"| A9(["Return HeuristicAnalysisReport(is_admissible, is_consistent, mean_tightness, max_over, max_tri)"])
    A9 --> A10(["check_admissibility_and_consistency() trả (is_admissible, is_consistent)"])
```

### 4.4. `compute_heuristic_matrix(grid, goal, mode)`

```mermaid
flowchart TD
    M0(["Start: grid, goal, mode"]) --> M1{"grid rỗng hoặc goal không hợp lệ / bị chặn?"}
    M1 -->|"Có"| M_INF(["Return [] hoặc ma trận toàn inf"])
    M1 -->|"Không"| M2{"Phân nhánh theo mode"}
    M2 -->|"'octile' / 'euclidean' / 'chebyshev' / 'manhattan'"| M3["Duyệt mọi ô trống (x, y): matrix[y][x] = h_fn((x, y), goal)"] --> M_OUT(["Return matrix H[y][x]"])
    M2 -->|"'bfs'"| M4["Khởi tạo deque([goal]), matrix[gy][gx]=0; BFS 8 hướng (+1 mỗi bước)"] --> M_OUT
    M2 -->|"'exact'"| M5["Dijkstra ngược từ goal dùng 1-based IndexedMinHeap với chi phí 1.0 / sqrt(2)"] --> M_OUT
    M2 -->|"Khác"| M_ERR(["Raise ValueError"])
```
