# Ant Colony Optimization: tìm đường trên lưới 2D có vật cản

Dec 19, 2026 · @Kaiuday

## 1. Giới thiệu

Phần này trình bày cách nhóm cài đặt Ant Colony Optimization (ACO) để tìm đường trên lưới 8 hướng. Vì bài toán đã có lời giải tối ưu bằng Dijkstra hay A\*, câu hỏi ở đây không phải ACO có giải được hay không, mà là đường của nó dài hơn tối ưu bao nhiêu, chạy mất bao lâu, và pheromone thực sự đóng góp được gì.

Bản cài đặt dựa trên Ant System của Dorigo và cộng sự [1]. Mỗi con kiến chọn bước dựa trên hai tín hiệu: lượng pheromone trên cạnh và khoảng cách còn lại tới đích. Khác với bản gốc, khi gặp ngõ cụt kiến không bị loại mà lùi lại và thử ô khác. Nhờ vậy, chỉ cần điểm đầu và điểm đích liên thông là con kiến nào cũng tới được đích.

Với cấu hình cơ bản, đường tốt nhất trong 30 lượt chạy dài hơn tối ưu 4,52% trên bản đồ Random, nhưng tới 22,37% trên Maze. Trên Maze, kiến cũng phải làm nhiều việc hơn hẳn, như số lượt xét ô ở mục 8 cho thấy.

## 2. Mô hình bài toán và độ khó

**Đầu vào.** Một lưới H × W, mỗi ô là ô trống (0) hoặc vật cản (1), cùng hai ô trống s (điểm đầu) và t (điểm đích). Tọa độ viết theo (x, y), tức (cột, hàng).

**Đồ thị.** Mỗi ô trống là một đỉnh, nối với các ô kề theo 8 hướng. Bước chéo chỉ được phép khi cả hai ô ngang và dọc bên cạnh đều trống, để đường đi không cắt qua góc vật cản. Bước ngang hoặc dọc tốn 1, bước chéo tốn √2.

**Đầu ra và mục tiêu.** Một dãy ô P đi từ s tới t, trong đó mỗi cặp ô liên tiếp là một cạnh hợp lệ. Mục tiêu là tổng chi phí cạnh nhỏ nhất:

$$
L(P)=\sum_{(u,v)\in P} c(u,v),\qquad c(u,v)\in\{1,\sqrt{2}\}.
$$

Nếu s trùng t, solver trả về [s]. Nếu t không nằm trong vùng liên thông của s, hoặc cấu hình không cho con kiến nào chạy, solver trả về None.

**Độ khó.** Đây là bài toán đường đi ngắn nhất trên đồ thị có trọng số dương, thuộc lớp P: Dijkstra với heap nhị phân giải được trong O((\|V\| + \|E\|) log \|V\|). Vì luôn biết được lời giải tối ưu, nhóm đo chất lượng của ACO bằng phần trăm chênh lệch so với tối ưu:

$$
\mathrm{Gap}(\%)=100\left(\frac{L(P)}{L^*}-1\right).
$$

trong đó L\* là chi phí tối ưu trên chính đồ thị lưới mà ACO dùng.

## 3. Thuật toán

### 3.1 Dựng đường của một kiến

Mỗi con kiến bắt đầu với stack chứa s và tập seen chứa s. Ở mỗi bước, kiến nhìn các ô kề hợp lệ của ô trên đỉnh stack, bỏ qua những ô đã có trong seen, rồi chọn ngẫu nhiên một ô v với xác suất:

$$
P(u\to v)=\frac{\tau_{u,v}^{\alpha}\eta_v^{\beta}}{\sum_{k\in C}\tau_{u,k}^{\alpha}\eta_k^{\beta}},\qquad \eta_v=\frac{1}{1+h(v)}.
$$

Ở đây h(v) là khoảng cách octile từ v tới đích, tính như thể không có vật cản: h = max(dx, dy) + (√2 − 1) × min(dx, dy), với dx, dy là độ lệch theo hai trục. α quyết định kiến tin vào pheromone tới đâu, còn β quyết định kiến tin vào khoảng cách tới đâu.

Nếu không còn ô kề nào chưa thăm, kiến bỏ ô cuối khỏi stack nhưng vẫn giữ nó trong seen, nên sẽ không quay lại ngõ cụt đó nữa. Nói cách khác, mỗi con kiến là một lần duyệt theo chiều sâu (DFS), chỉ khác ở chỗ thứ tự thử các ô kề được rút ngẫu nhiên theo trọng số. Khi kiến chạm đích, nội dung stack chính là một đường đơn từ s tới t.

### 3.2 Pheromone

Pheromone trên cạnh được viết là τ(u,v) = 1 + B(u,v), trong đó B là phần do kiến rải thêm, ban đầu bằng 0 và dùng chung cho cả hai chiều của cạnh. Trong một vòng, các kiến chạy lần lượt nhưng cùng đọc giá trị B của đầu vòng. B chỉ được cập nhật sau khi mọi con kiến đã đi xong:

$$
B_{\mathrm{mới}}(e)=(1-\rho)B_{\mathrm{cũ}}(e)+\sum_{P\ni e}\frac{Q}{L(P)}.
$$

Mỗi đường tới đích rải Q/L(P) lên từng cạnh của nó, nên đường càng ngắn thì mỗi cạnh nhận càng nhiều. Chỉ phần B bay hơi, còn mức nền 1 giữ nguyên, nên τ không bao giờ xuống dưới 1 và không cạnh nào bị bỏ quên hẳn. Với biến thể Elitist, cuối mỗi vòng đường tốt nhất từ đầu tới giờ được rải thêm e × Q/L\_best trên từng cạnh. Đặt e = 0 thì quay về bản cơ bản.

### 3.3 Tác động của β và miền số an toàn

β = 32 nghe có vẻ rất lớn so với các giá trị 2 đến 5 hay gặp, nhưng có lý do. Khi đích còn xa, hai ô kề nhau có khoảng cách octile gần bằng nhau, chẳng hạn tỉ số heuristic chỉ là 32/31. Với β = 2, trọng số của hai ô chỉ chênh khoảng 1,07 lần, gần như chọn đều. Với β = 32, mức chênh là 2,76 lần, đủ để kiến có hướng đi rõ ràng. Mục 6 kiểm tra lựa chọn này bằng thực nghiệm.

**Cách tính trọng số.** Trong code, solver dùng η tương đối (1 + h(u))/(1 + h(v)) thay cho 1/(1 + h(v)). Mọi ứng viên tại u đều được nhân cùng một hệ số nên phân phối xác suất không đổi, nhưng giá trị luôn nằm quanh 1 thay vì rất nhỏ khi ở xa đích. Vì hai ô kề chỉ chênh octile tối đa √2, η nằm trong khoảng 1/3 đến 3. Với miền tham số cho phép, trọng số dương nhỏ nhất không dưới 3^−128 và tổng của tám ứng viên dưới 10^210. Cả hai đều nằm gọn trong phạm vi của float 64 bit, nên không cần cơ chế chống tràn số riêng.

### 3.4 Mã giả

```text
ACO(grid, s, t, m, R):
    nếu s = t: trả [s]
    nếu m = 0 hoặc R = 0: trả None
    B ← rỗng, best ← None
    lặp R vòng:
        với mỗi kiến:
            tạo RNG theo seed, vòng và chỉ số kiến
            stack ← [s], seen ← {s}
            khi stack còn phần tử và ô cuối khác t:
                C ← các ô kề hợp lệ của ô cuối, chưa thuộc seen
                nếu C rỗng: lấy ô cuối khỏi stack
                nếu có ứng viên: lấy mẫu một ô, thêm vào stack và seen
            nếu tới t: chấm đường, cập nhật best và cộng lượng rải
        nếu e > 0 và đã có best: rải thêm trên các cạnh của best
        bay hơi B, cộng lượng rải rồi ghi chi phí của best
    trả best
```

![Các bước trong một vòng ACO](aco-report-figures/01-luong-aco.png)

Hình 1. Trình tự xử lý một vòng ACO.

## 4. Phân tích thuật toán

Trong phần này, Vᵣ là số ô tới được từ s, m là số kiến mỗi vòng và R là số vòng.

### 4.1 Bất biến đường đi

Trong suốt quá trình kiến đi, stack luôn thỏa ba điều: phần tử đầu là s, hai ô liên tiếp tạo thành cạnh hợp lệ, và không ô nào xuất hiện hai lần. Thêm ô giữ nguyên ba điều này vì kiến chỉ thêm ô kề chưa thăm. Quay lui cũng vậy vì nó chỉ bỏ ô cuối. Vì thế khi kiến chạm t, stack là một đường đơn hợp lệ từ s tới t.

### 4.2 Điều kiện dừng

Một ô được đánh dấu ngay khi vào stack và giữ dấu đó kể cả sau khi bị lấy ra, nên mỗi ô vào stack nhiều nhất một lần. Stack bắt đầu với s, do đó một con kiến có tối đa Vᵣ − 1 lần tiến và Vᵣ lần lùi, tổng cộng không quá 2Vᵣ − 1 bước. Kiến luôn dừng, dù có tới đích hay không.

### 4.3 Tính đầy đủ

Với m ≥ 1 và R ≥ 1, nếu t liên thông với s thì ngay con kiến đầu tiên đã tìm ra đường, không phụ thuộc may rủi. Kiến chỉ dừng khi gặp t hoặc khi stack rỗng. Stack rỗng nghĩa là mọi ô đã lấy ra đều không còn hàng xóm nào chưa thăm, tức kiến đã đi hết vùng liên thông của s giống như DFS. Nếu đến lúc đó t vẫn chưa được thăm thì t nằm ngoài vùng này.

Solver giữ đường có chi phí thấp nhất mà các kiến đã tìm được. Nếu giữ nguyên dữ liệu và seed, tăng số vòng chỉ có thể giảm hoặc giữ nguyên chi phí đang giữ. Sau số vòng hữu hạn, đường trả về vẫn có thể dài hơn đường tối ưu.

### 4.4 Hội tụ của chi phí tốt nhất

Gọi L_best(R) là chi phí thấp nhất tìm được sau R vòng và L\* là chi phí tối ưu trên lưới. Ta xét xác suất L_best(R) đạt L\* khi R tăng, với ít nhất một kiến mỗi vòng, s khác t, tồn tại đường tối ưu P\* và ρ > 0. Lập luận dùng cận trên và dưới của pheromone, tương tự cách Stützle và Dorigo [2] phân tích hội tụ.

- **Cận dưới.** Vì B ≥ 0 nên τ luôn lớn hơn hoặc bằng 1.

- **Cận trên.** Mọi đường đều có chi phí ít nhất L\*, nên kể cả phần elite, mỗi vòng một cạnh nhận không quá (m + e)Q/L\*. Do bay hơi theo hệ số ρ, B không vượt quá (m + e)Q/(ρL\*).

- **Heuristic dương.** Trên lưới hữu hạn, tỉ số heuristic luôn dương và bị chặn trên.

Ở mỗi bước dọc theo P\*, ô kế tiếp của đường này vẫn chưa được thăm và có trọng số dương. Nhân các cận dưới của xác suất chọn đúng bước cho ta một cận p\_min > 0 cho xác suất một kiến đi đúng P\*, kể cả khi đã biết kết quả của các kiến trước. Với m kiến mỗi vòng, xác suất gặp P\* sau R vòng thỏa:

$$
\Pr[\text{đã gặp }P^*]\ge 1-(1-p_{\min})^{mR}\xrightarrow[R\to\infty]{}1.
$$

Khi tìm được P\*, solver giữ chi phí L\* ở mọi vòng sau. Vì thế trong mô hình xác suất, xác suất L_best(R) đạt L\* tiến tới 1. Pheromone điều chỉnh xác suất chọn bước qua từng vòng. Đại lượng được chứng minh hội tụ là chi phí tốt nhất. Cận p\_min có thể rất nhỏ và bộ lấy mẫu trong code dùng số thực hữu hạn. Với 15 vòng, chất lượng nghiệm được đánh giá bằng gap và đồ thị chi phí theo thời gian.

### 4.5 Độ phức tạp

Stack và seen chứa tối đa Vᵣ ô, còn pheromone được lưu trong bảng băm theo cạnh. Mỗi bước xét tối đa tám ô kề, mỗi lần tra bảng tốn O(1) kỳ vọng. Các kiến chạy tuần tự: đường của kiến này được chấm xong trước khi kiến sau xuất phát.

| Phần việc | Thời gian trường hợp xấu | Bộ nhớ phụ |
| --- | --- | --- |
| Kiểm tra đầu vào | O(HW) | O(1) |
| Dựng một đường | O(Vᵣ) | O(Vᵣ) cho stack và seen |
| Xử lý pheromone | O(mVᵣ) mỗi vòng | O(Vᵣ) cho bonus và lượng rải |
| Một vòng (m kiến) | O(mVᵣ) | O(Vᵣ) khi chạy tuần tự |
| Toàn bộ (R vòng) | O(HW + RmVᵣ) | O(Vᵣ + R), gồm lịch sử |

Trường hợp xấu O(mVᵣ) mỗi vòng xảy ra khi kiến phải quay lui qua gần hết bản đồ. Mục 8 đo số lượt xét ô, số ứng viên và thời gian chạy để xem điều này thể hiện ra sao trên hai loại địa hình.

## 5. Thiết lập thực nghiệm

**Dữ liệu.** Hai bản đồ 32 × 32 từ MovingAI [4]: random-32-32-20 (vật cản rải ngẫu nhiên) và maze-32-32-2 (mê cung). Điểm đầu và đích lấy từ các file scenario đi kèm.

**Cấu hình.** Mọi lượt chạy dùng 12 kiến, 15 vòng, ρ = 0,2 và Q = 10. Cách chọn α, β và hệ số elite được trình bày ở mục 6.

**Tái lập.** Mỗi con kiến có bộ sinh số ngẫu nhiên riêng, khởi tạo từ seed của lần chạy, số thứ tự vòng và số thứ tự kiến. Pheromone chỉ được cập nhật ở cuối vòng, nên cùng một seed luôn cho cùng một kết quả. Trên tập báo cáo, mỗi cấu hình chạy 30 seed cho mỗi ca.

**Đo đạc.** Runtime được đo quanh lời gọi solve(), gồm cả kiểm tra lưới và tìm đường. Việc đọc file, tạo solver và kiểm tra đường đầu ra nằm ngoài phần đo. L\* lấy từ độ dài tối ưu ghi trong file scenario.

**Môi trường.** Intel Core i5-9300H (4 lõi, 8 luồng logic), Windows 10, Python 3.12.3, chỉ dùng thư viện chuẩn.

Các bộ đếm được hiểu như sau. Một lượt chấm đường là một lần tính chi phí cho một đường hoàn chỉnh. Một lượt xét ô là một lần duyệt danh sách hàng xóm của ô trên đỉnh stack. Số ứng viên là số ô kề chưa thăm được tính trọng số. Bộ đếm được làm mới ở mỗi lần gọi solve().

## 6. Chọn α và β

Nhóm sàng lọc 16 cặp (α, β) ở lần khảo sát sơ bộ rồi thử các ứng viên tốt nhất trên các ca khác. Cặp (1, 32) đạt gap trung bình thấp nhất, 9,35%, nên được chọn làm cấu hình ACO cơ bản cho các phép đo chính.

| Giai đoạn | Scenario | Các ca | Seed | Mục đích |
| --- | --- | --- | --- | --- |
| Sàng lọc | random-2 | 4 ca trên 2 map | 0–2 | Thử 16 tổ hợp α ∈ {0; 0,5; 1; 2} × β ∈ {16; 24; 32; 48} |
| Kiểm tra | random-3 | 4 ca khác | 10–15 | So 5 cấu hình ứng viên |
| Minh họa | random-1 | ca đầu tiên mỗi map | 0–29 | Đo đường và runtime ở mục 7–9 |

Ở vòng sàng lọc, (2, 16) đứng đầu với gap 25,47%. Vòng kiểm tra lấy ba cặp α dương tốt nhất từ vòng sàng lọc, thêm (1, 24) làm mốc và (0, 48) để xem bỏ pheromone thì kết quả ra sao.

| (α, β) | Random | Maze | Gap trung bình |
| --- | --- | --- | --- |
| (1, 32) | 4,22% | 14,48% | 9,35% |
| (2, 24) | 5,46% | 15,13% | 10,29% |
| (1, 24) | 6,17% | 15,78% | 10,98% |
| (0, 48) | 4,96% | 17,25% | 11,10% |
| (2, 16) | 7,54% | 16,39% | 11,96% |

![Ma trận xếp hạng tham số](aco-report-figures/02-luoi-tham-so.png)

Hình 2. Gap trung bình (%) của 16 cặp tham số ở vòng sàng lọc.

Điều đáng chú ý là (2, 16), cặp dẫn đầu vòng sàng lọc, lại đứng cuối ở vòng kiểm tra. Thứ hạng thay đổi khá nhiều khi đổi ca, đó là lý do nhóm chọn tham số dựa trên tập kiểm tra. Ngoài ra, ở cả năm cấu hình, gap trên Maze đều cao hơn trên Random, khoảng 2 đến 4 lần.

**So sánh ghép cặp.** Trên 24 cặp cùng ca và seed, (1, 32) cho đường ngắn hơn (1, 24) ở 10 lượt, bằng nhau ở 9 lượt và dài hơn ở 5 lượt. Bỏ các cặp bằng nhau, kiểm định Wilcoxon hai phía (hoán vị dấu) cho W = 38 và p = 0,223. Như vậy (1, 32) được chọn vì có gap trung bình thấp nhất, nhưng chưa thể nói nó tốt hơn (1, 24) một cách có ý nghĩa thống kê.

**Ablation pheromone.** Để tách riêng tác dụng của pheromone, nhóm so (1, 32) với (0, 32), hai cấu hình chỉ khác nhau ở α. Trên bốn ca kiểm tra, trung bình gap trung vị là 9,94% khi có pheromone và 11,43% khi không có.

Với biến thể Elitist, nhóm thử e = 0, 1, 3, 5 trên bốn ca sàng lọc và chọn e = 3. Chạy 30 seed trên mỗi ca kiểm tra, Elitist đạt trung bình gap trung vị 8,44%. Mức giảm trên Maze lớn hơn trên Random: gap trung bình của các trung vị trên Maze giảm từ 15,48% xuống 12,85%.

| Cấu hình | Random | Maze | Gap trung bình |
| --- | --- | --- | --- |
| ACO cơ bản | 4,41% | 15,48% | 9,94% |
| Elitist (e = 3) | 4,03% | 12,85% | 8,44% |
| Không pheromone (α = 0) | 5,97% | 16,89% | 11,43% |

## 7. Kết quả trên Random và Maze

Trên ca đầu tiên của file random-1 ở mỗi bản đồ, ACO cơ bản với (α, β) = (1, 32) tìm được đường ở cả 30 lượt chạy, đúng như tính đầy đủ ở mục 4.3. Bảng dưới ghi cả đường tốt nhất lẫn trung vị, vì với một thuật toán ngẫu nhiên, độ dao động giữa các seed cũng quan trọng như kết quả tốt nhất.

| Map | Hợp lệ | L\* (ô) | Tốt nhất (ô) | Gap tốt nhất | Trung vị [Q1–Q3] (ô) |
| --- | --- | --- | --- | --- | --- |
| Random | 30/30 | 31,31 | 32,73 | 4,52% | 34,73 [34,55–35,56] |
| Maze | 30/30 | 64,31 | 78,70 | 22,37% | 85,87 [83,04–87,22] |

![Hai đường ACO trên Random và Maze](aco-report-figures/03-duong-di.png)

Hình 3. Đường ACO ngắn nhất trong 30 seed trên Random và Maze. S và G là điểm đầu và đích. Nét đứt là mốc đường tối ưu trên lưới.

**Ảnh hưởng của địa hình.** Trên Maze, khoảng cách octile giữa s và t chỉ là 30,80 ô, trong khi đường ngắn nhất thật dài 64,31 ô: muốn tới đích phải đi vòng ra xa trước. Octile không biết có tường, nên những bước trông như gần đích hơn lại thường dẫn kiến vào nhánh cụt. Số lượt xét ô ở mục 8 trên Maze gấp khoảng 8 lần Random, phản ánh đúng điều này.

**Tốt nhất và trung vị.** Ở lần khảo sát sơ bộ, β = 24 cho trung vị 35,31 ô trên Random và 88,82 ô trên Maze. Khi tăng β lên 32, trung vị giảm trên cả hai ca, còn đường tốt nhất dài thêm lần lượt 0,83 và 0,49 ô. Khoảng tứ phân vị (Q3 − Q1) giảm từ 1,85 xuống 1,01 ô trên Random và từ 4,27 xuống 4,18 ô trên Maze. Mức thu hẹp rõ hơn trên ca Random.

Cần lưu ý rằng hai ca minh họa này từng xuất hiện trong lần khảo sát β sơ bộ, nên kết quả có thể hơi lạc quan. Việc chọn tham số ở mục 6 chỉ dùng các ca khác.

## 8. Thời gian chạy

### 8.1 Runtime và profiling

Thời gian trung vị của ACO cơ bản là 94,94 ms trên Random và 475,17 ms trên Maze, tức Maze chậm hơn khoảng 5 lần. Theo profiling, phần lớn thời gian nằm ở bước kiến dựng đường trên cả hai bản đồ.

| Map | Runtime trung vị [Q1–Q3] (ms) | Đánh giá ứng viên | Lượt xét ô kề | Dựng đường | Bộ nhớ đỉnh (MiB) |
| --- | --- | --- | --- | --- | --- |
| Random | 94,94 [91,40–99,28] | 30.576 | 8.561 | 89,1% | 0,06 |
| Maze | 475,17 [463,10–493,77] | 124.370 | 68.406 | 96,2% | 0,12 |

Runtime và các bộ đếm là trung vị qua 30 seed. Profiling và bộ nhớ đỉnh (lượng cấp phát Python theo tracemalloc) được đo riêng với seed 0.

Trong cả 30 seed của mỗi ca, mỗi lượt chạy đều dựng và chấm chi phí cho 180 đường. Trung vị số lượt xét ô trên mỗi đường là khoảng 48 trên Random và 380 trên Maze. Tính trên cả lượt chạy, số lượt xét ô trên Maze gấp khoảng 8 lần Random (68.406 so với 8.561), số ứng viên được tính trọng số gấp 4,1 lần và thời gian gấp 5 lần. Một lượt xét ô có thể có rất ít ứng viên, hoặc không có ứng viên nếu kiến phải quay lui.

### 8.2 Runtime theo kích thước lưới

Để xem runtime tăng thế nào theo kích thước, nhóm đo trên các lưới vuông trống 8 × 8, 16 × 16, 24 × 24 và 32 × 32, với điểm đầu và đích ở hai góc đối diện. Mỗi kích thước chạy 30 seed với 12 kiến và 15 vòng.

| Lưới | Số ô | Runtime trung vị [Q1–Q3] (ms) |
| --- | --- | --- |
| 8 × 8 | 64 | 20,17 [19,51–21,06] |
| 16 × 16 | 256 | 45,35 [41,75–47,13] |
| 24 × 24 | 576 | 72,92 [70,73–76,32] |
| 32 × 32 | 1.024 | 120,10 [116,19–125,75] |

![Runtime theo số ô](aco-report-figures/04-runtime.png)

Hình 4. Runtime theo số ô trên trục log–log. Điểm biểu diễn trung vị, còn thanh dọc biểu diễn khoảng Q1–Q3.

Khi số ô tăng 16 lần, từ 64 lên 1.024, runtime trung vị chỉ tăng khoảng 5,96 lần, từ 20,17 ms lên 120,10 ms, ứng với độ dốc khoảng 0,64 trên đồ thị log–log. Con số này thấp hơn nhiều so với cận xấu nhất (độ dốc 1) và có thể giải thích được. Trên lưới trống, β lớn khiến kiến đi gần như thẳng theo đường chéo và hầu như không quay lui, nên số ô mỗi kiến ghé tỉ lệ với cạnh lưới, tức khoảng √Vᵣ, cho độ dốc 0,5. Phần vượt lên 0,64 nhiều khả năng đến từ bước kiểm tra đầu vào O(HW) và những lần kiến đi lệch khỏi đường chéo.

Cận xấu nhất chỉ lộ ra khi kiến phải duyệt gần hết bản đồ, như trên mê cung. Bốn kích thước lưới trống ở đây chưa đủ để kiểm tra trường hợp đó.

## 9. Chi phí theo thời gian

Để thấy ACO cải thiện nghiệm nhanh đến đâu, nhóm theo dõi lượt chạy seed 0 trên mỗi bản đồ và ghi lại thời điểm mỗi khi có con kiến tìm được đường ngắn hơn đường đang giữ.

| Map | Thời gian tới đường đầu | Chi phí ban đầu (ô) | Chi phí cuối (ô) | Giảm |
| --- | --- | --- | --- | --- |
| Random | 1,24 ms | 105,60 | 36,73 | 65,2% |
| Maze | 5,41 ms | 107,91 | 88,36 | 18,1% |

![Chi phí tốt nhất theo thời gian](aco-report-figures/05-chi-phi-theo-thoi-gian.png)

Hình 5. Độ dài nghiệm tốt nhất theo thời gian trong lượt seed 0. Nét đứt là chi phí tối ưu trên lưới.

Với seed 0, đường đầu tiên được tìm thấy sau 1,24 ms trên Random và 5,41 ms trên Maze. Sau 15 vòng, chi phí tốt nhất giảm 65,2% trên Random và 18,1% trên Maze so với đường đầu tiên. Đồ thị mô tả tiến trình cải thiện của một lượt chạy trên mỗi bản đồ. Để đánh giá tác động của việc tăng số vòng lên Maze, cần đo cùng ca với các số vòng khác nhau.

## 10. Hạn chế và hướng cải tiến

- **Phạm vi bản đồ.** Mỗi họ MovingAI chỉ có một bản đồ đại diện. Nhiều cặp đầu–đích giúp thấy được khác biệt giữa các ca, nhưng muốn kết luận cho cả họ bản đồ thì cần thêm bản đồ độc lập.

- **Cấu hình cố định.** Mọi bảng đều dùng 12 kiến, 15 vòng, ρ = 0,2 và Q = 10. Ảnh hưởng của các tham số này chưa được khảo sát.

- **Đóng góp của pheromone còn nhỏ.** Bỏ pheromone mà giữ nguyên β chỉ làm gap trung bình tăng từ 9,94% lên 11,43%. Với β lớn, heuristic vẫn quyết định phần lớn lựa chọn của kiến, và bốn ca kiểm tra còn quá ít để khẳng định chắc chắn.

Một số hướng có thể làm tiếp:

- **Rải thêm pheromone.** Elitist e = 3 đã được cài và giảm gap trung bình từ 9,94% xuống 8,44%, chủ yếu nhờ Maze. Bước tiếp theo là thử MAX–MIN Ant System, chỉ cho đường tốt nhất rải pheromone và chặn τ trong [τ\_min, τ\_max].

- **Rút ngắn đường đã tìm.** Có thể nối tắt giữa hai điểm trên đường khi chúng nhìn thấy nhau (line of sight). Khi đó đường không còn đi theo tám hướng mà thuộc mô hình any-angle, nên cần ghi rõ khi so với tối ưu trên lưới.

- **Đổi heuristic chọn bước.** Thay vì chỉ dùng khoảng cách còn lại, có thể dựa vào cả chi phí cạnh và mức giảm khoảng cách sau mỗi bước, rồi đo xem kiến có bớt đi vòng trên Maze hay không.

## 11. Kết luận

Nhóm đã cài đặt một biến thể Ant System trong đó mỗi con kiến là một DFS có trọng số. Nhờ quay lui, thuật toán luôn tìm được đường khi điểm đầu và đích liên thông, và mỗi con kiến không tốn quá 2Vᵣ − 1 bước.

Trên hai ca minh họa, đường tốt nhất dài hơn tối ưu 4,52% trên Random và 22,37% trên Maze. Cùng số đường được dựng, số lượt xét ô trên Maze cao hơn khoảng 8 lần. Elitist giảm gap trong nhóm ca kiểm tra, rõ nhất ở Maze. Kết quả cho thấy chất lượng và thời gian chạy thay đổi đáng kể theo cấu trúc bản đồ. Đây là lý do nhóm xem kết quả theo từng họ bản đồ khi liên hệ với định lý No Free Lunch [3].

## Tài liệu tham khảo

[1] M. Dorigo, V. Maniezzo, A. Colorni (1996). The Ant System: Optimization by a colony of cooperating agents. IEEE Transactions on Systems, Man, and Cybernetics, Part B, 26(1), 29–41.

[2] T. Stützle, M. Dorigo (2002). A Short Convergence Proof for a Class of Ant Colony Optimization Algorithms. IEEE Transactions on Evolutionary Computation, 6(4), 358–365.

[3] D. H. Wolpert, W. G. Macready (1997). No Free Lunch Theorems for Optimization. IEEE Transactions on Evolutionary Computation, 1(1), 67–82.

[4] N. Sturtevant (2012). Benchmarks for Grid-Based Pathfinding. IEEE Transactions on Computational Intelligence and AI in Games, 4(2), 144–148.

## Dữ liệu và tái lập

Từ thư mục gốc của repo, chạy `python -m experiments.aco_benchmark` để chạy lại các phép đo ACO cơ bản, Elitist và ablation. Kết quả được ghi vào [results.json](aco-benchmark/results.json). Thư mục output/aco-benchmark cũng lưu dữ liệu của lần khảo sát sơ bộ: [aco-alpha-beta-sweep.json](aco-benchmark/aco-alpha-beta-sweep.json) cho phép quét α, β và kiểm định ghép cặp, [routes-beta32.json](aco-benchmark/routes-beta32.json) cho so sánh β = 24 với β = 32 trên hai ca minh họa. Hai tệp khảo sát lưu kết quả từ phiên bản ACO trước đó. Lệnh trên chạy các phép đo chính bằng solver hiện tại.

## Khai báo sử dụng AI

Nhóm dùng Codex để hỗ trợ viết script đo, kiểm tra số liệu, vẽ hình, dàn trang và biên tập, và dùng Claude để review mã nguồn và biên tập văn bản. Thiết kế thuật toán và các thí nghiệm do nhóm tự lựa chọn.
