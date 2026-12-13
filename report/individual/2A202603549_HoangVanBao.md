# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- **Họ tên** Hoàng Văn Bảo
- **MSSV** `2A202603549` · **Mã buổi** `CS11`
- **Repo** [BaoAIuet/K5-L3-DAY26-HoangVanBao-2A202603549-VLMVLA-ROBOT](https://github.com/BaoAIuet/K5-L3-DAY26-HoangVanBao-2A202603549-VLMVLA-ROBOT)

Các thí nghiệm chạy trong mô phỏng 2D NumPy và MuJoCo Franka Panda. Mỗi tập có 5 seed sinh từ MSSV và mã buổi. `choose()` xếp các cấu hình trên tuning theo số lượt thành công giảm dần, số lượt va chạm tăng dần, số takeover trung bình tăng dần rồi đến giá trị cấu hình để phân xử hòa. TN A, B và C chỉ đánh giá cấu hình được chọn trên 5 seed eval. TN C2 và E kiểm tra các điều kiện định trước trên cùng các seed eval của mình. [Kết quả](../../src/robot/results.json) · [CSV từng lượt và nhật ký lệnh](../../src/robot/results/)

Lệnh tạo kết quả từ thư mục `src/robot`, sau khi đã ghi dự đoán và tải model Panda.

```sh
python run_all.py all --mssv 2A202603549 --repair --operator --bonus
```

## 0. Dự đoán so với kết quả

Các dự đoán được ghi bằng `run_all.py predict` trước khi chạy thí nghiệm. [Dự đoán gốc](../../src/robot/results.json) · [Thứ tự lệnh](../../src/robot/results/runs.csv)

| TN | Dự đoán gốc | Kết quả đo và giải thích |
|---|---|---|
| A | Trên seed tuning với guard bật, tôi dự đoán hạ τ từ ∞ xuống 0,02 sẽ giảm số lượt va chạm và tăng takeover mỗi lượt vì các chunk có nhiều hướng bất đồng bị chặn trước khi thực thi. | Đúng về takeover (`0,60 → 1,00`/lần), sai về va chạm (`0/5` ở cả hai ngưỡng). Guard với biên `0,025 m` đã đủ để 5 lượt tuning tránh va chạm ngay khi tắt cổng τ. Với `τ = 0,02`, cổng còn chặn `0,40` chu kỳ/lượt, trong đó có thể có mẫu đầu vẫn an toàn. |
| B | Khi tắt cổng τ trên seed tuning, tôi dự đoán biên 0,05 m giảm số lượt va chạm so với biên 0 m nhưng tăng takeover mỗi lượt do guard cũng chặn một số đường an toàn sát vật cản. | Đúng về takeover (`0,60 → 1,00`/lần), sai về va chạm (`0/5` ở cả hai biên). Với các seed tuning, biên lớn hơn từ chối thêm chunk gần vùng cấm, trong khi ở biên `0 m` các lượt đã tránh được va chạm. |
| C | Trên tay Panda, tôi dự đoán guard thân giảm số lượt va chạm với cột so với guard điểm vì link có bán kính. Khi khối dời 4 cm, replan sẽ giảm sai số vị trí khối so với resume vì quan sát lại đích gắp. | Đúng về va chạm trên tuning (`1/5 → 0/5` từ `point_guard` sang `body_guard`). Khi khối dời `4 cm`, `replan` nhấc được `4/5` trên eval, còn `resume` đạt `0/5`. Chỉ số `cube_err_cm` được ghi trước lúc dời khối, nên dự đoán về sai số sau trả quyền chưa có số đo trực tiếp. |
| E | Trên seed eval với expert và đích bị dời, tôi dự đoán replan tăng số lượt tới đích và giảm takeover mỗi lượt so với resume vì chunk mới hướng tới đích vừa quan sát, còn điều kiện không dời ít chịu sai lệch đích. | Với expert, `τ = 0,02` và biên `0,05 m`, hai chế độ bật dời đích đều tới đích `5/5` và có `1,40` takeover/lần trên eval. `replan` vẫn giảm số bước/lượt từ `38,4` xuống `20,8` và lỗi đã chạy/lượt từ `0,40` xuống `0,00`. Lợi ích đo được nằm ở đường đi ngắn hơn và ít chunk lỗi hơn. |

## 1. Độ bất định và biên guard · TN A, B

Trên 5 seed tuning, cả hai TN dùng `toy_vla`, xác suất bơm lỗi `0,30` và `handback = replan`. Mỗi ô ghi **tới đích/5 · va chạm/5 · takeover/lần**.

| TN A · biên `0,025 m` | τ = ∞ | τ = 0,05 | τ = 0,02 | τ = 0,01 |
|---|---:|---:|---:|---:|
| Tuning | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 1,00 | 5/5 · 0/5 · 1,00 | 5/5 · 0/5 · 1,00 |

| TN B · τ = ∞ | Biên 0 m | Biên 0,025 m | Biên 0,05 m | Biên 0,08 m |
|---|---:|---:|---:|---:|
| Tuning | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 1,00 | 5/5 · 0/5 · 1,80 |

- τ được chọn là ∞ ở biên `0,025 m`, nhờ số takeover/lần thấp nhất sau khi hòa về thành công và va chạm trên tuning. Trên eval, tới đích `3/5`, va chạm `2/5`, takeover/lần `0,00`, `min_clearance` nhỏ nhất `−0,00563 m`. [TN A](../../src/robot/results/tau.csv)
- Biên được chọn là `0 m` với `τ = ∞`. Hai biên `0 m` và `0,025 m` hòa cả ba metric trên tuning, nên `choose()` lấy biên nhỏ hơn. Trên eval, tới đích `3/5`, va chạm `2/5`, takeover/lần `0,00`, `min_clearance` nhỏ nhất `−0,00563 m`. [TN B](../../src/robot/results/margin.csv)

Trên tuning TN A, chuyển từ `τ = ∞` sang `τ = 0,02` ở biên `0,025 m` tăng tải operator `0,40` takeover/lần, đồng thời số chunk lỗi đã chạy giảm từ `0,60` xuống `0,00` mỗi lượt. Trên tuning TN B, ở `τ = ∞`, tăng biên từ `0 m` lên `0,08 m` tăng tải operator `1,20` takeover/lần và nâng khoảng hở nhỏ nhất từ `0,01950 m` lên `0,05698 m`. Số va chạm tuning giữ nguyên ở `0/5` trong hai so sánh. Trên eval của hai cấu hình được chọn, kết quả `2/5` va chạm với `0,00` takeover/lần cho thấy guard dựa vào vật cản quan sát đã bỏ lọt các đường đi có tiếp xúc trong thế giới mô phỏng. Theo thiết kế, các ngưỡng và biên còn lại chỉ có số tuning.

Độ bất định `u` là độ phân tán lớn nhất trong chunk, tính từ khoảng cách trung bình của 5 waypoint mẫu đến tâm của chúng ở từng bước. Cổng `u > τ` phát hiện các mẫu rẽ theo nhiều hướng, kể cả khi mẫu đầu tình cờ an toàn (`spread`). Lỗi `spike` có thể đẩy cùng một bước của cả 5 mẫu và giữ `u` thấp, nên guard còn kiểm tốc độ `0,075 m/bước` và kiểm tuổi quan sát `100 ms`, giới hạn vùng làm việc và khoảng cách tới toàn bộ đoạn chuyển động. Biên hình học trong TN B bù một phần sai số vị trí/bán kính vật cản quan sát được, đồng thời có thể loại các lối đi thực tế vẫn an toàn.

Kiểm riêng waypoint có thể bỏ sót vật cản nằm giữa hai điểm hợp lệ. Guard chiếu tâm vật cản lên đoạn nối hai waypoint, giới hạn điểm chiếu trong đoạn, rồi từ chối nếu khoảng cách ngắn nhất nhỏ hơn hoặc bằng bán kính quan sát cộng biên. Guard 2D dùng `ep.perceived`. Bộ mô phỏng dùng vật cản thật để phát hiện tiếp xúc khi thực thi và chấm lại đường đi.

## 2. Tay Franka Panda · TN C và C2

TN C chạy 5 seed tuning với biên `0,025 m` và xác suất bơm lỗi `0,30`. Cột thành công đếm lượt giữ khối ở độ cao hơn `0,05 m` so với lúc đầu trong 30 bước cuối.

| Cấu hình | τ | Bán kính tay cộng vào guard (m) | Nhấc được | Va chạm | Takeover/lần |
|---|---:|---:|---:|---:|---:|
| `no_guard` | ∞ | Tắt guard | 0/5 | 2/5 | 0,00 |
| `point_guard` | ∞ | 0,00 | 3/5 | 1/5 | 13,40 |
| `body_guard` | ∞ | 0,05 | 3/5 | 0/5 | 14,00 |
| `body_guard_tau` | 0,02 | 0,05 | 5/5 | 0/5 | 14,80 |

`choose()` chọn `body_guard_tau` nhờ `5/5` lượt nhấc được trên tuning. Ở cùng thiết kế, biên và `τ = 0,02` trên eval, tay nhấc được `5/5`, va chạm `0/5`, có `16,20` takeover/lần (`8,80` do bất định và `7,40` do guard), và `min_clearance` nhỏ nhất `0,08794 m`. Trên seed tuning `165866898096996939`, `point_guard` có va chạm dù `min_clearance` của TCP là `0,10094 m`. `body_guard` trên cùng seed giữ `min_clearance` của TCP ở giá trị đó và kết thúc `dropped` sau `13` takeover, trong khi `point_guard` va chạm sau `10` takeover. [TN C](../../src/robot/results/arm.csv)

C2 so hai cách trả quyền khi khối dời `4 cm` trong lần tạm dừng `15` bước (`0,30 s`). Cả hai dùng guard thân, biên `0,025 m` và `τ = 0,02`, trên 5 seed eval.

| Handback | Nhấc được | Va chạm | Takeover/lần | Số bước/lượt |
|---|---:|---:|---:|---:|
| `resume` | 0/5 | 0/5 | 16,80 | 319,0 |
| `replan` | 4/5 | 0/5 | 22,60 | 447,8 |

`resume` tiếp tục chuỗi tư thế gắp theo tâm đã quan sát trước khi khối dời. `replan` lập lại kế hoạch trong `5/5` lượt eval, lùi về home trong `3/5` và đi vòng trên cột trong `2/5`. Số lượt nhấc tăng từ `0/5` lên `4/5` với chi phí thêm trung bình `128,8` bước và `5,80` takeover/lần. Sai số tâm khối `cube_err_cm` trung bình của lần quan sát ban đầu là `0,1604 cm` ở cả hai chế độ eval. Trên tuning C2, cùng thiết kế và `τ`, `replan` có `2/5` va chạm còn `resume` có `0/5`, cho thấy kế hoạch làm mới vẫn có thể va chạm trong mô phỏng. [TN C2](../../src/robot/results/arm_handback.csv)

Khi ít nhất một đầu của đoạn TCP thấp hơn đỉnh cột `0,30 m`, `point_guard` dùng ngưỡng `r_quan_sát + 0,025 m`. `body_guard` thêm `0,05 m` cho bàn tay/ngón, thành `r_quan_sát + 0,075 m`. Trong một ví dụ hình học với bán kính ước lượng `0,03 m` và khoảng cách phẳng từ đoạn TCP đến tâm cột `0,08 m`, ngưỡng guard điểm là `0,055 m`, ngưỡng guard thân là `0,105 m`. Guard điểm cho qua đoạn này, guard thân chặn. Phép nới bán kính xấp xỉ phần bàn tay quanh TCP. Bộ mô phỏng còn ghi nhận tiếp xúc robot–cột ngay cả khi `min_clearance` của riêng TCP vẫn dương.

Camera RGB-D nhìn từ trên dùng ngưỡng màu HSV cố định cho khối đỏ và cột xanh. Tâm và độ sâu của hộp bao được chiếu về hệ tọa độ bàn, với bán kính cột ước lượng từ nửa bề rộng hộp bao và độ sâu. Bán kính mô hình cột là `0,03 m`. Pixel biên, vùng bị che và độ sâu tại tâm hộp bao có thể làm sai bán kính ước lượng, kéo theo chặn dư khi bán kính bị ước lượng lớn hoặc bỏ lọt khi bị ước lượng nhỏ. Nếu tay che khối lúc `replan`, mô phỏng lùi về tư thế home để nhìn lại. Kế hoạch mới cũng có thể cần đi vòng trên đỉnh cột.

## 3. Trao quyền và dữ liệu · TN E

Ba điều kiện expert dưới đây dùng `τ = 0,02`, biên `0,05 m`, xác suất bơm lỗi `0,30` và 5 seed eval cho mỗi điều kiện. Cột `đích dời` là thiết lập thí nghiệm. Dịch chuyển chỉ xảy ra khi có takeover đầu tiên, với độ dời đặt là `0,15 m`. Trên mỗi nhánh bật dời đích, sự kiện xảy ra trong `3/5` lượt eval.

| handback | Đích dời | Operator | Tới đích | Va chạm | Takeover/lần | Lỗi/lượt | Số bước/lượt | Đoạn takeover/lượt |
|---|---|---|---:|---:|---:|---:|---:|---:|
| replan | không | expert | 5/5 | 0/5 | 1,00 | 0,00 | 16,8 | 1,00 |
| replan | có | expert | 5/5 | 0/5 | 1,40 | 0,00 | 20,8 | 1,40 |
| resume | có | expert | 5/5 | 0/5 | 1,40 | 0,40 | 38,4 | 0,80 |

Trên nhóm expert bật dời đích, `replan` giảm `17,6` bước/lượt và `0,40` chunk lỗi đã chạy/lượt so với `resume`, trong khi hai chế độ hòa về đích, va chạm và số takeover. Nếu chỉ tính 3 lượt có dịch chuyển thật trong mô phỏng, số takeover/lần vẫn bằng nhau (`2,33`), còn số bước/lượt là `24,0` với `replan` và `53,3` với `resume`. So với đối chứng `replan` giữ nguyên đích, nhánh `replan` bật dời đích tăng `0,40` takeover/lần và `4,0` bước/lượt, với cùng `5/5` tới đích và `0,00` lỗi/lượt. [TN E](../../src/robot/results/handback.csv)

Số đoạn là trung bình của `n_segments` qua 5 lượt eval. Trong hai nhánh expert bật dời đích, `resume` có `0,80` đoạn/lượt còn `replan` có `1,40`, dù cùng `1,40` chunk takeover/lần. Các chunk takeover liền nhau của `resume` có thể nằm trong một đoạn. Hai bước `hold` của `replan` ngắt đoạn trước khi quyền lại đổi.

`resume` giữ tọa độ đích cũ. Khi đích dời trong takeover, chunk sau trả quyền có thể kéo robot về vị trí cũ hoặc tiếp tục thực hiện hành động quanh vị trí đó, kéo dài lượt chạy và tạo thêm cơ hội cho cổng bất định hoặc guard kích hoạt takeover. `replan` đọc lại đích, xóa tham chiếu ACC của chunk trước và thực hiện `HOLD_STEPS = 2` bước đứng yên mỗi lần trả quyền. TN E dùng bất đồng 5 mẫu cho cổng τ. Ở `20 ms` mỗi bước, mỗi lần làm mới tiêu tốn `40 ms` trong mô phỏng dù đích không dời. TN E có nhánh đối chứng `replan` với đích giữ nguyên để quan sát chi phí đó trong các lượt cụ thể.

`authority` ghi `policy`, `takeover`, `repair` hoặc `hold` cho từng bước. Mỗi đoạn `[start, end)` gom các bước liên tiếp do takeover hoặc repair thực thi và giữ `trigger` ở bước đầu. Với dữ liệu kiểu LeRobot, có thể ghép ảnh/quan sát, trạng thái và action đã chạy theo cùng chỉ số thời gian, chọn khung `takeover` làm mẫu sửa lỗi và giữ `policy`/`repair`/`hold` làm trường phân loại. Các đoạn takeover tập trung ở trạng thái khó do guard và cổng τ lựa chọn. Nếu lấy riêng các đoạn đó để bắt chước, phân phối dữ liệu lệch về trạng thái gần lỗi. Nếu gộp `hold` với thao tác chuyên gia, mô hình còn có thể học dừng trong lúc đứng yên chỉ để đợi quan sát.

## 4. Giới hạn

1. **Policy.** `toy_vla` lấy mẫu từ kế hoạch script có nhiễu và lỗi được bơm theo kịch bản. TN D dùng ensemble hồi quy trên dữ liệu expert. Tỉ lệ va chạm và ngưỡng `τ` đo được phụ thuộc phân bố lỗi và thang đo bất đồng trong lab. Một VLA học từ ảnh và ngôn ngữ có thể sai đồng thuận với phân bố rất khác.
2. **Detector.** TN C dùng detector ngưỡng HSV trên ảnh RGB-D render, còn TN A/B mô phỏng sai số tâm và bán kính vật cản. Hiệu quả tăng biên đo được phụ thuộc các sai số đó. Che khuất, ánh sáng và nhiễu độ sâu của camera thật có thể thay đổi cả tỉ lệ chặn dư lẫn nguy cơ bỏ lọt.
3. **Operator.** Expert 2D định tuyến trên lưới với trạng thái mô phỏng. `SurrogateOperator` mô phỏng phản xạ chậm, nhiễu và lặp bước. Các số takeover/lần và tỉ lệ thành công ở TN E chỉ mô tả hai bộ điều khiển này. Giao diện, cách quan sát và thời gian phản ứng của người thật có thể làm kết quả khác.
4. **Độ trễ.** Mô phỏng đưa độ trễ vào bằng số tick làm cũ vị trí quan sát, với tick đều `20 ms`. Thời gian CPU trong TN G đo một lần suy luận ensemble. Đường truyền camera, tiền xử lý, giao tiếp với bộ điều khiển và jitter có thể làm số bước trễ thực tế lớn hơn hoặc thay đổi giữa các chu kỳ.

## 5. Bonus

- **D · Ensemble học được.** Trên 5 seed tuning với `τ = ∞`, biên `0,025 m`, `n_exec = 4` và `handback = replan`, AUROC của bất đồng 5 mẫu là `0,5143` và AUROC của ACC một mẫu là `0,5192`. Đối với lượt chấm bất đồng 5 mẫu, `31,82%` chunk mang nhãn lỗi theo tiêu chí mô phỏng. Trung vị thời gian suy luận trên CPU là `0,4254 ms` với 5 mẫu và `0,2127 ms` với một mẫu, đo 16 lời gọi ở mỗi cấu hình. Cả hai AUROC gần `0,5` trên bộ seed này, nên việc dùng thêm mẫu tốn khoảng gấp đôi thời gian suy luận mà khả năng phân hạng lỗi vẫn yếu trong TN D. [TN D](../../src/robot/results/ensemble.csv)
- **G · Độ trễ.** `this_cpu` là trung vị `0,4231 ms` đo cho một lần suy luận ensemble 5 mẫu, tương ứng `1` tick sau khi làm tròn lên theo tick `20 ms`. `smolvla_orin` lấy mốc báo cáo `200 ms` ghi trong hồ sơ của lab, tương ứng `10` tick. Trên 5 seed tuning với `τ = 0,02`, biên `0,025 m` và `n_exec = 4`, takeover/lần lần lượt là `1,80`, `2,00` và `4,00` với hồ sơ `none`, `this_cpu` và `smolvla_orin`. Với `n_exec = 8`, các số tương ứng là `1,40`, `1,40` và `2,00`. Cả sáu điều kiện tới đích `5/5` và va chạm `0/5`. Với `10` tick, riêng phần trễ đã thêm `200 ms` vào tuổi quan sát, vượt ngưỡng `100 ms`, nên mỗi chu kỳ có `u ≤ τ` bị guard chặn vì dữ liệu cũ. [TN G](../../src/robot/results/latency.csv)
- **F · Jerk ở chỗ đổi quyền.** Trên 5 seed tuning với `τ = 0,02`, biên `0,025 m`, `n_exec = 8` và `handback = replan`, trung bình sai phân bậc ba lớn nhất trong cửa sổ ±3 bước là `0,06866 m` quanh `7` lần đổi quyền và `0,04590 m` quanh `4` biên chunk thường. Đây là chuẩn sai phân bậc ba của vị trí trên chuỗi bước, theo cách tổng hợp trung bình theo lượt của lab. [TN F](../../src/robot/results/jerk.csv)
- **Sửa chunk.** Trên 5 seed tuning TN B với `τ = ∞` và biên `0,05 m`, giữ tiền tố hợp lệ rồi đứng yên cho phần còn lại giảm tải từ `1,00` xuống `0,60` takeover/lần, giữ kết quả tới đích `5/5`, va chạm `0/5`, và tăng số bước trung bình từ `20,0` lên `59,6`. Ở biên `0,08 m`, takeover/lần giảm từ `1,80` xuống `0,80`, số va chạm giữ `0/5`, nhưng tới đích giảm từ `5/5` xuống `4/5` và có `1/5` timeout. Nếu quan sát đã cũ, runtime vẫn chuyển cho operator. [TN B có và không sửa chunk](../../src/robot/results/margin.csv)
- **Operator mô phỏng có lỗi.** Trên 5 seed eval TN E bật dời đích (`τ = 0,02`, biên `0,05 m`), cả `expert` và `SurrogateOperator` tới đích `5/5`, va chạm `0/5` ở cả hai cách trả quyền. Với `replan`, surrogate giữ tải `1,40` takeover/lần như expert và tăng số bước/lượt từ `20,8` lên `22,4`. Với `resume`, surrogate tăng tải từ `1,40` lên `1,60` takeover/lần, còn số bước/lượt giảm từ `38,4` xuống `20,8`. Trong cả hai chế độ, khoảng hở nhỏ nhất giảm từ `0,01141 m` của expert xuống `0,00541 m` của surrogate. Nhiễu, lặp bước và trễ phản xạ thay đổi cả quỹ đạo takeover và trạng thái lúc trả quyền. [TN E theo operator](../../src/robot/results/handback.csv)

## Ghi nhận hỗ trợ

Dùng trợ lý AI để diễn giải rubric, triển khai và rà soát `solution.py`, thiết lập môi trường, chạy kiểm tra và đối chiếu số trong báo cáo với dữ liệu sinh từ lab. Tài liệu sử dụng gồm [hướng dẫn Robot](../../src/robot/README.md), [rubric](../../src/robot/RUBRIC.md) và mã khung mô phỏng của bài.
