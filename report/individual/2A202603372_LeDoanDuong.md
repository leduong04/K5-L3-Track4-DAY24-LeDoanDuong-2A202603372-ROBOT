# Báo cáo Day 24 · Robot

- Họ tên, MSSV, phiên bản Python, commit chạy và commit trước reveal
- Tổng hợp verifier và đường dẫn JSON/CSV

## A · Offset thời gian

- Dự đoán, dấu thời gian, cơ chế và điều kiện.
- Bảng cấu hình × split × metric kèm đơn vị. Nêu tiêu chí chọn trên tuning và kết quả eval.
- Chọn Δt từ một hàng trong `results/A.csv`. Minh họa v·Δt và ω·Δt·r với v, ω và r đã nêu rõ. Dùng các phép tính để giải thích độ nhạy khi quay, rồi đối chiếu dự đoán bằng các metric tổng hợp trong CSV.

## B · Quỹ đạo và quyết định

- Dự đoán ban đầu. Bảng theo mô hình, horizon và kiểu chuyển động.
- So CV với hai mô hình còn lại và với bài đọc về người đi bộ. Lập bảng hai luật × hai mức C, đếm dừng sót/thừa và mẫu thiếu track. Báo độ phủ một phía 3σ theo nhóm với số mẫu và đối chiếu 99,87 %. Phân tích rủi ro của từng luật.
- Ghi split, metric, đơn vị và cơ chế giải thích.

## C · Chẩn đoán

- Dự đoán ban đầu. Dẫn commit chẩn đoán trước reveal, thời điểm hai bước và bảng đối chiếu trên eval.
- Trên tuning, so độ trễ và báo giả giữa NIS cửa sổ và CUSUM với cùng seed và `h`. Đếm lượt không phát hiện bằng `delay_censored`. Trên eval, báo riêng cấu hình đã chốt.
- Nêu điều dự đoán đúng hoặc sai dựa trên dữ liệu.

## Giới hạn và tái lập

- Các giới hạn, kèm điều kiện áp dụng kết luận.
- Lệnh chạy lại, kết quả verifier và bằng chứng bonus nếu có.
