# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT/Codex | Giải thích yêu cầu lab, hỗ trợ viết và sửa hàm CP1–CP5, rà soát báo cáo | Tôi kiểm tra gợi ý bằng cách đối chiếu với đặc tả và chạy test; chưa ghi nhận gợi ý sai còn sót. |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.

Kết quả tôi kiểm chứng: hiệu chỉnh extrinsic làm RMS tái chiếu giảm từ 22,466 px xuống 0,055 px; tôi xác nhận bằng `results/cp4_extrinsics.json` sau khi chạy `python run.py all`.

## Việc tốn nhiều thời gian nhất

Phần khó nhất là chuỗi biến đổi theo thời gian ở CP5: phải đưa điểm từ LiDAR sang body, sang world tại thời điểm đo, rồi về body tại thời điểm camera; cần giữ đúng chiều của phép biến đổi và timestamp.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra độ lệch giữa timestamp phần cứng của camera và LiDAR, gồm cả độ trễ cố định lẫn jitter theo thời gian/tải, bằng một xung hoặc mục tiêu chuyển động có thời điểm tham chiếu độc lập.
