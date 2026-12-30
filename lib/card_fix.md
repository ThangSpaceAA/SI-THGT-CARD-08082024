# Card MTFC2026 — Các lỗi đã sửa

| Đã sửa | Vị trí trong Card_MTFC2026_260420 |
|---|---|
| Sửa mất đồng bộ khi gói UART bị cắt, dính hoặc sai XOR. | [mspSerial.cpp · dòng 137](../Card_MTFC2026_260420/lib/mspSerial/mspSerial.cpp#L137) |
| Kiểm tra CS và IMEI khi ghi. Xếp hàng lệnh, bỏ lệnh cũ và tránh trả CMD5 sang lần chọn khác. | [main.cpp · dòng 553](../Card_MTFC2026_260420/src/main.cpp#L553), [dòng 719](../Card_MTFC2026_260420/src/main.cpp#L719) |
| Tách xóa và ghi Flash, bỏ qua dữ liệu không đổi, đọc lại trước khi báo thành công. Giữ số sê-ri và áp dụng độ trễ đúng pha. | [main.cpp · dòng 602](../Card_MTFC2026_260420/src/main.cpp#L602) |
| Nhận khung XVD 17 và 49 byte. Tắt 8 ngõ ra sau 5 giây mất tín hiệu, kể cả khi bộ đếm thời gian quay vòng. | [main.cpp · dòng 296](../Card_MTFC2026_260420/src/main.cpp#L296), [dòng 677](../Card_MTFC2026_260420/src/main.cpp#L677) |
| Sửa lỗi pha phụ thuộc còn đỏ khi chớp vàng. Xóa cờ đỏ và đặt lại bộ đếm trễ khi hết lệnh xanh. | [main.cpp · dòng 965](../Card_MTFC2026_260420/src/main.cpp#L965) |
| Giới hạn độ dài thông báo lỗi cảm biến để tránh tràn bộ đệm. | [main.cpp · dòng 311](../Card_MTFC2026_260420/src/main.cpp#L311) |
