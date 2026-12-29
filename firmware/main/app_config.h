#pragma once
// ---- Chia core ----
#define CORE_FACE   1   // camera + suy luận
#define CORE_APP    0   // FSM, cảm biến, màn hình

#define PRIO_FSM      6
#define PRIO_INPUT    5
#define PRIO_FACE     4
#define PRIO_DISPLAY  3

// ---- Khóa / PIN ----
#define PIN_LEN            4
#define DEFAULT_PIN        "1234"      // PIN mở cửa (đổi được trong menu, lưu NVS)
#define ADMIN_PIN_LEN      6
#define DEFAULT_ADMIN_PIN  "123456"    // mật khẩu vào menu (đổi được trong menu, lưu NVS)
#define UNLOCK_TIME_MS     3000
#define MAX_FAIL           3
#define LOCKOUT_MS         10000
#define FAIL_COOLDOWN_MS   1200

// ---- Menu ----
#define MENU_COUNT         10
#define STAR_HASH_MS       2000        // nhấn * rồi # trong khoảng này -> hỏi mật khẩu admin
#define IDLE_HOME_MS       8000        // xóa PIN đang gõ dở
#define IDLE_MENU_MS       20000       // tự thoát menu khi không bấm

// ---- Nhận diện khuôn mặt ----
#define SIM_THRESHOLD      0.60f       // ngưỡng similarity, chỉnh sau khi đo
#define CONFIRM_FRAMES     3           // số frame liên tiếp cùng ID mới mở cửa
#define FACE_SCAN_TIMEOUT_MS 12000     // thời gian tối đa mỗi lần bật camera quét mặt
#define REQUIRE_PIN_FOR_FACE 0         // 0: bấm # để quét mặt | 1: nhập đúng PIN rồi mới quét mặt
#define UNLOCK_COOLDOWN_MS 3000
#define ENROLL_TIMEOUT_MS  8000
#define SWAP_RGB565        1           // nếu không phát hiện được mặt / màu sai, thử đổi 1 <-> 0

// ---- Liveness cục bộ trên ESP32-S3 (Active: quay đầu trái/phải + anti-static) ----
#define FACE_LIVENESS_ENABLE   1       // 1: bật kiểm tra người thật | 0: tắt
#define LIVENESS_INVERT_YAW    0       // 1: đảo chiều trái/phải nếu ngược thực tế
#define LIVENESS_MIN_BOX_W     56      // bề rộng khuôn mặt tối thiểu (px trên QVGA 320x240)
#define LIVENESS_FRONT_YAW     0.16f   // |yaw| <= ngưỡng này coi là đang nhìn thẳng
#define LIVENESS_TURN_YAW      0.18f   // độ lệch yaw cần đạt so với lúc nhìn thẳng
#define LIVENESS_HOLD_FRAMES   2       // số frame liên tiếp đạt góc quay để xác nhận
#define LIVENESS_STEP_MS       5000    // thời gian tối đa cho bước quay đầu
#define LIVENESS_LOST_GRACE_MS 1200    // cho phép mất mặt tạm khi đang quay đầu
#define LIVENESS_ANTI_STATIC   1       // 1: kiểm tra ảnh có thay đổi độ sáng vùng mặt
#define LIVENESS_STATIC_DIFF   2.5f    // chênh lệch luma trung bình tối thiểu (0..255)

#define KEYPAD_DIAG            0       // 1: chi log cap chan PCF8574 khi bam phim (de do day), khong gui su kien
#define KEYPAD_DEBOUNCE_SCANS  3       // so lan quet (moi 10 ms) lien tiep giong nhau moi chap nhan phim

// ---- BLE Smart Key ----
#define BLE_DEVICE_NAME       "SmartDoorLock"
