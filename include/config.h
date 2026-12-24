#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =========================================================================
// 1. CẤU HÌNH CHÂN GPIO ESP32
// =========================================================================
// Giao tiếp I2C (Dùng chung cho VL53L1X và màn hình OLED SSD1306)
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;

// Driver động cơ BTS7960 (Chế độ 1 trục: Tiến / Lùi / Phanh động)
constexpr uint8_t PIN_BTS_R_EN  = 25;
constexpr uint8_t PIN_BTS_L_EN  = 26;
constexpr uint8_t PIN_BTS_R_PWM = 27; // PWM chiều tiến
constexpr uint8_t PIN_BTS_L_PWM = 14; // PWM chiều lùi

// Cảm biến tốc độ Encoder quang học (Đĩa 20 rãnh)
constexpr uint8_t PIN_ENCODER   = 32;

// =========================================================================
// 2. THÔNG SỐ CƠ KHÍ & CẢM BIẾN MÔ HÌNH
// =========================================================================
constexpr float WHEEL_DIAMETER_M   = 0.060f;                 // Đường kính bánh xe: 6 cm (0.06 m)
constexpr float WHEEL_CIRCUM_M     = PI * WHEEL_DIAMETER_M;  // Chu vi bánh xe ~ 0.1885 m
constexpr uint16_t ENCODER_SLOTS   = 20;                     // Đĩa encoder 20 xung/vòng
constexpr uint32_t ENCODER_DEBOUNCE_US = 800;                // Lọc nhiễu xung cơ khí (800 us)

// =========================================================================
// 3. CHU KỲ LẤY MẪU CÁC VÒNG ĐIỀU KHIỂN (CASCADED LOOP)
// =========================================================================
constexpr uint32_t INNER_LOOP_MS   = 20;   // Vòng trong (Tốc độ): 50 Hz (Ts = 0.02s)
constexpr uint32_t OUTER_LOOP_MS   = 100;  // Vòng ngoài (Khoảng cách): 10 Hz (Ts = 0.10s)
constexpr uint32_t DISPLAY_LOOP_MS = 250;  // Cập nhật OLED: 4 Hz (không làm trễ PID)

// =========================================================================
// 4. THÔNG SỐ BỘ ĐIỀU KHIỂN PID (TỪ KẾT QUẢ MÔ PHỎNG)
// =========================================================================
// Vòng ngoài: Điều khiển khoảng cách -> Đầu ra là vận tốc mong muốn v_des (m/s)
constexpr float OUTER_KP       = 1.5f;
constexpr float OUTER_KI       = 0.0f;
constexpr float OUTER_KD       = 0.0f;
constexpr float OUTER_TF       = 0.2f;     // Hằng số thời gian lọc khâu D (s)
constexpr float OUTER_OUT_MIN  = -0.30f;   // Giới hạn lùi tối đa: -0.3 m/s
constexpr float OUTER_OUT_MAX  =  0.30f;   // Giới hạn tiến tối đa: +0.3 m/s

// Vòng trong: Điều khiển tốc độ -> Đầu ra là độ rộng xung PWM (%)
constexpr float INNER_KP       = 75.0f;
constexpr float INNER_KI       = 300.0f;
constexpr float INNER_KD       = 0.0f;
constexpr float INNER_TF       = 0.05f;    // Hằng số thời gian lọc khâu D (s)
constexpr float INNER_OUT_MIN  = -58.0f;   // Giới hạn PWM lùi: -58%
constexpr float INNER_OUT_MAX  =  58.0f;   // Giới hạn PWM tiến: +58%

// =========================================================================
// 5. THÔNG SỐ SETPOINT ĐỘNG d(v) & AN TOÀN PHANH ĐỘNG (SHORT-BRAKE)
// =========================================================================
constexpr float D_STANDSTILL_M     = 0.25f;  // Khoảng cách dừng an toàn tối thiểu khi v = 0 (25 cm)
constexpr float REACTION_TIME_S    = 1.0f;   // Thời gian phản ứng tham chiếu t_pu = 1.0 s
constexpr float MAX_BRAKE_DECEL    = 6.95f;  // Gia tốc hãm thiết kế a = 6.95 m/s^2 (2*a = 13.9)
constexpr float DISTANCE_DEADBAND  = 0.015f; // Vùng chết khoảng cách (±1.5 cm) tránh rung giật khi dừng

// Ngưỡng kích hoạt phanh động Short-Brake & AEB
constexpr float AEB_CRITICAL_DIST_M = 0.12f; // Dưới 12 cm -> Phanh khẩn cấp ngay lập tức
constexpr float BRAKE_ERR_THRESHOLD = -0.06f;// Xe tiến quá sát setpoint > 6 cm -> Kích hoạt Short-Brake
constexpr uint32_t SHORT_BRAKE_MS   = 250;   // Thời gian giữ Short-Brake mỗi nhịp (ms)

// Cấu hình PWM phần cứng ESP32 (LEDC)
constexpr uint32_t PWM_FREQ_HZ     = 20000;  // 20 kHz (triệt tiêu tiếng rít động cơ DC)
constexpr uint8_t  PWM_RES_BITS    = 10;     // Độ phân giải 10-bit (0 - 1023)
constexpr uint16_t PWM_MAX_DUTY    = 1023;

// =========================================================================
// 6. WI-FI TELEMETRY & BỘ ĐỆM GHI LOG RAM (KHÔNG DÂY CHO SLIDE BÁO CÁO)
// =========================================================================
constexpr const char* WIFI_AP_SSID  = "SmartCar_ACC";
constexpr const char* WIFI_AP_PASS  = "12345678";
constexpr uint16_t LOG_MAX_SAMPLES  = 1500;  // 1500 mẫu @ 50Hz = 30 giây dữ liệu liên tục
constexpr uint8_t  PIN_START_BUTTON = 0;     // Nút BOOT trên ESP32 để bật/tắt nhanh không cần điện thoại

#endif // CONFIG_H