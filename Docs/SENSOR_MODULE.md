# Module Sensor & Detection — STM32F411

Module dùng STM32F411 (Black Pill hoặc Nucleo-F411RE), STM32Cube HAL và FreeRTOS
do CubeMX sinh. Các API task dùng FreeRTOS gốc (`FreeRTOS.h`, `task.h`, `queue.h`,
`semphr.h`), dùng được trong project CubeMX có CMSIS-RTOS v1 hoặc v2.

## Kiến trúc và dữ liệu

```mermaid
flowchart TD
    MPU[MPU6050 / I2C1] --> MP[Port STM32 / HAL I2C / mutex bus]
    MP --> MD[Drivers/MPU6050]
    Hall[Hall / PB0 EXTI0] --> HP[Port STM32 / TIM2 1 MHz]
    HP --> HD[Drivers/Hall]
    HD -->|snapshot bảo vệ bằng PRIMASK| Speed[Services/Speed]
    MD -->|IMU đã hiệu chuẩn| Core[Application/sensor_core]
    Speed -->|tốc độ, gia tốc bánh xe, quãng đường| Core
    Core --> ED[Services/EventDetection]
    ED -->|sự kiện ở mẫu hiện tại| Core
    Task[Application/sensor_task / 100 ms] -->|đọc cảm biến và gọi step| Core
    Core --> Latest[Bản ghi mới nhất / mutex riêng]
    Core --> Queue[Queue event_t / 8 phần tử]
    Latest --> HMI[OLED / System / Logger]
    Queue --> Logger[Task Logger nhận sự kiện]
```

Drivers và Services là C99 thuần, không phụ thuộc HAL/RTOS. Port lo giao tiếp
phần cứng, task lo nhịp chạy và đồng bộ. `sensor_core_step()` cập nhật Speed
trước, rồi truyền tốc độ mới và gia tốc IMU vào EventDetection. Lõi không dùng
malloc; phép tính float phù hợp FPU đơn chính xác của F411. Dùng literal có hậu
tố `f`, `sqrtf`, `fabsf` khi mở rộng thuật toán.

Task giữ driver/core, mutex, queue và dữ liệu mới nhất trong biến static.
Mỗi chu kỳ đọc MPU, lấy snapshot Hall, gọi core, chép bản ghi dưới mutex rồi
gửi event vào queue không chờ. Queue đầy thì bỏ sự kiện mới và tăng dropped.
Mutex bản ghi chỉ giữ lúc chép/đọc dữ liệu; mutex I2C do bên tích hợp cung cấp
được dùng riêng cho từng giao dịch, không giữ suốt quá trình hiệu chuẩn.

## Đấu dây và hệ trục

| Tín hiệu | Kết nối mặc định trên STM32F411 |
|---|---|
| MPU6050 VCC / GND | 3V3 / GND chung |
| MPU6050 SCL / SDA | PB6 / PB7 (I2C1) |
| MPU6050 AD0 | GND, địa chỉ 7 bit 0x68 |
| MPU6050 INT | Không dùng, task đọc định kỳ |
| Hall OUT | PB0 / EXTI0, pull-up ngoài 10 kΩ lên 3V3 |
| Hall VCC / GND | 3V3 hoặc 5V tùy module / GND chung |

Hall A3144/KY-003 thường kéo OUT xuống khi có nam châm: dùng cạnh xuống. Đảm bảo
mức OUT phù hợp GPIO 3,3 V, kể cả khi cấp module bằng 5 V; kiểm tra pull-up có
sẵn trên module. MPU/OLED dùng chung I2C1 phải có địa chỉ khác nhau và dùng cùng
mutex I2C trong mọi task truy cập bus.

Gắn cứng cảm biến: **+X hướng trước xe, +Y bên trái, +Z hướng lên**. Khi đứng
yên và nằm ngang sau hiệu chuẩn: ax≈ay≈0 g, az≈+1 g, gyro≈0 °/s. Phanh tạo ax
âm. Nếu lắp khác hướng phải chuyển hệ trục trước khi đưa mẫu vào core. Nhiệt độ
trong bản ghi là nhiệt độ chip MPU.

## Cấu hình CubeMX / CubeIDE

1. Chọn STM32F411, cấu hình clock phù hợp board. Bật I2C1, PB6 SCL / PB7 SDA,
   Fast mode **400 kHz**, ngõ ra open-drain và pull-up bus lên 3V3.
2. Bật **TIM2**, clock nội, đếm lên tự do ở **1 MHz**. Nếu clock TIM2 là 100 MHz,
   đặt **Prescaler = 99**, **Counter Period = 0xFFFFFFFF**. Với clock khác, dùng
   `Prescaler = clock_TIM2 / 1000000 - 1`. Xem clock timer thực trong clock tree
   (có thể gấp đôi clock APB1); không suy ra trực tiếp từ SystemCoreClock.
   Không dùng TIM2 làm HAL timebase hoặc cho chức năng khác. Port tự gọi
   `HAL_TIM_Base_Start()`, không cần bật ngắt update TIM2.
3. Đặt **PB0 = GPIO_EXTI0**, **Falling edge**, **Pull-up**; bật NVIC EXTI0.
   Đặt giá trị số của mức ưu tiên NVIC **>=
   `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`**, theo cấu hình FreeRTOS
   của project. IRQ handler do CubeMX sinh phải gọi `HAL_GPIO_EXTI_IRQHandler()`.
4. Bật FreeRTOS và cấp phát động (`configSUPPORT_DYNAMIC_ALLOCATION = 1`), bật
   mutex (`configUSE_MUTEXES = 1`). Dùng tick 32 bit và tần số tick thông thường
   1000 Hz để timestamp ms theo tick có độ phân giải 1 ms. Heap phải đủ cho stack
   sensor **512 word = 2048 byte**, TCB, mutex, queue, task Logger, idle task và
   các task khác; 2048 byte không phải tổng heap cần cấp. Theo dõi stack high
   water mark và heap còn lại trên phần cứng.
5. HAL timebase nên dùng timer khác TIM2 theo cấu hình CubeMX/FreeRTOS của
   project. Khởi tạo GPIO, I2C1 và TIM2 trước `sensor_task_start()`.

Thêm các thư mục sau vào include path của project CubeIDE:

```text
Drivers/MPU6050
Drivers/MPU6050/port
Drivers/Hall
Drivers/Hall/port
Services/Speed
Services/EventDetection
Application
```

Thêm hoặc link các thư mục vào project, đảm bảo các nguồn sau được build:

```text
Drivers/MPU6050/mpu6050.c
Drivers/MPU6050/port/mpu6050_port_stm32.c
Drivers/Hall/hall.c
Drivers/Hall/port/hall_port_stm32.c
Services/Speed/speed.c
Services/EventDetection/event_detection.c
Application/sensor_core.c
Application/sensor_task.c
```

Include path phải có HAL, CMSIS, FreeRTOS và `FreeRTOSConfig.h` do CubeMX sinh.
Không thêm `Tests/*.c` vào firmware. Liên kết thư viện toán `m` cho `sqrtf` nếu
project chưa có. Cấu hình Cortex-M4/FPU/float ABI nhất quán với project System.
Không cần file CMake của module.

## Nhịp chạy, phục hồi MPU và thời gian

`sensor_task_start()` tạo mutex bản ghi, queue, khởi tạo Hall/timer và gọi
`xTaskCreate()` với `stack_words`. Hàm không đọc I2C và không hiệu chuẩn, có thể
gọi trước hoặc sau scheduler. Việc `mpu6050_port_stm32_init()` → `mpu6050_init()`
→ `mpu6050_calibrate(..., calib_samples, 10)` thực hiện **ở đầu task**. Giữ xe
đứng yên, nằm ngang khoảng 1 giây sau khi task bắt đầu chạy; thời gian thực tế
còn phụ thuộc I2C và độ phân giải tick. Bản ghi đầu tiên chỉ có sau bước này.

Không tìm thấy MPU hoặc lỗi hiệu chuẩn không làm task dừng. Task dùng mẫu thay
thế: `imu_ok=false`, ax=ay=gyro=temp=0, az=1; Hall và tốc độ vẫn cập nhật.
Mẫu trung tính không tạo sự kiện giả với ngưỡng mặc định và kết thúc đợt phanh
đang theo dõi. Khi đọc MPU lỗi, mẫu đó cũng dùng dữ liệu thay thế. Sau 1000 ms
kể từ lỗi hoặc lần thử thất bại kết thúc, task thử init lại, rồi hiệu chuẩn lại
nếu bật. Khi kết nối lại cũng phải giữ xe đứng yên. Hiệu chuẩn có thể trì hoãn
các mẫu; task đặt lại mốc `vTaskDelayUntil()` sau retry để tránh chạy bù liên tiếp.

Vòng lặp dùng `vTaskDelayUntil()` với period mặc định 100 ms, tối thiểu một tick.
`now_us = hall_port_stm32_micros()` lấy từ TIM2, cùng nguồn thời gian với xung
Hall; bộ đếm tràn sau khoảng 71,6 phút. `now_ms =
(uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS` lấy từ tick scheduler, không
chia bộ đếm TIM2 đã tràn. Hai mốc có thể khác gốc thời gian. Timestamp bản ghi
và sự kiện dùng ms theo tick RTOS; với tick 32 bit 1000 Hz sẽ tràn khoảng 49,7
ngày. Lõi dùng phép trừ uint32_t để chịu tràn giữa hai mốc liên tiếp.

Log đi qua `SENSOR_LOG(...)`, mặc định `((void)0)`. Có thể cung cấp định nghĩa
macro cho translation unit `sensor_task.c` qua cấu hình build/header được nạp
trước khi biên dịch. Đảm bảo backend log an toàn giữa các task và phù hợp stack.

## Thuật toán và mặc định

Hall bỏ xung đến sớm hơn debounce tính từ xung hợp lệ trước. Snapshot chứa tổng
số xung, thời điểm xung cuối và chu kỳ hai xung cuối; port lưu/khôi phục PRIMASK
khi chép để tránh ISR chen ngang.

Với C là chu vi bánh, P là số xung/vòng và T là chu kỳ giây:

- Tốc độ thô `v = (C/P)/T` m/s; km/h bằng `v * 3.6f`. Lần update đầu chỉ ghi mốc,
  tốc độ và gia tốc bằng 0. Chưa có hai xung thì tốc độ thô bằng 0.
- Nếu tuổi xung cuối lớn hơn chu kỳ cuối thì dùng tuổi xung thay T, phản ánh xe
  chậm lại. Khi tuổi xung đạt timeout thì tốc độ về 0 ngay.
- EMA: `v_filtered = alpha*v + (1-alpha)*v_previous`; v thô bằng 0 thì dừng ngay.
- Gia tốc bánh xe bằng chênh lệch tốc độ lọc chia dt; dt=0 giữ gia tốc cũ.
  Quãng đường cộng số xung mới nhân C/P từ mốc update đầu.

Va chạm dùng `sqrtf(ax*ax + ay*ay + (az-1)*(az-1))`, bỏ trọng lực theo hệ trục
đã gắn. Đạt ngưỡng thì báo ngay, ưu tiên hơn phanh. Phanh dùng ax âm liên tục
đủ lâu và tốc độ lúc bắt đầu đợt đủ lớn; mỗi đợt báo một lần. Peak phanh là |ax|
lớn nhất đến mẫu kích hoạt, speed của event là tốc độ lúc bắt đầu phanh. Va chạm
lưu gia tốc động và tốc độ của mẫu kích hoạt. Sau mỗi sự kiện, cooldown chặn mọi
sự kiện mới, nhưng vẫn cập nhật trạng thái phanh.

| Cấu hình | Mặc định |
|---|---|
| `hi2c` / `htim_us` / `i2c_mutex` | NULL; phải gán hai handle phần cứng, mutex tùy chia sẻ bus |
| MPU địa chỉ / accel / gyro | 0x68 / ±8 g / ±500 °/s |
| MPU DLPF / sample divider | 3 (~44 Hz) / 9 (100 Hz) |
| Hiệu chuẩn | 100 mẫu, chờ 10 ms giữa mẫu; `calib_samples=0` bỏ qua |
| Hall pin / debounce | `GPIO_PIN_0` (PB0 do CubeMX chọn) / 2000 µs |
| Chu vi bánh / xung mỗi vòng | 0,204 m (bánh Ø65 mm) / 1 |
| Timeout tốc độ / EMA alpha | 2000000 µs / 0,5 |
| Ngưỡng phanh / thời gian tối thiểu | 0,45 g / 200 ms |
| Tốc độ tối thiểu bắt đầu phanh | 2,0 km/h |
| Ngưỡng va chạm / cooldown | 2,5 g / 2000 ms |
| Task period / stack / priority | 100 ms / 512 word / `tskIDLE_PRIORITY + 3` |
| Queue sự kiện | 8 phần tử `event_t` |

Đổi C/P theo bánh xe và số nam châm thực tế. Chỉnh ngưỡng qua `cfg.event` trước
start sau khi đánh giá dữ liệu đo. `EVT_USER_MARK` là loại sự kiện chung để HMI
đánh dấu; sensor không tự phát loại này.

## API và ví dụ tích hợp

| API | Hành vi |
|---|---|
| `sensor_task_default_config(&cfg)` | Điền mặc định; handle/mutex NULL; cfg NULL không làm gì |
| `sensor_task_start(&cfg)` | Trả 0 nếu tạo thành công; âm nếu tham số/tài nguyên/Hall lỗi hoặc đã start |
| `sensor_get_latest(&rec)` | Chép dưới mutex; false nếu chưa start, chưa có mẫu hoặc out NULL; không gọi từ ISR |
| `sensor_get_event_queue()` | `void*` ép sang QueueHandle_t; NULL trước start |
| `sensor_get_dropped_events()` | Số sự kiện bị bỏ do queue đầy; 0 trước start |

Gọi start tuần tự từ luồng khởi tạo. Các handle và mutex I2C phải tồn tại suốt
đời module. Start từ chối cfg/hi2c/htim_us NULL, period hoặc stack bằng 0;
pin bằng 0 bị port Hall từ chối. Start lỗi giải phóng mutex bản ghi và queue
đã tạo; port chưa có deinit nên timer/Hall đã khởi tạo có thể còn hoạt động.
Không có API stop; consumer không xóa queue do module sở hữu.

Ví dụ dưới đây là phần tích hợp vào `main.c` CubeMX, sau các include do CubeMX
sinh (`main.h`, `i2c.h`, `tim.h`, `gpio.h`, `cmsis_os.h` tùy bố cục project):

```c
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "sensor_task.h"
#include "hall_port_stm32.h"

static SemaphoreHandle_t i2c_mutex;

static void logger_task(void *arg)
{
    QueueHandle_t events = (QueueHandle_t)sensor_get_event_queue();
    event_t evt;
    (void)arg;
    for (;;) {
        if (xQueueReceive(events, &evt, portMAX_DELAY) == pdTRUE) {
            /* Thay bằng ghi SD/UART thực tế trong task, không ghi trong ISR. */
            printf("event,%lu,%s,%.3f,%.3f\r\n",
                   (unsigned long)evt.timestamp_ms,
                   event_type_to_string(evt.type),
                   (double)evt.peak_g, (double)evt.speed_kmh);
        }
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    hall_port_stm32_on_exti(GPIO_Pin);
    /* Xử lý nút nhấn/EXTI khác tại đây nếu có. */
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_TIM2_Init();

    osKernelInitialize();
    /* Giữ MX_FREERTOS_Init() của project nếu đang dùng để tạo task khác. */
    MX_FREERTOS_Init();

    i2c_mutex = xSemaphoreCreateMutex();
    if (i2c_mutex == NULL) {
        Error_Handler();
        return 1;
    }
    sensor_task_config_t cfg;
    sensor_task_default_config(&cfg);
    cfg.hi2c = &hi2c1;
    cfg.htim_us = &htim2;
    cfg.i2c_mutex = (void *)i2c_mutex;
    if (sensor_task_start(&cfg) != 0) {
        Error_Handler();
        return 1;
    }
    /* OLED phải nhận cùng i2c_mutex và khóa quanh mỗi giao dịch HAL. */
    if (xTaskCreate(logger_task, "logger", 512, NULL,
                    tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        Error_Handler();
        return 1;
    }
    osKernelStart();
    for (;;) {
    }
}
```

Giữ đúng thứ tự init của project CubeMX; với CMSIS-RTOS v1, giữ trình tự khởi
tạo kernel mà project đã sinh, đặt phần tạo mutex/task trước `osKernelStart()`.
Ghép callback vào callback chung của System, không định nghĩa hai lần. Nếu đã
có task Logger thì thêm phần nhận queue vào task đó. Ví dụ `printf` cần backend
UART/SD và hỗ trợ định dạng float của C library; ép kiểu double ở điểm xuất
chuỗi variadic là có chủ đích, không nằm trong thuật toán lõi. Đo stack của
Logger nếu bật float formatting.

Queue có một dòng sự kiện: nhiều consumer sẽ chia nhau các phần tử, không nhận
bản sao. Dùng một task nhận rồi phân phối nếu nhiều nhánh cần cùng sự kiện.
OLED hoặc Logger đọc bản ghi qua `sensor_get_latest()`; polling có thể lặp/bỏ
mẫu, nên so timestamp và dùng queue khi cần nhận sự kiện ngay cả khi mẫu đó đã
bị thay thế. `rec.event` chỉ biểu diễn sự kiện ở chính mẫu hiện tại.

CSV đề nghị: `timestamp_ms,speed_kmh,ax_g,ay_g,az_g,event`. Tên event dùng
`event_type_to_string()`: `NONE`, `HARD_BRAKE`, `CRASH`, `USER_MARK`. Có thể thêm
`imu_ok` để phân biệt mẫu thay thế và theo dõi dropped để biết sự kiện bị mất.

## Kiểm tra PC và firmware

Chạy test C99 tại thư mục gốc repo trong bash, dùng compiler có sẵn:

```bash
CC=gcc bash Tests/run_tests.sh
# Hoặc môi trường Python đã cài ziglang:
CC="'/d/HK261/BTL LT HTN/.venv/Scripts/python' -m ziglang cc" bash Tests/run_tests.sh
```

Test PC chỉ build lõi, không build task hoặc port STM32. `test_sensor_core`
kiểm tra IMU lỗi/sao chép mẫu, tốc độ từ xung Hall, phanh gấp, va chạm và đối số
NULL. Lõi cần sạch `-std=c99 -Wall -Wextra -Werror -Wdouble-promotion`; test có
thể dùng double để so sánh. Chạy toolchain firmware với Cortex-M4/FPU khi project
System sẵn sàng. Trên board cần kiểm tra EXTI, tốc độ timer, mutex I2C khi dùng
OLED, start trước scheduler, mất/kết nối lại MPU, queue đầy và stack/heap.
