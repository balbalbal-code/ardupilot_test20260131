//
// Simple test for the AP_AHRS interface
//

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_ExternalAHRS/AP_ExternalAHRS.h>
#include <AP_Vehicle/AP_Vehicle.h>

void setup();
void loop();

const AP_HAL::HAL& hal = AP_HAL::get_HAL();


static AP_SerialManager serial_manager;

class DummyVehicle : public AP_Vehicle {
public:
    AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override { return true; };
    uint8_t get_mode() const override { return 1; };
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) override {};
    void init_ardupilot() override {};
    void load_parameters() override {};
    void init() {
        BoardConfig.init();     // 初始化飞控板基本配置，包括gpio、sbus驱动初始化，系统RTC设置，SD卡初始化
        ins.init(100);          // 惯性传感器采样频率初始化，为多级滤波器使能并分配内存，
        ahrs.init();            // 更新飞控板安装角度，并配置到imu和磁罗盘；使能多源传感器融合算法（dcm or ekf）
    }
    AP_Int32 unused_log_bitmask;
    struct LogStructure log_structure[1] = {
    };
    const AP_Int32 &get_log_bitmask() override { return unused_log_bitmask; }

    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    uint8_t get_num_log_structures() const override {
        return 0;
    }
};

static DummyVehicle vehicle;

// choose which AHRS system to use
// AP_AHRS_DCM ahrs = AP_AHRS_DCM::create(barometer, gps);
auto &ahrs = vehicle.ahrs;
// 在硬件启动时，调用一次setup()，main()函数隐藏在HAL
void setup(void)
{
    vehicle.init();
    serial_manager.init();      // 根据不同串口协议，初始化串口（波特率，端口）
    AP::compass().init();
    if (!AP::compass().read()) {
        hal.console->printf("No compass detected\n");
    }
    AP::gps().init();
}
// 在AP_HAL中循环调用
void loop(void)
{
    static uint16_t counter;
    static uint32_t last_t, last_print, last_compass;
    uint32_t now = AP_HAL::micros();
    float heading = 0;

    if (last_t == 0) {
        last_t = now;
        return;
    }
    last_t = now;

    if (now - last_compass > 100 * 1000UL &&
        AP::compass().read()) {
        heading = AP::compass().calculate_heading(ahrs.get_rotation_body_to_ned());
        // read compass at 10Hz
        last_compass = now;
    }

    ahrs.update();
    counter++;

    if (now - last_print >= 100000 /* 100ms : 10hz */) {
        Vector3f drift  = ahrs.get_gyro_drift();
        hal.console->printf(
                "r:%4.1f  p:%4.1f y:%4.1f "
                    "drift=(%5.1f %5.1f %5.1f) hdg=%.1f rate=%.1f\n",
                (double)ahrs.get_roll_deg(),
                (double)ahrs.get_pitch_deg(),
                (double)ahrs.get_yaw_deg(),
                (double)degrees(drift.x),
                (double)degrees(drift.y),
                (double)degrees(drift.z),
                (double)(AP::compass().use_for_yaw() ? degrees(heading) : 0.0f),
                (double)((1.0e6f * counter) / (now-last_print)));
        last_print = now;
        counter = 0;
    }
}

GCS_Dummy _gcs;

AP_HAL_MAIN();
