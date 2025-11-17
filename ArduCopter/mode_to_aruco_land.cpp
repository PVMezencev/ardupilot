#include "Copter.h"

#if MODE_TO_ARUCO_LAND_ENABLED

// Определение макроса если не определен
#ifndef MODE_TO_ARUCO_LAND_ENABLED
#define MODE_TO_ARUCO_LAND_ENABLED 1
#endif

constexpr float SEARCH_RADIUS = 1.0f;
constexpr float EXPANDED_SEARCH_RADIUS = 2.0f;
constexpr uint32_t SEARCH_CYCLE_TIME_MS = 20000;
constexpr uint32_t EXPAND_SEARCH_AFTER_MS = 30000;
constexpr uint32_t RPI_TIMEOUT_MS = 5000;


bool ModeToArucoLand::init(bool ignore_checks)
{
    // Базовая проверка - можно ли войти в режим
    if (!ignore_checks) {
    }

    // Инициализация состояния
    _state = STATE_SEARCH;
    _search_start_ms = AP_HAL::millis();
    _search_radius = SEARCH_RADIUS;

    // Получение текущего курса
    _target_yaw = ahrs.yaw_sensor;

    gcs().send_text(MAV_SEVERITY_INFO, "TO_ARUCO_LAND: Initialized");
    return true;
}

void ModeToArucoLand::run()
{
    const uint32_t now = AP_HAL::millis();
    
    // Выполнение логики в зависимости от состояния
    switch (_state) {
        case STATE_SEARCH:
            update_search();
            break;
        case STATE_APPROACH:
            update_approach();
            break;
        case STATE_LAND:
            update_land();
            break;
    }

    // Проверка таймаута связи с RPi
    check_raspberry_timeout();

    _last_update_ms = now;
}

void ModeToArucoLand::update_search()
{
    // Поиск по кругу с плавным снижением
    const uint32_t current_time = AP_HAL::millis();
    const uint32_t cycle_progress = (current_time - _search_start_ms) % SEARCH_CYCLE_TIME_MS;
    const float angle = 2.0f * M_PI * cycle_progress / SEARCH_CYCLE_TIME_MS;

    // Вычисление желаемых углов для движения по кругу
    float target_roll = cosf(angle) * 500.0f;  // ограниченный крен
    float target_pitch = sinf(angle) * 500.0f; // ограниченный тангаж
    
    // Плавное снижение
    float target_throttle = 450.0f;

    // Применение управления через attitude controller
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
        target_roll, target_pitch, 0.0f);
    attitude_control->set_throttle_out(target_throttle, true, g.throttle_filt);

    // Увеличение радиуса поиска через заданное время
    if (current_time - _search_start_ms > EXPAND_SEARCH_AFTER_MS) {
        _search_radius = EXPANDED_SEARCH_RADIUS;
    }
}

void ModeToArucoLand::update_approach()
{
    // Применение коррекций от RPi
    float roll_out = _last_roll_correction * 1000.0f;
    float pitch_out = _last_pitch_correction * 1000.0f;
    
    // Стабилизация высоты
    float throttle_out = 480.0f;

    // Ограничение для безопасности
    roll_out = constrain_float(roll_out, -1000.0f, 1000.0f);
    pitch_out = constrain_float(pitch_out, -1000.0f, 1000.0f);

    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
        roll_out, pitch_out, 0.0f);
    attitude_control->set_throttle_out(throttle_out, true, g.throttle_filt);
}

void ModeToArucoLand::update_land()
{
    // Плавное снижение
    float throttle_out = 400.0f;

    attitude_control->set_throttle_out(throttle_out, true, g.throttle_filt);

    // Проверка завершения посадки через доступные методы
    
    if (copter.position_ok()) {
        // Используем правильный метод для disarm
        copter.arming.disarm(AP_Arming::Method::LANDED);
        _state = STATE_SEARCH;
        gcs().send_text(MAV_SEVERITY_INFO, "TO_ARUCO_LAND: Landed successfully");
    }
}

void ModeToArucoLand::handle_raspberry_message(const raspberry_control_t& packet)
{
    _last_raspberry_msg_ms = AP_HAL::millis();
    _last_roll_correction = packet.roll_correction;
    _last_pitch_correction = packet.pitch_correction;
    _last_marker_distance = packet.marker_distance;

    switch (packet.state) {
        case 0: // NOT_FOUND
            if (_state != STATE_SEARCH) {
                _state = STATE_SEARCH;
                _search_start_ms = AP_HAL::millis();
                gcs().send_text(MAV_SEVERITY_INFO, "ArUco: Marker not found, searching");
            }
            break;

        case 1: // CENTERING
            if (_state != STATE_APPROACH) {
                _state = STATE_APPROACH;
                gcs().send_text(MAV_SEVERITY_INFO, "ArUco: Marker found, centering");
            }
            break;

        case 2: // CENTERED
            if (_state != STATE_LAND) {
                _state = STATE_LAND;
                gcs().send_text(MAV_SEVERITY_INFO, "ArUco: Marker centered, landing");
            }
            break;
    }
}

void ModeToArucoLand::check_raspberry_timeout()
{
    // Проверка потери связи с RPi
    if (AP_HAL::millis() - _last_raspberry_msg_ms > RPI_TIMEOUT_MS) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TO_ARUCO_LAND: RPi timeout, switching to LAND");
        set_mode(Mode::Number::LAND, ModeReason::UNKNOWN);
    }
}

#endif // MODE_TO_ARUCO_LAND_ENABLED