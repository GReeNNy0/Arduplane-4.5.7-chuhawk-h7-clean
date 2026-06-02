#include "Plane.h"

// =====================================================
// NO GPS LAUNCH SETTINGS
// =====================================================

// Целевой pitch после BOOST-фазы
static constexpr int16_t NO_GPS_CLIMB_PITCH_CD = 3500;    // 35°

// Сколько держим pitch, который был в момент запуска мотора
static constexpr uint32_t NO_GPS_BOOST_TIME_MS = 1500;    // 1.5 sec

// Время плавного выхода с boost pitch до 35°
static constexpr uint32_t NO_GPS_RAMP_TIME_MS = 2000;     // 2 sec

// Ограничения boost pitch
static constexpr int16_t NO_GPS_BOOST_PITCH_MIN_CD = 0;     // 0°
static constexpr int16_t NO_GPS_BOOST_PITCH_MAX_CD = 4500;  // 45°

// Состояние NO GPS логики
static bool nogps_motor_started = false;
static uint32_t nogps_motor_start_ms = 0;
static int16_t nogps_boost_pitch_cd = 0;


bool Plane::auto_takeoff_check(void)
{
    const uint32_t now = millis();

    // До запуска мотора:
    // крылья ровно, pitch нейтральный.
    nav_roll_cd = 0;
    nav_pitch_cd = 0;

    // Если не заармлен — всё сбрасываем.
    if (!arming.is_armed_and_safety_off()) {
        memset(&takeoff_state, 0, sizeof(takeoff_state));

        auto_state.baro_takeoff_alt = barometer.get_altitude();

        nogps_motor_started = false;
        nogps_motor_start_ms = 0;
        nogps_boost_pitch_cd = 0;

        return false;
    }

    // Защита от разрыва цикла проверки
    if (takeoff_state.last_check_ms &&
        (now - takeoff_state.last_check_ms) > 200) {
        memset(&takeoff_state, 0, sizeof(takeoff_state));
        return false;
    }

    takeoff_state.last_check_ms = now;

    // =====================================================
    // IMU acceleration without gravity
    // =====================================================

    const Vector3f acc_body = ins.get_accel();

    const Vector3f g_ef(0.0f, 0.0f, GRAVITY_MSS);

    const Matrix3f &Rbn = ahrs.get_rotation_body_to_ned();

    const Vector3f g_body = Rbn.transposed() * g_ef;

    const Vector3f acc_lin = acc_body - g_body;

    float xacc = acc_lin.x;

    // Фильтр ускорения
    static float xacc_f = 0.0f;
    const float alpha = 0.2f;
    xacc_f += alpha * (xacc - xacc_f);
    xacc = xacc_f;

    // Задержка после толчка
    const uint16_t wait_time_ms =
        MIN(uint16_t(g.takeoff_throttle_delay) * 100, 12700);

    // =====================================================
    // SINGLE PUSH: start motor and launch
    // =====================================================

    if (!takeoff_state.launchTimerStarted) {

        // Ждём единственный толчок
        if (!is_zero(g.takeoff_throttle_min_accel) &&
            xacc < g.takeoff_throttle_min_accel) {
            return false;
        }

        takeoff_state.launchTimerStarted = true;
        takeoff_state.last_tkoff_arm_time = now;

        gcs().send_text(MAV_SEVERITY_INFO,
                        "NO GPS LAUNCH: push %.2f wait %.1f",
                        (double)xacc,
                        (double)(wait_time_ms * 0.001f));

        return false;
    }

    // Проверка ориентации
    if (ahrs.pitch_sensor <= -3000 ||
        ahrs.pitch_sensor >= 8000 ||
        (!fly_inverted() && labs(ahrs.roll_sensor) > 4500)) {

        gcs().send_text(MAV_SEVERITY_WARNING,
                        "NO GPS LAUNCH: bad attitude");

        takeoff_state.launchTimerStarted = false;
        takeoff_state.last_tkoff_arm_time = 0;
        return false;
    }

    // Ждём задержку после толчка
    if ((now - takeoff_state.last_tkoff_arm_time) < wait_time_ms) {
        return false;
    }

    // Запуск TAKEOFF
    takeoff_state.launchTimerStarted = false;
    takeoff_state.last_tkoff_arm_time = 0;
    takeoff_state.start_time_ms = now;

    steer_state.hold_course_cd = -1;
    steer_state.locked_course_err = 0;

    auto_state.baro_takeoff_alt = barometer.get_altitude();

    nogps_motor_started = true;
    nogps_motor_start_ms = now;

    // Запоминаем pitch в момент запуска
    nogps_boost_pitch_cd = constrain_int16(
        ahrs.pitch_sensor,
        NO_GPS_BOOST_PITCH_MIN_CD,
        NO_GPS_BOOST_PITCH_MAX_CD
    );

    gcs().send_text(MAV_SEVERITY_INFO,
                    "NO GPS LAUNCH: motor start xacc %.2f boost %.1f",
                    (double)xacc,
                    (double)(nogps_boost_pitch_cd * 0.01f));

    return true;
}


void Plane::takeoff_calc_roll(void)
{
    // Без GPS держим только крылья ровно
    nav_roll_cd = 0;
}


void Plane::takeoff_calc_pitch(void)
{
    const uint32_t now = millis();

    // До старта мотора — нейтральный pitch
    if (!nogps_motor_started || takeoff_state.start_time_ms == 0) {
        nav_pitch_cd = 0;
        return;
    }

    const uint32_t dt_from_motor = now - nogps_motor_start_ms;

    // =====================================================
    // BOOST PHASE
    // =====================================================
    // Держим pitch, который был в момент броска.
    // Не пытаемся агрессивно опустить нос вниз.
    // =====================================================

    if (dt_from_motor < NO_GPS_BOOST_TIME_MS) {
        nav_pitch_cd = nogps_boost_pitch_cd;
        return;
    }

    // =====================================================
    // CLIMB RAMP
    // =====================================================

    const uint32_t ramp_dt = dt_from_motor - NO_GPS_BOOST_TIME_MS;

    if (ramp_dt >= NO_GPS_RAMP_TIME_MS) {
        nav_pitch_cd = NO_GPS_CLIMB_PITCH_CD;
        return;
    }

    const float k = float(ramp_dt) / float(NO_GPS_RAMP_TIME_MS);

    nav_pitch_cd = nogps_boost_pitch_cd +
        int16_t(k * float(NO_GPS_CLIMB_PITCH_CD - nogps_boost_pitch_cd));
}


int16_t Plane::get_takeoff_pitch_min_cd(void)
{
    return 0;
}


int8_t Plane::takeoff_tail_hold(void)
{
    return 0;
}


#if AP_LANDINGGEAR_ENABLED
void Plane::landing_gear_update(void)
{
    g2.landing_gear.update(relative_ground_altitude(g.rangefinder_landing));
}
#endif
