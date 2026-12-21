#include "AP_FarDriverThrottle.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BattMonitor/AP_BattMonitor_Backend.h>
#include <cmath>

extern const AP_HAL::HAL& hal;

// Анонимное пространство имен для изоляции констант внутри этого файла
namespace {
    // Настройки портов и связи
    constexpr AP_SerialManager::SerialProtocol SERIAL_PROTO_FARDRIVER = (AP_SerialManager::SerialProtocol)100;
    constexpr uint32_t DEFAULT_BAUDRATE = 57600;

    // Лимиты буферов передачи/приема
    // КРИТИЧЕСКОЕ ИСПРАВЛЕНИЕ: Буфер увеличен до 64, так как входящий фрейм АНК стал 27 байт
    constexpr uint32_t MAX_RX_BYTES_PER_LOOP = 64; 
    constexpr uint32_t MIN_TX_SPACE_REQUIRED = 16;
    constexpr uint32_t PACKET_SIZE_BYTES = 16;

    // Временные интервалы (мс)
    // ИСПРАВЛЕНИЕ: Изменено на 500 мс согласно ТЗ вывода телеметрии
    constexpr uint32_t TELEMETRY_TEXT_INTERVAL_MS = 500; 
    constexpr uint32_t TELEMETRY_FLOAT_INTERVAL_MS = 250;
    constexpr uint32_t DIAG_INTERVAL_MS = 200;
    constexpr uint32_t BATTERY_INTERVAL_MS = 250;
    constexpr uint32_t REVERSE_GEAR_DELAY_MS = 1000;
    constexpr uint32_t REVERSE_STOP_FRESH_MS = 500;
    constexpr uint16_t REVERSE_STOP_RPM = 20;
    constexpr uint32_t DEFAULT_LINK_TIMEOUT_MS = 1500;
    constexpr uint32_t LINK_WARN_INTERVAL_MS = 2000;

    // Масштабирование и физика управления
    // throttle_out приходит в процентах -100..100 (как AP_MotorsUGV::get_throttle())
    // Порог трогания FarDriver: ниже 15 % мотор не вращается,
    // поэтому рабочий диапазон стика ремапится в [MIN_MOVE_POWER_PERCENT .. MAX_POWER_PERCENT]
    constexpr uint8_t MIN_MOVE_POWER_PERCENT = 15;
    constexpr uint8_t MAX_POWER_PERCENT = 100;
    
    // Шаги изменения мощности (Slew Rate)
    constexpr uint8_t POWER_RAMP_UP_STEP = 1;
    constexpr uint8_t POWER_RAMP_DOWN_STEP = 10;
    constexpr uint8_t POWER_REVERSE_BRAKE_STEP = 5;

    // Направления движения контроллера FarDriver
    constexpr uint8_t DIRECTION_FORWARD = 0;
    constexpr uint8_t DIRECTION_REVERSE = 1;
}

const AP_Param::GroupInfo AP_FarDriverThrottle::var_info[] = {
    AP_GROUPINFO("MAX_RPM", 1, AP_FarDriverThrottle, max_rpm, 3000),

    // @Param: LINK_TO
    // @DisplayName: FarDriver link timeout
    // @Description: No valid telemetry frame for this many ms fails link_ok() and triggers the throttle failsafe (immediate zero power; disarms when armed). 0 uses 1500 ms.
    // @Units: ms
    // @Range: 0 30000
    // @User: Standard
    AP_GROUPINFO("LINK_TO", 2, AP_FarDriverThrottle, link_timeout, 1500),
    AP_GROUPEND
};

AP_FarDriverThrottle::AP_FarDriverThrottle() {
    fardriver_protocol_init();
    AP_Param::setup_object_defaults(this, var_info);
}

void AP_FarDriverThrottle::init(AP_SerialManager &serial_manager) {
    _uart = serial_manager.find_serial(SERIAL_PROTO_FARDRIVER, 0);
    if (_uart == nullptr) {
        return;
    }
    uint32_t baud = serial_manager.find_baudrate(SERIAL_PROTO_FARDRIVER, 0);
    if (baud == 0) {
        baud = DEFAULT_BAUDRATE;
    }
    _uart->begin(baud);
    const int8_t port = serial_manager.find_portnum(SERIAL_PROTO_FARDRIVER, 0);
    gcs().send_text(MAV_SEVERITY_INFO, "FarDriver: using SERIAL%d @%u",
                    (int)port, (unsigned)baud);
}

uint32_t AP_FarDriverThrottle::link_timeout_ms() const
{
    const int16_t ms = link_timeout.get();
    return (ms > 0) ? (uint32_t)ms : DEFAULT_LINK_TIMEOUT_MS;
}

bool AP_FarDriverThrottle::link_ok() const
{
    if (_uart == nullptr || _last_rx_ms == 0) {
        return false;
    }
    return (AP_HAL::millis() - _last_rx_ms) <= link_timeout_ms();
}

void AP_FarDriverThrottle::update(float throttle_out) {
    if (_uart == nullptr || !_uart->is_initialized()) {
        return; 
    }

    const uint32_t now = AP_HAL::millis();
    uint32_t available_bytes = _uart->available();
    FardriverTelemetry telemetry_data{};

    if (available_bytes > MAX_RX_BYTES_PER_LOOP) {
        available_bytes = MAX_RX_BYTES_PER_LOOP;
    }
    _rx_bytes += available_bytes;
    
    for (uint32_t i = 0; i < available_bytes; i++) {
        const uint8_t b = _uart->read();
        if (fardriver_parse_telemetry(b, &telemetry_data)) {
            _last_rx_ms = now;
            _last_rpm = telemetry_data.rpm;
            _batt_voltage = telemetry_data.voltage;
            _batt_current = telemetry_data.current;
            _batt_soc = (telemetry_data.charge_state <= 100) ? telemetry_data.charge_state : 255;
            _rx_frames++;
            
            // Отправляем именованные флоаты для графиков в Mission Planner
            if (now - _last_telem_float_ms >= TELEMETRY_FLOAT_INTERVAL_MS) {
                _last_telem_float_ms = now;
                gcs().send_named_float("OUTBM_Volt", telemetry_data.voltage);
                gcs().send_named_float("OUTBM_Curr", telemetry_data.current);
                gcs().send_named_float("OUTBM_Temp", (float)telemetry_data.temperature_mot); // Исправлено имя поля
                gcs().send_named_float("OUTBM_RPM",  (float)telemetry_data.rpm);
                
                // ИСПРАВЛЕНИЕ: Вывод новых линейных и фазных токов на графики GCS телеметрии
                gcs().send_named_float("OUTBM_LCur", telemetry_data.line_current);
                gcs().send_named_float("OUTBM_PCur", telemetry_data.phase_current);
            }

            // Текстовый вывод в консоль GCS по таймеру
            static uint32_t last_gcs_text_ms = 0;
            if (now - last_gcs_text_ms >= TELEMETRY_TEXT_INTERVAL_MS) {
                last_gcs_text_ms = now;

                // В лог консоли выводим полные расширенные данные по токам и заряду АКБ
                gcs().send_text(MAV_SEVERITY_INFO, "OUTB_MOT: RPM: %u | Bat: %.1fV | %.1fA | LineCur: %.1fA | PhaseCur: %.1fA | SOC: %d%%", 
                                telemetry_data.rpm, 
                                (double)telemetry_data.voltage, 
                                (double)telemetry_data.current,
                                (double)telemetry_data.line_current,
                                (double)telemetry_data.phase_current,
                                telemetry_data.charge_state);
            }
        }
    }

    // Watchdog: only a valid telemetry frame proves the link. Trigger the
    // failsafe only after a link that was up goes silent, so a vehicle without
    // a configured/powered drive does not trip it spuriously.
    if (_last_rx_ms != 0) {
        const uint32_t silent_ms = now - _last_rx_ms;
        if (silent_ms > link_timeout_ms()) {
            if (!_link_failsafe) {
                _link_failsafe = true;
                _last_link_warn_ms = now;
                gcs().send_text(MAV_SEVERITY_CRITICAL,
                                "FarDriver: link lost, STOP (silent %ums)",
                                (unsigned)silent_ms);
            } else if (_last_link_warn_ms == 0 ||
                       (now - _last_link_warn_ms) >= LINK_WARN_INTERVAL_MS) {
                _last_link_warn_ms = now;
                gcs().send_text(MAV_SEVERITY_CRITICAL,
                                "FarDriver: link still down (silent %ums)",
                                (unsigned)silent_ms);
            }
        } else if (_link_failsafe) {
            _link_failsafe = false;
            _last_link_warn_ms = 0;
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: link restored");
        }
    }

#if AP_BATTERY_ENABLED && AP_BATTERY_SCRIPTING_ENABLED
    // Feed FarDriver battery data into AP_BattMonitor (configured as Scripting)
    // so ArduPilot sends BATTERY_STATUS to the GCS and QGC shows SOC/voltage/current.
    if (now - _last_batt_ms >= BATTERY_INTERVAL_MS) {
        _last_batt_ms = now;
        BattMonitorScript_State bs{};
        bs.voltage = _batt_voltage;
        if (!_link_failsafe && _batt_soc != 255) {
            bs.healthy = true;
            bs.capacity_remaining_pct = _batt_soc;
            bs.current_amps = _batt_current;
        } else {
            bs.healthy = false;
            bs.capacity_remaining_pct = UINT8_MAX;
        }
        AP::battery().handle_scripting(0, bs);
    }
#endif

    // Логика отправки команд управления на FarDriver (раз в SEND_INTERVAL_MS)
    if (now - _last_send_ms < SEND_INTERVAL_MS) {
        return;
    }
    if (_uart->txspace() < MIN_TX_SPACE_REQUIRED) {
        return; 
    }
    _last_send_ms = now;

    uint8_t target_power = 0;
    uint8_t target_dir = DIRECTION_FORWARD;

    if (!_link_failsafe && !isnan(throttle_out)) {
        throttle_out = constrain_float(throttle_out, -MAX_POWER_PERCENT, MAX_POWER_PERCENT);
        const float throttle_mag = fabsf(throttle_out);
        if (throttle_mag > 0.0f) {
            // Ремап стика: 1..100 % -> [MIN_MOVE_POWER_PERCENT..MAX_POWER_PERCENT]
            const float mapped = MIN_MOVE_POWER_PERCENT +
                (MAX_POWER_PERCENT - MIN_MOVE_POWER_PERCENT) * (throttle_mag / (float)MAX_POWER_PERCENT);
            target_power = (uint8_t)constrain_float(mapped, MIN_MOVE_POWER_PERCENT, MAX_POWER_PERCENT);
            target_dir = (throttle_out < 0.0f) ? DIRECTION_REVERSE : DIRECTION_FORWARD;
        }
    }
    
    if (target_power > MAX_POWER_PERCENT) {
        target_power = MAX_POWER_PERCENT;
    }

    static uint8_t CurrentPower = 0;
    static uint8_t CurrentDir = DIRECTION_FORWARD;
    static uint32_t ReverseDelayTimer = 0;

    if (_link_failsafe) {
        // Failsafe: drop power immediately, bypassing slew/direction delays
        CurrentPower = 0;
        CurrentDir = DIRECTION_FORWARD;
        ReverseDelayTimer = 0;
        _rev_wait_warned = false;
    } else if (CurrentDir != target_dir) {
        // Безопасный переход на реверс (сброс газа в 0 -> задержка -> переключение)
        if (CurrentPower > 0) {
            CurrentPower = (CurrentPower > POWER_REVERSE_BRAKE_STEP) ? (CurrentPower - POWER_REVERSE_BRAKE_STEP) : 0;
        } else {
            if (ReverseDelayTimer == 0) {
                ReverseDelayTimer = now;
                _rev_wait_warned = false;
            }
            const bool telemetry_fresh = (_last_rx_ms != 0) &&
                                         ((now - _last_rx_ms) <= REVERSE_STOP_FRESH_MS);
            const bool motor_stopped = telemetry_fresh && (_last_rpm <= REVERSE_STOP_RPM);
            if ((now - ReverseDelayTimer) >= REVERSE_GEAR_DELAY_MS) {
                if (motor_stopped) {
                    CurrentDir = target_dir;
                    ReverseDelayTimer = 0;
                } else if (!_rev_wait_warned) {
                    _rev_wait_warned = true;
                    gcs().send_text(MAV_SEVERITY_INFO,
                                    "FarDriver: dir change wait, rpm=%u", (unsigned)_last_rpm);
                }
            }
        }
    } else {
        ReverseDelayTimer = 0;
        _rev_wait_warned = false;
        if (CurrentPower < target_power) {
            if (CurrentPower < MIN_MOVE_POWER_PERCENT && target_power >= MIN_MOVE_POWER_PERCENT) {
                // Мёртвую зону (до порога трогания) проскакиваем за один тик
                CurrentPower = MIN_MOVE_POWER_PERCENT;
            } else {
                CurrentPower += POWER_RAMP_UP_STEP;
                if (CurrentPower > target_power) {
                    CurrentPower = target_power;
                }
            }
        } else if (CurrentPower > target_power) {
            CurrentPower = (CurrentPower > POWER_RAMP_DOWN_STEP) ? (CurrentPower - POWER_RAMP_DOWN_STEP) : 0;
        }
    }

    uint8_t tx_packet[PACKET_SIZE_BYTES];
    fardriver_create_power_packet(CurrentPower, CurrentDir, tx_packet);
    _uart->write(tx_packet, PACKET_SIZE_BYTES);

    if (now - _last_diag_ms >= DIAG_INTERVAL_MS) {
        _last_diag_ms = now;
        gcs().send_named_float("FD_RxBytes", (float)_rx_bytes);
        gcs().send_named_float("FD_RxFrame", (float)_rx_frames);
        gcs().send_named_float("FD_Power", (float)CurrentPower);
        gcs().send_named_float("FD_Dir", (float)CurrentDir);
        gcs().send_named_float("FD_Thr", throttle_out);
        gcs().send_named_float("FD_Tgt", target_dir == DIRECTION_REVERSE
                                          ? -(float)target_power : (float)target_power);
    }
}
