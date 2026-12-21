#include "AP_FarDriverThrottle.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BattMonitor/AP_BattMonitor_Backend.h>
#include <AP_ESC_Telem/AP_ESC_Telem.h>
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

    // Статусные биты FarDriver (байт 10)
    constexpr uint8_t STATUS_REVERSE       = (1U << 0);
    constexpr uint8_t STATUS_MOTOR_LINK    = (1U << 1);
    constexpr uint8_t STATUS_GPS_OK        = (1U << 2);
    constexpr uint8_t STATUS_GPS_VALID     = (1U << 3);
    constexpr uint8_t STATUS_OVERHEAT      = (1U << 4);
    constexpr uint8_t STATUS_BMS_LINK      = (1U << 5);
    constexpr uint8_t STATUS_CHARGING      = (1U << 6);

    // Температурные пороги (°C), гистерезис 10 °C
    constexpr int8_t MOTOR_TEMP_WARN_C      = 100;
    constexpr int8_t CONTROLLER_TEMP_WARN_C = 90;
    constexpr int8_t TEMP_HYST_C            = 10;

    // Детектор заклинивания / остановки вала
    constexpr uint8_t  STALL_POWER_PERCENT = 30;
    constexpr uint16_t STALL_RPM           = 50;
    constexpr uint32_t STALL_TIME_MS       = 2000;

    // Проверка обратной связи направления
    constexpr uint32_t DIR_MISMATCH_TIME_MS = 1000;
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

bool AP_FarDriverThrottle::charging() const
{
    return link_ok() && _status_valid && ((_last_status & STATUS_CHARGING) != 0);
}

bool AP_FarDriverThrottle::overheated() const
{
    return link_ok() && _status_valid &&
           (((_last_status & STATUS_OVERHEAT) != 0) || _motor_hot_warned || _controller_hot_warned);
}

bool AP_FarDriverThrottle::drive_fault() const
{
    return link_ok() && _status_valid && ((_last_status & STATUS_MOTOR_LINK) == 0);
}

void AP_FarDriverThrottle::update_status(const FardriverTelemetry &t)
{
    const uint8_t status = t.status;
    const uint8_t old = _last_status;
    const bool had_status = _status_valid;

    const bool charging_now = (status & STATUS_CHARGING) != 0;
    const bool charging_old = had_status && ((old & STATUS_CHARGING) != 0);
    if (charging_now != charging_old) {
        if (charging_now) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "FarDriver: charging active");
        } else {
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: charging off");
        }
    }

    const bool overheat_now = (status & STATUS_OVERHEAT) != 0;
    const bool overheat_old = had_status && ((old & STATUS_OVERHEAT) != 0);
    if (overheat_now != overheat_old) {
        if (overheat_now) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "FarDriver: overheat flag");
        } else {
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: overheat cleared");
        }
    }

    const bool motor_link_now = (status & STATUS_MOTOR_LINK) != 0;
    const bool motor_link_old = had_status && ((old & STATUS_MOTOR_LINK) != 0);
    if ((had_status && motor_link_now != motor_link_old) || (!had_status && !motor_link_now)) {
        if (motor_link_now) {
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: motor controller link restored");
        } else {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "FarDriver: motor controller link lost");
        }
    }

    if (t.temperature_mot >= MOTOR_TEMP_WARN_C) {
        if (!_motor_hot_warned) {
            _motor_hot_warned = true;
            gcs().send_text(MAV_SEVERITY_WARNING, "FarDriver: motor hot (%dC)", (int)t.temperature_mot);
        }
    } else if (t.temperature_mot <= (MOTOR_TEMP_WARN_C - TEMP_HYST_C) && _motor_hot_warned) {
        _motor_hot_warned = false;
        gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: motor temp ok (%dC)", (int)t.temperature_mot);
    }

    if (t.temperature_ecu >= CONTROLLER_TEMP_WARN_C) {
        if (!_controller_hot_warned) {
            _controller_hot_warned = true;
            gcs().send_text(MAV_SEVERITY_WARNING, "FarDriver: controller hot (%dC)", (int)t.temperature_ecu);
        }
    } else if (t.temperature_ecu <= (CONTROLLER_TEMP_WARN_C - TEMP_HYST_C) && _controller_hot_warned) {
        _controller_hot_warned = false;
        gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: controller temp ok (%dC)", (int)t.temperature_ecu);
    }

    _motor_temp_c = t.temperature_mot;
    _controller_temp_c = t.temperature_ecu;
    _last_status = status;
    _status_valid = true;
}

void AP_FarDriverThrottle::update_battery_and_esc(uint32_t now)
{
    const uint32_t dt_ms = (_last_batt_ms == 0) ? 0 : (now - _last_batt_ms);
    _last_batt_ms = now;
    const bool fresh = !_link_failsafe && (_last_rx_ms != 0) &&
                       ((now - _last_rx_ms) <= link_timeout_ms());

    if (fresh && _batt_current > 0.0f && _batt_current <= 680.0f && dt_ms > 0) {
        _consumed_mah += _batt_current * (float)dt_ms / 3600.0f;
    }

#if AP_BATTERY_ENABLED && AP_BATTERY_SCRIPTING_ENABLED
    // Feed FarDriver battery data into AP_BattMonitor (configured as Scripting)
    // so ArduPilot sends BATTERY_STATUS to the GCS and QGC shows SOC/voltage/current.
    BattMonitorScript_State bs{};
    bs.voltage = _batt_voltage;
    if (fresh && _batt_soc != 255) {
        bs.healthy = true;
        bs.capacity_remaining_pct = _batt_soc;
        bs.current_amps = _batt_current;
        bs.consumed_mah = _consumed_mah;
    } else {
        bs.healthy = false;
        bs.capacity_remaining_pct = UINT8_MAX;
    }
    AP::battery().handle_scripting(0, bs);
#endif

#if HAL_WITH_ESC_TELEM
    if (fresh) {
        AP_ESC_Telem_Backend::TelemetryData td{};
        td.temperature_cdeg = (int16_t)_controller_temp_c * 100;
        td.motor_temp_cdeg = (int16_t)_motor_temp_c * 100;
        td.voltage = _batt_voltage;
        td.current = _batt_current;
        td.consumption_mah = _consumed_mah;
        const uint16_t mask = AP_ESC_Telem_Backend::TelemetryType::TEMPERATURE |
                              AP_ESC_Telem_Backend::TelemetryType::MOTOR_TEMPERATURE |
                              AP_ESC_Telem_Backend::TelemetryType::VOLTAGE |
                              AP_ESC_Telem_Backend::TelemetryType::CURRENT |
                              AP_ESC_Telem_Backend::TelemetryType::CONSUMPTION;
        AP::esc_telem().update_telem_data(0, td, mask);
        AP::esc_telem().update_rpm(0, (float)_last_rpm, 0.0f);
    }
#endif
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
            update_status(telemetry_data);
            _rx_frames++;
            
            // Отправляем именованные флоаты для графиков в Mission Planner
            if (now - _last_telem_float_ms >= TELEMETRY_FLOAT_INTERVAL_MS) {
                _last_telem_float_ms = now;
                gcs().send_named_float("OUTBM_Volt", telemetry_data.voltage);
                gcs().send_named_float("OUTBM_Curr", telemetry_data.current);
                gcs().send_named_float("OUTBM_Temp", (float)telemetry_data.temperature_mot); // Исправлено имя поля
                gcs().send_named_float("OUTBM_TECU", (float)telemetry_data.temperature_ecu);
                gcs().send_named_float("OUTBM_SOC", (float)telemetry_data.charge_state);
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

    if (now - _last_batt_ms >= BATTERY_INTERVAL_MS) {
        update_battery_and_esc(now);
    }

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

    const bool telemetry_fresh = (_last_rx_ms != 0) &&
                                 ((now - _last_rx_ms) <= REVERSE_STOP_FRESH_MS) &&
                                 _status_valid;

    // Stall detection: commanded power above threshold but the shaft is not turning
    if (_link_failsafe || !telemetry_fresh || CurrentPower < STALL_POWER_PERCENT) {
        _stall_since_ms = 0;
        if (_stall_fault) {
            _stall_fault = false;
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: motor stall cleared");
        }
    } else if (_last_rpm <= STALL_RPM) {
        if (_stall_since_ms == 0) {
            _stall_since_ms = now;
        } else if (!_stall_fault && (now - _stall_since_ms) >= STALL_TIME_MS) {
            _stall_fault = true;
            gcs().send_text(MAV_SEVERITY_CRITICAL,
                            "FarDriver: motor stalled (pwr=%u%%, rpm=%u)",
                            (unsigned)CurrentPower, (unsigned)_last_rpm);
        }
    } else {
        _stall_since_ms = 0;
        if (_stall_fault) {
            _stall_fault = false;
            gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: motor stall cleared");
        }
    }

    // Direction feedback check against the drive's reverse status bit
    if (telemetry_fresh && CurrentPower >= MIN_MOVE_POWER_PERCENT) {
        const bool reported_reverse = (_last_status & STATUS_REVERSE) != 0;
        const bool command_reverse = (CurrentDir == DIRECTION_REVERSE);
        if (reported_reverse != command_reverse) {
            if (_dir_mismatch_since_ms == 0) {
                _dir_mismatch_since_ms = now;
            } else if (!_dir_mismatch_warned && (now - _dir_mismatch_since_ms) >= DIR_MISMATCH_TIME_MS) {
                _dir_mismatch_warned = true;
                gcs().send_text(MAV_SEVERITY_CRITICAL,
                                "FarDriver: direction mismatch (cmd=%s, drive=%s)",
                                command_reverse ? "R" : "D", reported_reverse ? "R" : "D");
            }
        } else {
            _dir_mismatch_since_ms = 0;
            if (_dir_mismatch_warned) {
                _dir_mismatch_warned = false;
                gcs().send_text(MAV_SEVERITY_NOTICE, "FarDriver: direction feedback OK");
            }
        }
    } else {
        _dir_mismatch_since_ms = 0;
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
        gcs().send_named_float("FD_Status", (float)_last_status);
    }
}
