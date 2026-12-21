#ifndef AP_FAR_DRIVER_THROTTLE_H
#define AP_FAR_DRIVER_THROTTLE_H

#include <AP_HAL/AP_HAL.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_Param/AP_Param.h>
#include "fardriver_protocol.h"

class AP_FarDriverThrottle 
{
    public:
        AP_FarDriverThrottle();

        void init(AP_SerialManager &serial_manager);
        void update(float throttle_out);

        bool enabled() const { return _uart != nullptr; }
        bool link_ok() const;
        bool link_failsafe() const { return _link_failsafe; }

        static const struct AP_Param::GroupInfo var_info[];

    private:
        uint32_t link_timeout_ms() const;

        AP_HAL::UARTDriver* _uart = nullptr;
        uint32_t _last_send_ms = 0;
        const uint32_t SEND_INTERVAL_MS = 100; 
        uint32_t _last_rx_ms = 0;
        uint32_t _last_link_warn_ms = 0;
        uint32_t _last_diag_ms = 0;
        uint32_t _last_telem_float_ms = 0;
        uint32_t _last_batt_ms = 0;
        uint32_t _rx_bytes = 0;
        uint32_t _rx_frames = 0;
        uint16_t _last_rpm = 0;
        float _batt_voltage = 0.0f;
        float _batt_current = 0.0f;
        uint8_t _batt_soc = 255;
        bool _link_failsafe = false;
        bool _rev_wait_warned = false;

        AP_Int16 max_rpm;
        AP_Int16 link_timeout;
};

#endif
