/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  Quectel LG290P (03) GNSS driver

  The LG290P speaks NMEA 0183, a set of proprietary $PQTM commands and
  RTCM3 (input for RTK corrections). There is no binary protocol. This
  driver:

   - identifies the receiver with the $PQTMVERNO query
   - configures the message set and rate at start up (unless
     GPS_AUTO_CONFIG is disabled)
   - takes position/velocity/time from $PQTMPVT, the RTK quality
     indicator and correction age from GGA, position accuracy estimates
     from $PQTMEPE and speed accuracy from $PQTMVEL
   - forwards RTCM3 corrections from the autopilot to the receiver
   - optionally enables the receiver's PPS output pin (GPS_DRV_OPTIONS
     bit 9), which is a hardware signal and needs its own wire to a
     PPS-capable input on the autopilot; it cannot be read over the UART

  Protocol reference: Quectel LG290P GNSS Protocol Specification V1.0.0
 */
#pragma once

#include "AP_GPS_config.h"

#if AP_GPS_QUECTEL_ENABLED

#include <AP_Math/AP_Math.h>
#include "AP_GPS.h"
#include "GPS_Backend.h"
#include <AP_HAL/utility/RingBuffer.h>

class AP_GPS_QUECTEL : public AP_GPS_Backend
{
    friend class AP_GPS_QUECTEL_Test;

public:
    AP_GPS_QUECTEL(AP_GPS &_gps, AP_GPS::Params &_params, AP_GPS::GPS_State &_state, AP_HAL::UARTDriver *_port);

    bool read() override;

    // feed one byte to the detector. Returns true when the stream
    // identifies an LG290P
    static bool _detect(struct QUECTEL_detect_state &state, uint8_t data);

    const char *name() const override { return "Quectel LG290P"; }

    // RTCM3 corrections from the autopilot, queued for the UART
    void inject_data(const uint8_t *data, uint16_t len) override;

    AP_GPS::GPS_Status highest_supported_status(void) override { return AP_GPS::GPS_OK_FIX_3D_RTK_FIXED; }

    bool is_configured(void) const override {
        return gps._auto_config == AP_GPS::GPS_AUTO_CONFIG_DISABLE || config.step >= config_step_count;
    }

    bool is_healthy(void) const override;

    bool get_lag(float &lag_sec) const override { lag_sec = 0.15f; return true; }

    void broadcast_configuration_failure_reason(void) const override;

#if HAL_LOGGING_ENABLED
    void Write_AP_Logger_Log_Startup_messages() const override;
#endif

    // the command sent to the receiver at each configuration step
    // (without $, checksum and line ending), or nullptr past the end
    static const char *config_command(uint8_t step, char *buf, uint8_t buflen, uint16_t rate_ms,
                                       bool pps_enable = false);

private:
    // one parsed sentence, with fields split in place
    static constexpr uint8_t MAX_FIELDS = 24;
    static constexpr uint16_t LINE_LEN = 192;

    // number of steps in the configuration sequence
    static constexpr uint8_t config_step_count = 14;

    static constexpr uint32_t CONFIG_TIMEOUT_MS = 300;
    static constexpr uint8_t CONFIG_MAX_TRIES = 5;

    // bytes queued for the UART, commands and RTCM3 alike so that
    // messages are never interleaved
    ByteBuffer tx_buf{2048};

    // line parser
    char line[LINE_LEN] {};
    uint16_t line_len = 0;
    bool in_line = false;
    uint8_t ck_calc = 0;
    bool in_checksum = false;
    uint8_t ck_digits = 0;
    uint8_t ck_recv = 0;

    bool parse_byte(uint8_t c);
    bool handle_sentence(char *s, uint16_t len);

    // sentence handlers, f[0] is the sentence name
    bool handle_pvt(char *f[], uint8_t n, uint16_t sentence_len);
    bool handle_gga(char *f[], uint8_t n);
    void handle_epe(char *f[], uint8_t n);
    void handle_vel(char *f[], uint8_t n);
    void handle_version(char *f[], uint8_t n);
    void handle_command_reply(char *f[], uint8_t n);

    // number parsing helpers, all return false on an empty/invalid field
    static bool parse_scaled(const char *s, uint8_t decimals, int32_t &out);
    static bool parse_float(const char *s, float &out);

    // one navigation epoch assembled from PVT and GGA
    struct {
        bool valid;
        int32_t time_ms;       // hhmmss.sss as integer, epoch key
        uint32_t date_ddmmyy;
        uint32_t tow_ms;
        uint8_t fix_type;
        uint8_t num_sv;
        bool have_pos;
        int32_t lat, lng, alt_cm;
        bool have_sep;
        float sep_m;
        bool have_vel;
        Vector3f vel_ned;
        uint16_t hdop_cm, vdop_cm;
        uint32_t arrival_ms;
        uint16_t length;       // PQTMPVT sentence length, for UART timestamp
    } pvt {};

    struct {
        bool valid;
        int32_t time_ms;
        uint8_t quality;
        bool have_diff_age;
        float diff_age_s;
    } gga {};

    struct {
        bool valid;
        uint32_t last_ms;
        float horizontal, vertical;
    } epe {};

    struct {
        bool valid;
        uint32_t last_ms;
        float speed_acc;
    } vel {};

    // commit the current epoch to the frontend state
    bool commit_epoch(bool have_quality);
    static AP_GPS::GPS_Status status_from(uint8_t fix_type, bool have_quality, uint8_t quality);
    static void set_auto_config_for_test(AP_GPS &g, int8_t v) { g._auto_config.set(v); }

    // configuration state machine
    struct {
        uint8_t step;
        uint8_t tries;
        uint8_t failures;
        bool sent;
        uint32_t sent_ms;
        uint32_t resume_ms;    // hold off until this time (after a reset)
        char pending[24];      // command name we expect a reply from
    } config {};

    void update_config();
    void config_reply(bool ok);
    bool send_command(const char *cmd);
    // steps of the receiver-mode switch sequence to rover (mode 1), 0 when not switching
    uint8_t switch_step = 0;

    // write as much of tx_buf as the UART will take
    void flush_tx();

    // receiver identification
    char fw_version[24] {};
    char fw_date[12] {};
    bool have_version = false;

    uint32_t last_pvt_ms = 0;
    uint8_t rcvr_mode = 0;         // 0 unknown, 1 rover, 2 base
    bool announced = false;
};

// sent while probing baud rates so that the receiver announces itself
// even when it is not streaming NMEA
#define QUECTEL_DETECT_SETUP "$PQTMVERNO*58\r\n"

#endif // AP_GPS_QUECTEL_ENABLED
