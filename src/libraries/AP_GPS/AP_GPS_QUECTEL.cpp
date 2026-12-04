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
  Quectel LG290P (03) GNSS driver. See AP_GPS_QUECTEL.h
 */

#include "AP_GPS_config.h"

#if AP_GPS_QUECTEL_ENABLED

#include "AP_GPS_QUECTEL.h"
#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>

#include <ctype.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

extern const AP_HAL::HAL& hal;

// status text for the ground station. Skipped when no GCS is running,
// which is the case in the unit tests
#if HAL_GCS_ENABLED && !defined(HAL_BUILD_AP_PERIPH)
#define QUECTEL_TEXT(severity, format, args...) do { if (GCS::get_singleton() != nullptr) { GCS_SEND_TEXT(severity, format, ##args); } } while (0)
#else
#define QUECTEL_TEXT(severity, format, args...) GCS_SEND_TEXT(severity, format, ##args)
#endif

// how long to wait for the matching GGA before committing a PVT alone
#define QUECTEL_GGA_WAIT_MS 100

// time the receiver needs to come back after $PQTMSRR
#define QUECTEL_RESET_HOLDOFF_MS 3000

// a PVT older than this marks the receiver as unhealthy
#define QUECTEL_HEALTH_TIMEOUT_MS 2000

AP_GPS_QUECTEL::AP_GPS_QUECTEL(AP_GPS &_gps, AP_GPS::Params &_params, AP_GPS::GPS_State &_state, AP_HAL::UARTDriver *_port) :
    AP_GPS_Backend(_gps, _params, _state, _port)
{
    // this receiver reports vertical velocity and accuracy
    state.have_vertical_velocity = true;
    // the very first thing the module needs is its version
    config.step = 0;
}

/*
  detect a LG290P. The receiver answers $PQTMVERNO with
  $PQTMVERNO,LG290P03AANR01A03S,... and announces itself at boot with
  $PQTMVER,1,MODULE,LG290P03AANR01A03S,...
 */
bool AP_GPS_QUECTEL::_detect(struct QUECTEL_detect_state &state, uint8_t data)
{
    static const char reply[]   = "PQTMVERNO,LG290P";
    static const char startup[] = "PQTMVER,1,MODULE,LG290P";

    if (data == '$') {
        state.len = 0;
        state.active = true;
        return false;
    }
    if (!state.active) {
        return false;
    }
    if (data == '\r' || data == '\n' || data == '*') {
        state.active = false;
        return false;
    }
    if (state.len >= sizeof(state.buf)) {
        state.active = false;
        return false;
    }
    state.buf[state.len++] = char(data);

    if (state.len == sizeof(reply)-1 && memcmp(state.buf, reply, state.len) == 0) {
        state.active = false;
        return true;
    }
    if (state.len == sizeof(startup)-1 && memcmp(state.buf, startup, state.len) == 0) {
        state.active = false;
        return true;
    }
    return false;
}

/*
  configuration command for a step of the start up sequence. Every
  command is applied to the port we are connected to and is not saved
  to flash: it is re-sent at each boot, so a receiver is never left
  in a state the autopilot does not know about.
 */
const char *AP_GPS_QUECTEL::config_command(uint8_t step, char *buf, uint8_t buflen, uint16_t rate_ms, bool pps_enable)
{
    switch (step) {
    case 0:
        return "PQTMVERNO";
    case 1:
        return "PQTMCFGRCVRMODE,R";
    case 2:
        // match GPS_RATE_MS, whose own range is 50-200ms (5-20Hz,
        // the range AP_GPS health & itow timing track)
        snprintf(buf, buflen, "PQTMCFGFIXRATE,W,%u", unsigned(constrain_int32(rate_ms, 50, 1000)));
        return buf;
    case 3:
        return "PQTMCFGMSGRATE,W,GGA,1";
    case 4:
        return "PQTMCFGMSGRATE,W,PQTMPVT,1,1";
    case 5:
        return "PQTMCFGMSGRATE,W,PQTMEPE,1,2";
    case 6:
        return "PQTMCFGMSGRATE,W,RMC,0";
    case 7:
        return "PQTMCFGMSGRATE,W,VTG,0";
    case 8:
        return "PQTMCFGMSGRATE,W,GSA,0";
    case 9:
        return "PQTMCFGMSGRATE,W,GSV,0";
    case 10:
        return "PQTMCFGMSGRATE,W,GLL,0";
    case 11:
        // differential mode auto (use RTCM3 corrections when present),
        // absolute mode (ensure absolute position accuracy)
        return "PQTMCFGRTK,W,1,1";
    case 12:
        // speed accuracy, used for state.speed_accuracy (<MsgVer>=1 required)
        return "PQTMCFGMSGRATE,W,PQTMVEL,1,1";
    case 13:
        // PPS is a hardware pin, not something read back over the
        // UART: this only tells the receiver whether to drive it
        return pps_enable ? "PQTMCFGPPS,W,1,1,100,1,1,0" : "PQTMCFGPPS,W,1,0";
    }
    return nullptr;
}

/*
  queue a command with the NMEA framing and checksum
 */
bool AP_GPS_QUECTEL::send_command(const char *cmd)
{
    uint8_t ck = 0;
    for (const char *p = cmd; *p; p++) {
        ck ^= uint8_t(*p);
    }
    char out[80];
    const int n = snprintf(out, sizeof(out), "$%s*%02X\r\n", cmd, unsigned(ck));
    if (n <= 0 || n >= int(sizeof(out)) || tx_buf.space() < uint32_t(n)) {
        return false;
    }
    tx_buf.write((const uint8_t *)out, n);
    return true;
}

void AP_GPS_QUECTEL::flush_tx()
{
    if (port == nullptr) {
        return;
    }
    uint32_t avail;
    const uint8_t *p = tx_buf.readptr(avail);
    while (p != nullptr && avail > 0) {
        const uint32_t space = port->txspace();
        if (space == 0) {
            return;
        }
        const uint32_t n = port->write(p, MIN(avail, space));
        if (n == 0) {
            return;
        }
        tx_buf.advance(n);
        p = tx_buf.readptr(avail);
    }
}

/*
  RTCM3 data from the autopilot. It is queued as a whole or dropped
  as a whole: a fragment of a frame would only make the receiver
  discard the frame anyway, and must never be followed by a command.
 */
void AP_GPS_QUECTEL::inject_data(const uint8_t *data, uint16_t len)
{
    if (port == nullptr || len == 0) {
        return;
    }
    if (tx_buf.get_size() == 0) {
        // no queue memory, fall back to a direct write
        AP_GPS_Backend::inject_data(data, len);
        return;
    }
    if (tx_buf.space() >= len) {
        tx_buf.write(data, len);
    }
    flush_tx();
}

void AP_GPS_QUECTEL::update_config()
{
    if (gps._auto_config == AP_GPS::GPS_AUTO_CONFIG_DISABLE || config.step >= config_step_count) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    if (now < config.resume_ms) {
        return;
    }

    // commands to switch the receiver back to rover mode (mode 1) if it
    // was previously saved in base mode
    static const char *const switch_cmds[] = {
        "PQTMCFGRCVRMODE,W,1",
        "PQTMSAVEPAR",
        "PQTMSRR",
    };

    char buf[40];
    const char *cmd;
    if (switch_step != 0) {
        cmd = switch_cmds[switch_step-1];
    } else {
        const uint16_t rate_ms = (params.rate_ms > 0)
            ? uint16_t(constrain_int32(params.rate_ms, 50, 200))
            : gps.get_rate_ms(state.instance);
        cmd = config_command(config.step, buf, sizeof(buf), rate_ms,
                             option_set(AP_GPS::DriverOptions::QuectelEnablePPS));
    }
    if (cmd == nullptr) {
        config.step = config_step_count;
        return;
    }

    if (!config.sent) {
        if (!send_command(cmd)) {
            return;
        }
        config.sent = true;
        config.sent_ms = now;
        config.tries++;
        // replies are named after the command, up to the first comma
        const char *comma = strchr(cmd, ',');
        const size_t n = comma ? size_t(comma - cmd) : strlen(cmd);
        memset(config.pending, 0, sizeof(config.pending));
        strncpy(config.pending, cmd, MIN(n, sizeof(config.pending)-1));

        if (switch_step == 3) {
            // $PQTMSRR is not answered: the receiver reboots. Start again
            // once it is back.
            switch_step = 0;
            config.step = 0;
            config.tries = 0;
            config.sent = false;
            config.resume_ms = now + QUECTEL_RESET_HOLDOFF_MS;
            rcvr_mode = 1;
        }
        return;
    }

    if (now - config.sent_ms > CONFIG_TIMEOUT_MS) {
        config.sent = false;
        if (config.tries >= CONFIG_MAX_TRIES) {
            config_reply(false);
        }
    }
}

/*
  a reply to the command in flight has arrived (ok), or we gave up (!ok)
 */
void AP_GPS_QUECTEL::config_reply(bool ok)
{
    if (!ok) {
        config.failures++;
    }
    config.sent = false;
    config.tries = 0;
    config.pending[0] = 0;
    if (switch_step != 0) {
        if (switch_step < 3) {
            switch_step++;
        }
        return;
    }
    config.step++;
    if (config.step >= config_step_count) {
        QUECTEL_TEXT(MAV_SEVERITY_INFO, "GPS %u: %s configured%s",
                      unsigned(state.instance+1), name(),
                      config.failures ? " with errors" : "");
    }
}

void AP_GPS_QUECTEL::handle_command_reply(char *f[], uint8_t n)
{
    if (config.pending[0] == 0 || strcmp(f[0], config.pending) != 0 || n < 2) {
        return;
    }
    const bool error = strcmp(f[1], "ERROR") == 0;

    if (strcmp(f[0], "PQTMVERNO") == 0) {
        // $PQTMVERNO,<VerStr>,<BuildDate>,<BuildTime>
        if (!error && n >= 3) {
            memset(fw_version, 0, sizeof(fw_version));
            memset(fw_date, 0, sizeof(fw_date));
            strncpy(fw_version, f[1], sizeof(fw_version)-1);
            strncpy(fw_date, f[2], sizeof(fw_date)-1);
            have_version = true;
        }
        config_reply(!error);
        return;
    }

    if (error) {
        config_reply(false);
        return;
    }
    if (strcmp(f[0], "PQTMCFGRCVRMODE") == 0 && n >= 3 && config.step == 1 && switch_step == 0) {
        // $PQTMCFGRCVRMODE,OK,<Mode>
        rcvr_mode = uint8_t(atoi(f[2]));
        if (rcvr_mode != 1) {
            QUECTEL_TEXT(MAV_SEVERITY_WARNING, "GPS %u: LG290P switching to rover mode",
                          unsigned(state.instance+1));
            config.sent = false;
            config.tries = 0;
            config.pending[0] = 0;
            switch_step = 1;
            return;
        }
    }
    config_reply(strcmp(f[1], "OK") == 0);
}

/*
  $PQTMVER,1,MODULE,<VerStr>,<BuildDate>,<BuildTime> sent at power up
 */
void AP_GPS_QUECTEL::handle_version(char *f[], uint8_t n)
{
    if (n >= 5) {
        memset(fw_version, 0, sizeof(fw_version));
        memset(fw_date, 0, sizeof(fw_date));
        strncpy(fw_version, f[3], sizeof(fw_version)-1);
        strncpy(fw_date, f[4], sizeof(fw_date)-1);
        have_version = true;
    }
    // the receiver rebooted, so anything we configured is gone
    if (gps._auto_config != AP_GPS::GPS_AUTO_CONFIG_DISABLE && config.step >= config_step_count) {
        config.step = 0;
        config.tries = 0;
        config.sent = false;
        config.failures = 0;
    }
}

/*
  $PQTMEPE,2,<North>,<East>,<Down>,<2D>,<3D>
 */
void AP_GPS_QUECTEL::handle_epe(char *f[], uint8_t n)
{
    float e2d, down;
    if (n < 7 || !parse_float(f[5], e2d) || !parse_float(f[4], down)) {
        return;
    }
    epe.horizontal = e2d;
    epe.vertical = fabsf(down);
    epe.last_ms = AP_HAL::millis();
    epe.valid = true;
}

/*
  $PQTMVEL,<MsgVer>,<Time>,<VelN>,<VelE>,<VelD>,<GrdSpd>,<Spd>,<Heading>,
           <GrdSpdAcc>,<SpdAcc>,<HeadingAcc>
  PVT has speed and heading but no accuracy for either; this is the
  only sentence that gives state.speed_accuracy a real value.
 */
void AP_GPS_QUECTEL::handle_vel(char *f[], uint8_t n)
{
    float spd_acc;
    if (n < 11 || !parse_float(f[10], spd_acc)) {
        return;
    }
    vel.speed_acc = spd_acc;
    vel.last_ms = AP_HAL::millis();
    vel.valid = true;
}

/*
  $PQTMPVT,<MsgVer>,<TOW>,<Date>,<Time>,<Res>,<FixType>,<NumSV>,<LeapS>,
           <Lat>,<Lon>,<Alt>,<Sep>,<VelN>,<VelE>,<VelD>,<Spd>,<Heading>,
           <HDOP>,<PDOP>
 */
bool AP_GPS_QUECTEL::handle_pvt(char *f[], uint8_t n, uint16_t sentence_len)
{
    if (n < 20 || atoi(f[1]) != 1) {
        return false;
    }
    bool ret = false;
    if (pvt.valid) {
        // the GGA for the previous epoch never arrived
        ret = commit_epoch(false);
    }
    pvt = decltype(pvt){};
    pvt.length = sentence_len;

    int32_t tow, date, time_ms, fix, nsv;
    if (!parse_scaled(f[2], 0, tow) || !parse_scaled(f[3], 0, date) ||
        !parse_scaled(f[4], 3, time_ms) || !parse_scaled(f[6], 0, fix)) {
        return ret;
    }
    pvt.tow_ms = tow;
    pvt.time_ms = time_ms;
    pvt.fix_type = fix;
    // YYYYMMDD -> DDMMYY
    pvt.date_ddmmyy = uint32_t(date % 100) * 10000U + uint32_t((date / 100) % 100) * 100U + uint32_t((date / 10000) % 100);
    pvt.num_sv = parse_scaled(f[7], 0, nsv) ? nsv : 0;

    pvt.have_pos = parse_scaled(f[9], 7, pvt.lat) && parse_scaled(f[10], 7, pvt.lng) && parse_scaled(f[11], 2, pvt.alt_cm);
    pvt.have_sep = parse_float(f[12], pvt.sep_m);

    float vn, ve, vd;
    if (parse_float(f[13], vn) && parse_float(f[14], ve) && parse_float(f[15], vd)) {
        pvt.vel_ned = Vector3f(vn, ve, vd);
        pvt.have_vel = true;
    }

    float hdop = 99.99f, pdop = 99.99f;
    IGNORE_RETURN(parse_float(f[18], hdop));
    IGNORE_RETURN(parse_float(f[19], pdop));
    pvt.hdop_cm = uint16_t(constrain_float(roundf(hdop * 100.0f), 0, 9999));
    pvt.vdop_cm = pdop >= hdop && pdop < 99.0f ? uint16_t(constrain_float(roundf(sqrtf(pdop*pdop - hdop*hdop) * 100.0f), 0, 9999)) : 9999;

    pvt.arrival_ms = AP_HAL::millis();
    pvt.valid = true;
    last_pvt_ms = pvt.arrival_ms;

    if (gga.valid && gga.time_ms == pvt.time_ms) {
        return commit_epoch(true) || ret;
    }
    return ret;
}

/*
  GGA provides the quality indicator (RTK fix/float/DGPS) and
  differential correction age:
  $--GGA,<UTC>,<Lat>,<N/S>,<Lon>,<E/W>,<Quality>,<NumSatUsed>,<HDOP>,
         <Alt>,M,<Sep>,M,<DiffAge>,<DiffStation>
 */
bool AP_GPS_QUECTEL::handle_gga(char *f[], uint8_t n)
{
    int32_t time_ms, quality;
    if (n < 7 || !parse_scaled(f[1], 3, time_ms) || !parse_scaled(f[6], 0, quality)) {
        return false;
    }
    gga.time_ms = time_ms;
    gga.quality = quality;
    gga.have_diff_age = (n >= 14) && parse_float(f[13], gga.diff_age_s) && gga.diff_age_s >= 0.0f;
    gga.valid = true;
    if (pvt.valid && pvt.time_ms == time_ms) {
        return commit_epoch(true);
    }
    return false;
}

AP_GPS::GPS_Status AP_GPS_QUECTEL::status_from(uint8_t fix_type, bool have_quality, uint8_t quality)
{
    if (fix_type < 2) {
        return AP_GPS::NO_FIX;
    }
    const bool fix3d = fix_type >= 3;
    if (!have_quality) {
        return fix3d ? AP_GPS::GPS_OK_FIX_3D : AP_GPS::GPS_OK_FIX_2D;
    }
    switch (quality) {
    case 0:
    case 6:
        return AP_GPS::NO_FIX;
    case 2:
        return fix3d ? AP_GPS::GPS_OK_FIX_3D_DGPS : AP_GPS::GPS_OK_FIX_2D;
    case 4:
        return fix3d ? AP_GPS::GPS_OK_FIX_3D_RTK_FIXED : AP_GPS::GPS_OK_FIX_2D;
    case 5:
        return fix3d ? AP_GPS::GPS_OK_FIX_3D_RTK_FLOAT : AP_GPS::GPS_OK_FIX_2D;
    default:
        return fix3d ? AP_GPS::GPS_OK_FIX_3D : AP_GPS::GPS_OK_FIX_2D;
    }
}

/*
  move the epoch we have assembled into the frontend state
 */
bool AP_GPS_QUECTEL::commit_epoch(bool have_quality)
{
    if (!pvt.valid) {
        return false;
    }
    pvt.valid = false;
    const uint32_t now = AP_HAL::millis();
    const bool quality_ok = have_quality && gga.valid && gga.time_ms == pvt.time_ms;
    gga.valid = false;

    state.status = status_from(pvt.fix_type, quality_ok, gga.quality);
    state.num_sats = pvt.num_sv;
    state.hdop = pvt.hdop_cm;
    state.vdop = pvt.vdop_cm;

    if (state.status >= AP_GPS::GPS_OK_FIX_2D && pvt.have_pos) {
        state.location.lat = pvt.lat;
        state.location.lng = pvt.lng;
        if (pvt.have_sep) {
            // ArduPilot's undulation is MSL minus ellipsoid height,
            // the receiver reports the geoid height above the ellipsoid
            state.undulation = -pvt.sep_m;
            state.have_undulation = true;
        }
        set_alt_amsl_cm(state, pvt.alt_cm);
        make_gps_time(pvt.date_ddmmyy, pvt.time_ms);
        state.time_week_ms = pvt.tow_ms;
    }

    if (state.status >= AP_GPS::GPS_OK_FIX_3D && pvt.have_vel) {
        state.velocity = pvt.vel_ned;
        state.have_vertical_velocity = true;
        velocity_to_speed_course(state);
    } else {
        state.velocity.zero();
        state.ground_speed = 0;
        state.have_vertical_velocity = false;
    }

    if (state.status >= AP_GPS::GPS_OK_FIX_2D) {
        const bool vel_ok = vel.valid && now - vel.last_ms < 1000;
        state.have_speed_accuracy = vel_ok;
        if (vel_ok) {
            state.speed_accuracy = vel.speed_acc;
        }
        const bool epe_ok = epe.valid && now - epe.last_ms < 1000;
        state.have_horizontal_accuracy = epe_ok;
        state.have_vertical_accuracy = epe_ok;
        if (epe_ok) {
            state.horizontal_accuracy = epe.horizontal;
            state.vertical_accuracy = epe.vertical;
        }
        if (quality_ok && gga.have_diff_age && state.status >= AP_GPS::GPS_OK_FIX_3D_DGPS) {
            state.rtk_age_ms = uint32_t(constrain_float(roundf(gga.diff_age_s * 1000.0f), 0.0f, float(UINT32_MAX - 1U)));
        } else {
            state.rtk_age_ms = 0;
        }
    } else {
        state.have_speed_accuracy = false;
        state.have_horizontal_accuracy = false;
        state.have_vertical_accuracy = false;
        state.rtk_age_ms = 0;
    }

    state.last_gps_time_ms = now;
    if (pvt.tow_ms != _last_itow_ms) {
        check_new_itow(pvt.tow_ms, pvt.length);
    } else {
        set_uart_timestamp(pvt.length);
    }
    return true;
}

/*
  process one complete, checksum-verified sentence. s has no leading $
  and no checksum, len is the number of characters in it
 */
bool AP_GPS_QUECTEL::handle_sentence(char *s, uint16_t len)
{
    char *f[MAX_FIELDS];
    uint8_t n = 0;
    f[n++] = s;
    for (char *p = s; *p && n < MAX_FIELDS; p++) {
        if (*p == ',') {
            *p = 0;
            f[n++] = p + 1;
        }
    }
    const char *name = f[0];
    const uint16_t sentence_len = len + 6; // $, *, checksum and line ending

    if (strcmp(name, "PQTMPVT") == 0) {
        return handle_pvt(f, n, sentence_len);
    }
    if (strcmp(name, "PQTMEPE") == 0) {
        handle_epe(f, n);
        return false;
    }
    if (strcmp(name, "PQTMVEL") == 0) {
        handle_vel(f, n);
        return false;
    }
    if (strlen(name) == 5 && name[0] == 'G' && strcmp(name+2, "GGA") == 0) {
        return handle_gga(f, n);
    }
    if (strcmp(name, "PQTMVER") == 0) {
        handle_version(f, n);
        return false;
    }
    if (strncmp(name, "PQTM", 4) == 0) {
        handle_command_reply(f, n);
    }
    return false;
}

bool AP_GPS_QUECTEL::parse_byte(uint8_t c)
{
    if (c == '$') {
        in_line = true;
        line_len = 0;
        ck_calc = 0;
        in_checksum = false;
        ck_digits = 0;
        ck_recv = 0;
        return false;
    }
    if (!in_line) {
        return false;
    }
    if (in_checksum) {
        if (!isxdigit(c)) {
            in_line = false;
            return false;
        }
        const uint8_t v = isdigit(c) ? c - '0' : (toupper(c) - 'A' + 10);
        ck_recv = (ck_recv << 4) | v;
        if (++ck_digits == 2) {
            in_line = false;
            if (ck_recv == ck_calc) {
                line[line_len] = 0;
                return handle_sentence(line, line_len);
            }
        }
        return false;
    }
    if (c == '*') {
        in_checksum = true;
        return false;
    }
    if (c == '\r' || c == '\n' || line_len >= LINE_LEN - 1) {
        in_line = false;
        return false;
    }
    line[line_len++] = char(c);
    ck_calc ^= c;
    return false;
}

bool AP_GPS_QUECTEL::read()
{
    if (port == nullptr) {
        return false;
    }
    bool updated = false;

    update_config();
    flush_tx();

    uint32_t n = MIN(port->available(), 2048U);
    while (n-- > 0) {
        const int16_t c = port->read();
        if (c < 0) {
            break;
        }
#if AP_GPS_DEBUG_LOGGING_ENABLED
        const uint8_t b = uint8_t(c);
        log_data(&b, 1);
#endif
        if (parse_byte(uint8_t(c))) {
            updated = true;
        }
    }

    // a GGA that never came must not hold back the position
    if (pvt.valid && AP_HAL::millis() - pvt.arrival_ms > QUECTEL_GGA_WAIT_MS) {
        if (commit_epoch(false)) {
            updated = true;
        }
    }

    if (!announced && have_version) {
        announced = true;
        QUECTEL_TEXT(MAV_SEVERITY_INFO, "GPS %u: %s %s %s",
                      unsigned(state.instance+1), name(), fw_version, fw_date);
    }
    return updated;
}

bool AP_GPS_QUECTEL::is_healthy() const
{
    return last_pvt_ms != 0 && AP_HAL::millis() - last_pvt_ms < QUECTEL_HEALTH_TIMEOUT_MS;
}

void AP_GPS_QUECTEL::broadcast_configuration_failure_reason() const
{
    if (gps._auto_config == AP_GPS::GPS_AUTO_CONFIG_DISABLE) {
        return;
    }
    if (config.failures != 0) {
        QUECTEL_TEXT(MAV_SEVERITY_WARNING, "GPS %u: %s %u config command(s) failed",
                      unsigned(state.instance+1), name(), unsigned(config.failures));
    } else if (config.step < config_step_count) {
        QUECTEL_TEXT(MAV_SEVERITY_INFO, "GPS %u: %s configuring", unsigned(state.instance+1), name());
    }
}

#if HAL_LOGGING_ENABLED
void AP_GPS_QUECTEL::Write_AP_Logger_Log_Startup_messages() const
{
    AP_GPS_Backend::Write_AP_Logger_Log_Startup_messages();
    if (have_version) {
        AP::logger().Write_MessageF("LG290P %u %s %s", unsigned(state.instance+1), fw_version, fw_date);
    }
}
#endif

/*
  parse a decimal number into an integer scaled by 10^decimals, rounding
  the first dropped digit. Avoids floating point so that coordinates keep
  their full 1e-7 degree resolution.
 */
bool AP_GPS_QUECTEL::parse_scaled(const char *s, uint8_t decimals, int32_t &out)
{
    if (s == nullptr || *s == 0) {
        return false;
    }
    bool neg = false;
    if (*s == '-') {
        neg = true;
        s++;
    } else if (*s == '+') {
        s++;
    }
    int64_t v = 0;
    bool any = false;
    while (isdigit(*s)) {
        v = v * 10 + (*s++ - '0');
        if (v > 1000000000000LL) {
            return false;
        }
        any = true;
    }
    uint8_t got = 0;
    bool round_up = false;
    if (*s == '.') {
        s++;
        while (isdigit(*s)) {
            if (got < decimals) {
                v = v * 10 + (*s - '0');
                got++;
            } else if (got == decimals) {
                round_up = *s >= '5';
                got++;
            }
            s++;
            any = true;
        }
    }
    if (!any || *s != 0) {
        return false;
    }
    for (uint8_t i = got; i < decimals; i++) {
        v *= 10;
    }
    if (round_up) {
        v++;
    }
    if (neg) {
        v = -v;
    }
    if (v > INT32_MAX || v < INT32_MIN) {
        return false;
    }
    out = int32_t(v);
    return true;
}

bool AP_GPS_QUECTEL::parse_float(const char *s, float &out)
{
    if (s == nullptr || *s == 0) {
        return false;
    }
    char *end = nullptr;
    const float v = strtof(s, &end);
    if (end == s || *end != 0 || isnan(v) || isinf(v)) {
        return false;
    }
    out = v;
    return true;
}

#endif // AP_GPS_QUECTEL_ENABLED
