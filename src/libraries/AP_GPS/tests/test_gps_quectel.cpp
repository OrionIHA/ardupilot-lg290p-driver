#include <AP_gtest.h>

#include <AP_GPS/AP_GPS.h>
#include <AP_GPS/AP_GPS_QUECTEL.h>

#include <string>
#include <vector>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// build a checksummed NMEA sentence from the body between $ and *
static std::string sentence(const std::string &body)
{
    uint8_t ck = 0;
    for (char c : body) {
        ck ^= uint8_t(c);
    }
    char tail[8];
    snprintf(tail, sizeof(tail), "*%02X\r\n", unsigned(ck));
    return "$" + body + tail;
}

// AP_GPS is a singleton, all tests share one
static AP_GPS &test_gps()
{
    static AP_GPS gps;
    return gps;
}

class AP_GPS_QUECTEL_Test
{
public:
    static bool parse_scaled(const char *s, uint8_t dec, int32_t &out) {
        return AP_GPS_QUECTEL::parse_scaled(s, dec, out);
    }

    // feed a stream into a backend without a UART, return true if any
    // sentence updated the state
    static bool feed(AP_GPS_QUECTEL &b, const std::string &data) {
        bool updated = false;
        for (char c : data) {
            updated |= b.parse_byte(uint8_t(c));
        }
        return updated;
    }

    static void set_auto_config(AP_GPS &gps, int8_t v) {
        AP_GPS_QUECTEL::set_auto_config_for_test(gps, v);
    }
};


// a UART that records what the driver writes and replays what the
// test queues, with a limited transmit buffer like a real port
class FakeUART : public AP_HAL::UARTDriver
{
public:
    std::string tx;
    std::string rx;
    uint32_t tx_room = 1024;   // bytes accepted per call to service()

    // free the transmit buffer, as the hardware would between calls
    void service() { tx_room = 1024; }

    bool is_initialized() override { return true; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override { return tx_room; }
    void _begin(uint32_t, uint16_t, uint16_t) override {}
    size_t _write(const uint8_t *buffer, size_t size) override {
        const size_t n = MIN(size, size_t(tx_room));
        tx.append((const char *)buffer, n);
        tx_room -= n;
        return n;
    }
    ssize_t _read(uint8_t *buffer, uint16_t count) override {
        const size_t n = MIN(size_t(count), rx.size());
        memcpy(buffer, rx.data(), n);
        rx.erase(0, n);
        return n;
    }
    void _end() override {}
    void _flush() override {}
    uint32_t _available() override { return rx.size(); }
    bool _discard_input() override { rx.clear(); return true; }
};

// commands ($P...*CK\r\n) found in what the driver wrote, checksums verified
static std::vector<std::string> commands_in(const std::string &tx)
{
    std::vector<std::string> ret;
    size_t pos = 0;
    while ((pos = tx.find("$P", pos)) != std::string::npos) {
        const size_t star = tx.find('*', pos);
        if (star == std::string::npos || star + 4 > tx.size()) {
            break;
        }
        uint8_t ck = 0;
        for (size_t i = pos + 1; i < star; i++) {
            ck ^= uint8_t(tx[i]);
        }
        char want[8];
        snprintf(want, sizeof(want), "%02X\r\n", unsigned(ck));
        if (tx.compare(star + 1, 4, want) == 0) {
            ret.push_back(tx.substr(pos + 1, star - pos - 1));
        }
        pos = star;
    }
    return ret;
}

// what a LG290P answers to a command
static std::string reply_to(const std::string &cmd, int mode)
{
    if (cmd == "PQTMVERNO") {
        return sentence("PQTMVERNO,LG290P03AANR01A03S,2024/04/30,10:53:07");
    }
    if (cmd == "PQTMCFGRCVRMODE,R") {
        return sentence("PQTMCFGRCVRMODE,OK," + std::to_string(mode));
    }
    if (cmd == "PQTMSRR") {
        return "";
    }
    return sentence(cmd.substr(0, cmd.find(',')) + ",OK");
}

// run the driver against the fake receiver until it is configured
static std::vector<std::string> configure(AP_GPS_QUECTEL &b, FakeUART &uart, int mode, int rounds = 60)
{
    std::vector<std::string> seen;
    size_t handled = 0;
    for (int i = 0; i < rounds && !b.is_configured(); i++) {
        uart.service();
        b.read();
        const auto cmds = commands_in(uart.tx);
        for (; handled < cmds.size(); handled++) {
            seen.push_back(cmds[handled]);
            uart.rx += reply_to(cmds[handled], mode);
        }
    }
    return seen;
}

TEST(AP_GPS_QUECTEL, parse_scaled)
{
    int32_t v;
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("31.12738291", 7, v));
    ASSERT_EQ(311273829, v);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("-117.26372910", 7, v));
    ASSERT_EQ(-1172637291, v);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("34.212", 2, v));
    ASSERT_EQ(3421, v);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("083737.000", 3, v));
    ASSERT_EQ(83737000, v);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("31075000", 0, v));
    ASSERT_EQ(31075000, v);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::parse_scaled("7", 3, v));
    ASSERT_EQ(7000, v);
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::parse_scaled("", 2, v));
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::parse_scaled("1.2x", 2, v));
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::parse_scaled("99999999999", 2, v));
}

TEST(AP_GPS_QUECTEL, detect)
{
    const char *good[] = {
        "$PQTMVERNO,LG290P03AANR01A03S,2024/04/30,10:53:07*18\r\n",
        "$PQTMVER,1,MODULE,LG290P03AANR01A03S,2024/04/30,10:53:07*32\r\n",
        // garbage first, receiver mid-stream
        "\xff\x01$GNGGA,1,2,3*00\r\n$PQTMVERNO,LG290P03AANR01A03S,2024/04/30,10:53:07*18\r\n",
    };
    for (const char *s : good) {
        QUECTEL_detect_state st {};
        bool found = false;
        for (const char *p = s; *p; p++) {
            found |= AP_GPS_QUECTEL::_detect(st, uint8_t(*p));
        }
        ASSERT_TRUE(found) << s;
    }

    const char *bad[] = {
        "$GNGGA,083737.00,3107.7,N,11726.4,E,1,09,2.16,34.2,M,5.2,M,,*4D\r\n",
        "$PQTMVERNO,LG580P03AANR01A03S,2024/04/30,10:53:07*18\r\n",
        "$PQTMVERNO,ERROR,1*00\r\n",
        "$PQTMVERNO",
    };
    for (const char *s : bad) {
        QUECTEL_detect_state st {};
        bool found = false;
        for (const char *p = s; *p; p++) {
            found |= AP_GPS_QUECTEL::_detect(st, uint8_t(*p));
        }
        ASSERT_FALSE(found) << s;
    }
}

TEST(AP_GPS_QUECTEL, config_commands)
{
    char buf[40];
    ASSERT_STREQ("PQTMVERNO", AP_GPS_QUECTEL::config_command(0, buf, sizeof(buf), 200));
    ASSERT_STREQ("PQTMCFGFIXRATE,W,200", AP_GPS_QUECTEL::config_command(2, buf, sizeof(buf), 200));
    // 50ms/20Hz, the top of GPS_RATE_MS' own range, passes through unclamped
    ASSERT_STREQ("PQTMCFGFIXRATE,W,50", AP_GPS_QUECTEL::config_command(2, buf, sizeof(buf), 50));
    // faster than GPS_RATE_MS allows is clamped
    ASSERT_STREQ("PQTMCFGFIXRATE,W,50", AP_GPS_QUECTEL::config_command(2, buf, sizeof(buf), 10));

    // the sequence ends, and every command is short enough to send
    uint8_t n = 0;
    while (const char *c = AP_GPS_QUECTEL::config_command(n, buf, sizeof(buf), 200)) {
        ASSERT_LT(strlen(c), 60u);
        n++;
    }
    ASSERT_EQ(14, n);

    // RTK auto/absolute mode and PQTMVEL with <MsgVer>=1
    ASSERT_STREQ("PQTMCFGRTK,W,1,1", AP_GPS_QUECTEL::config_command(11, buf, sizeof(buf), 200));
    ASSERT_STREQ("PQTMCFGMSGRATE,W,PQTMVEL,1,1", AP_GPS_QUECTEL::config_command(12, buf, sizeof(buf), 200));

    // PPS is off unless the driver option asks for it
    ASSERT_STREQ("PQTMCFGPPS,W,1,0", AP_GPS_QUECTEL::config_command(13, buf, sizeof(buf), 200));
    ASSERT_STREQ("PQTMCFGPPS,W,1,1,100,1,1,0", AP_GPS_QUECTEL::config_command(13, buf, sizeof(buf), 200, true));

    // the identity query in the baud probe blob carries the checksum
    // given in the protocol specification
    ASSERT_STREQ("$PQTMVERNO*58\r\n", QUECTEL_DETECT_SETUP);
}

TEST(AP_GPS_QUECTEL, epoch)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    AP_GPS_QUECTEL b(gps, params, state, nullptr);

    const std::string gga = sentence("GNGGA,083737.000,3107.63,N,11715.82,E,4,09,2.16,34.2,M,5.2,M,1.2,0000");
    const std::string pvt = sentence("PQTMPVT,1,31075000,20221225,083737.000,,3,09,18,31.12738291,117.26372910,34.212,5.267,3.212,2.928,0.238,4.346,34.12,2.16,4.38");
    const std::string epe = sentence("PQTMEPE,2,0.010,0.012,0.020,0.016,0.026");
    const std::string vel = sentence("PQTMVEL,1,083737.000,3.212,2.928,0.238,4.346,4.353,34.12,0.030,0.025,1.50");

    // EPE and VEL first so the epoch picks them up, then PVT and GGA in either order
    AP_GPS_QUECTEL_Test::feed(b, epe);
    AP_GPS_QUECTEL_Test::feed(b, vel);
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::feed(b, pvt));
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::feed(b, gga));

    ASSERT_EQ(AP_GPS::GPS_OK_FIX_3D_RTK_FIXED, state.status);
    ASSERT_EQ(311273829, state.location.lat);
    ASSERT_EQ(1172637291, state.location.lng);
    ASSERT_EQ(3421, state.location.alt);
    ASSERT_EQ(9, state.num_sats);
    ASSERT_EQ(216, state.hdop);
    ASSERT_FLOAT_EQ(3.212f, state.velocity.x);
    ASSERT_FLOAT_EQ(2.928f, state.velocity.y);
    ASSERT_FLOAT_EQ(0.238f, state.velocity.z);
    ASSERT_TRUE(state.have_vertical_velocity);
    ASSERT_TRUE(state.have_horizontal_accuracy);
    ASSERT_FLOAT_EQ(0.016f, state.horizontal_accuracy);
    ASSERT_FLOAT_EQ(0.020f, state.vertical_accuracy);
    ASSERT_TRUE(state.have_speed_accuracy);
    ASSERT_FLOAT_EQ(0.025f, state.speed_accuracy);
    ASSERT_EQ(31075000u, state.time_week_ms);
    ASSERT_EQ(1200u, state.rtk_age_ms);
    ASSERT_EQ(31075000u, b.get_last_itow_ms());
    ASSERT_TRUE(state.corrected_timestamp_updated);
    ASSERT_FLOAT_EQ(-5.267f, state.undulation);

    // GGA ahead of PVT, quality 5 is RTK float
    const std::string gga2 = sentence("GNGGA,083738.000,3107.63,N,11715.82,E,5,09,2.16,34.2,M,5.2,M,0.8,0000");
    const std::string pvt2 = sentence("PQTMPVT,1,31076000,20221225,083738.000,,3,09,18,31.12738291,117.26372910,34.212,5.267,3.212,2.928,0.238,4.346,34.12,2.16,4.38");
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::feed(b, gga2));
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::feed(b, pvt2));
    ASSERT_EQ(AP_GPS::GPS_OK_FIX_3D_RTK_FLOAT, state.status);
    ASSERT_EQ(800u, state.rtk_age_ms);

    // 2D fix must not be promoted to 3D RTK even if GGA quality is non-zero
    const std::string gga2d = sentence("GNGGA,083739.000,3107.63,N,11715.82,E,4,04,2.16,34.2,M,5.2,M,1.0,0000");
    const std::string pvt2d = sentence("PQTMPVT,1,31077000,20221225,083739.000,,2,04,18,31.12738291,117.26372910,34.212,5.267,,,,,,2.16,4.38");
    AP_GPS_QUECTEL_Test::feed(b, gga2d);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::feed(b, pvt2d));
    ASSERT_EQ(AP_GPS::GPS_OK_FIX_2D, state.status);

    // a corrupted checksum is ignored
    std::string bad = sentence("GNGGA,083740.000,3107.63,N,11715.82,E,1,09,2.16,34.2,M,5.2,M,1.0,0000");
    bad[bad.size() - 4] ^= 1;
    ASSERT_FALSE(AP_GPS_QUECTEL_Test::feed(b, bad));

    // no fix: empty position fields clear stale velocity/accuracy/rtk age
    const std::string nofix = sentence("PQTMPVT,1,1000,20221225,163355.000,,0,00,,,,,,,,,,,99.99,99.99");
    const std::string nogga = sentence("GNGGA,163355.000,,,,,0,00,99.99,,,,,,");
    AP_GPS_QUECTEL_Test::feed(b, nofix);
    ASSERT_TRUE(AP_GPS_QUECTEL_Test::feed(b, nogga));
    ASSERT_EQ(AP_GPS::NO_FIX, state.status);
    ASSERT_EQ(0, state.num_sats);
    ASSERT_FALSE(state.have_vertical_velocity);
    ASSERT_FALSE(state.have_horizontal_accuracy);
    ASSERT_FALSE(state.have_vertical_accuracy);
    ASSERT_FALSE(state.have_speed_accuracy);
    ASSERT_EQ(0u, state.rtk_age_ms);
}

TEST(AP_GPS_QUECTEL, configuration)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);

    const auto seen = configure(b, uart, 1);
    ASSERT_TRUE(b.is_configured());

    // every step sent exactly once, in order, with a valid checksum
    ASSERT_EQ(14u, seen.size());
    ASSERT_STREQ("PQTMVERNO", seen[0].c_str());
    ASSERT_STREQ("PQTMCFGRCVRMODE,R", seen[1].c_str());
    // unset params.rate_ms (0) falls back to GPS_MAX_RATE_MS (200ms)
    ASSERT_STREQ("PQTMCFGFIXRATE,W,200", seen[2].c_str());
    ASSERT_STREQ("PQTMCFGMSGRATE,W,GGA,1", seen[3].c_str());
    ASSERT_STREQ("PQTMCFGMSGRATE,W,PQTMPVT,1,1", seen[4].c_str());
    ASSERT_STREQ("PQTMCFGRTK,W,1,1", seen[11].c_str());
    ASSERT_STREQ("PQTMCFGMSGRATE,W,PQTMVEL,1,1", seen[12].c_str());
    // no GPS_DRV_OPTIONS bit set, PPS stays off
    ASSERT_STREQ("PQTMCFGPPS,W,1,0", seen[13].c_str());

    // nothing is saved to flash on a normal start
    ASSERT_TRUE(uart.tx.find("SAVEPAR") == std::string::npos);
    ASSERT_TRUE(uart.tx.find("SRR") == std::string::npos);
}

TEST(AP_GPS_QUECTEL, auto_config_disabled)
{
    AP_GPS &gps = test_gps();
    AP_GPS_QUECTEL_Test::set_auto_config(gps, 0);
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);

    ASSERT_TRUE(b.is_configured());
    uart.rx = sentence("PQTMPVT,1,31075000,20221225,083737.000,,3,09,18,31.12738291,117.26372910,34.212,5.267,3.212,2.928,0.238,4.346,34.12,2.16,4.38")
            + sentence("GNGGA,083737.000,3107.63,N,11715.82,E,4,09,2.16,34.2,M,5.2,M,1.0,0000");
    uart.service();
    ASSERT_TRUE(b.read());
    ASSERT_TRUE(uart.tx.empty());

    AP_GPS_QUECTEL_Test::set_auto_config(gps, 1);
}

TEST(AP_GPS_QUECTEL, configuration_error_reply_moves_on)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);

    // a receiver that refuses the fix rate must not stall the rest
    size_t handled = 0;
    std::vector<std::string> seen;
    for (int i = 0; i < 60 && !b.is_configured(); i++) {
        uart.service();
        b.read();
        const auto cmds = commands_in(uart.tx);
        for (; handled < cmds.size(); handled++) {
            seen.push_back(cmds[handled]);
            if (cmds[handled].rfind("PQTMCFGFIXRATE", 0) == 0) {
                uart.rx += sentence("PQTMCFGFIXRATE,ERROR,3");
            } else {
                uart.rx += reply_to(cmds[handled], 1);
            }
        }
    }
    ASSERT_TRUE(b.is_configured());
    ASSERT_EQ(14u, seen.size());
}

TEST(AP_GPS_QUECTEL, base_mode_is_switched_to_rover)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);

    // stop once the reset has been sent: the receiver is then rebooting
    size_t handled = 0;
    std::vector<std::string> seen;
    for (int i = 0; i < 30; i++) {
        if (!seen.empty() && seen.back() == "PQTMSRR") {
            break;
        }
        uart.service();
        b.read();
        const auto cmds = commands_in(uart.tx);
        for (; handled < cmds.size(); handled++) {
            seen.push_back(cmds[handled]);
            uart.rx += reply_to(cmds[handled], 2);
        }
    }
    ASSERT_TRUE(seen.size() >= 5);
    ASSERT_STREQ("PQTMCFGRCVRMODE,R", seen[1].c_str());
    ASSERT_STREQ("PQTMCFGRCVRMODE,W,1", seen[2].c_str());
    ASSERT_STREQ("PQTMSAVEPAR", seen[3].c_str());
    ASSERT_STREQ("PQTMSRR", seen[4].c_str());
    ASSERT_FALSE(b.is_configured());
}

TEST(AP_GPS_QUECTEL, rtcm_is_forwarded_whole_and_in_order)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);
    configure(b, uart, 1);
    uart.tx.clear();

    // two messages of 700 bytes, each starting with the RTCM3 preamble
    std::string m1(700, char(0x11)), m2(700, char(0x22));
    m1[0] = m2[0] = char(0xD3);

    // the UART takes only 256 bytes at a time
    uart.tx_room = 256;
    b.inject_data((const uint8_t *)m1.data(), m1.size());
    b.inject_data((const uint8_t *)m2.data(), m2.size());
    for (int i = 0; i < 20; i++) {
        uart.tx_room = 256;
        b.read();
    }
    ASSERT_EQ(m1 + m2, uart.tx);
}

TEST(AP_GPS_QUECTEL, rtcm_never_lands_inside_a_command)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);

    // RTCM arrives while the configuration is running
    std::string m(300, char(0x33));
    m[0] = char(0xD3);
    b.inject_data((const uint8_t *)m.data(), m.size());
    size_t handled = 0;
    for (int i = 0; i < 80 && !b.is_configured(); i++) {
        uart.service();
        b.read();
        if (i == 3) {
            b.inject_data((const uint8_t *)m.data(), m.size());
        }
        const auto cmds = commands_in(uart.tx);
        for (; handled < cmds.size(); handled++) {
            uart.rx += reply_to(cmds[handled], 1);
        }
    }
    ASSERT_TRUE(b.is_configured());
    // every command parsed intact (14), and both RTCM messages are whole
    ASSERT_EQ(14u, commands_in(uart.tx).size());
    size_t count = 0, pos = 0;
    while ((pos = uart.tx.find(m, pos)) != std::string::npos) {
        count++;
        pos += m.size();
    }
    ASSERT_EQ(2u, count);
}

TEST(AP_GPS_QUECTEL, startup_banner_restarts_configuration)
{
    AP_GPS &gps = test_gps();
    AP_GPS::Params params {};
    AP_GPS::GPS_State state {};
    FakeUART uart;
    AP_GPS_QUECTEL b(gps, params, state, &uart);
    configure(b, uart, 1);
    ASSERT_TRUE(b.is_configured());

    // the receiver rebooted underneath us: its settings are gone
    uart.rx += sentence("PQTMVER,1,MODULE,LG290P03AANR01A03S,2024/04/30,10:53:07");
    uart.service();
    b.read();
    ASSERT_FALSE(b.is_configured());
    configure(b, uart, 1);
    ASSERT_TRUE(b.is_configured());
}

AP_GTEST_MAIN()
