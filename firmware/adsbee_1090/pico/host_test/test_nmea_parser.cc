#include <cstdio>
#include <cstring>
#include <string>

#include "awb_test_utils.hh"
#include "gtest/gtest.h"
#include "nmea_parser.hh"
#include "pps_clock.hh"
#include "../profiles/airgrep_gnss.hh"

namespace {

// Feed an entire NMEA sentence (including a trailing CRLF) byte-by-byte into the parser and return
// the SentenceType reported on the terminating byte.
NMEAParser::SentenceType FeedSentence(NMEAParser& parser, const char* sentence) {
    NMEAParser::SentenceType result = NMEAParser::kSentenceNone;
    for (const char* p = sentence; *p != '\0'; p++) {
        NMEAParser::SentenceType r = parser.IngestByte(*p);
        if (r != NMEAParser::kSentenceNone) result = r;
    }
    return result;
}

}  // namespace

TEST(NMEAParser, ParsesGSANavModeAcrossTalkers) {
    NMEAParser parser;
    parser.SetTimestampMs(1234);
    EXPECT_EQ(FeedSentence(parser, "$GNGSA,A,3,01,11,31,14,22,32,04,25,03,,,,1.56,0.91,1.27*15\r\n"), NMEAParser::kSentenceGSA);
    EXPECT_EQ(parser.fix().nav_mode, 3);
    EXPECT_EQ(FeedSentence(parser, "$GPGSA,M,2,,,,,,,,,,,,,,,,1\r\n"), NMEAParser::kSentenceGSA);
    EXPECT_EQ(parser.fix().nav_mode, 2);
    EXPECT_EQ(FeedSentence(parser, "$GLGSA,A,1,,,,,,,,,,,,,,,,2\r\n"), NMEAParser::kSentenceGSA);
    EXPECT_EQ(parser.fix().nav_mode, 1);
    EXPECT_EQ(parser.fix().nav_mode_timestamp_ms, 1234u);
    EXPECT_EQ(parser.fix().last_update_timestamp_ms, 0u);
    for (const char* sentence : {"$GNGSA,A,\r\n", "$GNGSA,A,4\r\n", "$GNGSA,A,20\r\n"}) {
        EXPECT_EQ(FeedSentence(parser, sentence), NMEAParser::kSentenceMalformed);
        EXPECT_EQ(parser.fix().nav_mode, 0);
    }
}

TEST(NMEAParser, ParsesGPGGA) {
    NMEAParser parser;
    parser.SetTimestampMs(1000);
    // Standard GPS GGA with a valid fix at ~48.1173N, 11.5167E, 545.4m altitude, 8 satellites.
    auto type = FeedSentence(
        parser, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceGGA);

    const NMEAParser::GNSSFix& fix = parser.fix();
    EXPECT_TRUE(fix.valid);
    EXPECT_EQ(fix.num_satellites, 8);
    EXPECT_EQ(fix.fix_quality, 1);
    EXPECT_FLOAT_EQ(fix.hdop, 0.9f);
    EXPECT_NEAR(AWBToDeg(fix.latitude_awb), 48.1173f, 0.001f);
    EXPECT_NEAR(AWBToDeg(fix.longitude_awb), 11.5167f, 0.001f);
    EXPECT_NEAR(fix.altitude_ft, static_cast<int32_t>(545.4f * 3.28084f), 2);
    EXPECT_EQ(fix.last_update_timestamp_ms, 1000u);
}

TEST(NMEAParser, ParsesGGAGeoidSeparation) {
    NMEAParser parser;
    FeedSentence(parser, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    EXPECT_TRUE(parser.fix().geoid_separation_valid);
    EXPECT_EQ(parser.fix().geoid_separation_cm, 4690);

    // Negative separation (geoid below the ellipsoid, as over the US), sentence ending after the units field.
    FeedSentence(parser, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,10.0,M,-32.5,M*54\r\n");
    EXPECT_TRUE(parser.fix().geoid_separation_valid);
    EXPECT_EQ(parser.fix().geoid_separation_cm, -3250);

    // A receiver without a geoid model leaves the field empty.
    EXPECT_EQ(FeedSentence(parser, "$GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,M,,*4C\r\n"),
              NMEAParser::kSentenceGGA);
    EXPECT_FALSE(parser.fix().geoid_separation_valid);
    EXPECT_TRUE(parser.fix().valid);
}

// Decimal fields parse to hundredths with integer math, rounded half away from zero.
TEST(NMEAParser, ParsesGeoidSeparationFixedPoint) {
    struct {
        const char* field;
        bool valid;
        int32_t cm;
    } cases[] = {{"46.9", true, 4690},    {"-32.567", true, -3257}, {"1.234", true, 123}, {"1.235", true, 124},
                 {"-1.235", true, -124},  {"+5", true, 500},        {"-.5", true, -50},   {"0", true, 0},
                 {"12.3456789", true, 1235}, {"abc", false, 0},     {"1.2x", false, 0},   {"-", false, 0}};
    for (const auto& c : cases) {
        NMEAParser parser;
        char sentence[128];
        // No checksum: the parser accepts sentences without one.
        snprintf(sentence, sizeof(sentence), "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,%s,M,,\r\n",
                 c.field);
        EXPECT_EQ(FeedSentence(parser, sentence), NMEAParser::kSentenceGGA) << c.field;
        EXPECT_EQ(parser.fix().geoid_separation_valid, c.valid) << c.field;
        if (c.valid) {
            EXPECT_EQ(parser.fix().geoid_separation_cm, c.cm) << c.field;
        }
    }
}

TEST(NMEAParser, ParsesGSTAltitudeError) {
    NMEAParser parser;
    parser.SetTimestampMs(2000);
    EXPECT_EQ(FeedSentence(parser, "$GNGST,123519.00,7.2,4.1,2.9,79.4,3.1,2.4,5.0*74\r\n"), NMEAParser::kSentenceGST);
    EXPECT_TRUE(parser.fix().altitude_std_dev_valid);
    EXPECT_EQ(parser.fix().altitude_std_dev_cm, 500);
    EXPECT_EQ(parser.fix().altitude_std_dev_timestamp_ms, 2000u);
    EXPECT_FALSE(parser.fix().valid);  // GST carries no position.

    // Without a fix the error fields are empty.
    parser.SetTimestampMs(3000);
    EXPECT_EQ(FeedSentence(parser, "$GNGST,123519.00,,,,,,,*6A\r\n"), NMEAParser::kSentenceGST);
    EXPECT_FALSE(parser.fix().altitude_std_dev_valid);
    EXPECT_EQ(parser.fix().altitude_std_dev_timestamp_ms, 2000u);
}

TEST(NMEAParser, ParsesGPRMC) {
    NMEAParser parser;
    auto type = FeedSentence(
        parser, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceRMC);

    const NMEAParser::GNSSFix& fix = parser.fix();
    EXPECT_TRUE(fix.valid);
    EXPECT_NEAR(AWBToDeg(fix.latitude_awb), 48.1173f, 0.001f);
    EXPECT_NEAR(AWBToDeg(fix.longitude_awb), 11.5167f, 0.001f);
    EXPECT_EQ(fix.speed_kts, 22);          // 022.4 knots truncated to int.
    EXPECT_NEAR(fix.heading_deg, 84.4f, 0.1f);
}

// Multi-constellation talker IDs (GN/GL/GA) must parse the same as GP.
TEST(NMEAParser, TalkerIdAgnostic) {
    NMEAParser parser;
    auto type = FeedSentence(
        parser, "$GNRMC,123519,A,4807.038,N,01131.000,E,010.0,090.0,230394,,,A*66\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceRMC);
    EXPECT_TRUE(parser.fix().valid);
    EXPECT_NEAR(AWBToDeg(parser.fix().latitude_awb), 48.1173f, 0.001f);
}

// CASIC AT6558 receivers identify themselves with GPTXT and then emit multi-constellation
// GN-prefixed NMEA.  The informational and unsupported navigation sentences must not prevent the
// GGA/RMC sentences in the same stream from updating the fix state.
TEST(NMEAParser, ParsesAT6558StartupStream) {
    NMEAParser parser;

    EXPECT_EQ(FeedSentence(parser, "$GPTXT,01,01,02,MA=CASIC*27\r\n"),
              NMEAParser::kSentenceUnknown);
    EXPECT_EQ(FeedSentence(parser, "$GPTXT,01,01,02,IC=AT6558F-5N-32-1C580900*06\r\n"),
              NMEAParser::kSentenceUnknown);
    EXPECT_EQ(FeedSentence(parser, "$GPTXT,01,01,02,SW=URANUS5,V5.3.0.0*1D\r\n"),
              NMEAParser::kSentenceUnknown);

    parser.SetTimestampMs(1234);
    EXPECT_EQ(FeedSentence(parser, "$GNGGA,005538.537,,,,,0,00,25.5,,,,,,*70\r\n"),
              NMEAParser::kSentenceGGA);
    EXPECT_FALSE(parser.fix().valid);
    EXPECT_EQ(parser.fix().fix_quality, 0);
    EXPECT_EQ(parser.fix().num_satellites, 0);
    EXPECT_FLOAT_EQ(parser.fix().hdop, 25.5f);

    EXPECT_EQ(FeedSentence(parser, "$GPGSV,3,1,09,03,40,211,,04,67,330,,07,19,272,,08,08,169,,0*68\r\n"),
              NMEAParser::kSentenceUnknown);
    EXPECT_EQ(FeedSentence(parser, "$BDGSV,1,1,03,12,19,151,,19,45,158,,36,80,343,,0*45\r\n"),
              NMEAParser::kSentenceUnknown);
    EXPECT_EQ(FeedSentence(parser, "$GNRMC,005538.537,V,,,,,,,020826,,,M,V*2E\r\n"),
              NMEAParser::kSentenceRMC);
    EXPECT_FALSE(parser.fix().valid);
    uint64_t utc = 0;
    ASSERT_TRUE(parser.GetUTCUnixMs(1234, utc));  // Void RMC still carries the receiver's time.
    EXPECT_EQ(utc, 1785632138537ULL);
}

// A NMEA 4.11-style sentence with extra appended trailing fields must still parse the leading
// fields and ignore the extras.
TEST(NMEAParser, ToleratesExtraTrailingFields) {
    NMEAParser parser;
    // GGA with extra trailing fields after the standard layout (checksum recomputed to be ignored
    // by feeding a sentence with no '*' so the tolerant path accepts it).
    auto type = FeedSentence(
        parser, "$GNGGA,123519,4807.038,N,01131.000,E,1,12,0.8,100.0,M,46.9,M,,,EXTRA,FIELDS\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceGGA);
    EXPECT_TRUE(parser.fix().valid);
    EXPECT_EQ(parser.fix().num_satellites, 12);
}

// A sentence with an incorrect checksum must be rejected (fix unchanged).
TEST(NMEAParser, RejectsBadChecksum) {
    NMEAParser parser;
    // Establish a known-good fix first.
    FeedSentence(parser, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    ASSERT_TRUE(parser.fix().valid);
    uint32_t good_lat = parser.fix().latitude_awb;

    // Now feed a sentence with a deliberately wrong checksum (*00); it must be rejected.
    auto type = FeedSentence(
        parser, "$GPGGA,123519,0000.000,S,00000.000,W,1,08,0.9,1.0,M,46.9,M,,*00\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceChecksumFail);
    // Fix must be unchanged by the rejected sentence.
    EXPECT_EQ(parser.fix().latitude_awb, good_lat);
}

// A GGA reporting no fix (quality 0) must mark the fix invalid.
TEST(NMEAParser, NoFixMarksInvalid) {
    NMEAParser parser;
    auto type = FeedSentence(parser, "$GPGGA,123519,,,,,0,00,,,M,,M,,*6B\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceGGA);
    EXPECT_FALSE(parser.fix().valid);
}

// Unknown sentence types are reported as such without disturbing the fix.
TEST(NMEAParser, UnknownSentenceType) {
    NMEAParser parser;
    auto type = FeedSentence(parser, "$GPVTG,084.4,T,,M,022.4,N,041.5,K*6C\r\n");
    EXPECT_EQ(type, NMEAParser::kSentenceUnknown);
}

TEST(NMEAParser, UTCDateAndFraction) {
    NMEAParser parser;
    parser.SetTimestampMs(100);
    FeedSentence(parser, "$GPRMC,123519.5379,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A\r\n");
    uint64_t utc = 0;
    ASSERT_TRUE(parser.GetUTCUnixMs(123, utc));
    EXPECT_EQ(utc, 764426119560ULL);
}

TEST(NMEAParser, UTCMidnightAndFreshnessIndependentOfGGA) {
    NMEAParser parser;
    parser.SetTimestampMs(1000);
    FeedSentence(parser, "$GNRMC,235959.500,A,,,,,,,311226,,,A\r\n");
    uint64_t utc = 0;
    ASSERT_TRUE(parser.GetUTCUnixMs(2000, utc));
    EXPECT_EQ(utc, 1798761600500ULL);
    parser.SetTimestampMs(5999);
    FeedSentence(parser, "$GNGGA,000004,,,,,1,08,,1,M,,,,\r\n");
    ASSERT_TRUE(parser.GetUTCUnixMs(5999, utc));
    EXPECT_EQ(utc, 1798761604499ULL);
    EXPECT_FALSE(parser.GetUTCUnixMs(6000, utc));
    parser.SetTimestampMs(6001);
    FeedSentence(parser, "$GNRMC,000004.501,A,,,,,,,010127,,,A\r\n");
    ASSERT_TRUE(parser.GetUTCUnixMs(6001, utc));
    EXPECT_EQ(utc, 1798761604501ULL);
}

TEST(NMEAParser, UTCMonotonicClockWrap) {
    NMEAParser parser;
    parser.SetTimestampMs(0xFFFFFFF0);
    FeedSentence(parser, "$GPRMC,000000,A,,,,,,,010100,,,A\r\n");
    uint64_t utc = 0;
    ASSERT_TRUE(parser.GetUTCUnixMs(0x10, utc));
    EXPECT_EQ(utc, 946684800032ULL);
    EXPECT_FALSE(parser.GetUTCUnixMs(0x1380, utc));
}

TEST(NMEAParser, UTCGregorianDateAndYearWindow) {
    struct Sample { const char* date; uint64_t epoch_ms; };
    for (const auto& sample : {Sample{"290200", 951782400000ULL}, Sample{"010180", 315532800000ULL},
                               Sample{"311279", 3471206400000ULL}, Sample{"290224", 1709164800000ULL}}) {
        NMEAParser parser;
        std::string rmc = std::string("$GPRMC,000000,A,,,,,,,") + sample.date + ",,,A\r\n";
        FeedSentence(parser, rmc.c_str());
        uint64_t utc = 0;
        ASSERT_TRUE(parser.GetUTCUnixMs(0, utc)) << sample.date;
        EXPECT_EQ(utc, sample.epoch_ms) << sample.date;
    }
}

TEST(NMEAParser, UTCRejectsMalformedOrUntrustedSamples) {
    const char* bad_fields[] = {
        "000000,A,,,,,,,290223", "000000,A,,,,,,,310426", "000000,A,,,,,,,001026",
        "000000,A,,,,,,,011326", "000000,A,,,,,,,01102x", "000000,A,,,,,,,",
        "240000,A,,,,,,,111026", "126000,A,,,,,,,111026", "120061,A,,,,,,,111026",
        "120000x,A,,,,,,,111026", "120000.,A,,,,,,,111026", "120000.123x,A,,,,,,,111026",
        ",A,,,,,,,111026", ",V,,,,,,,111026", "120000,V,,,,,,,", "120000,X,,,,,,,111026",
        "120000,,,,,,,,111026", "120000,AX,,,,,,,111026",
        "235960,A,,,,,,,311216", "120000,A"
    };
    for (const char* fields : bad_fields) {
        NMEAParser parser;
        FeedSentence(parser, "$GPRMC,120000,A,,,,,,,111026,,,A\r\n");
        uint64_t utc = 123;
        ASSERT_TRUE(parser.GetUTCUnixMs(0, utc));
        FeedSentence(parser, (std::string("$GPRMC,") + fields + "\r\n").c_str());
        EXPECT_FALSE(parser.GetUTCUnixMs(0, utc)) << fields;
    }
}

// u-blox fills RMC time and date fields only when it considers them valid, also while status is V (no fix).
TEST(NMEAParser, UTCFromVoidRMCWithoutPosition) {
    NMEAParser parser;
    FeedSentence(parser, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A\r\n");
    FeedSentence(parser, "$GPRMC,123520,V,5000.000,N,01000.000,E,,,230394,,,N\r\n");
    uint64_t utc = 0;
    ASSERT_TRUE(parser.GetUTCUnixMs(0, utc));
    EXPECT_EQ(utc, 764426120000ULL);
    EXPECT_NEAR(AWBToDeg(parser.fix().latitude_awb), 48.1173f, 0.001f);
    EXPECT_NEAR(AWBToDeg(parser.fix().longitude_awb), 11.5167f, 0.001f);
}

TEST(NMEAParser, UTCNeedsDatedRMCAndRejectsBadChecksum) {
    NMEAParser parser;
    uint64_t utc = 123;
    FeedSentence(parser, "$GNGGA,120000,,,,,1,08,,1,M,,,,\r\n");
    EXPECT_FALSE(parser.GetUTCUnixMs(0, utc));
    EXPECT_EQ(utc, 123u);
    FeedSentence(parser, "$GPRMC,120000,A,,,,,,,111026,,,A*00\r\n");
    EXPECT_FALSE(parser.GetUTCUnixMs(0, utc));
}

TEST(NMEAParser, UTCInvalidationRequiresNewRMC) {
    NMEAParser parser;
    FeedSentence(parser, "$GPRMC,120000,A,,,,,,,111026,,,A\r\n");
    uint64_t utc;
    ASSERT_TRUE(parser.GetUTCUnixMs(0, utc));
    parser.InvalidateUTC();
    EXPECT_FALSE(parser.GetUTCUnixMs(0, utc));
    FeedSentence(parser, "$GNGGA,120000,,,,,1,08,,1,M,,,,\r\n");
    EXPECT_FALSE(parser.GetUTCUnixMs(0, utc));
    FeedSentence(parser, "$GPRMC,120001,A,,,,,,,111026,,,A\r\n");
    EXPECT_TRUE(parser.GetUTCUnixMs(0, utc));
}

TEST(NMEAParser, RMCUnixSeconds) {
    NMEAParser parser;
    uint64_t unix_seconds = 0;
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));  // No RMC yet.
    EXPECT_EQ(FeedSentence(parser, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n"),
              NMEAParser::kSentenceRMC);
    ASSERT_TRUE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_EQ(unix_seconds, 764426119u);  // 1994-03-23 12:35:19 UTC.

    // Year end, and the next second in the next year.
    FeedSentence(parser, "$GNRMC,235959.00,A,4807.038,N,01131.000,E,0.0,,311226,,,A*68\r\n");
    ASSERT_TRUE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_EQ(unix_seconds, 1798761599u);
    FeedSentence(parser, "$GNRMC,000000.00,A,4807.038,N,01131.000,E,0.0,,010127,,,A*69\r\n");
    ASSERT_TRUE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_EQ(unix_seconds, 1798761600u);
    EXPECT_FALSE(parser.RMCIsLeapSecond());

    // February 29 in a leap year; years 00-79 are 2000-2079.
    FeedSentence(parser, "$GNRMC,120000.00,A,4807.038,N,01131.000,E,0.0,,290228,,,A*6C\r\n");
    ASSERT_TRUE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_EQ(unix_seconds, 1835438400u);
    FeedSentence(parser, "$GNRMC,120000.00,A,4807.038,N,01131.000,E,0.0,,010179,,,A*61\r\n");
    ASSERT_TRUE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_EQ(unix_seconds, 3439800000u);
}

TEST(NMEAParser, RMCUnixSecondsNeedsFixDateAndWholeSecond) {
    NMEAParser parser;
    uint64_t unix_seconds = 0;
    // No fix (status V), even with a time and date.
    EXPECT_EQ(FeedSentence(parser, "$GNRMC,120000.00,V,,,,,,,231126,,,N*65\r\n"), NMEAParser::kSentenceRMC);
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));
    // Not a whole second: it can't label a PPS edge.
    FeedSentence(parser, "$GNRMC,120000.50,A,4807.038,N,01131.000,E,0.0,,231126,,,A*6F\r\n");
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));
    // February 29 in a year that has none, and no date at all.
    FeedSentence(parser, "$GNRMC,120000.00,A,4807.038,N,01131.000,E,0.0,,290226,,,A*62\r\n");
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));
    FeedSentence(parser, "$GNRMC,120000.00,A,4807.038,N,01131.000,E,0.0,,,,,A*6F\r\n");
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));
    // A leap second has no POSIX time.
    FeedSentence(parser, "$GNRMC,235960.00,A,4807.038,N,01131.000,E,0.0,,311226,,,A*62\r\n");
    EXPECT_FALSE(parser.GetRMCUnixSeconds(unix_seconds));
    EXPECT_TRUE(parser.RMCIsLeapSecond());
}

TEST(NMEAParser, AirgrepPPSLabelsAcrossMidnight) {
    NMEAParser parser;
    DevicePPSClock clock;
    constexpr uint16_t max_offset_ms = airgrep::kNavigationIntervalMs / 2 - 1;
    constexpr uint64_t midnight = 1798761600;
    for (int offset_ms : {-50, -30, -20, -10, -1, 0, 1, 10, 20, 30, 50}) {
        SCOPED_TRACE(offset_ms);
        char rmc[96];
        snprintf(rmc, sizeof(rmc), "$GNRMC,%s.%03d,A,,,,,,,%s,,,A\r\n",
                 offset_ms < 0 ? "235959" : "000000", (1000 + offset_ms) % 1000,
                 offset_ms < 0 ? "311226" : "010127");
        ASSERT_EQ(FeedSentence(parser, rmc), NMEAParser::kSentenceRMC);
        uint64_t seconds = 0;
        ASSERT_EQ(parser.GetRMCPPSLabel(seconds, max_offset_ms), NMEAParser::PPSLabel::Fix);
        ASSERT_EQ(seconds, midnight);
        clock.Label(1000000, 1085000, seconds * 1000);
        uint64_t utc_ms = 0;
        ASSERT_TRUE(parser.GetUTCUnixMs(0, utc_ms));
        EXPECT_EQ(utc_ms, midnight * 1000 + offset_ms);
        snprintf(rmc, sizeof(rmc), "$GNRMC,000000.%03d,A,,,,,,,010127,,,A\r\n", 500 + offset_ms);
        ASSERT_EQ(FeedSentence(parser, rmc), NMEAParser::kSentenceRMC);
        EXPECT_EQ(parser.GetRMCPPSLabel(seconds, max_offset_ms), NMEAParser::PPSLabel::BetweenPulses);
        ASSERT_TRUE(clock.GetUTCUnixMs(1550000, utc_ms));
        EXPECT_EQ(utc_ms, midnight * 1000 + 550);
    }
    for (const char* time : {"000000.250", "000000.750"}) {
        std::string rmc = std::string("$GNRMC,") + time + ",A,,,,,,,010127,,,A\r\n";
        FeedSentence(parser, rmc.c_str());
        uint64_t seconds = 0;
        EXPECT_EQ(parser.GetRMCPPSLabel(seconds, max_offset_ms), NMEAParser::PPSLabel::BetweenPulses);
    }
}
