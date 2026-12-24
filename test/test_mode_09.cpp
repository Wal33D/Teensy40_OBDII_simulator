// Service 09 (vehicle information) message lengths, SAE J1979:
//   49 <InfoType> <number of data items> <data items>
//   CVN       4 bytes per item      CALID    16 bytes per item, zero padded
//   ECU name  20 bytes per item     IUMPR    2 bytes per counter, 20 counters (spark ignition)
// request() takes the length of each reply from its ISO-TP PCI, like a scanner.
#include "harness.h"

namespace {

std::vector<uint8_t> tail(const std::vector<uint8_t>& bytes, size_t from) {
    if (bytes.size() <= from) return {};
    return std::vector<uint8_t>(bytes.begin() + from, bytes.end());
}

unsigned counter(const std::vector<uint8_t>& reply, int index) {
    size_t at = 3 + 2 * (size_t)index;
    if (reply.size() < at + 2) return 0xFFFFFFFF;
    return (reply[at] << 8) | reply[at + 1];
}

// 16 bytes: printable ASCII, then only 00 padding up to the end.
bool is_padded_ascii(const std::vector<uint8_t>& field) {
    size_t i = 0;
    while (i < field.size() && field[i] >= 0x20 && field[i] <= 0x7E) i++;
    if (i == 0) return false;
    for (; i < field.size(); i++)
        if (field[i] != 0x00) return false;
    return true;
}

}  // namespace

TEST(mode_09_cvn_keeps_all_four_bytes) {
    Exchange x = request(0x7DF, {0x09, 0x06});
    CHECK_EQ(x.replies.size(), 3);
    CHECK_EQ(x.payload(0x7E8), "49 06 01 EB 85 49 39");
    CHECK_EQ(x.payload(0x7E9), "49 06 01 5D EF 71 AD");
    CHECK_EQ(x.payload(0x7EB), "49 06 01 8C D7 FF 6C");
    CHECK_EQ(frame_text(x.frames.at(0)), "7E8 07 49 06 01 EB 85 49 39");
}

TEST(mode_09_iumpr_starts_with_the_item_count_then_20_counters) {
    Exchange x = request(0x7DF, {0x09, 0x08});
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    CHECK_EQ(x.payload(0x7E8),
             "49 08 14"
             " 14 10 B2 2E FF FF 14 10 FF FF 67 10 FF FF 14 10 00 00 00 00"
             " B2 21 0C 10 B2 00 00 00 00 01 B7 03 1A 0E 14 10 00 00 00 00");
    CHECK_EQ(reply.size(), 43);

    // On the bus: first frame with length 0x2B, then six consecutive frames.
    const char* on_the_bus[] = {
        "7E8 10 2B 49 08 14 14 10 B2", "7E8 21 2E FF FF 14 10 FF FF",
        "7E8 22 67 10 FF FF 14 10 00", "7E8 23 00 00 00 B2 21 0C 10",
        "7E8 24 B2 00 00 00 00 01 B7", "7E8 25 03 1A 0E 14 10 00 00",
        "7E8 26 00 00 00 00 00 00 00",
    };
    CHECK_EQ(x.frames.size(), 7);
    for (size_t i = 0; i < 7 && i < x.frames.size(); i++)
        CHECK_EQ(frame_text(x.frames[i]), on_the_bus[i]);

    // The values the simulator means to report (comments in modes/mode_09.cpp).
    CHECK_EQ(counter(reply, 0), 0x1410);   // OBDCOND    5,136
    CHECK_EQ(counter(reply, 1), 0xB22E);   // IGNCNTR   45,614
    CHECK_EQ(counter(reply, 2), 0xFFFF);   // CATCOMP1
    CHECK_EQ(counter(reply, 14), 0x0001);  // EVAPCOMP       1
    CHECK_EQ(counter(reply, 15), 0xB703);  // EVAPCOND  46,851
    CHECK_EQ(counter(reply, 16), 0x1A0E);  // SO2SCOMP1  6,670
    CHECK_EQ(counter(reply, 19), 0x0000);  // SO2SCOND2
}

TEST(mode_09_calibration_ids_are_16_bytes_each) {
    Exchange all = request(0x7DF, {0x09, 0x04});
    CHECK_EQ(all.replies.size(), 3);
    for (uint32_t id : {0x7E8u, 0x7E9u, 0x7EBu}) {
        std::vector<uint8_t> reply = all.bytes(id);
        CHECK_EQ(reply.size(), 19);  // 49 04 01 + 16
        reply.resize(3);
        CHECK_EQ(hex(reply), "49 04 01");
        CHECK(is_padded_ascii(tail(all.bytes(id), 3)));
    }
    // ECM calibration ID is unchanged: "2769011200190170"
    CHECK_EQ(all.payload(0x7E8), "49 04 01 32 37 36 39 30 31 31 32 30 30 31 39 30 31 37 30");

    // An ECU asked on its own request id gives the same answer as on 7DF.
    sim_reset();
    CHECK_EQ(request(0x7E1, {0x09, 0x04}).payload(0x7E9), all.payload(0x7E9));
    sim_reset();
    CHECK_EQ(request(0x7E3, {0x09, 0x04}).payload(0x7EB), all.payload(0x7EB));
}

TEST(mode_09_ecu_names_are_20_bytes_each) {
    Exchange all = request(0x7DF, {0x09, 0x0A});
    CHECK_EQ(all.replies.size(), 3);
    for (uint32_t id : {0x7E8u, 0x7E9u, 0x7EBu}) {
        std::vector<uint8_t> reply = all.bytes(id);
        CHECK_EQ(reply.size(), 23);  // 49 0A 01 + 20
        reply.resize(3);
        CHECK_EQ(hex(reply), "49 0A 01");
    }
    // "ECM" 00 "-EngineControl" 00 00, unchanged
    CHECK_EQ(all.payload(0x7E8),
             "49 0A 01 45 43 4D 00 2D 45 6E 67 69 6E 65 43 6F 6E 74 72 6F 6C 00 00");
    // "TCM" 00 "-TransmisCtrl" 00 00 00
    CHECK_EQ(all.payload(0x7E9),
             "49 0A 01 54 43 4D 00 2D 54 72 61 6E 73 6D 69 73 43 74 72 6C 00 00 00");

    // An ECU asked on its own request id gives the same answer as on 7DF.
    sim_reset();
    CHECK_EQ(request(0x7E1, {0x09, 0x0A}).payload(0x7E9), all.payload(0x7E9));
    sim_reset();
    CHECK_EQ(request(0x7E3, {0x09, 0x0A}).payload(0x7EB), all.payload(0x7EB));
}

// A scanner asks an ECU only for the InfoTypes its 09 00 bitmap announces, so
// for each of the three ECUs the bitmap and the answers have to agree.
// InfoType 02 (VIN) is reported by one ECU of the vehicle only, the ECM: the
// TCM and the FPCM neither announce it nor answer it, on 7DF or on their own id.
TEST(mode_09_each_ecu_answers_the_infotypes_its_bitmap_announces) {
    struct { uint32_t request_id, reply_id; const char* bitmap; } ecus[] = {
        {0x7E0, 0x7E8, "49 00 55 40 10 00"},  // 02 04 06 08 0A 14
        {0x7E1, 0x7E9, "49 00 14 40 00 00"},  // 04 06 0A
        {0x7E3, 0x7EB, "49 00 14 40 00 00"},  // 04 06 0A
    };
    for (const auto& ecu_under_test : ecus) {
        sim_reset();
        Exchange supported = request(ecu_under_test.request_id, {0x09, 0x00});
        CHECK_EQ(supported.payload(ecu_under_test.reply_id), ecu_under_test.bitmap);
        std::vector<uint8_t> bitmap = supported.bytes(ecu_under_test.reply_id);
        if (bitmap.size() != 6) continue;

        for (int infotype = 0x01; infotype <= 0x20; infotype++) {
            bool claimed = bitmap[2 + (infotype - 1) / 8] & (0x80 >> ((infotype - 1) % 8));
            sim_reset();
            Exchange x = request(ecu_under_test.request_id, {0x09, (uint8_t)infotype});
            std::vector<uint8_t> reply = x.bytes(ecu_under_test.reply_id);
            bool answered = reply.size() >= 2 && reply[0] == 0x49 && reply[1] == infotype;
            if (claimed != answered) {
                test_fail(__FILE__, __LINE__,
                          hex({(uint8_t)(ecu_under_test.reply_id >> 8),
                               (uint8_t)ecu_under_test.reply_id}) +
                          ": InfoType " + hex({(uint8_t)infotype}) +
                          (claimed ? " is in the bitmap but not answered"
                                   : " is answered but not in the bitmap"));
            }
        }
    }

    // On 7DF the three bitmaps are the same as on the ECUs' own ids, and the
    // VIN comes once, from 7E8.
    sim_reset();
    Exchange all = request(0x7DF, {0x09, 0x00});
    CHECK_EQ(all.replies.size(), 3);
    for (const auto& ecu_under_test : ecus)
        CHECK_EQ(all.payload(ecu_under_test.reply_id), ecu_under_test.bitmap);

    sim_reset();
    Exchange vin = request(0x7DF, {0x09, 0x02});
    CHECK_EQ(vin.replies.size(), 1);
    CHECK_EQ(vin.bytes(0x7E8).size(), 20);
    CHECK_EQ(request(0x7E1, {0x09, 0x02}).frames.size(), 0);
    CHECK_EQ(request(0x7E3, {0x09, 0x02}).frames.size(), 0);
}
