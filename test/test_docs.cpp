// README.md and docs/ against the code. `make test` runs in the repository
// root, so the files are read from there. Values that can be taken from the
// simulator (DTCs, reply bytes, LED pins) are; the rest is a list of
// statements that were wrong once and must not come back.
#include "harness.h"

#include <fstream>
#include <sys/stat.h>

namespace {

std::string read_file(const std::string& path) {
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
}

bool has(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

bool file_exists(const std::string& path) {
    struct stat info;
    return stat(path.c_str(), &info) == 0;
}

// The line of `text` that contains `part` ("" when there is none).
std::string line_with(const std::string& text, const std::string& part) {
    size_t at = text.find(part);
    if (at == std::string::npos) return "";
    size_t from = text.rfind('\n', at);
    size_t to = text.find('\n', at);
    from = (from == std::string::npos) ? 0 : from + 1;
    return text.substr(from, to == std::string::npos ? to : to - from);
}

const char* const all_docs[] = {
    "README.md", "docs/MODE_01.md", "docs/MODE_02.md", "docs/MODE_03.md",
    "docs/MODE_04.md", "docs/MODE_09.md",
};

// "P0100" from the two bytes of a DTC (powertrain codes only).
std::string dtc_name(uint8_t high, uint8_t low) {
    char name[8];
    snprintf(name, sizeof(name), "P%02X%02X", high & 0x3F, low);
    return name;
}

}  // namespace

TEST(docs_all_files_are_there) {
    for (const char* path : all_docs) CHECK(!read_file(path).empty());
}

TEST(docs_readme_links_point_to_files_in_the_repo) {
    std::string readme = read_file("README.md");
    for (size_t at = readme.find("]("); at != std::string::npos; at = readme.find("](", at + 2)) {
        size_t end = readme.find(')', at);
        if (end == std::string::npos) break;
        std::string target = readme.substr(at + 2, end - at - 2);
        if (target.empty() || target[0] == '#' || has(target, "://")) continue;
        target = target.substr(0, target.find('#'));
        if (!file_exists(target))
            test_fail(__FILE__, __LINE__, "README.md links to " + target + ", which does not exist");
    }
}

TEST(docs_name_the_dtcs_that_mode_03_returns) {
    press_sw1();
    std::vector<uint8_t> reply = request(0x7DF, {0x03}).bytes(0x7E8);
    CHECK_EQ(reply.size(), 6);
    if (reply.size() != 6) return;
    std::string readme = read_file("README.md");
    CHECK(has(readme, "Returns " + dtc_name(reply[2], reply[3])));  // P0100
    CHECK(has(readme, "Returns " + dtc_name(reply[4], reply[5])));  // P0200

    // The example in the mode 04 guide shows the mode 03 frame as it is sent.
    Exchange x = request(0x7DF, {0x03});
    std::string frame = frame_text(x.frames.at(0));  // "7E8 06 43 02 01 00 02 00 00"
    CHECK(has(read_file("docs/MODE_04.md"), "7E8: " + frame.substr(4, 23)));

    for (const char* path : all_docs) {
        std::string text = read_file(path);
        for (const char* wrong : {"P0118", "P0130"})
            if (has(text, wrong))
                test_fail(__FILE__, __LINE__, std::string(path) + " names " + wrong +
                          ", a code the simulator never returns");
    }
}

TEST(docs_readme_led_pins_are_the_pins_of_the_code) {
    std::string readme = read_file("README.md");
    CHECK(has(line_with(readme, "->  Red LED"), "Pin " + to_text(LED_red) + " "));
    CHECK(has(line_with(readme, "->  Green LED"), "Pin " + to_text(LED_green) + " "));
}

TEST(docs_show_the_readiness_bytes_the_simulator_sends) {
    std::string guide = read_file("docs/MODE_01.md");
    std::string since_clear = request(0x7DF, {0x01, 0x01}).payload(0x7E8);  // 41 01 00 07 E5 00
    std::string this_cycle = request(0x7DF, {0x01, 0x41}).payload(0x7E8);   // 41 41 00 05 E4 24
    CHECK(has(guide, since_clear.substr(6)));
    CHECK(has(guide, this_cycle.substr(6)));
    request(0x7DF, {0x04});
    CHECK(has(guide, request(0x7DF, {0x01, 0x01}).payload(0x7E8).substr(6)));  // after a clear
}

TEST(docs_show_the_09_08_frames_the_simulator_sends) {
    std::string guide = read_file("docs/MODE_09.md");
    Exchange x = request(0x7DF, {0x09, 0x08});
    CHECK_EQ(x.frames.size(), 7);
    for (const CAN_message_t& frame : x.frames) {
        std::string shown = "7E8: " + frame_text(frame).substr(4);
        if (!has(guide, shown))
            test_fail(__FILE__, __LINE__, "docs/MODE_09.md does not show the frame " + shown);
    }
}

// One VIN everywhere: the text, the frames and the assembled bytes shown are the
// ones sent. Its serial is invented (this repository is public) and its check
// digit is valid, because some scanners verify it.
TEST(docs_show_the_invented_vin_the_simulator_sends) {
    Exchange x = request(0x7DF, {0x09, 0x02});
    std::vector<uint8_t> reply = x.bytes(0x7E8);
    CHECK_EQ(reply.size(), 20);
    if (reply.size() != 20) return;
    std::string vin(reply.begin() + 3, reply.end());
    CHECK_EQ(vin.substr(11), "000000");

    const std::string letters = "ABCDEFGHJKLMNPRSTUVWXYZ";
    const std::string values = "12345678123457923456789";
    const int weights[] = {8, 7, 6, 5, 4, 3, 2, 10, 0, 9, 8, 7, 6, 5, 4, 3, 2};
    int sum = 0;
    for (int i = 0; i < 17; i++) {
        size_t letter = letters.find(vin[i]);
        sum += weights[i] * ((letter == std::string::npos ? vin[i] : values[letter]) - '0');
    }
    CHECK_EQ(vin.substr(8, 1), std::string(1, "0123456789X"[sum % 11]));

    CHECK_EQ(request(0x7E0, {0x09, 0x02}).payload(0x7E8), x.payload(0x7E8));
    for (const char* file : {"README.md", "CHANGELOG.md", "docs/MODE_01.md",
                             "docs/MODE_09.md", "modes/mode_09.cpp"}) {
        std::string text = read_file(file);
        CHECK(has(text, vin));
        for (size_t at = text.find("4JGDA5HB"); at != std::string::npos;
             at = text.find("4JGDA5HB", at + 1))
            CHECK_EQ(text.substr(at, 17), vin);
    }

    std::string guide = read_file("docs/MODE_09.md");
    CHECK(has(guide, x.payload(0x7E8)));
    for (const CAN_message_t& frame : x.frames)
        CHECK(has(guide, "7E8: " + frame_text(frame).substr(4)));
}

TEST(docs_dtc_letter_bits_are_p_c_b_u) {
    const std::string bits = "00 = P, 01 = C, 10 = B, 11 = U";
    CHECK(has(read_file("docs/MODE_03.md"), bits));
    CHECK(has(read_file("modes/mode_03.cpp"), bits));
}

// PID 55 and 57 are the short term secondary O2 trims, 56 and 58 the long term
// ones. One data byte each: PID 13 (33) announces banks 1 and 2, no bank 3 or 4.
TEST(docs_call_pid_56_and_58_long_term_trim) {
    std::string guide = read_file("docs/MODE_01.md");
    CHECK(has(guide, "PID 0x56 - Long Term Secondary O2 Sensor Trim - Bank 1"));
    CHECK(has(guide, "PID 0x58 - Long Term Secondary O2 Sensor Trim - Bank 2"));
    CHECK(!has(read_file("ecu_sim.h"), "SHORT_O2_TRIM"));
    CHECK_EQ(request(0x7DF, {0x01, 0x13}).payload(0x7E8), "41 13 33");
    CHECK_EQ(request(0x7DF, {0x01, 0x56}).payload(0x7E8), "41 56 7E");
    CHECK_EQ(request(0x7DF, {0x01, 0x58}).payload(0x7E8), "41 58 7F");
}

// InfoType 14 is the distance since the EVAP monitoring decision: a number, not
// status bits. The guide shows the frame and the number that are sent.
TEST(docs_call_infotype_14_the_evap_decision_distance) {
    Exchange x = request(0x7DF, {0x09, 0x14});
    CHECK_EQ(x.payload(0x7E8), "49 14 01 00 18");
    std::string guide = read_file("docs/MODE_09.md");
    CHECK(has(guide, "### PID 0x14: Distance Since EVAP Monitoring Decision"));
    CHECK(has(guide, "7E8: " + frame_text(x.frames.at(0)).substr(4)));
    CHECK(has(guide, "Distance: 0x0018 = 24"));
    for (const char* path : {"docs/MODE_09.md", "modes/mode_09.cpp", "ecu_sim.h", "CHANGELOG.md"})
        for (const char* wrong : {"PTO", "Auxiliary I", "AUX_IO", "Aux I/O"})
            if (has(read_file(path), wrong))
                test_fail(__FILE__, __LINE__, std::string(path) + " still says " + wrong);
}

// MCP2562 datasheet (DS20005167): VDD 4.5 to 5.5 V, VIO 1.8 to 5.5 V, STBY
// high (its internal pull-up) = standby.
TEST(docs_readme_feeds_the_transceiver_5v_and_its_logic_3v3) {
    std::string readme = read_file("README.md");
    CHECK(has(line_with(readme, "->  VDD"), "5V"));
    CHECK(has(line_with(readme, "->  VIO"), "3.3V"));
    CHECK(has(line_with(readme, "->  STBY"), "GND"));
    CHECK_EQ(line_with(readme, "->  VCC"), "");
}

TEST(docs_do_not_repeat_statements_the_code_contradicts) {
    struct { const char* file; const char* wrong; const char* why; } stale[] = {
        {"README.md", "100% SAE J1979", "no such claim while protocol gaps are known"},
        {"README.md", "**100%**", "no such claim while protocol gaps are known"},
        {"README.md", "your vehicle's OBD-II port", "the simulator must not be put on a car's bus"},
        {"README.md", "120 km/h", "the driving simulation never goes above 80 km/h"},
        {"README.md", "3500 RPM", "the driving simulation stays below 1,900 RPM"},
        {"README.md", "Heartbeat (500ms", "the built-in LED toggles once a second"},
        {"README.md", "Red flash", "the red LED is on while the DTCs are set"},
        {"docs/MODE_03.md", "Not implemented in this simulator", "modes 07 and 0A are implemented"},
        {"docs/MODE_04.md", "not implemented", "mode 0A is implemented"},
        {"docs/MODE_04.md", "Single ECU", "three ECUs are simulated"},
        {"docs/MODE_09.md", "isotp_init_transfer", "removed: answers start with send_response()"},
        {"docs/MODE_09.md", "isotp_queue_transfer", "removed: each ECU has its own transfer"},
        {"docs/MODE_09.md", "ISOTP_ERROR", "removed: overflow drops the transfer"},
        {"docs/MODE_09.md", "isotp_tx.state", "isotp_tx is one context per ECU"},
    };
    for (const auto& entry : stale) {
        if (has(read_file(entry.file), entry.wrong))
            test_fail(__FILE__, __LINE__, std::string(entry.file) + " still says \"" +
                      entry.wrong + "\" (" + entry.why + ")");
    }
}
