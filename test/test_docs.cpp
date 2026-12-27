// README.md and docs/ against the code. `make test` runs in the repository
// root, so the files are read from there. Values that can be taken from the
// simulator (DTCs, reply bytes, LED pins) are; the rest is a list of
// statements that were wrong once and must not come back.
#include "harness.h"

#include <cmath>
#include <cstdlib>
#include <dirent.h>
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

// The counters in the code blocks of the guide are the 40 bytes behind 49 08 14.
TEST(docs_show_the_09_08_counters_the_simulator_sends) {
    std::string guide = read_file("docs/MODE_09.md");
    std::vector<uint8_t> reply = request(0x7DF, {0x09, 0x08}).bytes(0x7E8);
    CHECK_EQ(reply.size(), 43);
    if (reply.size() != 43) return;
    std::string sent = hex(std::vector<uint8_t>(reply.begin() + 3, reply.end()));
    int blocks = 0;
    for (size_t at = guide.find("iumpr_values[] = {"); at != std::string::npos;
         at = guide.find("iumpr_values[] = {", at + 1)) {
        std::string block = guide.substr(at, guide.find("};", at) - at);
        std::vector<uint8_t> shown;
        for (size_t i = block.find("0x"); i != std::string::npos; i = block.find("0x", i + 2))
            shown.push_back((uint8_t)strtol(block.substr(i + 2, 2).c_str(), nullptr, 16));
        CHECK_EQ(hex(shown), sent);
        blocks++;
    }
    CHECK_EQ(blocks, 2);
}

// The transaction in the guide asks for STmin 0A; the time it gives between the
// two consecutive frames of the VIN is the one measured here.
TEST(docs_show_the_time_between_consecutive_frames) {
    send_raw(0x7E0, {0x02, 0x09, 0x02});
    send_raw(0x7E0, {0x30, 0x00, 0x0A});
    advance(50);
    CHECK_EQ(fake::bus.sent_ms.size(), 3);
    if (fake::bus.sent_ms.size() != 3) return;
    std::string gap = to_text(fake::bus.sent_ms[2] - fake::bus.sent_ms[1]);
    CHECK(has(read_file("docs/MODE_09.md"), "Consecutive Frame #2 (" + gap + " ms after CF#1"));
}

// Service 03 has no PID: the request is 01 03, wherever the guide shows it.
TEST(docs_show_the_mode_03_request_that_is_answered) {
    CHECK_EQ(send_raw(0x7DF, {0x01, 0x03}).size(), 1);
    std::string guide = read_file("docs/MODE_03.md");
    CHECK(has(guide, "[01] [03] [00] [00] [00] [00] [00] [00]"));
    CHECK(!has(guide, "[02] [03]"));
}

// After Mode 04 the next press of SW1 sets the fault again; the one after that
// takes it away. The guides that name SW1 as the way to get rid of it say so.
TEST(docs_say_that_sw1_sets_the_fault_again_after_mode_04) {
    auto engine = [](std::initializer_list<uint8_t> payload) {
        return request(0x7DF, payload).payload(0x7E8);
    };
    press_sw1();
    engine({0x04});
    press_sw1();
    CHECK_EQ(engine({0x03}), "43 02 01 00 02 00");
    CHECK_EQ(engine({0x01, 0x01}).substr(0, 8), "41 01 82");  // MIL on, two codes
    CHECK_EQ(engine({0x02, 0x02, 0x00}), "42 02 00 01 00");   // new freeze frames
    CHECK_EQ(engine({0x0A}), "4A 02 01 00 02 00");
    press_sw1();
    CHECK_EQ(engine({0x02, 0x02, 0x00}), "42 02 00 00 00");
    CHECK_EQ(engine({0x0A}), "4A 00");

    for (const char* path : {"README.md", "docs/MODE_02.md", "docs/MODE_03.md"})
        if (!has(read_file(path), "After Mode 04 the next press of SW1 sets the fault again"))
            test_fail(__FILE__, __LINE__, std::string(path) + " does not say it");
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

// The "Adding New Modes" steps, followed to the letter: the #define goes into a
// copy of ecu_sim.h, the handler into modes/mode_08.cpp, and it has to compile.
TEST(docs_readme_recipe_for_a_new_mode_compiles) {
    std::string readme = read_file("README.md");
    size_t recipe = readme.find("### Adding New Modes");
    std::vector<std::string> blocks;
    for (int i = 0; i < 2 && recipe != std::string::npos; i++) {
        size_t from = readme.find("```cpp\n", recipe);
        size_t to = from == std::string::npos ? from : readme.find("```", from + 7);
        if (to == std::string::npos) break;
        blocks.push_back(readme.substr(from + 7, to - from - 7));
        recipe = to + 3;
    }
    CHECK_EQ(blocks.size(), 2);
    if (blocks.size() != 2) return;
    CHECK(has(blocks[0], "#define MODE8 "));
    CHECK(has(blocks[1], "ModeRegistrar mode_08_registrar"));

    const std::string dir = "build/host-test/recipe";
    CHECK_EQ(system(("mkdir -p " + dir + "/modes").c_str()), 0);
    std::string header = read_file("ecu_sim.h");
    size_t modes = header.find("#define MODE9 ");
    CHECK(modes != std::string::npos);
    if (modes == std::string::npos) return;
    std::ofstream(dir + "/ecu_sim.h") << header.insert(modes, blocks[0]);
    std::ofstream(dir + "/mode_registry.h") << read_file("mode_registry.h");
    std::ofstream(dir + "/modes/mode_08.cpp") << blocks[1];

    const char* cxx = getenv("HOST_CXX");
    CHECK_EQ(system((std::string(cxx && *cxx ? cxx : "clang++") +
                     " -std=c++17 -fsyntax-only -Itest/fake " + dir + "/modes/mode_08.cpp").c_str()), 0);
}

TEST(docs_readme_file_list_has_every_mode) {
    std::string readme = read_file("README.md");
    DIR* dir = opendir("modes");
    CHECK(dir != nullptr);
    if (!dir) return;
    while (dirent* entry = readdir(dir)) {
        std::string name = entry->d_name;
        if (name[0] != '.' && !has(readme, "── " + name))
            test_fail(__FILE__, __LINE__, "README.md does not list modes/" + name);
    }
    closedir(dir);
}

// The PID count is what the three bitmaps announce, without PID 20 and 40
// (bitmaps themselves).
TEST(docs_pid_count_is_what_the_bitmaps_announce) {
    int pids = -2;
    for (uint8_t base : {0x00, 0x20, 0x40}) {
        std::vector<uint8_t> reply = request(0x7DF, {0x01, base}).bytes(0x7E8);
        CHECK_EQ(reply.size(), 6);
        for (size_t i = 2; i < reply.size(); i++)
            for (int bit = 0; bit < 8; bit++) pids += (reply[i] >> bit) & 1;
    }
    std::string count = to_text(pids);
    CHECK(has(read_file("README.md"), "(" + count + " PIDs Implemented)"));
    CHECK(has(read_file("README.md"), "Current Powertrain Data (" + count + " PIDs)"));
    CHECK(has(read_file("docs/MODE_01.md"), "Supported PIDs (" + count + " Total)"));
    CHECK(has(read_file("ROADMAP.md"), "**Total PIDs Implemented:** " + count + " "));
    CHECK(has(read_file("ecu_sim.h"), "(" + count + " PIDs)"));
}

// The RPM and speed ranges in the mode 01 guide, measured: each state is picked
// with random(0, 5), then polled with the low and the high end of every random().
TEST(docs_driving_state_ranges_are_those_of_the_simulation) {
    std::string guide = read_file("docs/MODE_01.md");
    auto poll = [](uint8_t pid) {
        advance(101);
        std::vector<uint8_t> reply = request(0x7DF, {0x01, pid}).bytes(0x7E8);
        if (reply.size() == 4) return (int)lround((reply[2] * 256 + reply[3]) / 4.0);
        return reply.size() == 3 ? (int)reply[2] : -1;
    };
    auto number = [](int n) {
        std::string text = to_text(n);
        return n < 1000 ? text : text.insert(text.size() - 3, ",");
    };
    struct { int state; const char* name; const char* speed; } states[] = {
        {0, "### 1. IDLE State", ""}, {1, "### 2. CITY State", "range"},
        {2, "### 3. ACCELERATING State", ""}, {3, "### 4. HIGHWAY State", "range"},
    };
    for (const auto& s : states) {
        fake::random_offset = s.state;
        advance(10001);
        poll(0x0C);
        fake::random_offset = 0;
        int rpm_low = poll(0x0C), speed_low = poll(0x0D);
        fake::random_offset = 1000;
        int rpm_high = poll(0x0C), speed_high = poll(0x0D);

        size_t at = guide.find(s.name);
        CHECK(at != std::string::npos);
        if (at == std::string::npos) continue;
        std::string section = guide.substr(at, guide.find("\n### ", at + 1) - at);
        CHECK_EQ(line_with(section, "**RPM**"),
                 "- **RPM**: " + number(rpm_low) + "-" + number(rpm_high));
        if (*s.speed)
            CHECK_EQ(line_with(section, "**Speed**"),
                     "- **Speed**: " + to_text(speed_low) + "-" + to_text(speed_high) + " km/h");
    }
    fake::random_offset = 0;  // leave the simulation in idle
    advance(10001);
    poll(0x0C);
}

TEST(docs_do_not_repeat_statements_the_code_contradicts) {
    struct { const char* file; const char* wrong; const char* why; } stale[] = {
        {"README.md", "100% SAE J1979", "no such claim while protocol gaps are known"},
        {"README.md", "**100%**", "no such claim while protocol gaps are known"},
        {"README.md", "your vehicle's OBD-II port", "the simulator must not be put on a car's bus"},
        {"ROADMAP.md", "100% OBD-II", "no such claim while protocol gaps are known"},
        {"ROADMAP.md", "100% SAE J1979", "no such claim while protocol gaps are known"},
        {"ROADMAP.md", "100% Complete", "no such claim while protocol gaps are known"},
        {"ROADMAP.md", "Zero protocol violations", "no such claim while protocol gaps are known"},
        {"README.md", "even after fault clears", "the second SW1 press clears the frames"},
        {"README.md", "persistence until Mode 04", "SW1 and a power cycle clear the frames too"},
        {"docs/MODE_02.md", "power cycles", "init() clears the frames"},
        {"docs/MODE_02.md", "Survives Power Loss", "init() clears the frames"},
        {"docs/MODE_02.md", "**ONLY**", "SW1 and a power cycle clear the frames too"},
        {"docs/MODE_02.md", "`42 0C [RPM]`", "the frame number follows the PID"},
        {"docs/MODE_02.md", "`42 0D [speed]`", "the frame number follows the PID"},
        {"docs/MODE_01.md", "before `can1.write()`", "answers go out through mode_01_send()"},
        {"docs/MODE_01.md", "Mode 01 is single-frame", "several PIDs can need a multi-frame answer"},
        {"docs/MODE_09.md", "    can1.write(", "answers go out through send_frame() or send_response()"},
        {"ROADMAP.md", "can1.write(", "answers go out through send_frame() or send_response()"},
        {"docs/MODE_01.md", "All Mode 01 values are based on", "six of them are simulated"},
        {"README.md", "All simulated values", "six of them come from random()"},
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
