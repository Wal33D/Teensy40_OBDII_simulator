// Host-side stand-in for FlexCAN_T4, used only by `make test`.
// Frames the firmware writes land in fake::bus.from_ecu; frames a test wants
// the firmware to receive are queued in fake::bus.to_ecu and handed out by readMB().
#ifndef FAKE_FLEXCAN_T4_H
#define FAKE_FLEXCAN_T4_H

#include <deque>
#include <vector>

#include "Arduino.h"

// Same fields and defaults as the real CAN_message_t for the members the
// firmware uses: a fresh message has len 8 and all data bytes zero.
struct CAN_message_t {
    uint32_t id = 0;
    uint16_t timestamp = 0;
    struct {
        bool extended = false;  // 29-bit identifier
        bool remote = false;    // remote transmission request, no data
    } flags;
    uint8_t len = 8;
    uint8_t buf[8] = {0};
};

enum CAN_DEV_TABLE { CAN1, CAN2, CAN3 };
enum FLEXCAN_RXQUEUE_TABLE { RX_SIZE_256 = 256 };
enum FLEXCAN_TXQUEUE_TABLE { TX_SIZE_16 = 16 };
enum FLEXCAN_FLTEN { REJECT_ALL, ACCEPT_ALL };

namespace fake {

struct Bus {
    std::deque<CAN_message_t> to_ecu;     // tester -> simulator
    std::vector<CAN_message_t> from_ecu;  // simulator -> tester, in send order
    std::vector<uint32_t> sent_ms;        // fake time at which each of from_ecu was sent
};
inline Bus bus;

}  // namespace fake

template <CAN_DEV_TABLE, FLEXCAN_RXQUEUE_TABLE, FLEXCAN_TXQUEUE_TABLE>
class FlexCAN_T4 {
public:
    void begin() {}
    void setBaudRate(uint32_t) {}
    void setMBFilter(FLEXCAN_FLTEN) {}
    void distribute() {}
    void mailboxStatus() {}

    int write(const CAN_message_t& msg) {
        fake::bus.from_ecu.push_back(msg);
        fake::bus.sent_ms.push_back(fake::now_ms);
        return 1;
    }

    int readMB(CAN_message_t& msg) {
        if (fake::bus.to_ecu.empty()) return 0;
        msg = fake::bus.to_ecu.front();
        fake::bus.to_ecu.pop_front();
        return 1;
    }
};

#endif  // FAKE_FLEXCAN_T4_H
