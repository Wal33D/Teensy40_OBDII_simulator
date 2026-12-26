// Host-side stand-in for FlexCAN_T4, used only by `make test`.
// Frames the firmware writes land in fake::bus.from_ecu. Frames for the firmware
// wait in fake::bus.to_ecu until readMB() or readFIFO() hands them out. A test puts
// them there with fake::bus.arrive(), which filters and overflows like the CAN
// controller, or directly, as a frame the controller has let through.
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
enum FLEXCAN_FLTEN { ACCEPT_ALL, REJECT_ALL };
enum FLEXCAN_IDE { NONE, EXT, RTR, STD, INACTIVE };

namespace fake {

struct Bus {
    std::deque<CAN_message_t> to_ecu;     // tester -> simulator
    std::vector<CAN_message_t> from_ecu;  // simulator -> tester, in send order
    std::vector<uint32_t> sent_ms;        // fake time at which each of from_ecu was sent

    // Receive side of the controller. As it starts: mailboxes, 4 of them for
    // 11-bit ids, every id accepted. With enableFIFO(): 6 frames, id filters.
    struct IdRange { uint32_t first, last; };
    bool fifo = false;
    bool accept_all = true;
    std::vector<IdRange> filters;  // FIFO filters for data frames with an 11-bit id

    // A frame on the wire. When there is no room a frame is lost: a full FIFO
    // does not take the new one, full mailboxes give up the last one they took.
    void arrive(const CAN_message_t& frame) {
        if (!fifo) {
            if (to_ecu.size() >= 4) to_ecu.pop_back();
            to_ecu.push_back(frame);
            return;
        }
        bool wanted = accept_all;
        for (const IdRange& range : filters)
            if (!frame.flags.extended && !frame.flags.remote && frame.id >= range.first &&
                frame.id <= range.last)
                wanted = true;
        if (wanted && to_ecu.size() < 6) to_ecu.push_back(frame);
    }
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

    void enableFIFO(bool status = true) {
        fake::bus.fifo = status;
        fake::bus.accept_all = true;
        fake::bus.filters.clear();
    }
    void setFIFOFilter(const FLEXCAN_FLTEN& input) {
        if (!fake::bus.fifo) return;  // as in the library: no FIFO, no filter
        fake::bus.accept_all = (input == ACCEPT_ALL);
        fake::bus.filters.clear();
    }
    bool setFIFOFilter(uint8_t filter, uint32_t id, const FLEXCAN_IDE& ide) {
        return setFIFOFilterRange(filter, id, id, ide);
    }
    bool setFIFOFilterRange(uint8_t filter, uint32_t first, uint32_t last, const FLEXCAN_IDE& ide) {
        if (!fake::bus.fifo || filter >= 8 || ide != STD) return false;
        fake::bus.filters.push_back({first, last});
        return true;
    }

    int write(const CAN_message_t& msg) {
        fake::bus.from_ecu.push_back(msg);
        fake::bus.sent_ms.push_back(fake::now_ms);
        return 1;
    }

    // With the FIFO on, no mailbox receives; without it readFIFO() has nothing.
    int readMB(CAN_message_t& msg) { return fake::bus.fifo ? 0 : take(msg); }
    int readFIFO(CAN_message_t& msg) { return fake::bus.fifo ? take(msg) : 0; }

private:
    int take(CAN_message_t& msg) {
        if (fake::bus.to_ecu.empty()) return 0;
        msg = fake::bus.to_ecu.front();
        fake::bus.to_ecu.pop_front();
        return 1;
    }
};

#endif  // FAKE_FLEXCAN_T4_H
