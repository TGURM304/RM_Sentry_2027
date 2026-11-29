#include "host_comm.hpp"
#include "utils/crc.h"

#include <algorithm>
#include <cstring>

namespace host_comm {
    static counters totals{};
    static detail::receiver* slots[max_receivers]{};
    static std::size_t slot_count{};

    counters stats() {
        detail::critical lock;
        return totals;
    }

}

namespace host_comm::detail {
    void count(std::uint32_t counters::*field, std::uint32_t amount) {
        critical lock;
        totals.*field += amount;
    }

    void fifo::push(bytes input) {
        const auto tail = (head + used) % data.size();
        const auto first = std::min(input.size(), data.size() - tail);
        std::memcpy(data.data() + tail, input.data(), first);
        std::memcpy(data.data(), input.data() + first, input.size() - first);
        used += input.size();
    }

    void fifo::pop(std::span<std::uint8_t> out) {
        const auto first = std::min(out.size(), data.size() - head);
        std::memcpy(out.data(), data.data() + head, first);
        std::memcpy(out.data() + first, data.data(), out.size() - first);
        head = (head + out.size()) % data.size();
        used -= out.size();
    }

    bool read(receiver& slot, void* out, std::size_t& size) {
        critical lock;
        if (!slot.registered) {
            for (std::size_t i = 0; i < slot_count; ++i) {
                if (slots[i]->id == slot.id) {
                    ++totals.registration_failed;
                    return false;
                }
            }
            if (slot_count == max_receivers) {
                ++totals.registration_failed;
                return false;
            }
            slots[slot_count++] = &slot;
            slot.registered = true;
        }
        if (!slot.fresh) return false;
        size = slot.size;
        std::memcpy(out, slot.data, size);
        slot.fresh = false;
        return true;
    }

    static std::uint8_t reverse_bits(std::uint8_t value) {
        static constexpr std::uint8_t nibble[]{0,8,4,12,2,10,6,14,1,9,5,13,3,11,7,15};
        return static_cast<std::uint8_t>((nibble[value & 15] << 4) | nibble[value >> 4]);
    }

    static std::uint16_t ccitt_false(bytes data) {
        // utils uses reflected CCITT; reverse input bits and the final remainder.
        std::uint16_t crc = 0xffff;
        std::uint8_t block[32];
        while (!data.empty()) {
            const auto n = std::min(sizeof(block), data.size());
            std::transform(data.begin(), data.begin() + n, block, reverse_bits);
            crc = crc16::calc(block, n, crc);
            data = data.subspan(n);
        }
        return static_cast<std::uint16_t>((reverse_bits(crc & 0xff) << 8) | reverse_bits(crc >> 8));
    }

    static std::uint16_t u16(const std::uint8_t* p) {
        return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
    }

    static void put16(std::uint8_t* p, std::uint16_t value) {
        p[0] = static_cast<std::uint8_t>(value);
        p[1] = static_cast<std::uint8_t>(value >> 8);
    }

    // 帧布局为 A5 5A | ID | LEN | Payload | CRC16。CRC 覆盖 ID、LEN 和 Payload。
    std::size_t encode(std::uint16_t id, bytes payload, frame& out) {
        if (id < 0x100 || id > 0x1ff || payload.size() > max_payload) return 0;
        out[0] = 0xa5;
        out[1] = 0x5a;
        put16(out.data() + 2, id);
        put16(out.data() + 4, static_cast<std::uint16_t>(payload.size()));
        if (!payload.empty()) std::memcpy(out.data() + 6, payload.data(), payload.size());
        put16(out.data() + 6 + payload.size(), ccitt_false({out.data() + 2, payload.size() + 4}));
        return payload.size() + 8;
    }

    bool dispatch(bytes f) {
        if (f.size() < 8 || f[0] != 0xa5 || f[1] != 0x5a ||
            f.size() > max_frame || std::size_t(u16(f.data() + 4)) + 8 != f.size()) {
            count(&counters::bad_length);
            return false;
        }
        if (u16(f.data() + f.size() - 2) != ccitt_false(f.subspan(2, f.size() - 4))) {
            count(&counters::bad_crc);
            return false;
        }
        const auto id = u16(f.data() + 2);
        const auto payload = f.subspan(6, f.size() - 8);
        critical lock;
        for (std::size_t i = 0; i < slot_count; ++i) {
            auto& s = *slots[i];
            if (s.id != id) continue;
            if (payload.size() > s.capacity || (!s.variable && payload.size() != s.capacity)) {
                ++totals.bad_length;
                return true; // The envelope is intact; consume the whole frame.
            }
            if (s.fresh) ++totals.overwritten;
            std::memcpy(s.data, payload.data(), payload.size());
            s.size = static_cast<std::uint16_t>(payload.size());
            s.fresh = true;
            ++totals.received;
            return true;
        }
        ++totals.unknown_id;
        return true;
    }

    void stream::input(bytes data) {
        while (!data.empty()) {
            const auto n = std::min(buffer.size() - used, data.size());
            std::memcpy(buffer.data() + used, data.data(), n);
            used += n;
            data = data.subspan(n);
            scan(false);
        }
    }

    void stream::scan(bool expired) {
        std::size_t pos = 0;
        while (pos < used) {
            const auto* p = buffer.data() + pos;
            const auto left = used - pos;
            if (p[0] != 0xa5 || (left >= 2 && p[1] != 0x5a)) {
                ++pos;
                continue;
            }
            if (left < 6) {
                if (expired) pos = used;
                break;
            }
            const auto len = u16(p + 4);
            const auto total = std::size_t(len) + 8;
            if (len > max_payload || (expired && left < total)) {
                count(&counters::bad_length);
                ++pos;
                continue;
            }
            if (left < total) break;
            // 完整有效的帧整帧跳过。校验失败时只前移一字节，以免错过后面的帧头。
            pos += dispatch({p, total}) ? total : 1;
        }
        if (pos) {
            used -= pos;
            std::memmove(buffer.data(), buffer.data() + pos, used);
        }
    }
}
