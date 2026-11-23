#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>
#include "bsp/sys.h"

namespace host_comm {
    using bytes = std::span<const std::uint8_t>;
    inline constexpr std::size_t max_payload = 256;
    inline constexpr std::size_t max_frame = max_payload + 8;
    inline constexpr std::size_t max_receivers = 24;
    inline constexpr std::size_t max_uart_ports = 2;

    struct counters {
        std::uint32_t received{}, overwritten{}, unknown_id{}, bad_length{}, bad_crc{};
        std::uint32_t overflow{}, tx_failed{}, registration_failed{};
        std::uint32_t rx_bytes{};
    };

    counters stats();

    namespace detail {
        using frame = std::array<std::uint8_t, max_frame>;
        std::size_t encode(std::uint16_t id, bytes payload, frame& out);
        bool dispatch(bytes frame);
        void count(std::uint32_t counters::* field, std::uint32_t amount = 1);

        struct critical {
            unsigned long state = bsp_sys_enter_critical();
            ~critical() { bsp_sys_exit_critical(state); }
        };

        // Initialized once at startup. Interrupt and task lookups use the physical port index.
        template <typename Channel, std::size_t Physical, std::size_t Active>
        struct ports {
            static_assert(Active > 0 && Active <= Physical);
            Channel storage[Active]{};
            Channel* by_port[Physical]{};

            Channel* claim(unsigned port) {
                critical lock;
                if (port >= Physical || by_port[port]) return nullptr;
                for (auto& c : storage) {
                    if (c.claimed) continue;
                    c.claimed = true;
                    by_port[port] = &c;
                    return &c;
                }
                return nullptr;
            }

            bool finish(unsigned port, bool ok) {
                critical lock;
                auto& c = *by_port[port];
                c.ready = c.claimed = ok;
                if (!ok) by_port[port] = nullptr;
                return ok;
            }
        };

        // Caller holds a critical section; head is the next byte to read.
        struct fifo {
            std::array<std::uint8_t, 1536> data{};
            std::size_t head{}, used{};
            void push(bytes input);
            void pop(std::span<std::uint8_t> out);
        };

        struct stream {
            frame buffer{};
            std::size_t used{};
            void input(bytes data);
            void scan(bool expired);
        };

        struct receiver {
            std::uint8_t* data;
            std::uint16_t id, capacity, size{};
            bool variable, registered{}, fresh{};
        };

        bool read(receiver& slot, void* out, std::size_t& size);

        // Aggregate initialization visits scalar leaves (including C arrays).
        // Count their wire widths, so an unsupported trailing field or padding fails too.
        struct scalar {
            std::size_t* width;

            template <typename U>
                requires ((std::is_integral_v<U> && !std::is_same_v<U, bool>) ||
                    std::is_same_v<U, float> || std::is_same_v<U, double>)
            constexpr operator U() const {
                *width += sizeof(U);
                return U{};
            }
        };

        template <typename T, std::size_t... I>
        consteval bool fits(std::index_sequence<I...>) {
            return requires { T{(static_cast<void>(I), scalar{})...}; };
        }

        template <typename T, std::size_t Low, std::size_t High>
        consteval std::size_t scalar_count() {
            if constexpr (Low == High) return Low;
            else {
                constexpr auto mid = (Low + High + 1) / 2;
                if constexpr (fits<T>(std::make_index_sequence<mid>{}))
                    return scalar_count<T, mid, High>();
                else return scalar_count<T, Low, mid - 1>();
            }
        }

        template <typename T, std::size_t... I>
        consteval bool wire_layout(std::index_sequence<I...>) {
            std::size_t width{};
            [[maybe_unused]] T probe{(static_cast<void>(I), scalar{&width})...};
            // Constant evaluation also rejects pointer, union and reference subobjects.
            constexpr auto repr = std::bit_cast<std::array<std::uint8_t, sizeof(T)>>(T{});
            return width == repr.size();
        }

        template <typename T>
        consteval void check_packet() {
            static_assert(std::endian::native == std::endian::little);
            static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == 4);
            static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == 8);
            static_assert(std::is_same_v<decltype(T::ID), const std::uint16_t>);
            static_assert(std::is_aggregate_v<T> && std::is_standard_layout_v<T> &&
                std::is_trivially_copyable_v<T> && std::is_trivially_copy_assignable_v<T>);
            static_assert(alignof(T) == 1 && sizeof(T) <= max_payload);
            static_assert(wire_layout<T>(std::make_index_sequence<scalar_count<T, 0, sizeof(T)>()>{}),
                          "use packed fixed-width numeric fields or arrays");
        }

        template <typename T>
        bytes outgoing(const T& packet) {
            check_packet<T>();
            static_assert(T::ID >= 0x100 && T::ID <= 0x1ff);
            return {reinterpret_cast<const std::uint8_t*>(&packet), sizeof(T)};
        }
    }

    // 首次调用登记该 ID，此前已解析的包会被忽略。每个 ID 只保留最新一包，读出后清除未读标记。
    template <typename T>
    bool receive(T& packet) {
        detail::check_packet<T>();
        static_assert(T::ID >= 0x200 && T::ID <= 0x2ff);
        static std::uint8_t storage[sizeof(T)];
        static constinit detail::receiver slot{storage, T::ID, sizeof(T), 0, false};
        std::size_t size{};
        return detail::read(slot, &packet, size);
    }

    // Use one capacity/type per ID. Zero-length payloads are valid.
    template <std::uint16_t Id, std::size_t N>
    bool receive_raw(std::array<std::uint8_t, N>& out, std::size_t& length) {
        static_assert(Id >= 0x200 && Id <= 0x2ff && N > 0 && N <= max_payload);
        static std::uint8_t storage[N];
        static constinit detail::receiver slot{storage, Id, N, 0, true};
        return detail::read(slot, out.data(), length);
    }
}
