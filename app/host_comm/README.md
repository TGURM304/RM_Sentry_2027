# 上下位机通信协议

## 通用帧

| SOF | Packet ID | LEN | Payload | CRC16 |
| --- | --- | --- | --- | --- |
| `A5 5A` | 2 字节 | 2 字节 | 0–256 字节 | 2 字节 |

多字节数值使用小端序。`LEN` 是 Payload 的字节数，整帧长度为 `LEN + 8`。CRC 使用 CRC-16/CCITT-FALSE，校验范围为 `Packet ID + LEN + Payload`。

| Packet ID | 方向 |
| --- | --- |
| `0x100–0x1FF` | 下位机 → 上位机 |
| `0x200–0x2FF` | 上位机 → 下位机 |

## 如何新增包

在 [host_packets.hpp](host_packets.hpp) 现有的 `#pragma pack(push, 1)` 和 `#pragma pack(pop)` 之间添加结构体。按方向选一个未用的 ID，按传输顺序声明字段。字段可用固定宽度整数、浮点数或它们的定长数组。

```cpp
struct Temperature {
    static constexpr std::uint16_t ID = 0x120;
    float celsius{};
};
```

发送时调用 `host_uart::send(port, packet)`。对于接收方向的包，首次调用 `host_uart::receive(packet)` 会自动登记类型，后续读到新包时返回 `true`。
