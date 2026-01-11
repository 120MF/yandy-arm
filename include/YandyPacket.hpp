#ifndef YANDYCC_YANDYPACKET_HPP
#define YANDYCC_YANDYPACKET_HPP
#include <cstdint>
#include <cstring>

#ifndef ADC_CHANNEL_COUNT
#pragma message("ADC_CHANNEL_COUNT not defined, using default value 8")
#define ADC_CHANNEL_COUNT 8
#endif

#include <RPL/Meta/PacketTraits.hpp>
#include <cstdint>

struct __attribute__((packed)) YandyPacket
{
    float channels[8]{};
};

static void serialize_adc_data(const uint16_t* adc_data,
                               const uint16_t adc_max_value, uint8_t* buffer)
{
    for (int i = 0; i < ADC_CHANNEL_COUNT; i++)
    {
        const uint16_t val = adc_data[i];
        buffer[2 * i] = static_cast<uint8_t>(val & 0xFF);
        buffer[2 * i + 1] = static_cast<uint8_t>((val >> 8) & 0xFF);
    }
    constexpr int index = 2 * ADC_CHANNEL_COUNT;
    memcpy(buffer + index, &adc_max_value, 2);
}

static YandyPacket create_from_buffer(const uint8_t* buffer)
{
    YandyPacket packet{};
    constexpr int index = 2 * ADC_CHANNEL_COUNT;

    const uint16_t max_raw = static_cast<uint16_t>(buffer[index]) |
        static_cast<uint16_t>(buffer[index + 1]) << 8;
    const auto max_value = static_cast<float>(max_raw);
    for (int i = 0; i < ADC_CHANNEL_COUNT; i++)
    {
        const uint16_t val = buffer[2 * i] | (buffer[2 * i + 1] << 8);
        packet.channels[i] = static_cast<float>(val) / max_value;
    }
    return packet;
}

template <>
struct RPL::Meta::PacketTraits<YandyPacket>
    : PacketTraitsBase<PacketTraits<YandyPacket>>
{
    static constexpr uint16_t cmd = 0x0604;
    static constexpr size_t size = sizeof(YandyPacket);
};

#endif // YANDYCC_YANDYPACKET_HPP
