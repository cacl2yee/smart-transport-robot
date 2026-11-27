#pragma once

#include "Map.h"

namespace GridChassisTest
{
class ScreenInput
{
public:
    enum class Event { None, Obstacles, InvalidObstacles, Zone1, Zone2, Showcase };

    constexpr bool obstaclesReceived() const { return obstaclesReceived_; }
    constexpr ObstacleMask mask() const { return mask_; }

    constexpr Event read(uint8_t byte)
    {
        if (byte == '\r')
        {
            Event event = Event::None;
            if (frame_ == Frame::Obstacles)
            {
                event = Event::InvalidObstacles;
                if (hasDigit_ && !invalid_)
                {
                    mask_ = pendingMask_;
                    obstaclesReceived_ = true;
                    event = Event::Obstacles;
                }
            }
            frame_ = Frame::Prefix;
            prefixLength_ = 0;
            return event;
        }
        if (byte == '\n' && frame_ != Frame::Obstacles)
            return Event::None;

        switch (frame_)
        {
        case Frame::Prefix:
            readPrefix(byte);
            break;
        case Frame::Obstacles:
            if (byte >= '0' && byte <= '9')
            {
                const ObstacleMask digit = byte - '0';
                if (pendingMask_ > (MAX_OBSTACLE_MASK - digit) / 10) invalid_ = true;
                if (!invalid_) pendingMask_ = pendingMask_ * 10 + digit;
                hasDigit_ = true;
            }
            else
            {
                invalid_ = true;
            }
            break;
        case Frame::Zone:
            if (byte == 0 || byte == 0xff) break;
            frame_ = Frame::Prefix;
            prefixLength_ = 0;
            if (byte == '1' || byte == 1) return Event::Zone1;
            if (byte == '2' || byte == 2) return Event::Zone2;
            if (byte == '3' || byte == 3) return Event::Showcase;
            break;
        }
        return Event::None;
    }

private:
    enum class Frame { Prefix, Obstacles, Zone };

    constexpr void readPrefix(uint8_t byte)
    {
        // 兼容屏幕回执、触摸事件和数值版 SEL 后的填充字节。
        if (byte < 0x20 || byte > 0x7e) return;
        if (prefixLength_ != 0)
        {
            const char *prefix = obstaclePrefix_ ? "OBS:" : "SEL:";
            if (byte == prefix[prefixLength_])
            {
                if (++prefixLength_ == 4)
                {
                    frame_ = obstaclePrefix_ ? Frame::Obstacles : Frame::Zone;
                    if (obstaclePrefix_)
                    {
                        pendingMask_ = 0;
                        hasDigit_ = invalid_ = false;
                    }
                }
                return;
            }
        }
        prefixLength_ = byte == 'O' || byte == 'S' ? 1 : 0;
        obstaclePrefix_ = byte == 'O';
    }

    uint8_t prefixLength_ = 0;
    bool obstaclePrefix_ = false;
    Frame frame_ = Frame::Prefix;
    ObstacleMask pendingMask_ = 0, mask_ = 0;
    bool hasDigit_ = false, invalid_ = false, obstaclesReceived_ = false;
};
}
