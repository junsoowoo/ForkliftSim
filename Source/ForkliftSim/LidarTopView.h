#pragma once

#include "LidarSafety.h"

namespace LidarTopView
{
    struct FPoint
    {
        FVector2D BodyM;
        int Scanner;
    };

    struct FFrame
    {
        TArray<FPoint, TInlineAllocator<540>> Points;
        bool Fresh[2] = {};
        bool TooClose[2] = {};
    };

    // Both axes use the vehicle frame at capture: X forward, Y right.
    FFrame Read(const LidarSafety::FSensor& Sensor, double Now);
    inline FVector2D ScreenOffset(FVector2D BodyM, double PixelsPerMetre)
    {
        return FVector2D(BodyM.Y, -BodyM.X) * PixelsPerMetre;
    }
}
