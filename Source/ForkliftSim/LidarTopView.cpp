#include "LidarTopView.h"
#include "WarehouseCampus.h"
#include "StabilityLab.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"

LidarTopView::FFrame LidarTopView::Read(const LidarSafety::FSensor& Sensor, double Now)
{
    FFrame Frame;
    const auto& Spec = Sensor.Spec;
    for (int Scanner = 0; Scanner < 2; ++Scanner)
    {
        const auto& Scan = Sensor.Channels[Scanner].Last;
        Frame.Fresh[Scanner] = Sensor.Fresh(Scanner, Now) &&
            Scan.Ranges.Num() == Spec.Rays && Scan.States.Num() == Spec.Rays;
        if (!Frame.Fresh[Scanner]) continue;

        const FVector2D Mount(Spec.Mount(Scanner));
        for (int Ray = 0; Ray < Spec.Rays; ++Ray)
        {
            Frame.TooClose[Scanner] |= Scan.States[Ray] == LidarSafety::EReturn::TooClose;
            const double Range = Scan.Ranges[Ray];
            if (Scan.States[Ray] != LidarSafety::EReturn::Valid || !FMath::IsFinite(Range) ||
                Range < Spec.MinM || Range > Spec.MaxM) continue;

            const double Angle = Spec.Angle(Scanner, Ray);
            Frame.Points.Add({Mount + FVector2D(FMath::Cos(Angle), FMath::Sin(Angle)) * Range, Scanner});
        }
    }
    return Frame;
}

void AWarehouseMapHUD::DrawLidarTopView(const AStabilityLab& Lab, float MainPanelBottom)
{
    const float Scale = FMath::Min3(FMath::Clamp(Canvas->ClipX / 1280.f, .55f, 1.15f),
        Canvas->ClipX / 320.f, (Canvas->ClipY - MainPanelBottom - 22.f) / 298.f);
    if (Scale < .40f) return;

    constexpr double HalfRangeM = 8.;
    const float Side = 248 * Scale;
    const float X = 16 * Scale;
    const float Y = Canvas->ClipY - 310 * Scale;
    const FVector2D Centre(X + Side * .5, Y + 29 * Scale + Side * .5);
    const double PixelsPerMetre = Side / (2. * HalfRangeM);
    const FLinearColor Cyan(.28f, .91f, .89f), Amber(1.f, .68f, .28f),
        Grid(.16f, .24f, .29f), Text(.77f, .82f, .85f), Alert(1.f, .44f, .36f);
    auto* Font = GEngine->GetSmallFont();
    DrawRect(FLinearColor(.026f, .042f, .056f, .94f), X - 8 * Scale, Y, Side + 16 * Scale, 302 * Scale);
    DrawText(TEXT("LiDAR / ") + Lab.VehicleId + TEXT("  [M]"), FLinearColor::White, X, Y + 5 * Scale, Font, Scale);

    auto Pixel = [&](double Forward, double Right)
    {
        return Centre + LidarTopView::ScreenOffset({Forward, Right}, PixelsPerMetre);
    };
    auto Line = [&](FVector2D A, FVector2D B, FLinearColor Colour)
    {
        DrawLine(A.X, A.Y, B.X, B.Y, Colour, 1.f);
    };
    for (int Offset = -8; Offset <= 8; Offset += 2)
    {
        Line(Pixel(-8, Offset), Pixel(8, Offset), Grid);
        Line(Pixel(Offset, -8), Pixel(Offset, 8), Grid);
    }
    DrawText(TEXT("FRONT"), Text, Centre.X - 17 * Scale, Y + 32 * Scale, Font, .72f * Scale);
    DrawText(TEXT("2 m / cell"), Text, X + 4 * Scale, Y + 32 * Scale, Font, .72f * Scale);

    auto VehiclePart = [&](double Rear, double Front, double Left, double Right, FLinearColor Colour)
    {
        const auto P = Pixel(Front, Left);
        DrawRect(Colour, P.X, P.Y, (Right - Left) * PixelsPerMetre, (Front - Rear) * PixelsPerMetre);
    };
    const auto& Vehicle = Lab.Settings;
    VehiclePart(-Vehicle.BodyLengthM / 2, Vehicle.BodyLengthM / 2, -Vehicle.BodyWidthM / 2,
        Vehicle.BodyWidthM / 2, FLinearColor(.40f, .53f, .62f));
    for (double Tine : {-Lab.PayloadSettings.ForkSpacingM / 2, Lab.PayloadSettings.ForkSpacingM / 2})
    {
        VehiclePart(Vehicle.ForkFaceXM(), Vehicle.ForkFaceXM() + Vehicle.Structure.LengthM,
            Tine - Vehicle.Structure.WidthM / 2, Tine + Vehicle.Structure.WidthM / 2, Text);
    }

    LidarTopView::FFrame Frame;
    if (Lab.VehicleGuard) Frame = LidarTopView::Read(Lab.VehicleGuard->Sensor, Lab.TimeS);
    const float Dot = FMath::Max(2.f, 2.7f * Scale);
    for (const auto& Hit : Frame.Points)
    {
        if (FMath::Abs(Hit.BodyM.X) >= HalfRangeM - Dot / PixelsPerMetre ||
            FMath::Abs(Hit.BodyM.Y) >= HalfRangeM - Dot / PixelsPerMetre) continue;
        const auto P = Pixel(Hit.BodyM.X, Hit.BodyM.Y);
        DrawRect(Hit.Scanner == 0 ? Cyan : Amber, P.X - Dot / 2, P.Y - Dot / 2, Dot, Dot);
    }
    const float FooterY = Y + 280 * Scale;
    const auto Label = [&](int Scanner, const TCHAR* Name, FLinearColor Colour, float LabelX)
    {
        const TCHAR* Status = !Frame.Fresh[Scanner] ? TEXT("missing/stale") :
            Frame.TooClose[Scanner] ? TEXT("near limit") : TEXT("live");
        DrawText(FString::Printf(TEXT("%s %s"), Name, Status), Frame.Fresh[Scanner] ? Colour : Alert,
            LabelX, FooterY, Font, .79f * Scale);
    };
    Label(0, TEXT("FRONT"), Cyan, X);
    Label(1, TEXT("REAR"), Amber, X + Side * .53f);
    if (Lab.VehicleGuard && Lab.VehicleGuard->Decision.Obstacle)
    {
        DrawText(TEXT("OBSTACLE"), Alert, X + Side - 62 * Scale, Y + 5 * Scale, Font, .76f * Scale);
    }
}
