#include "LidarSafety.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "StabilityLab.h"
#include "ChassisActor.h"
#include "ForkActor.h"
#include "JointSensors.h"
#include "DynamicsSensors.h"
#include "SensorLiftControl.h"
#include "SensorDrive.h"
#include "HandlingControl.h"
#include "MissionNavigation.h"
#include "CampusOperations.h"
#include "EngineUtils.h"
#include "Components/PrimitiveComponent.h"
#include "Components/StaticMeshComponent.h"
#include "InstancePhysicsRays.h"
#include "Physics/Experimental/PhysInterface_Chaos.h"
#include "Physics/PhysicsInterfaceTypes.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Serialization/Archive.h"
#include "DrawDebugHelpers.h"
#include "GameFramework/PlayerController.h"
#include "InputCoreTypes.h"

void FLidarSafetyRig::Update(AStabilityLab& Lab)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Forklift_LidarUpdate);
    const double Now=Lab.TimeS;const auto& S=Sensor.Spec;
    if(Now+1e-9>=NextScanS)
    {
        NextScanS=ScanPhaseS+(FMath::FloorToDouble((Now-ScanPhaseS+1e-9)*S.Hz)+1)/S.Hz;
        const FTransform Pose=Lab.Chassis->Body->GetComponentTransform();
        FVector Origins[2];TArray<FVector> Directions;TArray<double> Best;TArray<LidarSafety::EReturn> States;
        Directions.SetNum(S.Rays*2);Best.Init(S.MaxM*100,S.Rays*2);States.Init(LidarSafety::EReturn::NoReturn,S.Rays*2);
        for(int I=0;I<2;++I){Origins[I]=Pose.TransformPositionNoScale(S.Mount(I)*100);for(int K=0;K<S.Rays;++K){const int N=I*S.Rays+K;const double A=S.Angle(I,K);Directions[N]=Pose.TransformVectorNoScale(FVector(FMath::Cos(A),FMath::Sin(A),0));if(S.Masked(I,K))States[N]=LidarSafety::EReturn::SelfMasked;}}
        FInstancePhysicsRays InstanceRays(Lab.GetWorld());
        for(int N=0;N<Directions.Num();++N)if(States[N]!=LidarSafety::EReturn::SelfMasked)
        {double Distance;if(InstanceRays.Trace(Origins[N/S.Rays],Origins[N/S.Rays]+Directions[N]*Best[N],Distance)){Best[N]=Distance;States[N]=LidarSafety::EReturn::Valid;}}
        // One physics read lock per body per scan, rather than per ray. Include
        // welded simulation shapes; no query-profile mutation or object labels.
        TSet<const void*> VisitedPhysicsBodies;
        for(TActorIterator<AActor> It(Lab.GetWorld());It;++It)
        {
            if(!IsValid(*It)||!It->GetActorEnableCollision())continue;TInlineComponentArray<UPrimitiveComponent*> Components;It->GetComponents(Components);
            for(UPrimitiveComponent* B:Components)
            {
                if(B->IsA<UInstancedStaticMeshComponent>())continue;
                const auto Mode=B->GetCollisionEnabled();if(!B->IsRegistered()||(Mode!=ECollisionEnabled::PhysicsOnly&&Mode!=ECollisionEnabled::QueryAndPhysics)||!B->BodyInstance.IsValidBodyInstance())continue;
                FPhysicsCommand::ExecuteRead(B->BodyInstance.GetPhysicsActor(),[&](const FPhysicsActorHandle& Actor)
                {
                    if(!Actor||VisitedPhysicsBodies.Contains(Actor))return;VisitedPhysicsBodies.Add(Actor);const auto& API=Actor->GetGameThreadAPI();const FTransform BodyPose(API.R(),API.X());FVector LocalOrigins[2]={BodyPose.InverseTransformPositionNoScale(Origins[0]),BodyPose.InverseTransformPositionNoScale(Origins[1])};
                    PhysicsInterfaceTypes::FInlineShapeArray Shapes;FPhysicsInterface::GetAllShapes_AssumedLocked(Actor,Shapes);
                    struct FRayShape { const Chaos::FImplicitObject* Geometry; FBox Bounds; };
                    TArray<FRayShape,TInlineAllocator<16>> RayShapes;
                    FBox BodyBox(ForceInit);
                    bool Bounded=true;
                    for(const auto& Ref:Shapes)
                    {
                        const auto* Shape=Ref.Shape;
                        if(!Shape->GetSimEnabled()||Shape->GetIsProbe())continue;
                        const auto* Geometry=Shape->GetGeometry();
                        if(!Geometry)continue;
                        FBox Bounds(ForceInit);
                        if(Geometry->HasBoundingBox())
                        {
                            const auto LocalBounds=Geometry->BoundingBox();
                            Bounds=FBox(FVector(LocalBounds.Min()),FVector(LocalBounds.Max())).ExpandBy(.01);
                            BodyBox+=Bounds;
                        }
                        else Bounded=false;
                        RayShapes.Add({Geometry,Bounds});
                    }
                    if(RayShapes.IsEmpty())return;
                    const double MaxRangeSquared=FMath::Square(S.MaxM*100.);
                    const bool InRange[2]={
                        !Bounded||BodyBox.ComputeSquaredDistanceToPoint(LocalOrigins[0])<=MaxRangeSquared,
                        !Bounded||BodyBox.ComputeSquaredDistanceToPoint(LocalOrigins[1])<=MaxRangeSquared
                    };
                    if(!InRange[0]&&!InRange[1])return;
                    for(int N=0;N<Directions.Num();++N)
                    {
                        if(!InRange[N/S.Rays]||States[N]==LidarSafety::EReturn::SelfMasked||Best[N]<=UE_SMALL_NUMBER)continue;
                        const FVector Start=LocalOrigins[N/S.Rays],Dir=BodyPose.InverseTransformVectorNoScale(Directions[N]);
                        if(Bounded&&!FMath::LineBoxIntersection(BodyBox,Start,Start+Dir*Best[N],Dir*Best[N]))continue;
                        for(const auto& Shape:RayShapes)
                        {
                            if(Best[N]<=UE_SMALL_NUMBER)break;
                            if(Shape.Bounds.IsValid&&!FMath::LineBoxIntersection(Shape.Bounds,Start,Start+Dir*Best[N],Dir*Best[N]))continue;
                            Chaos::FReal D;Chaos::FVec3 P,Normal;int32 Face;
                            if(Shape.Geometry->Raycast(Start,Dir,Best[N],0,D,P,Normal,Face)&&D<=Best[N]){Best[N]=FMath::Max(0.,double(D));States[N]=LidarSafety::EReturn::Valid;}
                        }
                    }
                });
            }
        }
        for(int I=0;I<2;++I)
        {
            TArray<double> Ranges;TArray<LidarSafety::EReturn> Returns;for(int K=0;K<S.Rays;++K){const int N=I*S.Rays+K;Ranges.Add(Best[N]/100);Returns.Add(States[N]);if(ShowRays&&K%3==0)DrawDebugLine(Lab.GetWorld(),Origins[I],Origins[I]+Directions[N]*Best[N],States[N]==LidarSafety::EReturn::Valid?FColor::Orange:FColor::Cyan,false,.12,0,.6);}
            Sensor.Capture(I,Now,Ranges,Returns);
        }
    }
    Sensor.Deliver(Now);
    bool Critical=true;if(Lab.bSensorLiftRequested)Critical=Lab.SensorLift&&Lab.JointSensors&&Lab.DynamicsSensors&&Lab.JointSensors->Model.Usable(4,Now)&&Lab.JointSensors->Model.Usable(5,Now)&&Lab.DynamicsSensors->Model.Usable(1,Now);
    if(Lab.bSensorDriveRequested)Critical&=Lab.DriveSensors&&Lab.DriveSensors->Model.DataHealthy&&Lab.DriveSensors->Model.Calibrated;
    const bool Neutral=FMath::Abs(Lab.Throttle)<.01&&FMath::Abs(Lab.Strafe)<.01&&FMath::Abs(Lab.Steering)<.01&&FMath::Abs(Lab.Lift)<.01;
    const bool WasHold=Decision.DriveHold,WasLift=Decision.LiftHold;
    const auto* Controller=Lab.GetWorld()->GetFirstPlayerController();
    const bool Creep=!(Lab.bCampusVehicle&&Lab.Campus&&Lab.Campus->VehicleEngaged(Lab)&&!Lab.Campus->Job(Lab.VehicleId)->Held())&&!(Lab.MissionControl&&Lab.MissionControl->Model.Engaged)&&!(Lab.HandlingControl&&Lab.HandlingControl->Model.Working())&&(Lab.bCampusTestCreep||(Controller&&(!Lab.bCampusVehicle||Lab.bCampusSelected)&&(Controller->IsInputKeyDown(EKeys::LeftShift)||Controller->IsInputKeyDown(EKeys::RightShift)))||(Lab.IsPalletPerceptionTest()&&Lab.TestMode.EndsWith(TEXT("insert"))&&Now>=2&&Now<12)||(Lab.TestMode.EndsWith(TEXT("vehicle_guard_creep"))&&Now>=10&&Now<11));
    Decision.Step(Sensor,Now,Critical,Lab.SensorLift&&Lab.SensorLift->Model.Faulted,Neutral,EstopRequested,AckRequested,Creep,Lab.DriveSensors&&Lab.DriveSensors->Model.Faulted,[&](FVector2D P){return (Lab.bCampusVehicle&&Lab.Campus&&Lab.Campus->FleetPermit(Lab,P))||(Lab.HandlingControl&&Lab.HandlingControl->Model.TargetPoint(P))||(Lab.MissionControl&&Lab.MissionControl->CarriedPoint(P,Now));},Lab.bCampusVehicle&&Lab.Campus&&Lab.Campus->Job(Lab.VehicleId)&&(Lab.Campus->Job(Lab.VehicleId)->Travelling()||Lab.Campus->Job(Lab.VehicleId)->State.StartsWith(TEXT("align_"))||(Lab.HandlingControl&&Lab.HandlingControl->Model.Active&&Lab.HandlingControl->Model.Permit))?TFunction<bool(FVector2D)>([&](FVector2D P){return Lab.Campus->FleetField(Lab,P);}):Lab.MissionControl&&Lab.MissionControl->NavField(Now)?TFunction<bool(FVector2D)>([&](FVector2D P){return Lab.MissionControl->GuardPoint(P);}):TFunction<bool(FVector2D)>());EstopRequested=AckRequested=false;
    SawObstacle|=Decision.Obstacle;SawFault|=Decision.Faulted;
    if(WasHold&&!Decision.DriveHold)SawRecovered=true;
    if(WasLift&&!Decision.LiftHold&&Lab.JointSensors&&Lab.JointSensors->Model.Usable(4,Now))
    {RecoveryHeightM=Lab.JointSensors->Model.Channels[4].Last.Value;Lab.LiftTargetM=RecoveryHeightM;SawFaultRecovery=true;}
    if(!Csv||Now+1e-9<NextCsvS)return;NextCsvS=Now+.05;
    auto N=[](double V){return FString::Printf(TEXT("%.9f"),V);};auto B=[](bool V){return V?TEXT("1"):TEXT("0");};
    TArray<FString> C={N(Now),Decision.State,Decision.Reason,B(Decision.DriveHold),B(Decision.LiftHold),B(Decision.Faulted),B(Decision.Obstacle),FString::FromInt(Decision.Points),N(Decision.ClearanceM),FString::Printf(TEXT("%llu"),Sensor.Channels[0].Last.Sequence),FString::Printf(TEXT("%llu"),Sensor.Channels[1].Last.Sequence),N(Sensor.Channels[0].Last.CaptureS),N(Sensor.Channels[1].Last.CaptureS),B(Sensor.Fresh(0,Now)),B(Sensor.Fresh(1,Now)),B(Decision.AckRejected),N(Lab.SpeedMps),N(Lab.LateralMps),N(Lab.ForkHeightM)};
    FTCHARToUTF8 U(*(FString::Join(C,TEXT(","))+TEXT("\n")));Csv->Serialize((void*)U.Get(),U.Length());if(Now>=NextFlushS){Csv->Flush();NextFlushS=Now+5;}
}
