#include "HandlingControl.h"
#include "LidarSafety.h"
#include "PalletPerception.h"
#include "Misc/AutomationTest.h"
namespace {Handling::FInput Healthy(){Handling::FInput I;I.Now=2;I.Dt=.02;I.Measurements=I.Healthy=I.Camera=I.Geometry=I.Vision=I.HeelValid=I.Aligned=true;I.PerceptionStamp=2;I.Height=.035;return I;}}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingLiftGate,"ForkliftSim.Handling.FullInsertionBeforeLift",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingLiftGate::RunTest(const FString&)
{
    Handling::FModel M;auto I=Healthy();I.Request=Handling::ERequest::PickGround;M.Step(I);I.Request=Handling::ERequest::None;
    for(int K=0;K<80;++K){I.Now+=I.Dt;I.PerceptionStamp=I.Now;M.Step(I);}TestTrue(TEXT("Waits at insertion"),M.State==TEXT("insert"));
    I.Depth[0]=I.Depth[1]=1.08;for(bool& P:I.Presence)P=true;
    for(int K=0;K<30;++K){I.Now+=I.Dt;I.PerceptionStamp=I.Now;M.Step(I);}TestTrue(TEXT("Depth and presence alone never authorize lifting"),M.State==TEXT("insert")&&!M.FullSeen);
    I.Full=true;for(int K=0;K<30;++K){I.Now+=I.Dt;I.PerceptionStamp=I.Now;M.Step(I);}TestTrue(TEXT("Independent fused full evidence and settle authorize lift"),M.State==TEXT("pick_lift")&&M.FullSeen);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingFaults,"ForkliftSim.Handling.LatchedFailureAndExplicitRestart",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingFaults::RunTest(const FString&)
{
    for(int Kind=0;Kind<4;++Kind)
    {
        Handling::FModel M;auto I=Healthy();M.Start(I,Handling::ERequest::PickGround);M.State=TEXT("insert");
        if(Kind==0)I.Camera=false;if(Kind==1)I.Healthy=false;if(Kind==2)I.Obstacle=true;if(Kind==3)I.Manual=true;M.Step(I);
        TestTrue(TEXT("Camera/sensor/obstacle/manual failure latches stop"),M.Faulted&&M.Brake&&M.Velocity.IsNearlyZero()&&!M.Permit);
        I=Healthy();M.Step(I);TestTrue(TEXT("Healthy data does not auto-resume job"),M.Faulted&&!M.Active);
        I.Request=Handling::ERequest::PickGround;M.Step(I);TestTrue(TEXT("Fresh explicit request can restart from beginning"),M.Active&&!M.Faulted&&M.State==TEXT("pick_height"));
    }return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingPlaceGate,"ForkliftSim.Handling.UnloadRequiresMeasuredCarrier",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingPlaceGate::RunTest(const FString&)
{
    Handling::FModel M;M.Spec.RackX=3.2;M.Spec.RackY=0;auto I=Healthy();I.Request=Handling::ERequest::PlaceHigh;M.Step(I);TestFalse(TEXT("Empty forks cannot start place"),M.Active);
    I.Height=.25;I.Load[0]=I.Load[1]=1000;I.HeelDepth[0]=I.HeelDepth[1]=1.09;for(bool& P:I.Presence)P=true;M.Step(I);TestTrue(TEXT("Measured carrier at local surveyed approach accepted"),M.Active);
    I.Request=Handling::ERequest::None;M.State=TEXT("place_lower");I.Height=M.Tier+.035;
    for(int K=0;K<30;++K){I.Now+=I.Dt;M.Step(I);}TestTrue(TEXT("Height alone never authorizes withdrawal"),M.State==TEXT("place_lower"));
    I.Load[0]=I.Load[1]=0;for(int K=0;K<25;++K){I.Now+=I.Dt;M.Step(I);}TestTrue(TEXT("Measured load release and settle authorize withdrawal"),M.State==TEXT("place_withdraw")&&M.TransferSeen);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingPermission,"ForkliftSim.Handling.TargetPermissionIsSpatialAndRevocable",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingPermission::RunTest(const FString&)
{
    Handling::FModel M;M.Last=Healthy();M.Active=M.Permit=true;M.Last.Depth[0]=M.Last.Depth[1]=0;
    TestTrue(TEXT("Only expected measured pallet rectangle permitted"),M.TargetPoint(FVector2D(2.1,0)));TestFalse(TEXT("Side obstacle not exempt"),M.TargetPoint(FVector2D(1,.8)));TestFalse(TEXT("Rear obstacle not exempt"),M.TargetPoint(FVector2D(-1,0)));
    M.Last.Geometry=false;M.Receipt=true;M.Last.HeelValid=false;TestFalse(TEXT("Receipt alone cannot exempt beyond fixed carrier"),M.TargetPoint(FVector2D(2.1,0)));M.Last.HeelValid=true;M.Last.HeelDepth[0]=M.Last.HeelDepth[1]=1.13;TestTrue(TEXT("Fresh measured insertion bounds include actual pallet edge"),M.TargetPoint(FVector2D(2.1,0)));TestFalse(TEXT("Measured carrier does not exempt unrelated forward obstacle"),M.TargetPoint(FVector2D(2.5,0)));
    M.Last.Healthy=false;TestFalse(TEXT("Sensor invalidation revokes permission"),M.TargetPoint(FVector2D(2.1,0)));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingShortGap,"ForkliftSim.Handling.TransientReadingStopsBeforeRecheck",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingShortGap::RunTest(const FString&)
{
 Handling::FModel M;auto I=Healthy();M.Start(I,Handling::ERequest::PickGround);M.State=TEXT("insert");I.Measurements=false;M.Step(I);TestTrue(TEXT("One optical missing reading holds immediately, no motion"),M.Brake&&M.Velocity.IsNearlyZero()&&M.Active&&M.Permit);I.Now+=.1;I.Measurements=true;M.Step(I);TestTrue(TEXT("Fresh recheck can continue within bounded gap"),M.Active&&!M.Faulted);I.Measurements=false;M.Step(I);I.Now+=.3;M.Step(I);TestTrue(TEXT("Persistent gap latches stop"),M.Faulted&&M.Brake);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingAnchorGate,"ForkliftSim.Handling.LockedShapeRejectsOtherBoard",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingAnchorGate::RunTest(const FString&)
{
 TestTrue(TEXT("Small measured repeat innovation accepted"),PalletPerception::ConsistentAnchor(FVector(2,.1,.13),FVector(2.005,.102,.135),0,.005));TestFalse(TEXT("Lower crossboard cannot replace opening roof"),PalletPerception::ConsistentAnchor(FVector(2,.1,.1),FVector(2,.1,.13),0,0));TestFalse(TEXT("Displaced object cannot refresh same static track"),PalletPerception::ConsistentAnchor(FVector(2,.2,.13),FVector(2,.1,.13),0,0));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingInsertionStability,"ForkliftSim.Handling.InsertionHeightAndTerminalBrake",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingInsertionStability::RunTest(const FString&)
{
    constexpr double Clearance=.020;
    TestTrue(TEXT("Tight entry accepts the in-range encoder sample"),PalletPerception::WithinOpeningHeight(-.0144,Clearance,false));
    TestFalse(TEXT("New alignment rejects the out-of-range sample"),PalletPerception::WithinOpeningHeight(-.0154,Clearance,false));
    TestTrue(TEXT("Same locked insertion tolerates a 1 mm boundary crossing"),PalletPerception::WithinOpeningHeight(-.0154,Clearance,true));
    TestFalse(TEXT("Continued insertion still requires measured physical clearance"),PalletPerception::WithinOpeningHeight(-.018,Clearance,true));

    auto Input=Healthy();
    Handling::FModel Model;
    Model.Start(Input,Handling::ERequest::PickGround);
    Model.Transition(TEXT("insert"),Input.Now);
    Input.Full=true;
    Input.Depth[0]=Input.Depth[1]=1.076;
    Model.Step(Input);
    TestTrue(TEXT("Verified full depth begins a stationary settle"),Model.Brake&&Model.Velocity.IsZero());
    for(int K=0;K<24;++K)
    {
        Input.Depth[0]=Input.Depth[1]=K%2?1.076:1.073;
        Input.Now+=Input.Dt;Input.PerceptionStamp=Input.Now;
        Model.Step(Input);
        TestTrue(TEXT("Millimetre depth noise never pulses forward during settle"),Model.Brake&&Model.Velocity.IsZero());
    }
    TestEqual(TEXT("Continuous settled full insertion authorizes lift"),Model.State,FString(TEXT("pick_lift")));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingTrackRecovery,"ForkliftSim.Handling.LockedTrackRecovery",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingTrackRecovery::RunTest(const FString&)
{
    auto Input=Healthy();
    Input.TargetLocked=true;
    Input.VisualStamp=Input.PerceptionStamp;
    Handling::FModel Model;
    Model.Start(Input,Handling::ERequest::PickGround);
    Model.Transition(TEXT("insert"),Input.Now);
    Input.Now+=.02;
    Input.Geometry=Input.Vision=false;
    Input.Velocity.X=.08;
    Model.Step(Input);
    TestTrue(TEXT("Track gap immediately brakes without using the old target"),Model.Active&&Model.Brake&&
        Model.Velocity.IsZero()&&!Model.Permit&&Model.TrackGapSince==Input.Now);

    Input.Geometry=Input.Vision=true;
    Input.Velocity=FVector::ZeroVector;
    Input.Now+=.04;
    Model.Step(Input);
    TestFalse(TEXT("Pre-loss frame cannot reauthorize the pallet"),Model.Permit);
    Input.Now+=.04;Input.PerceptionStamp=Input.VisualStamp=Input.Now;Input.TargetLocked=false;
    Model.Step(Input);
    TestFalse(TEXT("New frame without association cannot release brake"),Model.Permit);
    Input.TargetLocked=true;Input.GuardHolding=true;
    for(int K=0;K<25;++K){Input.Now+=Input.Dt;Input.PerceptionStamp=Input.VisualStamp=Input.Now;Model.Step(Input);}
    TestTrue(TEXT("Even a matched stationary pallet waits for the guard"),Model.Brake&&Model.TrackRecoveries==0);
    Input.GuardHolding=false;
    for(int K=0;K<22;++K)
    {
        Input.Now+=Input.Dt;
        Input.PerceptionStamp=Input.Now;
        Input.Vision=Input.Measurements=K<19||K==21;
        if(Input.Vision)Input.VisualStamp=Input.Now;
        Model.Step(Input);
        if(K==20)TestTrue(TEXT("No brake release on a skipped frame or invalid range"),Model.Brake&&Model.TrackRecoveries==0);
    }
    Input.Now+=Input.Dt;Input.PerceptionStamp=Input.VisualStamp=Input.Now;Model.Step(Input);
    TestTrue(TEXT("Fresh aligned match and clear guard allow bounded resume"),Model.Active&&Model.TrackRecoveries==1&&Model.Velocity.X>0);

    Input.Now+=.02;Input.Geometry=Input.Vision=false;Model.Step(Input);
    Input.Now+=2.01;Model.Step(Input);
    TestTrue(TEXT("Persistent loss requires explicit recovery"),Model.Faulted&&Model.Brake&&
        Model.Reason==TEXT("pallet_reacquire_timeout")&&!Model.Permit);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingStationWithdraw,"ForkliftSim.Handling.WithdrawalUsesStationaryPalletFootprint",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingStationWithdraw::RunTest(const FString&)
{
    Handling::FModel Model;Model.Active=Model.Permit=Model.Place=Model.TransferSeen=true;
    Model.State=TEXT("place_withdraw");Model.Spec.SurveyRack=true;Model.Spec.WheelFront=.619;
    Model.Spec.RackX=Model.Spec.RackY=0.;
    Model.Last.Healthy=true;Model.Last.Pose={-2.3434,-.0015,.0004};
    TestTrue(TEXT("The supported pallet stays permitted as the vehicle backs away"),Model.TargetPoint({2.0196,-.4269}));
    TestFalse(TEXT("A point beside the pallet still blocks travel"),Model.TargetPoint({2.0196,-.75}));
    Model.Last.Pose.X=-.50;
    TestFalse(TEXT("A point inside the wheel stopping envelope is never permitted"),Model.TargetPoint({.55,0.}));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FHandlingRackHeight,"ForkliftSim.Handling.RechecksRackHeightOnlyBeforeEntry",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FHandlingRackHeight::RunTest(const FString&)
{
    auto Input=Healthy();Input.Height=.37;Input.Z=-.022;Input.Aligned=false;
    Input.Depth[0]=Input.Depth[1]=-.55;Input.Uncertainty=.025;Input.VisualStamp=Input.Now;
    Handling::FModel Model;Model.Spec.SurveyRack=true;Model.Start(Input,Handling::ERequest::PickLow);Model.Transition(TEXT("insert"),Input.Now);
    Model.Step(Input);
    TestTrue(TEXT("Brake before changing height"),Model.Brake&&Model.Velocity.IsZero()&&Model.HeightRechecks==1&&Model.HeightTarget==Input.Height);
    Input.Now+=Input.Dt;Input.TargetLocked=true;Input.GuardHolding=true;Model.Step(Input);
    TestTrue(TEXT("Stale evidence and guard hold prevent lift motion"),Model.HeightTarget==Input.Height);
    auto StepFresh=[&](){Input.Now+=Input.Dt;Input.PerceptionStamp=Input.VisualStamp=Input.Now;Model.Step(Input);};
    Input.GuardHolding=false;StepFresh();
    TestTrue(TEXT("Fresh same-pallet evidence corrects height without translation or turning"),Model.Brake&&Model.Velocity.IsZero()&&Model.YawRate==0&&FMath::IsNearlyEqual(Model.HeightTarget,.348));
    Input.Height=.349;Input.Z=-.001;Input.Aligned=true;
    for(int K=0;K<25;++K)StepFresh();
    TestTrue(TEXT("Settled fresh measurements permit insertion after correction"),!Model.Faulted&&Model.HeightRecheckSince<0&&Model.Velocity.X>0);
    Model.Spec.BeamLeft=-.75;Model.Spec.BeamRight=2.25;Model.Last.Pose={-2.345,-.014,.005};
    Model.Last.Depth[0]=Model.Last.Depth[1]=.102;Model.Last.Z=-.015;Model.Last.Height=.360;
    Model.VerifiedRackHeightM=.358;
    TestTrue(TEXT("Verified lift height retains the narrow shelf beam permission through vision jitter"),Model.TargetPoint({1.648,-.620}));
    TestFalse(TEXT("Shelf upright stays outside permitted beam geometry"),Model.TargetPoint({1.648,-.72}));
    Model.Last.Height=.352;
    TestFalse(TEXT("Dropping below verified shelf clearance revokes beam permission"),Model.TargetPoint({1.648,-.620}));
    Input.Presence[0]=true;StepFresh();
    Input.Presence[0]=false;Input.Z=-.022;Input.Aligned=false;StepFresh();
    TestTrue(TEXT("Possible previous entry prohibits later height correction even if depth drops"),Model.Brake&&Model.HeightRechecks==1);

    auto Low=Healthy();Low.Height=.355;Low.Z=.022;Low.Aligned=false;Low.TargetLocked=true;
    Low.Depth[0]=Low.Depth[1]=-.55;Low.Uncertainty=.025;Low.VisualStamp=Low.Now;
    Handling::FModel Shelf;Shelf.Spec.SurveyRack=true;Shelf.Spec.BeamLeft=-.75;Shelf.Spec.BeamRight=2.25;
    Shelf.Start(Low,Handling::ERequest::PickLow);Shelf.Transition(TEXT("insert"),Low.Now);Shelf.Step(Low);
    Low.Z=.001;Low.Aligned=true;
    for(int K=0;K<24;++K){Low.Now+=Low.Dt;Low.PerceptionStamp=Low.VisualStamp=Low.Now;Shelf.Step(Low);}
    TestTrue(TEXT("Aligned but too low for the beam stays braked and requests enough height to reopen hydraulic hold"),
        Shelf.HeightRecheckSince>=0&&Shelf.Brake&&FMath::IsNearlyEqual(Shelf.HeightTarget,.371));
    return true;
}
