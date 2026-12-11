#include "HandlingControl.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"
bool Handling::FSpec::Load(FString& Error)
{
    FString Text;TSharedPtr<FJsonObject> J;if(!FFileHelper::LoadFileToString(Text,*(FPaths::ProjectConfigDir()/TEXT("HandlingControl.json")))||!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J)||!J){Error=TEXT("Cannot read HandlingControl.json");return false;}
    struct F{const TCHAR* K;double* V;};F Fields[]={{TEXT("max_drive_mps"),&Speed},{TEXT("max_strafe_mps"),&Strafe},{TEXT("max_yaw_rad_s"),&Yaw},{TEXT("insert_depth_m"),&Depth},{TEXT("withdraw_m"),&Withdraw},{TEXT("carry_height_m"),&Carry},{TEXT("lift_clearance_m"),&Clear},{TEXT("stage_timeout_s"),&StageTimeout},{TEXT("job_timeout_s"),&JobTimeout},{TEXT("settle_dwell_s"),&Dwell},{TEXT("sensor_stale_s"),&Stale},{TEXT("max_station_approach_m"),&MaxApproach}};
    for(auto& V:Fields)if(!J->TryGetNumberField(V.K,*V.V)||!FMath::IsFinite(*V.V)||*V.V<=0){Error=TEXT("Invalid handling coefficient");return false;}
    if(J->HasField(TEXT("truck_insert_mps"))&&!J->TryGetNumberField(TEXT("truck_insert_mps"),TruckInsertSpeed))
    {Error=TEXT("Invalid truck insertion speed");return false;}
    if(J->HasField(TEXT("truck_withdraw_mps"))&&!J->TryGetNumberField(TEXT("truck_withdraw_mps"),TruckWithdrawSpeed))
    {Error=TEXT("Invalid truck withdrawal speed");return false;}
    if(!FMath::IsFinite(TruckInsertSpeed)||TruckInsertSpeed<=0.||TruckInsertSpeed>.15||
        !FMath::IsFinite(TruckWithdrawSpeed)||TruckWithdrawSpeed<=0.||TruckWithdrawSpeed>.30)
    {Error=TEXT("Truck handling speed outside supported bounds");return false;}
    if(Speed>.15||Strafe>.08||Yaw>.1||Depth<1.06||Depth>1.1||Withdraw<1.3||Withdraw>1.6||Carry>.4||Clear<.1||Clear>.2||Dwell<.3||Stale>.5||StageTimeout>60||JobTimeout>180||MaxApproach>3){Error=TEXT("Handling bounds unsupported");return false;}return true;
}
void Handling::FModel::Transition(const TCHAR* Next,double Now){State=Next;StageS=Now;StableS=0;VisionLostS=-1;}
bool Handling::FModel::Stable(bool V,double Dt){StableS=V?StableS+Dt:0;return StableS>=Spec.Dwell;}
void Handling::FModel::Stop(const TCHAR* Why){HeightTarget=Last.Height;StageS=Last.Now;FailedStage=State;Active=false;Faulted=true;Reason=Why;State=TEXT("fault_latched");Velocity=FVector2D::ZeroVector;YawRate=0;Brake=true;Permit=false;Receipt=false;}
bool Handling::FModel::Start(const FInput& I,ERequest R)
{
    Reason.Empty();
    if(!I.Healthy||I.Fault||I.Manual||I.Velocity.Size2D()>.025||FMath::Abs(I.Velocity.Z)>.025){Reason=TEXT("start_requires_healthy_stationary_neutral");return false;}
    Place=R==ERequest::PlaceLow||R==ERequest::PlaceHigh;Tier=R==ERequest::PickGround?0:(R==ERequest::PickHigh||R==ERequest::PlaceHigh?Spec.High:Spec.Low);
    if(Place)
    {
        bool Presence=true;for(bool V:I.Presence)Presence&=V;
        if(!I.HeelValid||!Presence||FMath::Min(I.HeelDepth[0],I.HeelDepth[1])-.03<1.02||FMath::Min(I.Load[0],I.Load[1])<80||I.Height<.12){Reason=TEXT("place_requires_measured_carried_full_depth");return false;}
        const double DX=Spec.RackX-Spec.ForkCenter-I.Pose.X;
        if(DX<-.1||DX>Spec.MaxApproach||FMath::Abs(I.Pose.Y-Spec.RackY)>.25||FMath::Abs(I.Pose.Yaw)>.12){Reason=TEXT("outside_surveyed_station_approach");return false;}
    }
    else if(I.Load[0]>80||I.Load[1]>80){Reason=TEXT("pickup_requires_empty_forks");return false;}
    Faulted=false;FailedStage.Empty();Active=true;FullSeen=false;TransferSeen=false;StartS=I.Now;StartPose=I.Pose;HeightTarget=I.Height;ReferenceLoad=I.Load[0]+I.Load[1];Receipt=Place;
    TrackGapSince=-1;GroundVelocityGapSince=-1;TrackRecoveries=0;AlignmentSince=-1;
    HeightRecheckSince=-1;VerifiedRackHeightM=-1;HeightRechecks=0;MayHaveEntered=false;
    Transition(Place?TEXT("place_raise"):TEXT("pick_height"),I.Now);return true;
}
void Handling::FModel::Step(const FInput& I)
{
    Last=I;Velocity=FVector2D::ZeroVector;YawRate=0;Brake=true;Permit=false;
    if(I.Cancel||I.Request==ERequest::Cancel){if(Working())Stop(TEXT("operator_cancel"));return;}
    if(I.Request!=ERequest::None&&!Active){Start(I,I.Request);return;}
    if(!Active)return;
    if(!I.Healthy||I.Fault){HeightTarget=I.Height;Stop(TEXT("required_sensor_or_controller_fault"));return;}
    if(I.Manual){HeightTarget=I.Height;Stop(TEXT("manual_takeover_requires_new_request"));return;}
    if(I.Now-StartS>Spec.JobTimeout||I.Now-StageS>Spec.StageTimeout){Stop(TEXT("stage_or_job_timeout"));return;}
    if(State!=TEXT("pick_lift")&&State!=TEXT("place_lower")&&((I.Load[0]>80&&I.Load[1]<20)||(I.Load[1]>80&&I.Load[0]<20))){Stop(TEXT("uneven_load"));return;}
    const bool Still=I.Velocity.Size2D()<.025&&FMath::Abs(I.Velocity.Z)<.025;
    auto HeightAt=[&](double H){HeightTarget=H;return FMath::Abs(I.Height-H)<.012;};
    auto Move=[&](double X,double Y,double Yaw,double Cap)
    {
        const double C=FMath::Cos(I.Pose.Yaw),S=FMath::Sin(I.Pose.Yaw),DX=X-I.Pose.X,DY=Y-I.Pose.Y;
        Velocity=FVector2D(FMath::Clamp(.7*(C*DX+S*DY),-Cap,Cap),FMath::Clamp(.7*(-S*DX+C*DY),-Spec.Strafe,Spec.Strafe));YawRate=FMath::Clamp(1.2*FMath::UnwindRadians(Yaw-I.Pose.Yaw),-Spec.Yaw,Spec.Yaw);
        const bool Near=FVector2D(DX,DY).Size()<.018&&FMath::Abs(FMath::UnwindRadians(Yaw-I.Pose.Yaw))<.018;
        if(Near){Velocity=FVector2D::ZeroVector;YawRate=0;Brake=true;}else Brake=false;
        return Stable(Near&&Still,I.Dt);
    };
    const bool TerminalTrack=State==TEXT("insert")&&I.TerminalEvidence&&I.TargetLocked&&!I.GuardHolding;
    const bool VisualAlignment=State==TEXT("align")&&I.Vision&&I.FrameWithinSensorWindow;
    const bool PickupGeometry=I.Camera&&I.Geometry&&I.PerceptionStamp>=0&&
        (I.Now-I.PerceptionStamp<=Spec.Stale||TerminalTrack||VisualAlignment);
    if(State==TEXT("pick_height"))
    {if(Stable(HeightAt(Tier+.035)&&Still,I.Dt))Transition(TEXT("acquire"),I.Now);}
    else if(State==TEXT("acquire"))
    {if(Stable(PickupGeometry&&I.Vision&&Still,I.Dt))Transition(TEXT("align"),I.Now);}
    else if(State==TEXT("align")||State==TEXT("insert"))
    {
        if(!PickupGeometry&&I.Camera&&I.Geometry&&I.FrameWithinSensorWindow&&TrackGapSince<0&&HeightRecheckSince<0)
        {
            // A delayed frame calls for a hold. Keep the existing lost-target
            // recovery when geometry is gone or the sensor expires.
            HeightTarget=I.Height;
            StableS=0;
            Reason=TEXT("waiting_for_depth_frame");
            Permit=I.Measurements&&I.Aligned&&(I.TargetLocked||I.Vision);
            if(I.Obstacle)Stop(TEXT("non_target_obstacle"));
            return;
        }
        if(HeightRecheckSince>=0&&!PickupGeometry)
        {
            // Stay braked at the measured height while the next depth frame is acquired.
            HeightTarget=I.Height;StableS=0;
            if(!I.Camera||I.Now-HeightRecheckSince>4.)Stop(TEXT("preinsert_height_evidence_lost"));
            return;
        }
        if(!I.Camera||(!PickupGeometry&&(State!=TEXT("insert")||!I.TargetLocked)))
        {Stop(TEXT("pallet_track_or_camera_lost"));return;}
        if(!PickupGeometry&&TrackGapSince<0)
        {
            TrackGapSince=I.Now;
            HeightTarget=I.Height;
            StableS=0;
        }
        if(TrackGapSince>=0)
        {
            Reason=TEXT("pallet_reacquire_hold");
            if(I.Now-TrackGapSince>2.){Stop(TEXT("pallet_reacquire_timeout"));return;}
            // The rig accepts visual detections only if they match the locked pallet.
            // Tracking/presence alone cannot release a brake after a loss.
            Permit=PickupGeometry&&I.TargetLocked&&I.VisualStamp>TrackGapSince&&I.Now-I.VisualStamp<=Spec.Stale&&
                I.Aligned&&FMath::Abs(I.Y)<.045&&FMath::Abs(I.Yaw)<.04&&
                FMath::Max(I.Depth[0],I.Depth[1])<=1.15;
            if(Permit&&I.Obstacle){Stop(TEXT("non_target_obstacle"));return;}
            if(Stable(Permit&&Still&&!I.GuardHolding,I.Dt)&&I.Vision&&I.Measurements)
            {
                TrackGapSince=-1;++TrackRecoveries;StableS=0;VisionLostS=-1;AlignmentSince=-1;Reason.Empty();
            }
            return;
        }
        Permit=true;
        if(!I.Measurements)
        {
            if(HeightRecheckSince>=0)HeightTarget=I.Height;
            StableS=0;Reason=TEXT("transient_measurement_gap_hold");if(VisionLostS<0)VisionLostS=I.Now;
            if(I.Now-VisionLostS>.25)Stop(TEXT("insertion_measurement_gap"));return;
        }
        VisionLostS=-1;Reason.Empty();
        if(FMath::Max(I.Depth[0],I.Depth[1])>1.15){Stop(TEXT("insertion_depth_limit"));return;}
        Permit=true;
        const double Depth=FMath::Min(I.Depth[0],I.Depth[1]);
        if(State==TEXT("align"))
        {
            HeightTarget=FMath::Clamp(I.Height+I.Z,0.,2.1);
            if(Depth>.08&&(FMath::Abs(I.Y)>.04||FMath::Abs(I.Yaw)>.04)){Stop(TEXT("alignment_requires_withdrawal"));return;}
            Velocity.Y=FMath::Clamp(I.Y*.8,-Spec.Strafe,Spec.Strafe);YawRate=FMath::Clamp(I.Yaw*.8,-Spec.Yaw,Spec.Yaw);Brake=false;
            const bool Ready=FMath::Abs(I.Y)<.018&&FMath::Abs(I.Yaw)<.018&&FMath::Abs(I.Z)<.008;
            if(Ready){Velocity=FVector2D::ZeroVector;YawRate=0;Brake=true;}
            if(Stable(Ready&&Still,I.Dt))Transition(TEXT("insert"),I.Now);
        }
        else
        {
            const bool Presence=I.Presence[0]||I.Presence[1]||I.Presence[2]||I.Presence[3];
            const double LeadingDepth=FMath::Max(I.Depth[0],I.Depth[1])+I.Uncertainty;
            MayHaveEntered|=Presence||LeadingDepth>=0.;
            const bool Outside=Spec.SurveyRack&&Tier>0&&!MayHaveEntered&&LeadingDepth<-.12&&
                I.Uncertainty>=0&&I.Uncertainty<=.08&&FMath::Abs(I.Load[0])<40&&FMath::Abs(I.Load[1])<40&&
                FMath::Abs(I.Y)<.025&&FMath::Abs(I.Yaw)<.025&&FMath::Abs(I.Z)<=.045;
            const bool NewVision=I.VisualStamp>=0&&I.Now-I.VisualStamp<=Spec.Stale;
            if(HeightRecheckSince<0&&HeightRechecks<2&&Outside&&I.Vision&&NewVision&&!I.Aligned&&FMath::Abs(I.Z)>.012)
            {
                HeightRecheckSince=I.Now;
                HeightRecheckStartM=I.Height;
                VerifiedRackHeightM=-1;
                ++HeightRechecks;
                StableS=0;
            }
            if(HeightRecheckSince>=0)
            {
                Reason=TEXT("preinsert_height_recheck");
                HeightTarget=I.Height;
                if(I.Obstacle||!Outside||I.Now-HeightRecheckSince>4.){Stop(TEXT("preinsert_height_recheck_failed"));return;}
                const bool Verified=Still&&!I.GuardHolding&&I.TargetLocked&&NewVision&&I.VisualStamp>HeightRecheckSince;
                const bool LowShelf=Spec.BeamRight>Spec.BeamLeft&&FMath::IsNearlyEqual(Tier,Spec.Low,.005);
                const bool AboveShelf=!LowShelf||I.Height>=Spec.Low+.008;
                if(Verified)
                {
                    // Reopen the hydraulic hold only while still outside the
                    // opening. Keep a small buffer to the shelf beam clearance.
                    const double Requested=AboveShelf?I.Height+I.Z:FMath::Max(I.Height+I.Z,Spec.Low+.021);
                    HeightTarget=FMath::Clamp(Requested,FMath::Max(0.,HeightRecheckStartM-.045),FMath::Min(2.1,HeightRecheckStartM+.045));
                }
                if(Stable(Verified&&AboveShelf&&I.Aligned&&FMath::Abs(I.Z)<.009,I.Dt)&&I.Vision)
                {
                    VerifiedRackHeightM=I.Height;
                    HeightRecheckSince=-1;AlignmentSince=-1;StableS=0;Reason.Empty();
                }
                return;
            }
            if(!I.Aligned||FMath::Abs(I.Y)>.045||FMath::Abs(I.Yaw)>.04){StableS=0;Reason=TEXT("alignment_recheck_hold");if(AlignmentSince<0)AlignmentSince=I.Now;if(I.Now-AlignmentSince>1)Stop(TEXT("insertion_alignment_lost"));return;}
            AlignmentSince=-1;Reason.Empty();
            // No yaw/side correction inside occupied channels.
            const bool Settling=I.Full&&FullSeen&&Depth>=Spec.Depth-.006;
            const double Speed=Spec.TruckPickup?Spec.TruckInsertSpeed:Spec.Speed;
            Velocity.X=FMath::Clamp((Spec.Depth-Depth)*.8,0.,Speed);Brake=Depth>=Spec.Depth||Settling;
            if(Brake)Velocity.X=0;
            if(!I.Full)StableS=0;
            if(I.Full){FullSeen=true;if(Stable(Still&&Depth>=Spec.Depth-.006,I.Dt)){InsertionHeight=I.Height;HeightTarget=Tier+Spec.Clear;Transition(TEXT("pick_lift"),I.Now);}}
        }
    }
    else if(State==TEXT("pick_lift"))
    {
        Permit=true;HeightTarget=Tier+Spec.Clear;
        if(!FullSeen){Stop(TEXT("lift_without_full_insertion"));return;}
        if(Stable(HeightAt(HeightTarget)&&I.Load[0]>80&&I.Load[1]>80&&Still,I.Dt))
        {ReferenceLoad=I.Load[0]+I.Load[1];Receipt=TransferSeen=true;WithdrawPose=I.Pose;Transition(TEXT("pick_withdraw"),I.Now);}
    }
    else if(State==TEXT("pick_withdraw")||State==TEXT("place_withdraw"))
    {
        Permit=true;const bool Pick=State==TEXT("pick_withdraw");
        if(Pick&&(I.Load[0]+I.Load[1]<ReferenceLoad*.55)){Stop(TEXT("carried_load_lost"));return;}
        if(!Pick&&I.Load[0]+I.Load[1]>(Spec.SurveyRack?100.:FMath::Max(100.,ReferenceLoad*.15))){Stop(TEXT("load_recontact_during_withdrawal"));return;}
        if(I.WaitForGroundVelocity)
        {
            if(GroundVelocityGapSince<0)GroundVelocityGapSince=I.Now;
            StableS=0;
            Reason=TEXT("waiting_for_ground_velocity");
            if(I.Obstacle||I.Now-GroundVelocityGapSince>.55)Stop(I.Obstacle?TEXT("non_target_obstacle"):TEXT("ground_velocity_reacquire_timeout"));
            return;
        }
        if(GroundVelocityGapSince>=0)
        {
            GroundVelocityGapSince=-1;
            Reason.Empty();
        }
        const bool LoadedTruckWithdrawal=Pick&&Spec.TruckPickup&&Receipt&&I.HeelValid&&
            FMath::Min(I.HeelDepth[0],I.HeelDepth[1])>.99&&FMath::Abs(I.HeelDepth[0]-I.HeelDepth[1])<.08&&
            FMath::Min(I.Load[0],I.Load[1])>80.&&I.Height>=Tier+.07;
        const double Speed=LoadedTruckWithdrawal?Spec.TruckWithdrawSpeed:Spec.Speed;
        if(Move(WithdrawPose.X-Spec.Withdraw*FMath::Cos(WithdrawPose.Yaw),WithdrawPose.Y-Spec.Withdraw*FMath::Sin(WithdrawPose.Yaw),WithdrawPose.Yaw,Speed))Transition(TEXT("lower_to_carry"),I.Now);
    }
    else if(State==TEXT("lower_to_carry"))
    {if(Receipt&&I.Load[0]+I.Load[1]<ReferenceLoad*.55){Stop(TEXT("carried_load_lost"));return;}if(Stable(HeightAt(Spec.SurveyRack&&Place?0:Spec.Carry)&&Still,I.Dt)){Active=false;Transition(TEXT("complete"),I.Now);}}
    else if(State==TEXT("place_raise"))
    {
        if(I.Load[0]+I.Load[1]<ReferenceLoad*.55){Stop(TEXT("carried_load_lost"));return;}
        if(Stable(HeightAt(Tier+Spec.Clear)&&Still,I.Dt))Transition(TEXT("place_approach"),I.Now);
    }
    else if(State==TEXT("place_approach"))
    {
        HeightTarget=Tier+Spec.Clear;Permit=true;
        if(I.Load[0]+I.Load[1]<ReferenceLoad*.55){Stop(TEXT("carried_load_lost"));return;}
        if(Move(Spec.RackX-Spec.ForkCenter,Spec.RackY,0,Spec.Speed))Transition(TEXT("place_lower"),I.Now);
    }
    else if(State==TEXT("place_lower"))
    {
        Permit=true;HeightTarget=Tier+(Spec.SurveyRack?Spec.UnloadOffset:.035);
        const bool Unloaded=I.Load[0]+I.Load[1]<(Spec.SurveyRack?50.:FMath::Max(50.,ReferenceLoad*.03));
        if(Stable(HeightAt(HeightTarget)&&Unloaded&&Still,I.Dt)){Receipt=false;TransferSeen=true;WithdrawPose=I.Pose;Transition(TEXT("place_withdraw"),I.Now);}
    }
    if(I.Obstacle&&State!=TEXT("pick_height")&&State!=TEXT("acquire")&&State!=TEXT("place_raise")){HeightTarget=I.Height;Stop(TEXT("non_target_obstacle"));}
}
bool Handling::FModel::TargetPoint(FVector2D P) const
{
    if(!Active||!Permit||!Last.Healthy||Last.Fault)return false;
    // Spatial association only, never actor tags. Points outside the target
    // pallet envelope / surveyed rack posts remain protected. Not safety-rated.
    if(!Place&&Last.Geometry&&Last.Camera)
    {
        const double X=Spec.ForkCenter+1.1-Spec.PalletHalfWidth-FMath::Min(Last.Depth[0],Last.Depth[1]);
        if(P.X>=X-.12&&P.X<=X+(Spec.SurveyRack?Spec.PalletLength+.12:1.34)&&FMath::Abs(P.Y-Last.Y)<.62)return true;
    }
    const bool Withdrawing=State==TEXT("place_withdraw");
    const double C=FMath::Cos(Last.Pose.Yaw),S=FMath::Sin(Last.Pose.Yaw);
    const FVector2D StationPoint(Last.Pose.X+C*P.X-S*P.Y,Last.Pose.Y+S*P.X+C*P.Y);
    if(Withdrawing&&Spec.SurveyRack&&TransferSeen&&P.X>Spec.WheelFront+.04&&
        FMath::Abs(StationPoint.X-Spec.RackX)<Spec.PalletLength*.5+.08&&
        FMath::Abs(StationPoint.Y-Spec.RackY)<Spec.PalletHalfWidth+.07)return true;
    if(Receipt||(State==TEXT("pick_lift")&&FullSeen)||(Withdrawing&&!Spec.SurveyRack))
    {
        if(State!=TEXT("place_withdraw")&&Last.HeelValid&&FMath::Min(Last.HeelDepth[0],Last.HeelDepth[1])>.99&&FMath::Abs(Last.HeelDepth[0]-Last.HeelDepth[1])<.08)
        {
            const double Front=Spec.ForkCenter+.6-(Last.HeelDepth[0]+Last.HeelDepth[1])*.5;
            if(P.X>=Front-.12&&P.X<=Front+Spec.PalletLength+.12&&FMath::Abs(P.Y)<.62)return true;
        }
        if(P.X>=Spec.ForkCenter-.64&&P.X<=Spec.ForkCenter+.64&&FMath::Abs(P.Y)<.62)return true;
    }
    // The lower shelf top is at Spec.Low. After a measured height recheck,
    // permit its surveyed beam only with a positive measured lift margin and
    // a still-aligned, locked opening. Wheel and upright exclusions below apply.
    const bool RecheckedOpening=State==TEXT("insert")&&Last.TargetLocked&&Last.Camera&&Last.Geometry&&Last.Aligned&&
        VerifiedRackHeightM>=0&&FMath::Abs(Last.Height-VerifiedRackHeightM)<=.006;
    const bool VerifiedLift=State==TEXT("pick_lift")&&FullSeen&&Last.Velocity.Size2D()<.025&&FMath::Abs(Last.Velocity.Z)<.025;
    const bool CheckedLowShelf=!Place&&HeightRechecks>0&&HeightRecheckSince<0&&FMath::IsNearlyEqual(Tier,Spec.Low,.005)&&
        Last.Height>=Spec.Low+.006&&(RecheckedOpening||VerifiedLift);
    if(Spec.SurveyRack&&Spec.BeamRight>Spec.BeamLeft&&(Last.Height>.36||CheckedLowShelf)&&P.X>Spec.WheelFront+.04)
    {
        // Reserve each 120 mm upright plus 25 mm range/pose allowance.
        // A surveyed low shelf cross-beam is below the raised blades and main
        // deck. Keep wheel stopping clearance and NEVER include the uprights.
        // Include the complete unresolved 50 mm minimum-range segment around
        // the surveyed 65 mm beam, plus the measured pose/range tolerance.
        if((FMath::Abs(StationPoint.X-Spec.BeamX)<.11||FMath::Abs(StationPoint.X-(Spec.BeamX+1.4))<.11)&&StationPoint.Y>Spec.BeamLeft+.085&&StationPoint.Y<Spec.BeamRight-.085)return true;
    }
    if(!Spec.SurveyRack&&(Place||Tier>0))
    {
        for(double DX:{-Spec.RackDepth*.5,Spec.RackDepth*.5})for(double DY:{-Spec.RackWidth*.5-.05,Spec.RackWidth*.5+.05})
            if(FMath::Abs(StationPoint.X-Spec.RackX-DX)<.12&&FMath::Abs(StationPoint.Y-Spec.RackY-DY)<.12)return true;
    }
    return false;
}
