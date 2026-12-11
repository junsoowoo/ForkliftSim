#include "CampusOperations.h"
#include "StabilityLab.h"
#include "ChassisActor.h"
#include "WheelActor.h"
#include "LidarSafety.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
void ACampusOperations::OperationsValidation(float Dt)
{
 if(TestStage==99||!Active())return;auto* V=Active();
 const bool StagingExitOnly=TestCase==TEXT("ops_inbound_staging_exit");
 const bool InnerStockFixture=TestCase==TEXT("ops_inbound_inner_stock");
 auto Finish=[&](bool Pass,const FString& Why){
 double MaxWorldStep=0,MaxPhysicsStep=0,MaxClockGap=0;
 for(const AStabilityLab* Vehicle:Vehicles)
 {
  const auto& State=Vehicle->ValidationState;
  MaxWorldStep=FMath::Max(MaxWorldStep,State.MaxGameStepS);
  MaxPhysicsStep=FMath::Max(MaxPhysicsStep,State.MaxInnerStepS);
  MaxClockGap=FMath::Max(MaxClockGap,FMath::Abs(Vehicle->TimeS-State.PhysicsSampleS));
 }
 SaveTasks();auto J=TasksTelemetry();J->SetBoolField(TEXT("pass"),Pass);J->SetStringField(TEXT("case"),TestCase);J->SetStringField(TEXT("reason"),Why);J->SetNumberField(TEXT("observed_game_fps"),V->GameFPS());J->SetNumberField(TEXT("sim_wall_ratio"),V->ProgressRatio());
 J->SetNumberField(TEXT("max_world_step_s"),MaxWorldStep);J->SetNumberField(TEXT("max_inner_physics_step_s"),MaxPhysicsStep);J->SetNumberField(TEXT("final_physics_clock_gap_s"),MaxClockGap);
 if(StagingExitOnly||InnerStockFixture){J->SetNumberField(TEXT("peak_loaded_transit_mps"),TestPeakLoadedMps);J->SetNumberField(TEXT("loaded_time_at_or_above_5_kph_s"),TestLoadedCruiseS);}
 J->SetStringField(TEXT("scope"),TEXT("Native physical rigs, actual sensor velocity, integrated motor/pump energy. Initialization-only routing and near-threshold SOC fixtures; no position or task-completion teleport."));FString T;FJsonSerializer::Serialize(J,TJsonWriterFactory<>::Create(&T));const FString Folder=FPaths::ProjectSavedDir()/TEXT("Validation/Operations");IFileManager::Get().MakeDirectory(*Folder,true);FFileHelper::SaveStringToFile(T,*(Folder/(TestCase+TEXT(".json"))),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);UE_LOG(LogTemp,Display,TEXT("OPERATIONS %s case=%s reason=%s"),Pass?TEXT("PASS"):TEXT("FAIL"),*TestCase,*Why);TestStage=99;FGenericPlatformMisc::RequestExitWithStatus(false,Pass?0:1);};
 const bool ParkingOnly=TestCase==TEXT("ops_inbound_parking");
 auto MeasureLoadedCruise=[&]()
 {
  bool AtCruise=false;
  for(const AStabilityLab* Vehicle:Vehicles)
  {
   const auto* J=Job(Vehicle->VehicleId);if(!J||!J->Carrying||!J->PickupReceipt||!J->Travelling())continue;
   const double ActualMps=FVector2D(Vehicle->SpeedMps,Vehicle->LateralMps).Size();
   TestPeakLoadedMps=FMath::Max(TestPeakLoadedMps,ActualMps);
   AtCruise|=ActualMps>=5./3.6;
  }
  if(AtCruise)TestLoadedCruiseS+=Dt;
 };
 if(TestCase==TEXT("ops_inbound_flow")||TestCase==TEXT("ops_inbound_dock_parallel")||ParkingOnly||InnerStockFixture)
 {
  if(Age<5&&TaskBoard.Tasks.Num()){Finish(false,TEXT("dispatch before truck arrival"));return;}
  if(Age<5&&!InnerStockFixture)for(int I=0;I<DockLanes.Num();++I)
  {
   const auto* Vehicle=Vehicles[I].Get();
   if(FVector2D(Vehicle->Chassis->GetActorLocation()/100.-ParkingStartM[I]).Size()>.12||VehicleEngaged(*Vehicle))
   {Finish(false,TEXT("AGV moved or did not spawn in its parking bay before truck arrival"));return;}
  }
  if(InboundPhase==5)for(const auto& P:Jobs)if(P.Value.Kind==TEXT("dock_position")&&P.Value.Held())
  {Finish(false,P.Key+TEXT(": parking transfer ")+P.Value.Reason);return;}
  for(const auto& T:TaskBoard.Tasks)if(T.RecoveryRequired){Finish(false,T.Load+TEXT(": ")+T.Phase+TEXT(" ")+T.Reason);return;}
  if(ParkingOnly||InnerStockFixture)
  {
   if(InnerStockFixture)MeasureLoadedCruise();
   const bool Delivered=InnerStockFixture&&InboundManifest.ContainsByPredicate([&](const FInboundPallet& P)
   {return P.Wave==0&&Inventory.Loads[P.Load].Slot==P.Stage;});
   if(PeakDockWithdraw==DockLanes.Num()&&(!InnerStockFixture||(Delivered&&TestLoadedCruiseS>=1.)))
   {Finish(true,InnerStockFixture?TEXT("three parallel withdrawals with the inner row present, loaded travel at or above 5 km/h and physical floor placement"):TEXT("all vehicles spawn in parking, drive to the dock after arrival and withdraw truck pallets concurrently"));return;}
   if(Age>(InnerStockFixture?210:330)||InboundPhase==4)Finish(false,TEXT("first unloading wave did not reach the required withdrawal, travel and placement: ")+Notice);
   return;
  }
  if(TestCase==TEXT("ops_inbound_dock_parallel"))
  {
   if(InboundPhase==2)
   {
    bool AllStaged=true;
    for(const auto& P:InboundManifest)AllStaged&=Inventory.Loads[P.Load].Slot==P.Stage;
    const bool Parallel=PeakDockWithdraw==DockLanes.Num();
    Finish(AllStaged&&Parallel,AllStaged&&Parallel?TEXT("all pallets staged and three vehicles measured withdrawing from the truck together"):TEXT("staging or concurrent withdrawal evidence missing"));return;
   }
   if(Age>1300||InboundPhase==4)Finish(false,InboundState()+TEXT(": ")+Notice);
   return;
  }
  if(InboundPhase==3){Finish(TaskBoard.Tasks.Num()==2*InboundManifest.Num(),TEXT("physical truck unloads, staging barrier and the three indoor storage tiers"));return;}
  if(Age>4800||InboundPhase==4)Finish(false,InboundState()+TEXT(": ")+Notice);
  return;
 }
 if(TestCase==TEXT("ops_inbound_racks")||StagingExitOnly)
 {
  if(InboundPhase==0&&Age>3)
  {
   bool Ready=true;
   for(const auto& P:InboundManifest)Ready&=Inventory.Loads[P.Load].Slot==P.Stage;
   if(Ready)QueueInboundStorage();
  }
  for(const auto& T:TaskBoard.Tasks)if(T.RecoveryRequired){Finish(false,T.Load+TEXT(": ")+T.Phase+TEXT(" ")+T.Reason);return;}
  if(StagingExitOnly)
  {
   MeasureLoadedCruise();
   for(AStabilityLab* Vehicle:Vehicles)
   {
    const auto* J=Job(Vehicle->VehicleId);if(!J||!J->Carrying||!J->PickupReceipt||!J->Travelling())continue;
    const auto& Drive=Vehicle->DriveSensors->Model;
    if(TestLoadedCruiseS>=1.&&Drive.Localized&&Vehicle->TimeS-Drive.LastMatchS<1.5&&Drive.MapPose(Vehicle->TimeS).X>StagingExit.X+.35)
    {Finish(true,TEXT("physical pallet exits staging and travels at or above 5 km/h for at least one second"));return;}
   }
   if(Age>210||InboundPhase==4)Finish(false,TEXT("staging aisle exit timeout: ")+Notice);
   return;
  }
  if(InboundPhase==3){Finish(TaskBoard.Tasks.Num()==InboundManifest.Num(),TEXT("measured staging pickup and placement at the three receiving tiers"));return;}
  if(Age>4200||InboundPhase==4)Finish(false,InboundState()+TEXT(": ")+Notice);
  return;
 }
 const bool PickupOnly=TestCase==TEXT("ops_pickup_continuity");
 if(PickupOnly||TestCase==TEXT("ops_outdoor_dispatch"))
 {
  if(TestStage==0&&Age>3){QueueAll();TestStage=1;}
  int Assigned=0,Moved=0,Picked=0,Deposited=0;
  for(const auto& T:TaskBoard.Tasks)
  {
   Assigned+=T.Assigned>=0;Moved+=T.Distance>1;const auto* J=Job(T.Vehicle);
   Picked+=J&&J->PickupReceipt;Deposited+=J&&J->DropoffReceipt;
   if(J&&J->Held()){Finish(false,T.Vehicle+TEXT(": ")+J->Reason);return;}
  }
  if(PeakMoving==3&&Moved==3&&Picked==3&&(PickupOnly||Deposited==3))
  {
   Finish(true,PickupOnly?TEXT("three default outdoor pickups obtained physical insertion and load-transfer receipts"):TEXT("three default vehicles move concurrently and all three transfer their outdoor pickup to indoor shelving"));return;
  }
  if(Age>(PickupOnly?120:360))Finish(false,FString::Printf(TEXT("outdoor dispatch timeout: assigned=%d moved=%d picked=%d deposited=%d peak=%d"),Assigned,Moved,Picked,Deposited,PeakMoving));
  return;
 }
 if(TestStage==0&&Age>3)
 {
  StartPosition=V->Chassis->GetActorLocation();TArray<WarehouseTasks::FRequest> R;int Count=TestCase==TEXT("ops_six")?6:TestCase==TEXT("ops_cross")?2:TestCase.StartsWith(TEXT("ops_parallel"))?3:1;
  for(int I=0;I<Count;++I){WarehouseTasks::FRequest Q;Q.Load=LoadOrder[I];Q.PreferredVehicle=Vehicles[I]->VehicleId;if(TestCase.StartsWith(TEXT("ops_parallel")))Q.Destination=FString::Printf(TEXT("S01-B%d-S-L1-2"),I+1);R.Add(Q);}TArray<FString> Ids;FString Why;if(!AddTasks(R,Ids,Why)){Finish(false,Why);return;}TestStage=1;StageStarted=Age;
 }
 if(TestCase.StartsWith(TEXT("ops_parallel")))
 {
  for(const auto& P:Jobs)if(P.Value.Held()){Finish(false,P.Value.Reason);return;}
  if(Age>16){const bool Sections=TestCase.EndsWith(TEXT("sections"));int Moved=0;for(const auto& T:TaskBoard.Tasks)Moved+=T.Distance>1;Finish(Sections?(PeakMoving>=3&&Moved==3):(PeakMoving==1&&Moved==1),TEXT("identical three-job physical fixture: compare concurrent measured motion under whole-job versus section-window reservation"));return;}
 }
 else if(TestCase==TEXT("ops_cross"))
 {
  for(const auto& T:TaskBoard.Tasks){if(T.State==TEXT("failed")||T.State==TEXT("paused")){Finish(false,T.Reason);return;}SawPeer|=T.TrafficWait>.5;}
  if(TaskBoard.Tasks.Num()==2&&TaskBoard.Tasks[0].Distance>11&&TaskBoard.Tasks[1].Distance>.3&&PeakMoving>=2){Finish(SawPeer,TEXT("crossing waits while occupied, then second real vehicle proceeds after first clears tail while first job remains active"));return;}
 }
 else if(TestCase==TEXT("ops_six"))
 {
  if(Age>16){bool Good=Vehicles.Num()==6&&Batteries.Num()==6;int Wheels=0,Assigned=0;double Energy=0,Distance=0;for(const AStabilityLab* B:Vehicles){const auto& D=B->DriveSensors->Model;Good&=D.Ready&&D.Localized&&B->TimeS-D.LastMatchS<1.5;Wheels+=B->Wheels.Num();Energy+=Batteries[B->VehicleId].ConsumedWh;}for(const auto& T:TaskBoard.Tasks){Assigned+=T.Assigned>=0;Distance+=T.Distance;}Finish(Good&&Wheels==24&&Assigned==6&&Energy>0&&Distance>.15,TEXT("six independent physical/sensor rigs, 24 driven wheels, six actual assignments and observed motion/energy; not six-vehicle long-run throughput"));return;}
 }
 else if(TestCase.StartsWith(TEXT("ops_charge")))
 {
  auto& B=Batteries[V->VehicleId];auto* J=Job(V->VehicleId);
  if(TestCase==TEXT("ops_charge_interlock"))
  {
   if(TestStage==1&&J&&J->State==TEXT("charging")&&B.ChargeSeconds>.2){V->VehicleGuard->Sensor.ManualOutage=true;TestStage=2;StageStarted=Age;TestDepth=B.ChargedWh;}
   if(TestStage==2&&Age-StageStarted>1){Finish(J&&J->Held()&&!B.Charging&&B.ChargedWh-TestDepth<.3&&TaskBoard.Tasks[0].Pending()&&FMath::Abs(V->SpeedMps)<.03,TEXT("real sensor outage opens virtual charging contactor, holds charger/vehicle and prevents pending transport dispatch"));return;}
  }
  else if(CompletedCharges==1&&TaskBoard.Tasks[0].Assigned>=0&&TaskBoard.Tasks[0].Distance>.15){bool Clear=true;for(const auto& C:Chargers)Clear&=C.Owner!=V->VehicleId;Finish(Clear&&B.ChargedWh>0&&B.ConsumedWh>0&&B.Sessions==1,TEXT("low-SOC vehicle drives to reserved charger, charges only at measured stationary dock, releases charger and receives queued transport"));return;}
  if(J&&J->Held()&&TestStage==1){Finish(false,J->Reason);return;}
 }
 else if(TestCase==TEXT("ops_critical")&&Age>6)
 {
  const auto& B=Batteries[V->VehicleId];bool Zero=true;for(const AWheelActor* W:V->Wheels)Zero&=FMath::Abs(W->DriveTorqueNm)<.1;
  Finish(B.CriticalLatched&&!ReadyForTask(*V)&&TaskBoard.Tasks[0].Pending()&&Zero&&FMath::Abs(V->SpeedMps)<.03,TEXT("critical SOC latches drive hold and forbids both new transport and automatic fault recovery"));return;
 }
 if(Age>120)Finish(false,TEXT("operations_qualification_timeout"));
}
