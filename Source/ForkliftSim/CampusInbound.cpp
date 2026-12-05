#include "CampusOperations.h"

bool ACampusOperations::InboundEnabled() const
{
    return BoardEnabled()&&!InboundManifest.IsEmpty()&&(!FleetTest||TestCase.StartsWith(TEXT("ops_inbound_")));
}

FString ACampusOperations::InboundState() const
{
    if(!InboundEnabled())return FString();
    switch(InboundPhase)
    {
    case 0: return TEXT("waiting_for_truck");
    case 1: return TEXT("unloading_to_staging");
    case 2: return TEXT("staged_to_storage");
    case 3: return TEXT("complete");
    case 5: return TEXT("positioning_from_parking");
    default: return TEXT("recovery_required");
    }
}

void ACampusOperations::StartInbound()
{
    if(!InboundEnabled()||InboundPhase!=0)return;
    for(const auto& P:InboundManifest)
    {
        if(Inventory.Loads[P.Load].Slot!=P.Truck){InboundPhase=4;Notice=TEXT("Inbound load missing from truck: ")+P.Load;return;}
    }
    InboundPhase=5;
    Notice=TEXT("Wingbody docked / releasing vehicles from the parking bays");
    UE_LOG(LogTemp,Display,TEXT("INBOUND_ARRIVAL sim=%.2f pallets=%d"),Age,InboundManifest.Num());
    SaveTasks();
}

void ACampusOperations::ServiceInbound()
{
    if(!InboundEnabled())return;
    if(!InboundPhase)
    {
        if(BoardAuto&&Age>=5.&&TestCase!=TEXT("ops_inbound_racks")&&TestCase!=TEXT("ops_inbound_staging_exit"))StartInbound();
        return;
    }
    if(InboundPhase==5)
    {
        if(!PositionInboundFleet())return;
        InboundWave=0;
        if(!QueueInboundWave(true))return;
        InboundPhase=1;
        Notice=TEXT("Vehicles in unloading positions / unloading to staging");
        SaveTasks();
        return;
    }
    if(InboundPhase>=3)return;
    const bool Unloading=InboundPhase==1;
    for(const auto& P:InboundManifest)
    {
        if(P.Wave!=InboundWave)continue;
        const FString& Destination=Unloading?P.Stage:P.Storage;
        const auto* Task=TaskBoard.Tasks.FindByPredicate([&](const WarehouseTasks::FTask& T){return T.Load==P.Load&&T.Destination==Destination;});
        if(!Task)return;
        if(Task->State==TEXT("cancelled")||Task->State==TEXT("interrupted"))
        {InboundPhase=4;Notice=TEXT("Inbound task interrupted: ")+Task->Id;return;}
        if(Task->State!=TEXT("completed")||!Task->Picked||!Task->Dropped||Inventory.Loads[P.Load].Slot!=Destination)return;
    }
    if(Unloading)
    {
        if(++InboundWave<InboundWaves){if(QueueInboundWave(true))SaveTasks();return;}
        for(const auto& P:InboundManifest)if(Inventory.Loads[P.Load].Slot!=P.Stage)
        {InboundPhase=4;Notice=TEXT("Inbound pallet missing from the staging buffer: ")+P.Load;return;}
        QueueInboundStorage();return;
    }
    if(--InboundWave>=0){if(QueueInboundWave(false))SaveTasks();return;}
    InboundPhase=3;
    Notice=TEXT("Inbound complete / all pallets in assigned rack positions");
    UE_LOG(LogTemp,Display,TEXT("INBOUND_PHASE %s sim=%.2f"),*InboundState(),Age);
    SaveTasks();
}

void ACampusOperations::QueueInboundStorage()
{
    InboundWave=InboundWaves-1;
    if(!QueueInboundWave(false))return;
    InboundPhase=2;
    Notice=TEXT("Staging verified / moving to the assigned indoor racks");
    UE_LOG(LogTemp,Display,TEXT("INBOUND_PHASE %s sim=%.2f"),*InboundState(),Age);
    SaveTasks();
}

bool ACampusOperations::QueueInboundWave(bool Unloading)
{
    TArray<WarehouseTasks::FRequest> Requests;
    for(const auto& P:InboundManifest)
    {
        if(P.Wave!=InboundWave)continue;
        WarehouseTasks::FRequest R;R.Load=P.Load;R.Destination=Unloading?P.Stage:P.Storage;
        R.Tier=Unloading?1:Inventory.Slots[P.Storage].Tier;
        R.PreferredVehicle=FString::Printf(TEXT("AGV-%02d"),P.Lane+1);
        Requests.Add(MoveTemp(R));
    }
    TArray<FString> Ids;
    if(!TaskBoard.Add(Requests,Age,Ids,Notice)){InboundPhase=4;return false;}
    UE_LOG(LogTemp,Display,TEXT("INBOUND_WAVE %s wave=%d sim=%.2f"),Unloading?TEXT("unload"):TEXT("storage"),InboundWave+1,Age);
    return true;
}
