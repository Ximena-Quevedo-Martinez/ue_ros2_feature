// GEMSTAR_ROS2_Loader.h — Componente que instancia el ROS2Manager
//
// Este componente se adjunta al actor GEMSTARRoot via el sistema
// Game Features de UE5 (configurado en el GameFeatureData .uasset).
//
// En BeginPlay(), instancia un AROS2Manager, lo registra con GEMSTARRoot,
// y llama Configure() para inicializar el nodo ROS 2. Es el mismo patron
// que usan todos los demas plugins de GEMSTAR (GEMSTAR_Log_Loader,
// GEMSTAR_Vehicle_Loader, etc.).

#pragma once
#include "GEMSTARRoot.h"
#include "ROS2Manager.h"

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "GEMSTAR_ROS2_Loader.generated.h"

UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class UE_ROS2_FEATURERUNTIME_API UGEMSTAR_ROS2_Loader : public UActorComponent
{
	GENERATED_BODY()

public:
	UGEMSTAR_ROS2_Loader();

protected:
	virtual void BeginPlay() override;

public:
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
};
