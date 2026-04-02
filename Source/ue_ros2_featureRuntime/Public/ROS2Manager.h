// ROS2Manager.h — Actor manager de GEMSTAR para la interfaz ROS 2
//
// Este actor sigue el mismo patron que LogManager y VisualizerManager:
// es un "consumidor" en el sistema de dataflow de GEMSTAR. Recibe datos
// de sensores (SensorView, SensorData) via callbacks y los publica como
// topics de ROS 2.
//
// Ciclo de vida:
// 1. GEMSTAR_ROS2_Loader lo instancia en BeginPlay() del GEMSTARRoot
// 2. Configure() parsea la seccion [ros2] del .ini y crea el nodo ROS 2
// 3. ConnectInputs() lo registra como consumidor de los sensores configurados
// 4. Cada tick, los sensores llaman SensorViewDataUpdate_Implementation()
// 5. El manager serializa el protobuf OSI y lo publica via ROS 2
//
// Los topics se crean dinamicamente al recibir el primer mensaje de cada sensor.

#pragma once

#include "GEMSTARRoot.h"
#include "SensorDataUpdate.h"
#include "VehicleDataUpdate.h"
#include "OSITrafficLightDataUpdate.h"
#include "ROS2Node.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "ROS2Manager.generated.h"

UCLASS()
class UE_ROS2_FEATURERUNTIME_API AROS2Manager :
	public AActor,
	public ISensorDataUpdate,
	public IVehicleDataUpdate,
	public IOSITrafficLightDataUpdate,
	public IGEMSTARManager
{
	GENERATED_BODY()

public:
	AROS2Manager();

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

public:
	virtual void Tick(float DeltaTime) override;

	/** Llamado por GEMSTARRoot durante el descubrimiento de plugins */
	void Configure(TMap<FString, FInnerConfig> Configurations, AGEMSTARRoot* root);

	/** ISensorDataUpdate — recibe datos crudos del sensor (reflexiones) */
	void SensorViewDataUpdate_Implementation(FSensorView& sensorViewData) override;

	/** ISensorDataUpdate — recibe datos procesados del sensor (nubes de puntos) */
	void SensorDataUpdate_Implementation(FSensorData& sensorData) override;

	/** IVehicleDataUpdate — recibe actualizaciones de posicion del vehiculo */
	void VehicleDataUpdate_Implementation(FVehicleDataUpdateData& data) override;

	/** IOSITrafficLightDataUpdate — recibe estado de semaforos */
	void OSITrafficLightDataUpdate_Implementation(FGroundTruthWrapper& trafficLightData) override;

	/** IGEMSTARManager — registro de dataflow (solo consumidor, no productor) */
	virtual bool RegisterDataflow_Implementation(AActor* consumer, FString& producer, GEMSTARInterfaceType interfaceName) override;

private:
	AGEMSTARRoot* GEMSTARRoot = nullptr;
	FROS2Node ROS2Node;

	/** Mapa de sensor ID a indice de publisher — se crean al recibir el primer mensaje */
	TMap<FName, int32> SensorViewPublishers;
	TMap<FName, int32> SensorDataPublishers;
	int32 VehiclePublisherIndex = -1;
	int32 TrafficLightPublisherIndex = -1;

	// --- ADORe-native publishers and subscription ---

	/** Publica /ego_vehicle/vehicle_state_dynamic (solo para el Ego, ObjectId==0) */
	int32 VehicleStateDynamicPublisherIndex = -1;

	/** Publica /ego_vehicle/traffic_participants (todos los NPCs, batch por tick) */
	int32 TrafficParticipantsPublisherIndex = -1;

	/** Suscripcion a /ego_vehicle/next_vehicle_command */
	int32 VehicleCommandSubscriptionIndex = -1;

	/** Buffer de NPCs acumulados en el tick actual para el batch de TrafficParticipantSet */
	TArray<FVehicleDataUpdateData> PendingParticipants;

	/** Ultimo VehicleCommand recibido de ADORe (Phase 3: alimentar a esmini) */
	double LastCommandSteeringAngle = 0.0;
	double LastCommandAcceleration  = 0.0;

	/** Offset UTM: suma al RawX/Y para que las coordenadas de ADORe sean absolutas */
	double UTMOffsetX = 0.0;
	double UTMOffsetY = 0.0;

	/** Obtiene o crea un publisher para un sensor dado */
	int32 GetOrCreateSensorViewPublisher(const FName& SensorID);
	int32 GetOrCreateSensorDataPublisher(const FName& SensorID);

	/** Publica el estado del Ego como VehicleStateDynamic */
	void PublishVehicleStateDynamic(const FVehicleDataUpdateData& data);

	/** Publica el batch de NPCs acumulado como TrafficParticipantSet */
	void PublishTrafficParticipantSet();

public:
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "GEMSTAR")
	bool debugmode = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "GEMSTAR")
	FString NodeName = TEXT("gemstar");

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "GEMSTAR")
	FString Namespace = TEXT("/gemstar");
};
