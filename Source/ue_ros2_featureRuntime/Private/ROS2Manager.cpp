// ROS2Manager.cpp — Implementacion del manager ROS 2 de GEMSTAR
//
// Patron identico a LogManager: recibe datos de sensores via callbacks
// del sistema de dataflow de GEMSTAR, pero en vez de escribir a disco,
// los publica como topics de ROS 2.
//
// Los datos OSI (SensorView, SensorData) se serializan a bytes con
// protobuf SerializeAsString() y se publican como UInt8MultiArray.
// Cualquier subscriber ROS 2 puede deserializarlos con las bindings
// de OSI para Python o C++.

#include "ROS2Manager.h"
#include "osi_common.pb.h"

AROS2Manager::AROS2Manager()
{
	PrimaryActorTick.bCanEverTick = true;
}

void AROS2Manager::BeginPlay()
{
	Super::BeginPlay();
}

void AROS2Manager::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	Super::EndPlay(EndPlayReason);
	ROS2Node.Shutdown();
}

void AROS2Manager::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (ROS2Node.IsInitialized())
	{
		// Phase 2: aqui se drenaran subscripciones entrantes (comandos de control)
		ROS2Node.SpinOnce();
	}
}

void AROS2Manager::Configure(TMap<FString, FInnerConfig> Configurations, AGEMSTARRoot* root)
{
	GEMSTARRoot = root;

	// Si no hay seccion [ros2] en el .ini, el plugin no se activa
	// (esto pasa en mapas de test que no configuran ROS 2)
	if (Configurations.Num() == 0)
	{
		UE_LOG(LogTemp, Warning, TEXT("ROS2Manager: No configuration found, ROS 2 node will not start."));
		return;
	}

	if (Configurations.Num() > 1)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2Manager: Got multiple configurations."));
		return;
	}

	for (const TPair<FString, FInnerConfig>& Config : Configurations)
	{
		// Leer nombre del nodo y namespace del .ini
		const FString* NodeNameStr = Config.Value.Entries.Find("NodeName");
		if (NodeNameStr) NodeName = *NodeNameStr;

		const FString* NamespaceStr = Config.Value.Entries.Find("Namespace");
		if (NamespaceStr) Namespace = *NamespaceStr;

		const FString* DebugStr = Config.Value.Entries.Find("Debug");
		if (DebugStr) debugmode = DebugStr->ToBool();

		// Inicializar el nodo ROS 2
		if (!ROS2Node.Init(NodeName, Namespace))
		{
			UE_LOG(LogTemp, Error, TEXT("ROS2Manager: Failed to initialize ROS 2 node"));
			return;
		}

		// Crear publishers fijos (vehiculo y semaforos)
		VehiclePublisherIndex = ROS2Node.CreatePublisher(TEXT("vehicle"));
		TrafficLightPublisherIndex = ROS2Node.CreatePublisher(TEXT("traffic_lights"));

		// Conectar a los sensores configurados en Input=[]
		// Mismo patron que LogManager: ConnectInputs registra este actor
		// como consumidor de los productores listados
		const FString* Inputs = Config.Value.Entries.Find("Input");
		if (Inputs)
		{
			ConnectInputs(Inputs, root, this, GEMSTARInterfaceType::SENSORVIEW);
		}
	}
}

// Callback: un sensor envia un SensorView (datos crudos de reflexion)
void AROS2Manager::SensorViewDataUpdate_Implementation(FSensorView& sensorViewData)
{
	if (!ROS2Node.IsInitialized()) return;

	if (sensorViewData.sensorview != nullptr)
	{
		// Obtener o crear un publisher para este sensor especifico
		int32 PubIndex = GetOrCreateSensorViewPublisher(sensorViewData.ID);
		if (PubIndex >= 0)
		{
			// Serializar el mensaje OSI a bytes de protobuf
			std::string serialized = sensorViewData.sensorview->SerializeAsString();
			ROS2Node.Publish(PubIndex,
				reinterpret_cast<const uint8*>(serialized.data()),
				serialized.size());

			if (debugmode)
			{
				UE_LOG(LogTemp, Log, TEXT("ROS2: Published SensorView '%s' (%d bytes)"),
					*sensorViewData.ID.ToString(), serialized.size());
			}
		}
	}
}

// Callback: un sensor envia SensorData (datos procesados, nubes de puntos)
void AROS2Manager::SensorDataUpdate_Implementation(FSensorData& sensorData)
{
	if (!ROS2Node.IsInitialized()) return;

	if (sensorData.sensordata != nullptr)
	{
		int32 PubIndex = GetOrCreateSensorDataPublisher(sensorData.ID);
		if (PubIndex >= 0)
		{
			std::string serialized = sensorData.sensordata->SerializeAsString();
			ROS2Node.Publish(PubIndex,
				reinterpret_cast<const uint8*>(serialized.data()),
				serialized.size());

			if (debugmode)
			{
				UE_LOG(LogTemp, Log, TEXT("ROS2: Published SensorData '%s' (%d bytes)"),
					*sensorData.ID.ToString(), serialized.size());
			}
		}
	}
}

// Callback: actualizacion de posicion de vehiculo
// Convierte FVehicleDataUpdateData (struct de UE) a osi3::BaseMoving (protobuf OSI)
// para mantener consistencia con los demas topics que publican protobuf serializado.
// Nota: UE usa centimetros mano izquierda, OSI usa metros mano derecha — aqui
// aplicamos la conversion basica (cm->m, invertir Y).
void AROS2Manager::VehicleDataUpdate_Implementation(FVehicleDataUpdateData& data)
{
	if (!ROS2Node.IsInitialized() || VehiclePublisherIndex < 0) return;

	osi3::BaseMoving base;

	// Convertir posicion de UE (cm, mano izquierda) a OSI (m, mano derecha)
	base.mutable_position()->set_x(data.Position.GetLocation().X / 100.0);
	base.mutable_position()->set_y(-data.Position.GetLocation().Y / 100.0);
	base.mutable_position()->set_z(data.Position.GetLocation().Z / 100.0);

	// Convertir bounding box de UE (cm) a OSI (m)
	base.mutable_dimension()->set_length(data.BoundingBox.X / 100.0);
	base.mutable_dimension()->set_width(data.BoundingBox.Y / 100.0);
	base.mutable_dimension()->set_height(data.BoundingBox.Z / 100.0);

	std::string serialized = base.SerializeAsString();
	ROS2Node.Publish(VehiclePublisherIndex,
		reinterpret_cast<const uint8*>(serialized.data()),
		serialized.size());
}

// Callback: actualizacion de semaforos
void AROS2Manager::OSITrafficLightDataUpdate_Implementation(FGroundTruthWrapper& trafficLightData)
{
	// Phase 2: serializar datos OSI de semaforos y publicar
}

// Solo consumidor, no productor
bool AROS2Manager::RegisterDataflow_Implementation(AActor* consumer, FString& producer, GEMSTARInterfaceType interfaceName)
{
	return false;
}

// Crea un publisher la primera vez que llega un SensorView de un sensor nuevo.
// Si el sensor no tiene ID (NAME_None), se genera un nombre con contador.
int32 AROS2Manager::GetOrCreateSensorViewPublisher(const FName& SensorID)
{
	if (int32* Existing = SensorViewPublishers.Find(SensorID))
	{
		return *Existing;
	}

	FString SensorName = SensorID.IsNone()
		? FString::Printf(TEXT("sensor_%d"), SensorViewPublishers.Num())
		: SensorID.ToString();
	FString TopicName = FString::Printf(TEXT("sensor_view/%s"), *SensorName);
	int32 Index = ROS2Node.CreatePublisher(TopicName);
	if (Index >= 0)
	{
		SensorViewPublishers.Add(SensorID, Index);
	}
	return Index;
}

// Crea un publisher la primera vez que llega un SensorData de un sensor nuevo
int32 AROS2Manager::GetOrCreateSensorDataPublisher(const FName& SensorID)
{
	if (int32* Existing = SensorDataPublishers.Find(SensorID))
	{
		return *Existing;
	}

	FString SensorName = SensorID.IsNone()
		? FString::Printf(TEXT("sensor_%d"), SensorDataPublishers.Num())
		: SensorID.ToString();
	FString TopicName = FString::Printf(TEXT("sensor_data/%s"), *SensorName);
	int32 Index = ROS2Node.CreatePublisher(TopicName);
	if (Index >= 0)
	{
		SensorDataPublishers.Add(SensorID, Index);
	}
	return Index;
}
