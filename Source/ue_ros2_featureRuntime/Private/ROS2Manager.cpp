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

// ADORe-native message types (built with Humble, ABI-compatible at RTPS level)
#include "adore_ros2_msgs/msg/vehicle_state_dynamic.h"
#include "adore_ros2_msgs/msg/vehicle_command.h"
#include "adore_ros2_msgs/msg/traffic_participant_set.h"
#include "adore_ros2_msgs/msg/traffic_participant_detection.h"
#include "adore_ros2_msgs/msg/traffic_participant.h"
#include "adore_ros2_msgs/msg/traffic_classification.h"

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

	if (!ROS2Node.IsInitialized()) return;

	// Drenar mensajes de control entrantes (VehicleCommand de ADORe)
	ROS2Node.SpinOnce();

	// Publicar batch de NPCs acumulados por los callbacks de VehicleDataUpdate
	if (PendingParticipants.Num() > 0)
	{
		PublishTrafficParticipantSet();
		PendingParticipants.Empty();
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

		// Offset UTM para coordenadas ADORe (esmini = relativo a escenario, ADORe = UTM absoluto)
		const FString* OffsetXStr = Config.Value.Entries.Find("UTMOffsetX");
		if (OffsetXStr) UTMOffsetX = FCString::Atod(**OffsetXStr);
		const FString* OffsetYStr = Config.Value.Entries.Find("UTMOffsetY");
		if (OffsetYStr) UTMOffsetY = FCString::Atod(**OffsetYStr);

		// Crear publishers fijos (vehiculo y semaforos, legado OSI/protobuf)
		VehiclePublisherIndex = ROS2Node.CreatePublisher(TEXT("vehicle"));
		TrafficLightPublisherIndex = ROS2Node.CreatePublisher(TEXT("traffic_lights"));

		// Crear publishers ADORe-native (adore_ros2_msgs tipos C)
		VehicleStateDynamicPublisherIndex = ROS2Node.CreateTypedPublisher(
			TEXT("vehicle_state_dynamic"),
			ROSIDL_GET_MSG_TYPE_SUPPORT(adore_ros2_msgs, msg, VehicleStateDynamic));

		TrafficParticipantsPublisherIndex = ROS2Node.CreateTypedPublisher(
			TEXT("traffic_participants"),
			ROSIDL_GET_MSG_TYPE_SUPPORT(adore_ros2_msgs, msg, TrafficParticipantSet));

		// Subscripcion a VehicleCommand de ADORe
		VehicleCommandSubscriptionIndex = ROS2Node.CreateSubscription(
			TEXT("next_vehicle_command"),
			ROSIDL_GET_MSG_TYPE_SUPPORT(adore_ros2_msgs, msg, VehicleCommand),
			[this](void* MsgPtr) {
				auto* Cmd = static_cast<adore_ros2_msgs__msg__VehicleCommand*>(MsgPtr);
				LastCommandSteeringAngle = Cmd->steering_angle;
				LastCommandAcceleration  = Cmd->acceleration;
				if (debugmode)
				{
					UE_LOG(LogTemp, Log, TEXT("ROS2: VehicleCommand received: steer=%.4f acc=%.3f"),
						Cmd->steering_angle, Cmd->acceleration);
				}
			},
			// VehicleCommand has no sequences — init is just memset(0), always succeeds
			[](void* MsgPtr) -> bool {
				FMemory::Memzero(MsgPtr, sizeof(adore_ros2_msgs__msg__VehicleCommand));
				return true;
			},
			[](void* /*MsgPtr*/) { /* no heap members to free */ },
			sizeof(adore_ros2_msgs__msg__VehicleCommand));

		// Conectar a los sensores configurados en Input=[] (SensorView/SensorData)
		const FString* Inputs = Config.Value.Entries.Find("Input");
		if (Inputs)
		{
			ConnectInputs(Inputs, root, this, GEMSTARInterfaceType::SENSORVIEW);
		}

		// Conectar al proveedor de datos de vehiculo (VehicleInput=[esmini]) para
		// recibir VehicleDataUpdate callbacks y publicar topics ADORe-native.
		// EsminiManager registra consumers solo bajo TRAFFICUPDATE (ver RegisterDataflow_Implementation).
		const FString* VehicleInputs = Config.Value.Entries.Find("VehicleInput");
		if (VehicleInputs)
		{
			ConnectInputs(VehicleInputs, root, this, GEMSTARInterfaceType::TRAFFICUPDATE);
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

// Callback: actualizacion de posicion de vehiculo.
// ObjectId==0 es el Ego (convencion de esmini) — se publica como VehicleStateDynamic.
// El resto son NPCs — se acumulan para publicarse como TrafficParticipantSet en Tick().
// Tambien publica el legacy OSI topic para compatibilidad con herramientas existentes.
void AROS2Manager::VehicleDataUpdate_Implementation(FVehicleDataUpdateData& data)
{
	if (!ROS2Node.IsInitialized()) return;

	// --- Legacy OSI publish (protobuf, topic "vehicle") ---
	if (VehiclePublisherIndex >= 0)
	{
		osi3::BaseMoving base;
		base.mutable_position()->set_x(data.Position.GetLocation().X / 100.0);
		base.mutable_position()->set_y(-data.Position.GetLocation().Y / 100.0);
		base.mutable_position()->set_z(data.Position.GetLocation().Z / 100.0);
		base.mutable_dimension()->set_length(data.BoundingBox.X / 100.0);
		base.mutable_dimension()->set_width(data.BoundingBox.Y / 100.0);
		base.mutable_dimension()->set_height(data.BoundingBox.Z / 100.0);
		std::string serialized = base.SerializeAsString();
		ROS2Node.Publish(VehiclePublisherIndex,
			reinterpret_cast<const uint8*>(serialized.data()),
			serialized.size());
	}

	// --- ADORe-native publish ---
	if (data.ObjectId == 0)
	{
		// Ego vehicle -> vehicle_state_dynamic
		PublishVehicleStateDynamic(data);
	}
	else
	{
		// NPC or bicycle -> batch for TrafficParticipantSet
		PendingParticipants.Add(data);
	}
}

void AROS2Manager::PublishVehicleStateDynamic(const FVehicleDataUpdateData& data)
{
	if (VehicleStateDynamicPublisherIndex < 0) return;

	adore_ros2_msgs__msg__VehicleStateDynamic Msg;
	FMemory::Memzero(&Msg, sizeof(Msg));

	// RawX/Y/Z are esmini coords (meters, right-handed).
	// Add UTM offset to produce absolute UTM position expected by ADORe.
	Msg.x = static_cast<double>(data.RawX) + UTMOffsetX;
	Msg.y = static_cast<double>(data.RawY) + UTMOffsetY;
	Msg.z = static_cast<double>(data.RawZ);
	Msg.vx = static_cast<double>(data.Vx);
	Msg.vy = static_cast<double>(data.Vy);
	Msg.yaw_angle     = static_cast<double>(data.HeadingRad);
	Msg.yaw_rate      = 0.0; // not available from esmini
	Msg.steering_angle = static_cast<double>(data.SteeringAngle);
	Msg.ax = 0.0;
	Msg.ay = 0.0;
	Msg.time = static_cast<double>(data.Timestamp);
	// header.stamp left zeroed — ADORe uses time field

	ROS2Node.PublishTyped(VehicleStateDynamicPublisherIndex, &Msg);

	if (debugmode)
	{
		UE_LOG(LogTemp, Log, TEXT("ROS2: VehicleStateDynamic x=%.2f y=%.2f yaw=%.3f spd=%.2f"),
			Msg.x, Msg.y, Msg.yaw_angle, data.speed);
	}
}

void AROS2Manager::PublishTrafficParticipantSet()
{
	if (TrafficParticipantsPublisherIndex < 0 || PendingParticipants.Num() == 0) return;

	int32 N = PendingParticipants.Num();

	// Allocate and init the set message (zeroes all sub-sequences)
	adore_ros2_msgs__msg__TrafficParticipantSet* SetMsg =
		adore_ros2_msgs__msg__TrafficParticipantSet__create();
	if (!SetMsg) return;

	// Allocate N detection entries (each entry recursively inits sub-sequences)
	if (!adore_ros2_msgs__msg__TrafficParticipantDetection__Sequence__init(&SetMsg->data, N))
	{
		adore_ros2_msgs__msg__TrafficParticipantSet__destroy(SetMsg);
		return;
	}

	for (int32 i = 0; i < N; ++i)
	{
		const FVehicleDataUpdateData& Src = PendingParticipants[i];
		adore_ros2_msgs__msg__TrafficParticipantDetection& Det = SetMsg->data.data[i];

		// Motion state
		adore_ros2_msgs__msg__VehicleStateDynamic& Ms = Det.participant_data.motion_state;
		Ms.x = static_cast<double>(Src.RawX) + UTMOffsetX;
		Ms.y = static_cast<double>(Src.RawY) + UTMOffsetY;
		Ms.z = static_cast<double>(Src.RawZ);
		Ms.vx = static_cast<double>(Src.Vx);
		Ms.vy = static_cast<double>(Src.Vy);
		Ms.yaw_angle = static_cast<double>(Src.HeadingRad);
		Ms.time = static_cast<double>(Src.Timestamp);

		// Classification: map esmini objectCategory to ADORe type_id
		// esmini objectType 2 = Pedestrian, objectCategory 6 = Bicycle
		uint8_t type_id = adore_ros2_msgs__msg__TrafficClassification__CAR; // default
		if (Src.ObjectType == 2)
		{
			type_id = adore_ros2_msgs__msg__TrafficClassification__PEDESTRIAN;
		}
		else if (Src.ObjectCategory == 6)
		{
			type_id = adore_ros2_msgs__msg__TrafficClassification__BICYCLE;
		}
		Det.participant_data.classification.type_id = type_id;

		// Tracking ID and sensor bitfield
		Det.participant_data.tracking_id = Src.ObjectId;
		Det.detection_by_sensor =
			adore_ros2_msgs__msg__TrafficParticipantDetection__LIDAR;
	}

	ROS2Node.PublishTyped(TrafficParticipantsPublisherIndex, SetMsg);

	if (debugmode)
	{
		UE_LOG(LogTemp, Log, TEXT("ROS2: TrafficParticipantSet published (%d participants)"), N);
	}

	adore_ros2_msgs__msg__TrafficParticipantSet__destroy(SetMsg);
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
