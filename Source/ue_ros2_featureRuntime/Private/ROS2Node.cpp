// ROS2Node.cpp — Implementacion del wrapper rcl
//
// Todas las llamadas son a la API C de ROS 2. Los return values de rcl
// se castean a (void) donde no afectan la logica, porque UE compila con
// -Werror y las funciones rcl estan marcadas con warn_unused_result.

#include "ROS2Node.h"
#include "rosidl_runtime_c/primitives_sequence_functions.h"

FROS2Node::FROS2Node()
	: Context(rcl_get_zero_initialized_context())
	, Node(rcl_get_zero_initialized_node())
	, Allocator(rcl_get_default_allocator())
{
}

FROS2Node::~FROS2Node()
{
	Shutdown();
}

bool FROS2Node::Init(const FString& NodeName, const FString& Namespace)
{
	if (bInitialized) return true;

	// Asegurar que RMW_IMPLEMENTATION este configurado. Si no lo esta,
	// rcl_init puede fallar o elegir un middleware incorrecto.
	// Usamos rmw_fastrtps_cpp que es el default de Humble y viene bundled.
	if (!FPlatformMisc::GetEnvironmentVariable(TEXT("RMW_IMPLEMENTATION")).Len())
	{
		FPlatformMisc::SetEnvironmentVar(TEXT("RMW_IMPLEMENTATION"), TEXT("rmw_fastrtps_cpp"));
	}

	// Inicializar el contexto ROS 2 (equivalente a rclcpp::init())
	rcl_init_options_t InitOptions = rcl_get_zero_initialized_init_options();
	rcl_ret_t Ret = rcl_init_options_init(&InitOptions, Allocator);
	if (Ret != RCL_RET_OK)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2: Failed to init options: %d"), Ret);
		return false;
	}

	// argc=0, argv=nullptr porque no necesitamos argumentos de linea de comandos
	Ret = rcl_init(0, nullptr, &InitOptions, &Context);
	(void)rcl_init_options_fini(&InitOptions);
	if (Ret != RCL_RET_OK)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2: Failed to init context: %d"), Ret);
		return false;
	}

	// Crear el nodo ROS 2 dentro del namespace configurado
	rcl_node_options_t NodeOptions = rcl_node_get_default_options();
	Ret = rcl_node_init(
		&Node,
		TCHAR_TO_UTF8(*NodeName),
		TCHAR_TO_UTF8(*Namespace),
		&Context,
		&NodeOptions);
	if (Ret != RCL_RET_OK)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2: Failed to create node '%s': %d"), *NodeName, Ret);
		(void)rcl_shutdown(&Context);
		return false;
	}

	bInitialized = true;
	UE_LOG(LogTemp, Log, TEXT("ROS2: Node '%s' initialized in namespace '%s'"), *NodeName, *Namespace);
	return true;
}

void FROS2Node::Shutdown()
{
	if (!bInitialized) return;

	// Limpiar publishers, nodo y contexto en orden inverso a la creacion
	for (auto& Pub : Publishers)
	{
		(void)rcl_publisher_fini(&Pub, &Node);
	}
	Publishers.Empty();

	(void)rcl_node_fini(&Node);
	(void)rcl_shutdown(&Context);
	(void)rcl_context_fini(&Context);

	bInitialized = false;
	UE_LOG(LogTemp, Log, TEXT("ROS2: Node shut down."));
}

int32 FROS2Node::CreatePublisher(const FString& TopicName)
{
	if (!bInitialized)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2: Cannot create publisher — node not initialized"));
		return -1;
	}

	// Usar UInt8MultiArray como tipo de mensaje — contendra bytes de protobuf serializados
	const rosidl_message_type_support_t* TypeSupport =
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray);

	rcl_publisher_t Pub = rcl_get_zero_initialized_publisher();
	rcl_publisher_options_t PubOptions = rcl_publisher_get_default_options();

	rcl_ret_t Ret = rcl_publisher_init(
		&Pub,
		&Node,
		TypeSupport,
		TCHAR_TO_UTF8(*TopicName),
		&PubOptions);

	if (Ret != RCL_RET_OK)
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2: Failed to create publisher on '%s': %d"), *TopicName, Ret);
		return -1;
	}

	int32 Index = Publishers.Add(Pub);
	UE_LOG(LogTemp, Log, TEXT("ROS2: Publisher created on '%s' (index %d)"), *TopicName, Index);
	return Index;
}

bool FROS2Node::Publish(int32 PublisherIndex, const uint8* Data, int32 DataLen)
{
	if (!bInitialized || !Publishers.IsValidIndex(PublisherIndex))
	{
		return false;
	}

	// Construir un mensaje std_msgs/msg/UInt8MultiArray con los bytes serializados
	std_msgs__msg__UInt8MultiArray Msg;
	std_msgs__msg__UInt8MultiArray__init(&Msg);

	// Copiar los datos de protobuf al campo data del mensaje
	if (!rosidl_runtime_c__uint8__Sequence__init(&Msg.data, DataLen))
	{
		// Si falla la asignacion de memoria, no publicar datos corruptos
		std_msgs__msg__UInt8MultiArray__fini(&Msg);
		return false;
	}
	FMemory::Memcpy(Msg.data.data, Data, DataLen);
	Msg.data.size = DataLen;

	rcl_ret_t Ret = rcl_publish(&Publishers[PublisherIndex], &Msg, nullptr);

	std_msgs__msg__UInt8MultiArray__fini(&Msg);

	return Ret == RCL_RET_OK;
}

void FROS2Node::SpinOnce()
{
	// Phase 1 (solo publicacion): no hay subscripciones que procesar.
	// En Phase 2, aqui se llamara rcl_wait() con timeout=0 para drenar
	// mensajes entrantes de control (TrafficUpdate desde ADORe).
}
