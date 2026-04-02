// ROS2Node.h — Wrapper RAII alrededor de la API C de ROS 2 (rcl)
//
// Esta clase encapsula el ciclo de vida de un nodo ROS 2:
// inicializacion del contexto, creacion del nodo, creacion de publishers,
// publicacion de mensajes, y limpieza al destruir.
//
// Se usa la API C (rcl) en vez de la API C++ (rclcpp) por una razon critica:
// UE5 compila todo con clang/libc++, pero las bibliotecas de ROS 2 estan
// compiladas con gcc/libstdc++. Si usaramos rclcpp, habria conflictos de ABI
// (name mangling, std::string incompatible, etc.). La API C usa "extern C",
// que es binariamente compatible entre ambos toolchains.
//
// Los mensajes se publican como std_msgs/msg/UInt8MultiArray conteniendo
// bytes de protobuf serializados (OSI SensorView, SensorData, etc.).

#pragma once

#include "CoreMinimal.h"

// Headers de la API C de ROS 2
#include "rcl/rcl.h"
#include "rcl/node.h"
#include "rcl/publisher.h"
#include "rcl/subscription.h"
#include "rcl/wait.h"
#include "rcl/context.h"
#include "rcl/init.h"
#include "rcutils/logging.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

// Tipo C de std_msgs/msg/UInt8MultiArray
#include "std_msgs/msg/u_int8_multi_array.h"

class FROS2Node
{
public:
	FROS2Node();
	~FROS2Node();

	// No se puede copiar ni mover: los handles rcl no son copiables.
	FROS2Node(const FROS2Node&) = delete;
	FROS2Node& operator=(const FROS2Node&) = delete;
	FROS2Node(FROS2Node&&) = delete;
	FROS2Node& operator=(FROS2Node&&) = delete;

	/** Inicializa el contexto ROS 2 y crea un nodo. Retorna true si tuvo exito. */
	bool Init(const FString& NodeName, const FString& Namespace);

	/** Cierra el nodo y el contexto. Se puede llamar multiples veces. */
	void Shutdown();

	// --- Publishers ---

	/** Crea un publisher de std_msgs/msg/UInt8MultiArray (OSI binary blobs). */
	int32 CreatePublisher(const FString& TopicName);

	/** Crea un publisher con type support arbitrario (para adore_ros2_msgs, etc.). */
	int32 CreateTypedPublisher(const FString& TopicName,
	                           const rosidl_message_type_support_t* TypeSupport);

	/** Publica bytes serializados como UInt8MultiArray. */
	bool Publish(int32 PublisherIndex, const uint8* Data, int32 DataLen);

	/** Publica un mensaje rcl ya construido directamente (sin UInt8MultiArray wrapper). */
	bool PublishTyped(int32 PublisherIndex, const void* Msg);

	// --- Subscriptions ---

	/**
	 * Crea una subscripcion. El callback recibe un void* al mensaje deserializado.
	 * El llamador es responsable de castear al tipo correcto y de que la memoria
	 * del mensaje sea valida durante el callback.
	 * InitFn/FiniFn: funciones __init/__fini del tipo generado por rosidl.
	 */
	int32 CreateSubscription(const FString& TopicName,
	                         const rosidl_message_type_support_t* TypeSupport,
	                         TFunction<void(void*)> Callback,
	                         TFunction<bool(void*)> InitFn,
	                         TFunction<void(void*)> FiniFn,
	                         int32 MsgSizeBytes);

	/** Drena todas las subscripciones pendientes. Non-blocking (timeout=0). */
	void SpinOnce();

	bool IsInitialized() const { return bInitialized; }

private:
	bool bInitialized = false;
	rcl_context_t Context;
	rcl_node_t Node;
	rcl_allocator_t Allocator;
	TArray<rcl_publisher_t> Publishers;

	struct FSubscriptionEntry
	{
		rcl_subscription_t Sub;
		TFunction<void(void*)> Callback;
		TFunction<bool(void*)> InitFn;   // rosidl __init
		TFunction<void(void*)> FiniFn;   // rosidl __fini
		int32 MsgSizeBytes;               // sizeof(MsgType) for stack allocation
	};
	TArray<FSubscriptionEntry> Subscriptions;
};
