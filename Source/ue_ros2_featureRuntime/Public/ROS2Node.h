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

	// No se puede copiar ni mover: los handles rcl (contexto, nodo, publishers)
	// no son copiables — una copia causaria double-free al destruir.
	FROS2Node(const FROS2Node&) = delete;
	FROS2Node& operator=(const FROS2Node&) = delete;
	FROS2Node(FROS2Node&&) = delete;
	FROS2Node& operator=(FROS2Node&&) = delete;

	/** Inicializa el contexto ROS 2 y crea un nodo. Retorna true si tuvo exito. */
	bool Init(const FString& NodeName, const FString& Namespace);

	/** Cierra el nodo y el contexto. Se puede llamar multiples veces. */
	void Shutdown();

	/** Crea un publisher de std_msgs/msg/UInt8MultiArray en el topic dado. Retorna indice o -1 si falla. */
	int32 CreatePublisher(const FString& TopicName);

	/** Publica bytes serializados en el publisher del indice dado. */
	bool Publish(int32 PublisherIndex, const uint8* Data, int32 DataLen);

	/** Spin no-bloqueante — drena callbacks pendientes (para Phase 2: subscripciones). */
	void SpinOnce();

	bool IsInitialized() const { return bInitialized; }

private:
	bool bInitialized = false;
	rcl_context_t Context;
	rcl_node_t Node;
	rcl_allocator_t Allocator;
	TArray<rcl_publisher_t> Publishers;
};
