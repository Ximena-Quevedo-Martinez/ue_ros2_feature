// GEMSTAR_ROS2_Loader.cpp — Instancia el ROS2Manager al iniciar el juego
//
// Patron identico a GEMSTAR_Log_Loader: en BeginPlay() crea el manager,
// lo registra con GEMSTARRoot para obtener la configuracion del .ini,
// y llama Configure() que inicializa el nodo ROS 2 y crea los publishers.

#include "GEMSTAR_ROS2_Loader.h"

UGEMSTAR_ROS2_Loader::UGEMSTAR_ROS2_Loader()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UGEMSTAR_ROS2_Loader::BeginPlay()
{
	Super::BeginPlay();
	AActor* OwnerActor = GetOwner();
	AGEMSTARRoot* GemstarRoot = Cast<AGEMSTARRoot>(OwnerActor);
	if (GemstarRoot)
	{
		if (GemstarRoot->UseROS2)
		{
			FTransform SpawnTransform;
			FActorSpawnParameters SpawnParams;
			AROS2Manager* SpawnedActor = GetWorld()->SpawnActor<AROS2Manager>(
				AROS2Manager::StaticClass(), SpawnTransform, SpawnParams);

			TMap<FString, FInnerConfig> config =
				GemstarRoot->RegisterManagerAndGetConfiguration(SpawnedActor);
			SpawnedActor->Configure(config, GemstarRoot);
			UE_LOG(LogTemp, Log, TEXT("Registered and configured ROS 2 Manager"));
		}
	}
	else
	{
		UE_LOG(LogTemp, Error, TEXT("ROS2 Loader: Cast of GEMSTARRoot was not successful"));
	}
}

void UGEMSTAR_ROS2_Loader::TickComponent(float DeltaTime, ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
}
