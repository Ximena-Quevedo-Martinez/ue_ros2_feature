#pragma once

#include "Modules/ModuleManager.h"

class Fue_ros2_featureRuntimeModule : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
