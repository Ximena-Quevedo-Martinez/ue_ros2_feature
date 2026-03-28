// Build.cs para el plugin ue_ros2_feature
//
// Este archivo configura las dependencias de compilacion del plugin ROS 2.
// En Linux, enlaza las bibliotecas .so pre-compiladas de ROS 2 Humble
// que se encuentran en ThirdParty/ros2/ (copiadas desde /opt/ros/humble/).
//
// Se usa la API C de ROS 2 (rcl) en vez de rclcpp porque rcl es "extern C",
// lo que evita conflictos de ABI entre el clang/libc++ de UE y el gcc/libstdc++
// con el que fueron compiladas las bibliotecas de ROS 2. Es el mismo principio
// de "frontera ABI" que usamos con el sumo_c_wrapper.

using UnrealBuildTool;
using System.IO;
using System;
using System.Collections.Generic;
using System.Linq;
using UnrealBuildTool.Rules;

public class ue_ros2_featureRuntime : ModuleRules
{
    public ue_ros2_featureRuntime(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

        // Dependencia publica de GEMSTAR_Interfaces: necesaria para acceder a
        // IGEMSTARManager, ISensorDataUpdate, IVehicleDataUpdate, etc.
        PublicDependencyModuleNames.AddRange(
            new string[]
            {
                "Core",
                "GEMSTAR_Interfaces"
            }
        );

        PrivateDependencyModuleNames.AddRange(
            new string[]
            {
                "CoreUObject",
                "Engine",
                "Slate",
                "SlateCore"
            }
        );

        if (Target.Platform == UnrealTargetPlatform.Linux)
        {
            string ThirdPartyPath = Path.Combine(ModuleDirectory, "..", "..", "ThirdParty", "ros2");
            string ROS2Lib = Path.Combine(ThirdPartyPath, "lib");
            string ROS2Inc = Path.Combine(ThirdPartyPath, "include");

            // Los headers de ROS 2 Humble tienen estructura include/pkg/pkg/header.h
            // El codigo hace #include "pkg/header.h", asi que necesitamos ambos niveles:
            // 1. El directorio padre include/ (para includes cruzados como "rcl_yaml_param_parser/types.h")
            PublicIncludePaths.Add(ROS2Inc);
            // 2. Cada subdirectorio de paquete (para includes como "rcl/rcl.h")
            foreach (string dir in Directory.GetDirectories(ROS2Inc))
            {
                PublicIncludePaths.Add(dir);
            }

            // Enlazar todas las .so y copiarlas al directorio de salida binario
            foreach (string lib in Directory.GetFiles(ROS2Lib, "*.so"))
            {
                PublicAdditionalLibraries.Add(lib);
                RuntimeDependencies.Add(
                    Path.Combine("$(BinaryOutputDir)", Path.GetFileName(lib)),
                    lib);
            }

            // Suprimir warnings de los headers de ROS 2
            bEnableUndefinedIdentifierWarnings = false;
        }
    }
}
