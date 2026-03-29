#!/bin/bash
# setup_thirdparty.sh — Copia las bibliotecas y headers de ROS 2 Humble
# desde la instalacion del sistema a ThirdParty/ros2/
#
# Prerequisito: apt install ros-humble-desktop
#
# Estas bibliotecas estan en .gitignore porque son binarios especificos
# del sistema. Cada desarrollador ejecuta este script una vez.

set -e

ROS2_DIR="/opt/ros/humble"
TARGET_DIR="$(cd "$(dirname "$0")" && pwd)/ThirdParty/ros2"

if [ ! -d "$ROS2_DIR" ]; then
    echo "Error: ROS 2 Humble no encontrado en $ROS2_DIR"
    echo "Instalar con: sudo apt install ros-humble-desktop"
    exit 1
fi

mkdir -p "$TARGET_DIR/lib" "$TARGET_DIR/include"

# --- Bibliotecas (.so) ---
# rcl (API C de ROS 2) y sus dependencias transitivas
LIBS=(
    # Core rcl
    librcl.so
    librcutils.so
    librcpputils.so
    librcl_logging_interface.so
    librcl_logging_spdlog.so
    librcl_yaml_param_parser.so
    libament_index_cpp.so
    libtracetools.so
    # RMW (middleware abstraction)
    librmw.so
    librmw_implementation.so
    librmw_fastrtps_cpp.so
    librmw_fastrtps_shared_cpp.so
    librmw_dds_common.so
    librmw_dds_common__rosidl_generator_c.so
    librmw_dds_common__rosidl_typesupport_c.so
    librmw_dds_common__rosidl_typesupport_fastrtps_c.so
    # DDS (Fast-RTPS)
    libfastrtps.so
    libfastcdr.so
    # rosidl (serializacion)
    librosidl_runtime_c.so
    librosidl_typesupport_c.so
    librosidl_typesupport_fastrtps_c.so
    librosidl_typesupport_fastrtps_cpp.so
    librosidl_typesupport_introspection_c.so
    # Tipos de mensaje: std_msgs (UInt8MultiArray)
    libstd_msgs__rosidl_generator_c.so
    libstd_msgs__rosidl_typesupport_c.so
    libstd_msgs__rosidl_typesupport_fastrtps_c.so
    libstd_msgs__rosidl_typesupport_introspection_c.so
    # Tipos de mensaje: builtin_interfaces, rcl_interfaces (dependencias transitivas)
    libbuiltin_interfaces__rosidl_generator_c.so
    libbuiltin_interfaces__rosidl_typesupport_fastrtps_c.so
    librcl_interfaces__rosidl_generator_c.so
    librcl_interfaces__rosidl_typesupport_c.so
    librcl_interfaces__rosidl_typesupport_fastrtps_c.so
)

echo "Copiando bibliotecas..."
copied=0
for lib in "${LIBS[@]}"; do
    if [ -f "$ROS2_DIR/lib/$lib" ]; then
        cp "$ROS2_DIR/lib/$lib" "$TARGET_DIR/lib/"
        ((copied++))
    else
        echo "  Warning: $lib no encontrada"
    fi
done
echo "  $copied bibliotecas copiadas"

# --- Headers ---
PACKAGES=(
    rcl
    rcutils
    rcpputils
    rcl_yaml_param_parser
    rcl_logging_interface
    rmw
    rosidl_runtime_c
    rosidl_typesupport_c
    rosidl_typesupport_interface
    std_msgs
    builtin_interfaces
    rcl_interfaces
)

echo "Copiando headers..."
copied=0
for pkg in "${PACKAGES[@]}"; do
    if [ -d "$ROS2_DIR/include/$pkg" ]; then
        cp -r "$ROS2_DIR/include/$pkg" "$TARGET_DIR/include/"
        ((copied++))
    else
        echo "  Warning: headers de $pkg no encontrados"
    fi
done
echo "  $copied paquetes de headers copiados"

echo ""
echo "ThirdParty configurado en: $TARGET_DIR"
echo "Libs: $(ls "$TARGET_DIR/lib/"*.so 2>/dev/null | wc -l) archivos"
echo "Headers: $(ls -d "$TARGET_DIR/include/"*/ 2>/dev/null | wc -l) paquetes"
