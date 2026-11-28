# Resultado del procesamiento de la nube de puntos LIDAR en el corredor frontal del AGV.
uint8 ZONE_CLEAR=0
uint8 ZONE_WARNING=1
uint8 ZONE_STOP=2

std_msgs/Header header
bool obstacle_detected
float64 min_distance_m     # distancia al punto mas cercano dentro del corredor (si no hay obstaculo = rango maximo)
uint8 zone                 # ZONE_CLEAR / ZONE_WARNING / ZONE_STOP
uint32 points_in_corridor
