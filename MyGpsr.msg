//
// MyGpsr.msg
//

// Importamos definiciones básicas
import inet.common.INETDefs;
import inet.common.packet.chunk.Chunk;

// IMPORTANTE: Importamos el GPSR original para heredar de él
import inet.routing.gpsr.Gpsr; 

namespace inet;

// =============================================================================
// MyGpsrBeacon: Beacon mejorado
// =============================================================================
// Heredamos de "GpsrBeacon" (el original). 
// Así ya tenemos automáticamente 'address' y 'position'.
// Solo agregamos lo que falta: 'energyLevel'.
// =============================================================================
class MyGpsrBeacon extends GpsrBeacon
{
    double energyLevel; // Nivel de batería normalizado (0.0 a 1.0)
}

// NO redefinimos GpsrOption ni Enums, usamos los originales de INET.