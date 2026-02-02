# EA-GPSR: Energy-Aware Greedy Perimeter Stateless Routing

## Documentación Completa del Desarrollo

**Autor:** JCP Team
**Fecha:** Febrero 2026  
**Versión Final:** 2.0  
**Plataforma:** OMNeT++ 6.3.0 + INET 4.5

---

## Tabla de Contenidos

1. [Introducción y Motivación](#1-introducción-y-motivación)
2. [Arquitectura del Sistema](#2-arquitectura-del-sistema)
3. [Fase 1: Creación de Archivos Base](#3-fase-1-creación-de-archivos-base)
4. [Fase 2: Sistema de Energía en la Simulación](#4-fase-2-sistema-de-energía-en-la-simulación)
5. [Fase 3: Beacon con Información de Energía](#5-fase-3-beacon-con-información-de-energía)
6. [Fase 4: Implementación de EA-GPSR Greedy](#6-fase-4-implementación-de-ea-gpsr-greedy)
7. [Fase 5: Void Avoidance](#7-fase-5-void-avoidance)
8. [Fase 6: Fallback Graceful](#8-fase-6-fallback-graceful)
9. [Fase 7: Return to Sender](#9-fase-7-return-to-sender)
10. [Fase 8: Energy-Aware Perimeter](#10-fase-8-energy-aware-perimeter)
11. [Fase 9: Aislamiento del Modo Clásico](#11-fase-9-aislamiento-del-modo-clásico)
12. [Resumen de Funciones Implementadas](#12-resumen-de-funciones-implementadas)
13. [Configuración y Uso](#13-configuración-y-uso)
14. [Conclusiones](#14-conclusiones)

---

## 1. Introducción y Motivación

### 1.1 Problema del GPSR Clásico

El protocolo **GPSR (Greedy Perimeter Stateless Routing)** es un algoritmo de enrutamiento geográfico ampliamente utilizado en redes ad-hoc móviles (MANETs) y redes de sensores inalámbricos (WSN). Su funcionamiento se basa en:

1. **Modo Greedy:** Seleccionar el vecino más cercano al destino
2. **Modo Perimeter:** Cuando no hay vecino más cercano, usar Face Routing

**Limitación crítica:** GPSR ignora completamente el estado de energía de los nodos, lo que causa:

- Sobrecarga de nodos con buena conectividad (mueren prematuramente)
- Rutas que atraviesan nodos con batería casi agotada
- Particionamiento de red cuando nodos críticos mueren
- Reducción del tiempo de vida útil de la red

### 1.2 Solución Propuesta: EA-GPSR

**EA-GPSR (Energy-Aware GPSR)** extiende el protocolo original incorporando:

```
Score = α × (progreso hacia destino) + β × (energía residual)
```

Donde:
- `α` = peso de la distancia (distanceWeight)
- `β` = peso de la energía (energyWeight)
- Típicamente: α = 0.05, β = 0.95 (priorizando energía)

### 1.3 Objetivos del Desarrollo

1. ✅ Crear versión Energy-Aware de GPSR
2. ✅ Mantener compatibilidad con GPSR clásico (modo switchable)
3. ✅ Implementar Void Avoidance (evitar nodos con poca energía)
4. ✅ Implementar Fallback Graceful (usar nodo débil si no hay alternativa)
5. ✅ Implementar Return to Sender (propagar "no puedo" hacia atrás)
6. ✅ Extender Energy-Awareness al modo Perimeter

---

## 2. Arquitectura del Sistema

### 2.1 Archivos del Proyecto

```
inet4.5/src/inet/routing/mygpsr/
├── MyGpsr.cc           # Implementación principal (~1700 líneas)
├── MyGpsr.h            # Declaraciones de clase
├── MyGpsr.ned          # Definición de módulo OMNeT++
└── MyGpsrBeacon.msg    # Definición del mensaje beacon
```

### 2.2 Dependencias

```
┌─────────────────────────────────────────────────────────┐
│                      Nodo de Red                        │
├─────────────────────────────────────────────────────────┤
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────────┐ │
│  │   MyGpsr    │←→│ IMobility   │  │ SimpleEpEnergy  │ │
│  │  (routing)  │  │ (position)  │  │    Storage      │ │
│  └──────┬──────┘  └─────────────┘  └────────┬────────┘ │
│         │                                    │          │
│         │         ┌─────────────┐            │          │
│         └────────→│  IEpEnergy  │←───────────┘          │
│                   │   Storage   │                       │
│                   └─────────────┘                       │
└─────────────────────────────────────────────────────────┘
```

---

## 3. Fase 1: Creación de Archivos Base

### 3.1 Copia Inicial de Gpsr.cc → MyGpsr.cc

El primer paso fue copiar el archivo original `Gpsr.cc` de INET y renombrarlo:

```bash
cd /home/josssseph/Omnetpp/omnetpp-6.3.0/samples/inet4.5/src/inet/routing/gpsr/
cp Gpsr.cc ../mygpsr/MyGpsr.cc
cp Gpsr.h ../mygpsr/MyGpsr.h
cp Gpsr.ned ../mygpsr/MyGpsr.ned
```

### 3.2 Cambios en MyGpsr.h

Se añadieron las siguientes declaraciones al archivo header:

```cpp
// ============================================
// NUEVAS INCLUSIONES
// ============================================
#include "inet/power/contract/IEpEnergyStorage.h"
using namespace inet::power;

// ============================================
// NUEVOS MIEMBROS DE CLASE
// ============================================
class INET_API MyGpsr : public RoutingProtocolBase, /* ... */ {
  protected:
    // --- Parámetros Energy-Aware ---
    bool activeEnergyAware;           // Switch principal del modo EA
    double distanceWeight;            // Peso α para distancia
    double energyWeight;              // Peso β para energía
    double minEnergyThreshold;        // Umbral mínimo de energía (30%)
    
    // --- Parámetros Energy-Aware Perimeter ---
    bool activePerimeterEnergyAware;  // Switch para EA en Perimeter
    double perimeterEarlyExitThreshold;
    int maxPerimeterHops;
    
    // --- Tracking de Perimeter ---
    int currentPerimeterHopCount;
    double perimeterEntryDistance;
    
    // --- Módulo de Energía ---
    IEpEnergyStorage *energyStorage = nullptr;
    
    // --- Tabla de Energía de Vecinos ---
    std::map<L3Address, double> neighborEnergyTable;
    
    // --- Señales para Estadísticas ---
    static simsignal_t selfEnergyLevelSignal;
    static simsignal_t selectedNeighborScoreSignal;
    static simsignal_t selectedNeighborEnergySignal;
    static simsignal_t penaltyAppliedSignal;
    static simsignal_t validCandidatesSignal;
    static simsignal_t routingDecisionSignal;
    static simsignal_t perimeterHopsSignal;
    static simsignal_t perimeterEarlyExitSignal;
    static simsignal_t perimeterNeighborEnergySignal;
    
    // --- Nuevas Funciones ---
    double getSelfEnergyLevel() const;
    double getNeighborEnergyLevel(const L3Address& address) const;
    double calculateNeighborScore(const L3Address& neighborAddress,
                                  const Coord& destinationPosition,
                                  double currentDistanceToDestination) const;
    void initPerimeterTracking(double entryDistance);
    bool shouldAttemptEarlyExit(double currentDistance) const;
    L3Address selectBestPerimeterNeighbor(const std::vector<L3Address>& candidates,
                                          const Coord& destinationPosition) const;
};
```

### 3.3 Cambios en MyGpsr.ned

Se definieron los nuevos parámetros configurables:

```ned
simple MyGpsr extends RoutingProtocolBase like IManetRouting
{
    parameters:
        // --- Parámetros GPSR originales ---
        string planarizationMode @enum("", "GG", "RNG") = default("GG");
        string interfaces = default("wlan0");
        double beaconInterval @unit(s) = default(10s);
        double maxJitter @unit(s) = default(0.5s);
        double neighborValidityInterval @unit(s) = default(30s);
        bool displayBubbles = default(false);
        string outputInterface = default("wlan0");
        int positionByteLength @unit(B) = default(8B);
        
        // --- Rutas a módulos ---
        string interfaceTableModule;
        string routingTableModule;
        string networkProtocolModule;
        string energyStorageModule = default("energyStorage");
        
        // =====================================================
        // NUEVOS PARÁMETROS ENERGY-AWARE
        // =====================================================
        
        // Switch principal: true = EA-GPSR, false = GPSR Clásico
        bool activeEnergyAware = default(true);
        
        // Pesos para el cálculo del score
        double distanceWeight = default(0.3);  // α
        double energyWeight = default(0.7);    // β
        
        // Umbral mínimo de energía para penalización suave
        double minEnergyThreshold = default(0.3);  // 30%
        
        // =====================================================
        // PARÁMETROS ENERGY-AWARE PERIMETER
        // =====================================================
        bool activePerimeterEnergyAware = default(true);
        double perimeterEarlyExitThreshold = default(0.2);  // 20%
        int maxPerimeterHops = default(20);
        
        // =====================================================
        // SEÑALES PARA ESTADÍSTICAS
        // =====================================================
        @signal[selfEnergyLevel](type=double);
        @signal[selectedNeighborScore](type=double);
        @signal[selectedNeighborEnergy](type=double);
        @signal[penaltyApplied](type=long);
        @signal[validCandidates](type=long);
        @signal[routingDecision](type=long);
        @signal[perimeterHops](type=long);
        @signal[perimeterEarlyExit](type=long);
        @signal[perimeterNeighborEnergy](type=double);
        
        // =====================================================
        // ESTADÍSTICAS GRABABLES
        // =====================================================
        @statistic[selfEnergyLevel](title="Self Energy Level"; 
                   source=selfEnergyLevel; record=vector,stats);
        @statistic[selectedNeighborScore](title="Selected Neighbor Score"; 
                   source=selectedNeighborScore; record=vector,stats);
        @statistic[selectedNeighborEnergy](title="Selected Neighbor Energy"; 
                   source=selectedNeighborEnergy; record=vector,stats);
        @statistic[penaltyApplied](title="Penalties Applied"; 
                   source=penaltyApplied; record=count,vector);
        @statistic[validCandidates](title="Valid Candidates"; 
                   source=validCandidates; record=vector,stats);
        @statistic[routingDecision](title="Routing Decisions"; 
                   source=routingDecision; record=count);
        @statistic[perimeterHops](title="Perimeter Hops"; 
                   source=perimeterHops; record=vector,stats);
        @statistic[perimeterEarlyExit](title="Early Exit Count"; 
                   source=perimeterEarlyExit; record=count);
        @statistic[perimeterNeighborEnergy](title="Perimeter Neighbor Energy"; 
                   source=perimeterNeighborEnergy; record=vector,stats);
        
    gates:
        input ipIn;
        output ipOut;
}
```

---

## 4. Fase 2: Sistema de Energía en la Simulación

### 4.1 ¿Por qué agregar energía?

Para que EA-GPSR funcione, cada nodo necesita:

1. **Conocer su propia energía** → Módulo `SimpleEpEnergyStorage`
2. **Consumir energía al transmitir** → Módulo `StateBasedEpEnergyConsumer`
3. **Anunciar su energía a vecinos** → Beacons modificados

### 4.2 Configuración del Módulo de Energía

En el archivo `.ini` de simulación se añadió:

```ini
# ============================================
# CONFIGURACIÓN DE ENERGÍA PARA CADA NODO
# ============================================

# Módulo de almacenamiento de energía
**.hasStatus = true
**.energyStorage.typename = "SimpleEpEnergyStorage"

# Capacidad nominal de batería (en Julios)
**.energyStorage.nominalCapacity = 10000J

# Energía inicial (puede variar por nodo)
**.node[0].energyStorage.initialCapacity = 10000J   # 100%
**.node[1].energyStorage.initialCapacity = 8000J    # 80%
**.node[2].energyStorage.initialCapacity = 2000J    # 20%
**.node[3].energyStorage.initialCapacity = 500J     # 5%

# Consumidor de energía basado en estado
**.energyConsumer.typename = "StateBasedEpEnergyConsumer"

# Consumo por estado de la radio
**.energyConsumer.offPowerConsumption = 0mW
**.energyConsumer.sleepPowerConsumption = 1mW
**.energyConsumer.switchingPowerConsumption = 5mW
**.energyConsumer.receiverIdlePowerConsumption = 2mW
**.energyConsumer.receiverBusyPowerConsumption = 5mW
**.energyConsumer.receiverReceivingPowerConsumption = 10mW
**.energyConsumer.transmitterIdlePowerConsumption = 2mW
**.energyConsumer.transmitterTransmittingPowerConsumption = 100mW
```

### 4.3 Estructura del Nodo en NED

```ned
module WirelessHost extends NodeBase
{
    parameters:
        @display("i=device/cellphone");
        
    submodules:
        // Módulo de energía
        energyStorage: SimpleEpEnergyStorage {
            @display("p=100,400");
        }
        
        // Consumidor de energía
        energyConsumer: StateBasedEpEnergyConsumer {
            @display("p=200,400");
        }
        
        // Protocolo de enrutamiento
        routing: MyGpsr {
            @display("p=300,300");
        }
        
        // ... otros módulos
}
```

### 4.4 Conexión en MyGpsr.cc (initialize)

```cpp
void MyGpsr::initialize(int stage)
{
    if (stage == INITSTAGE_LOCAL) {
        // ... código existente ...
        
        // Intentar obtener referencia al módulo de energía
        const char *energyStoragePath = par("energyStorageModule");
        cModule *energyModule = nullptr;
        
        if (energyStoragePath != nullptr && strlen(energyStoragePath) > 0) {
            if (energyStoragePath[0] == '^') {
                // Ruta relativa desde este módulo
                energyModule = this->getModuleByPath(energyStoragePath);
            } else {
                // Ruta simple - buscar como submódulo del host
                energyModule = host->getSubmodule(energyStoragePath);
            }
        }
        
        if (energyModule) {
            energyStorage = check_and_cast<IEpEnergyStorage *>(energyModule);
            EV_INFO << "Energy storage module FOUND: " 
                    << energyModule->getFullPath() << endl;
        } else {
            energyStorage = nullptr;
            EV_WARN << "Energy storage module NOT found. "
                    << "Using default energy values." << endl;
        }
    }
}
```

---

## 5. Fase 3: Beacon con Información de Energía

### 5.1 ¿Por qué crear MyGpsrBeacon.msg?

El beacon original de GPSR solo contiene:
- Dirección del nodo
- Posición geográfica

**Para EA-GPSR necesitamos añadir el nivel de energía.**

### 5.2 Contenido de MyGpsrBeacon.msg

```msg
// ============================================
// MyGpsrBeacon.msg
// Beacon extendido con información de energía
// ============================================

import inet.common.INETDefs;
import inet.common.geometry.common.Coord;
import inet.networklayer.common.L3Address;

namespace inet;

// Beacon que incluye nivel de energía del nodo emisor
class MyGpsrBeacon extends FieldsChunk
{
    L3Address address;      // Dirección del nodo
    Coord position;         // Posición geográfica
    double energyLevel;     // Nivel de energía (0.0 - 1.0) ← NUEVO
}
```

### 5.3 Creación del Beacon (createBeacon)

```cpp
const Ptr<MyGpsrBeacon> MyGpsr::createBeacon()
{
    const auto& beacon = makeShared<MyGpsrBeacon>();
    
    // Datos originales
    beacon->setAddress(getSelfAddress());
    beacon->setPosition(mobility->getCurrentPosition());
    
    // NUEVO: Incluir nivel de energía
    double myEnergy = getSelfEnergyLevel();
    beacon->setEnergyLevel(myEnergy);
    
    // Emitir estadística
    emit(selfEnergyLevelSignal, myEnergy);
    
    // Tamaño: dirección + posición + energía (8 bytes para double)
    beacon->setChunkLength(B(
        getSelfAddress().getAddressType()->getAddressByteLength() + 
        positionByteLength + 
        8  // bytes para energyLevel
    ));
    
    return beacon;
}
```

### 5.4 Procesamiento del Beacon (processBeacon)

```cpp
void MyGpsr::processBeacon(Packet *packet)
{
    const auto& beacon = packet->peekAtFront<MyGpsrBeacon>();
    
    L3Address senderAddress = beacon->getAddress();
    Coord senderPosition = beacon->getPosition();
    double senderEnergy = beacon->getEnergyLevel();  // NUEVO
    
    // Guardar posición (como siempre)
    neighborPositionTable.setPosition(senderAddress, senderPosition);
    
    // NUEVO: Guardar energía del vecino
    neighborEnergyTable[senderAddress] = senderEnergy;
    
    delete packet;
}
```

### 5.5 Diagrama de Flujo de Beacons

```
┌─────────────────────────────────────────────────────────────────┐
│                     CICLO DE BEACONS                            │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│   Nodo A                              Nodo B                    │
│   ┌──────┐                            ┌──────┐                  │
│   │ 85%  │                            │ 45%  │                  │
│   └──┬───┘                            └──┬───┘                  │
│      │                                   │                      │
│      │  ┌─────────────────────────┐      │                      │
│      ├─→│ Beacon: {A, pos, 0.85} │─────→│                      │
│      │  └─────────────────────────┘      │                      │
│      │                                   │                      │
│      │  neighborEnergyTable[A] = 0.85    │                      │
│      │                                   │                      │
│      │  ┌─────────────────────────┐      │                      │
│      │←─│ Beacon: {B, pos, 0.45} │←─────┤                      │
│      │  └─────────────────────────┘      │                      │
│      │                                   │                      │
│   neighborEnergyTable[B] = 0.45          │                      │
│      │                                   │                      │
└──────┴───────────────────────────────────┴──────────────────────┘
```

---

## 6. Fase 4: Implementación de EA-GPSR Greedy

### 6.1 Función: getSelfEnergyLevel()

**Propósito:** Obtener el nivel de batería propio (0.0 - 1.0)

```cpp
double MyGpsr::getSelfEnergyLevel() const
{
    if (energyStorage == nullptr) {
        return 1.0;  // Sin módulo = batería llena
    }
    
    J residualEnergy = energyStorage->getResidualEnergyCapacity();
    J nominalEnergy = energyStorage->getNominalEnergyCapacity();
    
    if (nominalEnergy.get() <= 0) {
        return 1.0;  // Evitar división por cero
    }
    
    double energyLevel = residualEnergy.get() / nominalEnergy.get();
    
    // Limitar a rango [0.0, 1.0]
    return std::max(0.0, std::min(1.0, energyLevel));
}
```

**Pseudocódigo:**
```
FUNCIÓN getSelfEnergyLevel():
    SI no hay módulo de energía:
        RETORNAR 1.0 (batería llena por defecto)
    
    energíaRestante ← módulo.getResidualEnergyCapacity()
    energíaNominal ← módulo.getNominalEnergyCapacity()
    
    SI energíaNominal <= 0:
        RETORNAR 1.0
    
    nivel ← energíaRestante / energíaNominal
    RETORNAR clamp(nivel, 0.0, 1.0)
```

### 6.2 Función: getNeighborEnergyLevel()

**Propósito:** Obtener el nivel de energía de un vecino (recibido via beacon)

```cpp
double MyGpsr::getNeighborEnergyLevel(const L3Address& address) const
{
    auto it = neighborEnergyTable.find(address);
    if (it != neighborEnergyTable.end()) {
        return it->second;
    }
    return 0.5;  // Valor por defecto si no conocemos
}
```

**Pseudocódigo:**
```
FUNCIÓN getNeighborEnergyLevel(dirección):
    SI dirección está en tablaEnergíaVecinos:
        RETORNAR tablaEnergíaVecinos[dirección]
    SINO:
        RETORNAR 0.5 (valor conservador por defecto)
```

### 6.3 Función: calculateNeighborScore()

**Propósito:** Calcular el score combinado distancia+energía

**Fórmula Matemática:**
$$Score = \alpha \times progress + \beta \times energy$$

Donde:
- $progress = \frac{d_{actual} - d_{vecino}}{d_{actual}}$ (normalizado 0-1)
- $energy$ = nivel de batería del vecino (0-1)

```cpp
double MyGpsr::calculateNeighborScore(
    const L3Address& neighborAddress,
    const Coord& destinationPosition,
    double currentDistanceToDestination) const
{
    // Posición y distancia del vecino
    Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
    double neighborDistance = (destinationPosition - neighborPosition).length();
    
    // Calcular progreso normalizado
    double progress = 0.0;
    if (currentDistanceToDestination > 0) {
        progress = (currentDistanceToDestination - neighborDistance) 
                   / currentDistanceToDestination;
        progress = std::max(0.0, std::min(1.0, progress));
    }
    
    // Obtener energía del vecino
    double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
    
    // Score combinado
    double score = (distanceWeight * progress) + (energyWeight * neighborEnergy);
    
    return score;
}
```

**Pseudocódigo:**
```
FUNCIÓN calculateNeighborScore(vecino, posDestino, distActual):
    posVecino ← tablaPosiconesVecinos[vecino]
    distVecino ← distancia(posDestino, posVecino)
    
    // Progreso: qué tanto nos acerca al destino
    progreso ← (distActual - distVecino) / distActual
    progreso ← clamp(progreso, 0.0, 1.0)
    
    energía ← getNeighborEnergyLevel(vecino)
    
    // Score combinado ponderado
    score ← α × progreso + β × energía
    
    RETORNAR score
```

### 6.4 Ejemplo Visual de Cálculo de Score

```
Escenario:
- Nodo actual está a 100m del destino
- Vecino A: 80m del destino, 90% batería
- Vecino B: 60m del destino, 20% batería

Con α=0.05, β=0.95:

Vecino A:
  progreso = (100-80)/100 = 0.20
  score = 0.05×0.20 + 0.95×0.90 = 0.01 + 0.855 = 0.865 ✓

Vecino B:
  progreso = (100-60)/100 = 0.40
  score = 0.05×0.40 + 0.95×0.20 = 0.02 + 0.19 = 0.21

→ Se selecciona Vecino A (mayor score) aunque está más lejos
```

---

## 7. Fase 5: Void Avoidance

### 7.1 Motivación

**Problema:** Incluso con el sistema de score, un nodo con 5% de batería podría ser seleccionado si está muy cerca del destino.

**Solución:** Implementar dos niveles de Void Avoidance:

1. **ABSOLUTO:** Rechazar cualquier vecino con <10% de batería
2. **RELATIVO:** Rechazar vecinos con <50% de nuestra energía

### 7.2 Void Avoidance ABSOLUTO

```cpp
// Umbral crítico: 10%
const double criticalEnergyThreshold = 0.1;

for (auto& neighborAddress : neighborAddresses) {
    double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
    
    // VOID AVOIDANCE ABSOLUTO
    if (neighborEnergy < criticalEnergyThreshold) {
        EV_INFO << "[EA-GPSR] DISCARDED " << neighborAddress 
                << " | energy=" << (neighborEnergy*100) << "% (CRITICAL)" << endl;
        discardedCount++;
        continue;  // NO considerar este vecino
    }
    
    // ... resto del procesamiento
}
```

**Pseudocódigo:**
```
CONSTANTE UMBRAL_CRÍTICO = 0.10  // 10%

PARA CADA vecino EN listaVecinos:
    energíaVecino ← getNeighborEnergyLevel(vecino)
    
    SI energíaVecino < UMBRAL_CRÍTICO:
        // Nodo casi muerto - DESCARTAR
        LOG("DESCARTADO: " + vecino + " (energía crítica)")
        descartados++
        CONTINUAR
    
    // Procesar vecino normalmente...
```

### 7.3 Void Avoidance RELATIVO

**Concepto:** Si nosotros tenemos 80% de batería, no queremos enviar a un vecino con 30% porque probablemente morirá antes que nosotros, creando una ruta inestable.

```cpp
// Obtener nuestra energía
double selfEnergy = getSelfEnergyLevel();
const double relativeThresholdRatio = 0.5;  // 50%
double relativeThreshold = selfEnergy * relativeThresholdRatio;

for (auto& neighborAddress : neighborAddresses) {
    double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
    
    // VOID AVOIDANCE RELATIVO
    // Solo aplicar si nosotros tenemos buena energía (>30%)
    if (selfEnergy > minEnergyThreshold && neighborEnergy < relativeThreshold) {
        EV_INFO << "[EA-GPSR] DISCARDED " << neighborAddress 
                << " | energy=" << (neighborEnergy*100) 
                << "% (RELATIVE - below 50% of self)" << endl;
        discardedCount++;
        continue;
    }
    
    // ... resto del procesamiento
}
```

**Pseudocódigo:**
```
CONSTANTE RATIO_RELATIVO = 0.50  // 50% de nuestra energía

miEnergía ← getSelfEnergyLevel()
umbralRelativo ← miEnergía × RATIO_RELATIVO

PARA CADA vecino EN listaVecinos:
    energíaVecino ← getNeighborEnergyLevel(vecino)
    
    // Solo aplicar si nosotros tenemos buena energía
    SI miEnergía > 0.30 Y energíaVecino < umbralRelativo:
        LOG("DESCARTADO: " + vecino + " (energía relativa baja)")
        descartados++
        CONTINUAR
    
    // Procesar vecino normalmente...
```

### 7.4 Diagrama de Decisión de Void Avoidance

```
                    ┌─────────────────────┐
                    │   Evaluar Vecino    │
                    └──────────┬──────────┘
                               │
                    ┌──────────▼──────────┐
                    │ energía < 10%?      │
                    └──────────┬──────────┘
                         │           │
                        SÍ          NO
                         │           │
              ┌──────────▼───┐  ┌────▼────────────────┐
              │  DESCARTAR   │  │ miEnergía > 30%?    │
              │  (Crítico)   │  └─────────┬───────────┘
              └──────────────┘       │           │
                                    SÍ          NO
                                     │           │
                          ┌──────────▼──────┐ ┌──▼──────────┐
                          │ energíaVecino   │ │  ACEPTAR    │
                          │ < 50% de mí?    │ │  (sin check │
                          └────────┬────────┘ │   relativo) │
                              │         │     └─────────────┘
                             SÍ        NO
                              │         │
                   ┌──────────▼───┐ ┌───▼─────────┐
                   │  DESCARTAR   │ │   ACEPTAR   │
                   │  (Relativo)  │ │  candidato  │
                   └──────────────┘ └─────────────┘
```

---

## 8. Fase 6: Fallback Graceful

### 8.1 Problema

Si **todos** los vecinos son descartados por Void Avoidance, el paquete se perdería. Necesitamos un mecanismo de respaldo.

### 8.2 Solución: Fallback Graceful

Siempre guardamos el vecino con mayor energía como "backup". Si no hay candidatos válidos, usamos el backup (aunque tenga poca energía) como último recurso.

```cpp
// FALLBACK: Guardar el de mayor energía como backup
L3Address backupNeighbor;
double backupEnergy = -1.0;
double backupScore = -1.0;

for (auto& neighborAddress : neighborAddresses) {
    double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
    double score = calculateNeighborScore(...);
    
    // Siempre actualizar backup si este tiene más energía
    if (neighborEnergy > backupEnergy) {
        backupEnergy = neighborEnergy;
        backupNeighbor = neighborAddress;
        backupScore = score;
    }
    
    // ... void avoidance checks ...
}

// Si no hay candidatos válidos, usar backup
if (bestNeighbor.isUnspecified() && !backupNeighbor.isUnspecified()) {
    if (backupEnergy > 0.01) {  // Solo si no está muerto
        bestNeighbor = backupNeighbor;
        EV_WARN << "[EA-GPSR] FALLBACK ACTIVATED! Using " << backupNeighbor 
                << " | energy=" << (backupEnergy*100) << "%" << endl;
    }
}
```

**Pseudocódigo:**
```
backup ← NULL
energíaBackup ← -1

PARA CADA vecino EN listaVecinos:
    energía ← getNeighborEnergyLevel(vecino)
    
    // Siempre guardar el de mayor energía
    SI energía > energíaBackup:
        backup ← vecino
        energíaBackup ← energía
    
    // Void Avoidance checks...
    SI (void avoidance lo descarta):
        CONTINUAR
    
    // Actualizar mejor candidato...

// Al final, si no hay candidato válido
SI mejorCandidato ES NULL Y backup NO ES NULL:
    SI energíaBackup > 0.01:  // No está muerto
        mejorCandidato ← backup
        LOG("FALLBACK activado: usando " + backup)
```

---

## 9. Fase 7: Return to Sender

### 9.1 Problema de la Cadena

Considerar este escenario:

```
    Source ──→ Node1 ──→ Node2 ──→ Node3 ──→ Destination
                            │
                            └── Node3 no puede avanzar
                                (todos sus vecinos tienen poca energía)
```

**Sin Return to Sender:** El paquete se pierde en Node3.

**Con Return to Sender:** Node3 devuelve el paquete a Node2, quien intenta una ruta alternativa.

### 9.2 Implementación

#### 9.2.1 Detección de Paquete Devuelto

```cpp
L3Address senderAddress = gpsrOption->getSenderAddress();
L3Address excludedNeighbor;  // Vecino a excluir

if (!senderAddress.isUnspecified() && activeEnergyAware) {
    Coord senderPosition = neighborPositionTable.getPosition(senderAddress);
    double senderDistance = (destinationPosition - senderPosition).length();
    
    // Si el sender está MÁS CERCA del destino que nosotros,
    // significa que nos DEVOLVIÓ el paquete
    if (senderDistance < currentDistance) {
        excludedNeighbor = senderAddress;
        EV_WARN << "[EA-GPSR] RETURNED PACKET detected! " 
                << senderAddress << " couldn't forward" << endl;
    }
}
```

#### 9.2.2 Return to Sender cuando no hay ruta

```cpp
if (bestNeighbor.isUnspecified()) {
    // Verificar si hay ALGÚN vecino viable (excluyendo sender y excluido)
    bool hasViableNeighbor = false;
    
    for (const auto& neighborAddress : allNeighbors) {
        if (neighborAddress == senderAddress || 
            neighborAddress == excludedNeighbor) {
            continue;
        }
        
        double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
        bool hasAbsoluteEnergy = neighborEnergy > 0.1;
        bool hasRelativeEnergy = (selfEnergy <= 0.3) || 
                                 (neighborEnergy >= relativeThreshold);
        
        if (hasAbsoluteEnergy && hasRelativeEnergy) {
            hasViableNeighbor = true;
            break;
        }
    }
    
    // Si NO hay vecinos viables y tenemos sender, devolver
    if (!hasViableNeighbor && !senderAddress.isUnspecified()) {
        EV_WARN << "[EA-GPSR] RETURN TO SENDER! No viable path, "
                << "returning to " << senderAddress << endl;
        return senderAddress;
    }
}
```

### 9.3 Pseudocódigo Completo de Return to Sender

```
FUNCIÓN findGreedyRoutingNextHop(...):
    sender ← gpsrOption.getSenderAddress()
    vecinoExcluido ← NULL
    
    // PASO 1: Detectar si es paquete devuelto
    SI sender NO ES NULL Y activeEnergyAware:
        distSender ← distancia(sender, destino)
        SI distSender < distanciaActual:
            // Sender está más cerca del destino → nos devolvió el paquete
            vecinoExcluido ← sender
            LOG("Paquete devuelto detectado")
    
    // PASO 2: Buscar mejor vecino (excluyendo el que devolvió)
    mejorVecino ← NULL
    PARA CADA vecino EN listaVecinos:
        SI vecino = vecinoExcluido:
            CONTINUAR  // Excluir
        
        // ... evaluación normal con Void Avoidance ...
    
    // PASO 3: Si no hay ruta, intentar Return to Sender
    SI mejorVecino ES NULL Y activeEnergyAware:
        hayVecinoViable ← FALSO
        
        PARA CADA vecino EN todosLosVecinos:
            SI vecino = sender O vecino = vecinoExcluido:
                CONTINUAR
            
            energía ← getNeighborEnergyLevel(vecino)
            SI energía > 0.1 Y (miEnergía <= 0.3 O energía >= umbralRelativo):
                hayVecinoViable ← VERDADERO
                ROMPER
        
        SI NO hayVecinoViable Y sender NO ES NULL:
            LOG("RETURN TO SENDER: " + sender)
            RETORNAR sender
    
    // PASO 4: Si hay vecinos viables pero ninguno hace progreso → Perimeter
    SI mejorVecino ES NULL:
        gpsrOption.setRoutingMode(PERIMETER)
        RETORNAR findPerimeterRoutingNextHop(...)
    
    RETORNAR mejorVecino
```

### 9.4 Diagrama de Flujo de Return to Sender

```
┌─────────────────────────────────────────────────────────────────────┐
│                    RETURN TO SENDER FLOW                            │
├─────────────────────────────────────────────────────────────────────┤
│                                                                     │
│   Paquete llega a Node3                                            │
│          │                                                          │
│          ▼                                                          │
│   ┌──────────────────┐                                             │
│   │ ¿Sender (Node2)  │                                             │
│   │ está más cerca   │                                             │
│   │ del destino?     │                                             │
│   └────────┬─────────┘                                             │
│       NO   │   SÍ                                                  │
│            │   │                                                    │
│            │   ▼                                                    │
│            │   ┌──────────────────────┐                            │
│            │   │ PAQUETE DEVUELTO!    │                            │
│            │   │ Excluir Node2 de     │                            │
│            │   │ candidatos           │                            │
│            │   └──────────────────────┘                            │
│            │                                                        │
│            ▼                                                        │
│   ┌──────────────────────────────┐                                 │
│   │ Buscar mejor vecino          │                                 │
│   │ (con Void Avoidance)         │                                 │
│   └────────────┬─────────────────┘                                 │
│                │                                                    │
│       ┌────────┴────────┐                                          │
│   Encontrado        No encontrado                                  │
│       │                 │                                           │
│       ▼                 ▼                                           │
│   ┌────────┐    ┌───────────────────┐                              │
│   │ Enviar │    │ ¿Hay ALGÚN vecino │                              │
│   │ a él   │    │ viable (que no    │                              │
│   └────────┘    │ sea sender)?      │                              │
│                 └─────────┬─────────┘                              │
│                      │         │                                    │
│                     SÍ        NO                                   │
│                      │         │                                    │
│                      ▼         ▼                                    │
│              ┌───────────┐ ┌─────────────────────┐                 │
│              │ Cambiar a │ │ RETURN TO SENDER!   │                 │
│              │ Perimeter │ │ Devolver a Node2    │                 │
│              └───────────┘ └─────────────────────┘                 │
│                                     │                               │
│                                     ▼                               │
│                            Node2 recibe el paquete                 │
│                            con excludedNeighbor = Node3            │
│                            e intenta ruta alternativa              │
│                                                                     │
└─────────────────────────────────────────────────────────────────────┘
```

### 9.5 Decisión Fallback vs Return to Sender

Cuando todos los vecinos son descartados, hay que decidir:

1. **FALLBACK:** Usar el vecino de mayor energía aunque sea poca
2. **RETURN TO SENDER:** Devolver al sender para que busque otra ruta

**Criterio de decisión:**

```cpp
bool backupIsTooWeak = (selfEnergy > minEnergyThreshold && 
                        backupEnergy < relativeThreshold);
bool canReturnToSender = !senderAddress.isUnspecified();

if (backupIsTooWeak && canReturnToSender) {
    // NO activar Fallback - preferir Return to Sender
    EV_WARN << "[EA-GPSR] FALLBACK SKIPPED! "
            << "Backup has low relative energy. "
            << "Will Return to Sender." << endl;
}
else if (backupEnergy > 0.01) {
    // Usar Fallback
    bestNeighbor = backupNeighbor;
    EV_WARN << "[EA-GPSR] FALLBACK ACTIVATED!" << endl;
}
```

**Pseudocódigo:**
```
// Decidir entre Fallback y Return to Sender
backupMuyDébil ← miEnergía > 0.30 Y energíaBackup < umbralRelativo
puedoRetornar ← sender NO ES NULL

SI backupMuyDébil Y puedoRetornar:
    // El backup va a morir pronto, mejor devolver
    // para que el sender busque alternativa
    LOG("Fallback saltado - Return to Sender preferido")
    // (mejorVecino queda NULL → activará Return to Sender)
    
SINO SI energíaBackup > 0.01:
    // El backup tiene algo de energía, usarlo
    mejorVecino ← backup
    LOG("Fallback activado")
```

---

## 10. Fase 8: Energy-Aware Perimeter

### 10.1 Mejoras al Modo Perimeter

Cuando el modo Greedy falla (no hay vecino más cercano al destino), GPSR entra en modo Perimeter usando Face Routing. EA-GPSR añade las siguientes mejoras:

1. **Early Exit:** Salir del perimeter antes si estamos más cerca del destino
2. **Energy-Aware Selection:** Entre candidatos válidos, preferir el de mayor energía
3. **Hop Limit:** Evitar loops infinitos con un límite de saltos
4. **Alternative Route:** Si el grafo planar falla, intentar cualquier vecino

### 10.2 Función: initPerimeterTracking()

```cpp
void MyGpsr::initPerimeterTracking(double entryDistance)
{
    perimeterEntryDistance = entryDistance;
    currentPerimeterHopCount = 0;
    EV_DEBUG << "Perimeter tracking initialized" << endl;
}
```

### 10.3 Función: shouldAttemptEarlyExit()

```cpp
bool MyGpsr::shouldAttemptEarlyExit(double currentDistance) const
{
    if (perimeterEntryDistance <= 0) {
        return false;
    }
    
    // Si estamos X% más cerca que al entrar, intentar salir
    double threshold = perimeterEntryDistance * (1.0 - perimeterEarlyExitThreshold);
    
    return currentDistance < threshold;
}
```

**Pseudocódigo:**
```
FUNCIÓN shouldAttemptEarlyExit(distanciaActual):
    SI distanciaEntrada <= 0:
        RETORNAR FALSO
    
    // umbral = 80% de la distancia de entrada (si threshold = 0.2)
    umbral ← distanciaEntrada × (1.0 - perimeterEarlyExitThreshold)
    
    RETORNAR distanciaActual < umbral
```

### 10.4 Función: selectBestPerimeterNeighbor()

```cpp
L3Address MyGpsr::selectBestPerimeterNeighbor(
    const std::vector<L3Address>& candidates,
    const Coord& destinationPosition) const
{
    if (candidates.empty()) {
        return L3Address();
    }
    
    // Si no está activo EA-Perimeter, retornar el primero
    if (!activePerimeterEnergyAware) {
        return candidates.front();
    }
    
    const double criticalEnergyThreshold = 0.1;
    
    L3Address bestCandidate;
    double bestEnergy = -1.0;
    
    // Backup para Fallback
    L3Address backupCandidate;
    double backupEnergy = -1.0;
    
    for (const auto& candidate : candidates) {
        double energy = getNeighborEnergyLevel(candidate);
        
        // Siempre guardar el de mayor energía como backup
        if (energy > backupEnergy) {
            backupEnergy = energy;
            backupCandidate = candidate;
        }
        
        // Void Avoidance: Descartar con energía crítica
        if (energy < criticalEnergyThreshold) {
            continue;
        }
        
        // Penalizar vecinos con energía baja
        double effectiveEnergy = energy;
        if (energy < minEnergyThreshold) {
            effectiveEnergy *= 0.5;
        }
        
        if (effectiveEnergy > bestEnergy) {
            bestEnergy = effectiveEnergy;
            bestCandidate = candidate;
        }
    }
    
    // Fallback si todos descartados
    if (bestCandidate.isUnspecified() && !backupCandidate.isUnspecified()) {
        bestCandidate = backupCandidate;
    }
    
    return bestCandidate;
}
```

### 10.5 Return to Sender en Perimeter

El Return to Sender también funciona en modo Perimeter:

```cpp
// En findPerimeterRoutingNextHop, si no hay ruta:
if (activePerimeterEnergyAware) {
    L3Address senderAddress = gpsrOption->getSenderAddress();
    if (!senderAddress.isUnspecified() && !allNeighbors.empty()) {
        // Verificar si hay algún vecino con energía
        bool hasAnyViableNeighbor = false;
        // ... verificación ...
        
        if (!hasAnyViableNeighbor) {
            EV_WARN << "[EA-PERIMETER] RETURN TO SENDER! " 
                    << "No viable neighbors, returning to " 
                    << senderAddress << endl;
            return senderAddress;
        }
    }
}
```

---

## 11. Fase 9: Aislamiento del Modo Clásico

### 11.1 Problema

Durante el desarrollo, las funcionalidades Energy-Aware (Return to Sender, bubbles, logs) se ejecutaban incluso cuando `activeEnergyAware = false`, lo que hacía que el modo "Clásico" no fuera realmente clásico.

### 11.2 Solución

Envolver todas las características Energy-Aware con condicionales:

#### En findGreedyRoutingNextHop:

```cpp
// Detección de paquete devuelto - SOLO en modo EA
if (!senderAddress.isUnspecified() && activeEnergyAware) {
    // ... lógica de exclusión ...
}

// Return to Sender - SOLO en modo EA
if (bestNeighbor.isUnspecified()) {
    if (activeEnergyAware) {
        // ... lógica de Return to Sender ...
    }
    
    // Cambiar a Perimeter (esto sí es común)
    gpsrOption->setRoutingMode(GPSR_PERIMETER_ROUTING);
    // ...
}
```

#### En findPerimeterRoutingNextHop:

```cpp
// Return to Sender en Perimeter - SOLO en modo EA
if (activePerimeterEnergyAware) {
    L3Address senderAddress = gpsrOption->getSenderAddress();
    if (!senderAddress.isUnspecified()) {
        // ... Return to Sender logic ...
    }
}
```

### 11.3 Comportamiento por Modo

| Característica | Clásico | Energy-Aware |
|---------------|---------|--------------|
| Selección por distancia | ✅ | ✅ |
| Selección por energía | ❌ | ✅ |
| Void Avoidance | ❌ | ✅ |
| Fallback Graceful | ❌ | ✅ |
| Return to Sender | ❌ | ✅ |
| Detección paquete devuelto | ❌ | ✅ |
| Early Exit (Perimeter) | ❌ | ✅ |
| Energy-Aware Perimeter | ❌ | ✅ |
| Bubble "Return to sender!" | ❌ | ✅ |

---

## 12. Resumen de Funciones Implementadas

### 12.1 Tabla de Funciones

| Función | Propósito | Líneas |
|---------|-----------|--------|
| `getSelfEnergyLevel()` | Obtener batería propia (0-1) | ~760-780 |
| `getNeighborEnergyLevel()` | Obtener batería de vecino | ~785-795 |
| `calculateNeighborScore()` | Calcular score combinado | ~800-840 |
| `initPerimeterTracking()` | Iniciar tracking perimeter | ~845-850 |
| `shouldAttemptEarlyExit()` | Verificar salida anticipada | ~855-870 |
| `selectBestPerimeterNeighbor()` | Selección EA en perimeter | ~875-940 |
| `findGreedyRoutingNextHop()` | Routing Greedy modificado | ~950-1155 |
| `findPerimeterRoutingNextHop()` | Routing Perimeter modificado | ~1160-1445 |
| `createBeacon()` | Crear beacon con energía | ~280-310 |
| `processBeacon()` | Procesar beacon, guardar energía | ~330-350 |

### 12.2 Algoritmo Completo de findGreedyRoutingNextHop

```
FUNCIÓN findGreedyRoutingNextHop(destino, gpsrOption):
    posActual ← getMiPosición()
    posDestino ← gpsrOption.getDestinationPosition()
    distActual ← distancia(posActual, posDestino)
    vecinos ← getTablaVecinos()
    
    // =====================================
    // DETECCIÓN DE PAQUETE DEVUELTO (solo EA)
    // =====================================
    sender ← gpsrOption.getSenderAddress()
    vecinoExcluido ← NULL
    
    SI activeEnergyAware Y sender NO ES NULL:
        distSender ← distancia(sender, posDestino)
        SI distSender < distActual:
            vecinoExcluido ← sender
            LOG("Paquete devuelto detectado")
    
    // =====================================
    // MODO CLÁSICO (solo distancia)
    // =====================================
    SI NO activeEnergyAware:
        mejorVecino ← NULL
        mejorDistancia ← distActual
        
        PARA CADA vecino EN vecinos:
            distVecino ← distancia(vecino, posDestino)
            SI distVecino < mejorDistancia:
                mejorDistancia ← distVecino
                mejorVecino ← vecino
        
        RETORNAR mejorVecino O cambiar a Perimeter
    
    // =====================================
    // MODO ENERGY-AWARE
    // =====================================
    miEnergía ← getSelfEnergyLevel()
    umbralRelativo ← miEnergía × 0.5  // 50% de mi energía
    
    mejorVecino ← NULL
    mejorScore ← -1
    
    backup ← NULL
    energíaBackup ← -1
    
    PARA CADA vecino EN vecinos:
        // Excluir vecino que devolvió paquete
        SI vecino = vecinoExcluido:
            CONTINUAR
        
        distVecino ← distancia(vecino, posDestino)
        
        // Solo considerar vecinos que nos acercan
        SI distVecino >= distActual:
            CONTINUAR
        
        energía ← getNeighborEnergyLevel(vecino)
        score ← calculateNeighborScore(vecino, posDestino, distActual)
        
        // Guardar backup (el de mayor energía)
        SI energía > energíaBackup:
            backup ← vecino
            energíaBackup ← energía
        
        // VOID AVOIDANCE ABSOLUTO
        SI energía < 0.10:  // < 10%
            descartados++
            CONTINUAR
        
        // VOID AVOIDANCE RELATIVO
        SI miEnergía > 0.30 Y energía < umbralRelativo:
            descartados++
            CONTINUAR
        
        // Penalización suave
        SI energía < 0.30:
            score ← score × 0.7
        
        SI score > mejorScore:
            mejorScore ← score
            mejorVecino ← vecino
    
    // =====================================
    // FALLBACK vs RETURN TO SENDER
    // =====================================
    SI mejorVecino ES NULL Y backup NO ES NULL:
        backupDébil ← miEnergía > 0.30 Y energíaBackup < umbralRelativo
        
        SI backupDébil Y sender NO ES NULL:
            // Preferir Return to Sender
            (no activar Fallback)
        SINO SI energíaBackup > 0.01:
            mejorVecino ← backup
    
    // =====================================
    // RETURN TO SENDER (si sigue sin ruta)
    // =====================================
    SI mejorVecino ES NULL:
        hayVecinoViable ← buscarVecinoViable(excluyendo sender y excluido)
        
        SI NO hayVecinoViable Y sender NO ES NULL:
            LOG("RETURN TO SENDER!")
            RETORNAR sender
        
        // Si hay vecinos viables pero ninguno hace progreso → Perimeter
        gpsrOption.setRoutingMode(PERIMETER)
        RETORNAR findPerimeterRoutingNextHop(...)
    
    RETORNAR mejorVecino
```

---

## 13. Configuración y Uso

### 13.1 Archivo omnetpp.ini

```ini
# ============================================
# CONFIGURACIÓN GPSR CLÁSICO
# ============================================
[Config GPSR_Clasico]
description = "GPSR original - solo distancia"

# Desactivar Energy-Aware
**.routing.activeEnergyAware = false
**.routing.activePerimeterEnergyAware = false

# Parámetros ignorados (pero definidos por compatibilidad)
**.routing.distanceWeight = 1.0
**.routing.energyWeight = 0.0

# ============================================
# CONFIGURACIÓN EA-GPSR COMPLETO
# ============================================
[Config EA_GPSR_Full]
description = "EA-GPSR - distancia + energía"

# Activar Energy-Aware en Greedy y Perimeter
**.routing.activeEnergyAware = true
**.routing.activePerimeterEnergyAware = true

# Pesos (priorizar energía)
**.routing.distanceWeight = 0.05
**.routing.energyWeight = 0.95

# Umbral para penalización suave
**.routing.minEnergyThreshold = 0.3  # 30%

# Perimeter
**.routing.perimeterEarlyExitThreshold = 0.2  # 20%
**.routing.maxPerimeterHops = 20

# ============================================
# ENERGÍA DE NODOS (ejemplo)
# ============================================
**.node[0].energyStorage.initialCapacity = 10000J  # 100%
**.node[1].energyStorage.initialCapacity = 8000J   # 80%
**.node[2].energyStorage.initialCapacity = 2000J   # 20%
**.node[3].energyStorage.initialCapacity = 500J    # 5%
**.node[4].energyStorage.initialCapacity = 10000J  # 100%
```

### 13.2 Ejecución de Simulación

```bash
# Ir al directorio de simulación
cd ~/Omnetpp/omnetpp-6.3.0/samples/inet4.5/showcases/routing/manet

# Ejecutar GPSR Clásico
./run -u Cmdenv -c GPSR_Clasico -r 0

# Ejecutar EA-GPSR
./run -u Cmdenv -c EA_GPSR_Full -r 0
```

### 13.3 Análisis de Resultados

Los archivos `.vec` y `.sca` contienen las estadísticas:

```bash
# Ver estadísticas de energía
grep "selfEnergyLevel" results/EA_GPSR_Full-0.vec

# Ver vecinos seleccionados
grep "selectedNeighborEnergy" results/EA_GPSR_Full-0.vec

# Ver saltos en perimeter
grep "perimeterHops" results/EA_GPSR_Full-0.vec
```

---

## 14. Conclusiones

### 14.1 Logros

✅ **Implementación completa de EA-GPSR** con score combinado distancia+energía

✅ **Void Avoidance dual:**
   - Absoluto: Rechaza nodos con <10% batería
   - Relativo: Rechaza nodos con <50% de nuestra energía

✅ **Fallback Graceful:** Usa nodo débil como último recurso

✅ **Return to Sender:** Propaga "no puedo" hacia atrás en la cadena

✅ **Energy-Aware Perimeter:** Mejoras al modo Face Routing

✅ **Aislamiento de modos:** GPSR Clásico funciona sin características EA

### 14.2 Beneficios Esperados

1. **Mayor tiempo de vida de red:** Balancea carga entre nodos
2. **Menos paquetes perdidos:** Evita nodos a punto de morir
3. **Rutas más estables:** Prefiere nodos con buena energía
4. **Recuperación ante fallos:** Return to Sender permite rutas alternativas

### 14.3 Trabajo Futuro

- [ ] Implementar predicción de consumo de energía
- [ ] Añadir métricas de calidad de enlace (RSSI)
- [ ] Optimizar umbrales dinámicamente según densidad de red
- [ ] Comparar rendimiento con otros protocolos (AODV, DSR)

---

## Apéndice A: Compilación

```bash
cd ~/Omnetpp/omnetpp-6.3.0/samples/inet4.5
source setenv
make -j$(nproc)
```

## Apéndice B: Archivos Modificados

| Archivo | Cambios |
|---------|---------|
| `MyGpsr.cc` | Implementación principal (~1700 líneas) |
| `MyGpsr.h` | Declaraciones de nuevos miembros |
| `MyGpsr.ned` | Parámetros configurables |
| `MyGpsrBeacon.msg` | Beacon con campo energyLevel |

---

**Fin del Documento**

*Generado: Febrero 2026*
