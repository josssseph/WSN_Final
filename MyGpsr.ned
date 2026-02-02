//
// Copyright (C) 2013 OpenSim Ltd.
//
// SPDX-License-Identifier: LGPL-3.0-or-later
//

// =============================================================================
// MyGpsr - Energy-Aware GPSR (EA-GPSR)
// =============================================================================
// Esta versión mejorada de GPSR considera la EFICIENCIA ENERGÉTICA además de
// la posición geográfica para seleccionar el siguiente salto.
//
// Fórmula de selección:
//   Score = α × (progreso_normalizado) + β × (energía_normalizada)
//
// Donde:
//   - α = distanceWeight (peso para la distancia, por defecto 0.7)
//   - β = energyWeight (peso para la energía, por defecto 0.3)
//   - progreso_normalizado = qué tan cerca está el vecino del destino
//   - energía_normalizada = nivel de batería del vecino (0.0 - 1.0)
//
// Beneficios:
//   - Evita agotar nodos con poca batería
//   - Distribuye la carga de tráfico más uniformemente
//   - Prolonga el tiempo de vida de la red
// =============================================================================

package inet.routing.mygpsr;

import inet.routing.contract.IManetRouting;

//
// This module provides Energy-Aware Greedy Perimeter Stateless Routing.
// Extends GPSR by considering residual energy in routing decisions.
//
simple MyGpsr like IManetRouting
{
    parameters:
        // properties
        @display("i=block/routing");

        // context parameters
        string interfaceTableModule;   // The path to the InterfaceTable module
        string routingTableModule = default("^.ipv4.routingTable");
        string networkProtocolModule = default("^.ipv4.ip");
        string outputInterface = default("wlan0");
        
        // =============================================================================
        // NUEVO: Módulo de energía (para obtener nivel de batería)
        // =============================================================================
        // Dejar vacío "" si el nodo NO tiene batería configurada
        // Ejemplos de rutas válidas:
        //   - "^.energyStorage" (si el nodo tiene un submódulo llamado energyStorage)
        //   - ".energyStorage" (ruta relativa)
        //   - "" (sin módulo de energía - usará valores por defecto)
        string energyStorageModule = default("");  // Ruta al módulo de energía (vacío = sin batería)

        // GPSR parameters
        string planarizationMode @enum("", "GG", "RNG") = default("GG");
        string interfaces = default("*");
        double beaconInterval @unit(s) = default(10s);
        double maxJitter @unit(s) = default(0.5 * beaconInterval);
        double neighborValidityInterval @unit(s) = default(4.5 * beaconInterval);
        int positionByteLength @unit(B) = default(2 * 4B);
        
        // =============================================================================
        // NUEVO: Parámetros de Energy-Aware Routing
        // =============================================================================
        // Activa o desactiva el modo Energy-Aware
        // - true: Considera distancia + energía (MyGpsr mejorado)
        // - false: Solo considera distancia (GPSR clásico)
        // Útil para comparar el rendimiento entre ambos algoritmos
        bool activeEnergyAware = default(true);
        
        // Peso para la distancia en la función de costo (0.0 - 1.0)
        // Valor alto = prioriza llegar rápido al destino
        double distanceWeight = default(0.7);
        
        // Peso para la energía en la función de costo (0.0 - 1.0)
        // Valor alto = prioriza nodos con más batería
        double energyWeight = default(0.3);
        
        // Umbral mínimo de energía para considerar un nodo como candidato (0.0 - 1.0)
        // Nodos con energía menor a este umbral serán evitados si hay alternativas
        double minEnergyThreshold = default(0.1);
        
        // =============================================================================
        // NUEVO: Parámetros de Energy-Aware Perimeter Routing
        // =============================================================================
        // Activa consideración de energía también en modo perimetral
        bool activePerimeterEnergyAware = default(true);
        
        // Umbral para salida anticipada del perímetro (0.0 - 1.0)
        // Si la distancia actual es menor que distancia_entrada * (1 - threshold), 
        // y hay un vecino con energía suficiente, salir a modo Greedy
        double perimeterEarlyExitThreshold = default(0.2);
        
        // Máximo de saltos permitidos en modo perimetral
        // Si se excede, se considera el paquete como no entregable
        int maxPerimeterHops = default(50);

        // visualization parameters
        bool displayBubbles = default(false);   // display bubble messages about changes in routing state for packets
        
        // =============================================================================
        // ESTADÍSTICAS Y SEÑALES PARA ANÁLISIS
        // =============================================================================
        // Estas señales permiten grabar métricas durante la simulación para
        // comparar el rendimiento entre GPSR Clásico y Energy-Aware
        // =============================================================================
        
        // Señal: Nivel de energía propio (emitida cada vez que se envía un beacon)
        @signal[selfEnergyLevel](type=double);
        @statistic[selfEnergy](title="Self Energy Level"; source=selfEnergyLevel; record=vector,stats; interpolationmode=sample-hold);
        
        // Señal: Score del vecino seleccionado (solo en modo Energy-Aware)
        @signal[selectedNeighborScore](type=double);
        @statistic[neighborScore](title="Selected Neighbor Score"; source=selectedNeighborScore; record=vector,stats; interpolationmode=sample-hold);
        
        // Señal: Energía del vecino seleccionado
        @signal[selectedNeighborEnergy](type=double);
        @statistic[neighborEnergy](title="Selected Neighbor Energy"; source=selectedNeighborEnergy; record=vector,stats; interpolationmode=sample-hold);
        
        // Señal: Contador de penalizaciones aplicadas (cuando energía < umbral)
        @signal[penaltyApplied](type=long);
        @statistic[penalties](title="Penalties Applied"; source=penaltyApplied; record=count,vector);
        
        // Señal: Número de vecinos candidatos válidos
        @signal[validCandidates](type=long);
        @statistic[candidates](title="Valid Candidates Count"; source=validCandidates; record=vector,stats);
        
        // Señal: Decisiones de routing tomadas
        @signal[routingDecision](type=long);
        @statistic[decisions](title="Routing Decisions"; source=routingDecision; record=count);
        
        // =============================================================================
        // NUEVO: Señales para Energy-Aware Perimeter
        // =============================================================================
        // Señal: Saltos en modo perimetral por paquete
        @signal[perimeterHops](type=long);
        @statistic[perimeterHopCount](title="Perimeter Hop Count"; source=perimeterHops; record=vector,stats,histogram);
        
        // Señal: Salida anticipada del perímetro (1=exitosa, 0=no aplicó)
        @signal[perimeterEarlyExit](type=long);
        @statistic[earlyExits](title="Perimeter Early Exits"; source=perimeterEarlyExit; record=count,vector);
        
        // Señal: Energía del vecino seleccionado en modo perimeter
        @signal[perimeterNeighborEnergy](type=double);
        @statistic[perimeterEnergy](title="Perimeter Neighbor Energy"; source=perimeterNeighborEnergy; record=vector,stats);
        
    gates:
        input ipIn;
        output ipOut;
}

