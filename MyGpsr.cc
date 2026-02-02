//
// Copyright (C) 2013 OpenSim Ltd.
//
// SPDX-License-Identifier: LGPL-3.0-or-later
//


#include "inet/routing/mygpsr/MyGpsr.h"
#include "inet/routing/mygpsr/MyGpsr_m.h"  // Beacon con energía generado desde MyGpsr.msg

#include <algorithm>

#include "inet/common/INETUtils.h"
#include "inet/common/IProtocolRegistrationListener.h"
#include "inet/common/ModuleAccess.h"
#include "inet/common/ProtocolTag_m.h"
#include "inet/common/lifecycle/ModuleOperations.h"
#include "inet/linklayer/common/InterfaceTag_m.h"
#include "inet/networklayer/common/HopLimitTag_m.h"
#include "inet/networklayer/common/IpProtocolId_m.h"
#include "inet/networklayer/common/L3AddressTag_m.h"
#include "inet/networklayer/common/L3Tools.h"
#include "inet/networklayer/common/NextHopAddressTag_m.h"
#include "inet/networklayer/contract/IInterfaceTable.h"

#ifdef INET_WITH_IPv4
#include "inet/networklayer/ipv4/Ipv4Header_m.h"
#endif

#ifdef INET_WITH_IPv6
#include "inet/networklayer/ipv6/Ipv6ExtensionHeaders_m.h"
#include "inet/networklayer/ipv6/Ipv6InterfaceData.h"
#endif

#ifdef INET_WITH_NEXTHOP
#include "inet/networklayer/nexthop/NextHopForwardingHeader_m.h"
#endif

namespace inet {

Define_Module(MyGpsr);

// =============================================================================
// REGISTRO DE SEÑALES PARA ESTADÍSTICAS
// =============================================================================
// Estas señales se registran con OMNeT++ para poder emitir valores durante
// la simulación. Los nombres deben coincidir con los declarados en el .ned
// =============================================================================
simsignal_t MyGpsr::selfEnergyLevelSignal = registerSignal("selfEnergyLevel");
simsignal_t MyGpsr::selectedNeighborScoreSignal = registerSignal("selectedNeighborScore");
simsignal_t MyGpsr::selectedNeighborEnergySignal = registerSignal("selectedNeighborEnergy");
simsignal_t MyGpsr::penaltyAppliedSignal = registerSignal("penaltyApplied");
simsignal_t MyGpsr::validCandidatesSignal = registerSignal("validCandidates");
simsignal_t MyGpsr::routingDecisionSignal = registerSignal("routingDecision");

// Señales para Energy-Aware Perimeter
simsignal_t MyGpsr::perimeterHopsSignal = registerSignal("perimeterHops");
simsignal_t MyGpsr::perimeterEarlyExitSignal = registerSignal("perimeterEarlyExit");
simsignal_t MyGpsr::perimeterNeighborEnergySignal = registerSignal("perimeterNeighborEnergy");

static inline double determinant(double a1, double a2, double b1, double b2)
{
    return a1 * b2 - a2 * b1;
}

MyGpsr::MyGpsr()
{
}

MyGpsr::~MyGpsr()
{
    cancelAndDelete(beaconTimer);
    cancelAndDelete(purgeNeighborsTimer);
}

//
// module interface
//

void MyGpsr::initialize(int stage)
{
    if (stage == INITSTAGE_ROUTING_PROTOCOLS)
        addressType = getSelfAddress().getAddressType();

    RoutingProtocolBase::initialize(stage);

    if (stage == INITSTAGE_LOCAL) {
        // =============================================================================
        // MI CODIGO PERSONALIZADO - MyGpsr Energy-Aware (EA-GPSR)
        // =============================================================================
        // Esta versión mejorada de GPSR considera:
        // 1. Distancia geográfica al destino (como GPSR original)
        // 2. Nivel de energía residual de los vecinos (NUEVO)
        //
        // Fórmula: Score = α×progreso + β×energía
        // Donde α = distanceWeight, β = energyWeight
        // =============================================================================
        EV_INFO << "***********************************************" << endl;
        EV_INFO << "*** MyGpsr v2.0 - ENERGY-AWARE GPSR        ***" << endl;
        EV_INFO << "*** (Considera distancia + energía)        ***" << endl;
        EV_INFO << "***********************************************" << endl;
        
        // Gpsr parameters
        const char *planarizationModeString = par("planarizationMode");
        if (!strcmp(planarizationModeString, ""))
            planarizationMode = GPSR_NO_PLANARIZATION;
        else if (!strcmp(planarizationModeString, "GG"))
            planarizationMode = GPSR_GG_PLANARIZATION;
        else if (!strcmp(planarizationModeString, "RNG"))
            planarizationMode = GPSR_RNG_PLANARIZATION;
        else
            throw cRuntimeError("Unknown planarization mode");
        interfaces = par("interfaces");
        beaconInterval = par("beaconInterval");
        maxJitter = par("maxJitter");
        neighborValidityInterval = par("neighborValidityInterval");
        displayBubbles = par("displayBubbles");
        // context
        host = getContainingNode(this);
        interfaceTable.reference(this, "interfaceTableModule", true);
        outputInterface = par("outputInterface");
        mobility = check_and_cast<IMobility *>(host->getSubmodule("mobility"));
        routingTable.reference(this, "routingTableModule", true);
        networkProtocol.reference(this, "networkProtocolModule", true);
        // internal
        beaconTimer = new cMessage("BeaconTimer");
        purgeNeighborsTimer = new cMessage("PurgeNeighborsTimer");
        // packet size
        positionByteLength = par("positionByteLength");
        
        // =============================================================================
        // NUEVO: Inicialización de parámetros Energy-Aware
        // =============================================================================
        activeEnergyAware = par("activeEnergyAware");
        distanceWeight = par("distanceWeight");
        energyWeight = par("energyWeight");
        minEnergyThreshold = par("minEnergyThreshold");
        
        // Parámetros de Energy-Aware Perimeter
        activePerimeterEnergyAware = par("activePerimeterEnergyAware");
        perimeterEarlyExitThreshold = par("perimeterEarlyExitThreshold");
        maxPerimeterHops = par("maxPerimeterHops");
        
        // Inicializar tracking de perimeter
        currentPerimeterHopCount = 0;
        perimeterEntryDistance = 0.0;
        
        // Mostrar modo de operación
        if (activeEnergyAware) {
            EV_INFO << "*** MODO: Energy-Aware ACTIVADO ***" << endl;
            EV_INFO << "*** El algoritmo considera distancia + energía ***" << endl;
        } else {
            EV_INFO << "*** MODO: GPSR CLÁSICO (Energy-Aware DESACTIVADO) ***" << endl;
            EV_INFO << "*** El algoritmo solo considera distancia ***" << endl;
        }
        
        // Intentar obtener referencia al módulo de energía
        // El módulo energyStorage debe estar en el mismo nodo (host)
        const char *energyStoragePath = par("energyStorageModule");
        cModule *energyModule = nullptr;
        
        // Solo buscar si la ruta no está vacía
        if (energyStoragePath != nullptr && strlen(energyStoragePath) > 0) {
            // Si la ruta empieza con "^." significa ruta relativa desde este módulo
            // Usamos getModuleByPath desde 'this' para rutas relativas
            // O buscamos directamente en el host para rutas simples
            if (energyStoragePath[0] == '^') {
                // Ruta relativa (ej: "^.energyStorage") - buscar desde este módulo
                energyModule = this->getModuleByPath(energyStoragePath);
            } else {
                // Ruta simple (ej: "energyStorage") - buscar como submódulo del host
                energyModule = host->getSubmodule(energyStoragePath);
            }
        }
        
        if (energyModule) {
            energyStorage = check_and_cast<IEpEnergyStorage *>(energyModule);
            EV_INFO << "Energy storage module FOUND: " << energyModule->getFullPath() << endl;
        } else {
            energyStorage = nullptr;
            EV_WARN << "Energy storage module NOT found at: " << energyStoragePath 
                    << ". Energy-aware routing will use default energy values." << endl;
        }
        
        EV_INFO << "Energy-Aware parameters: distanceWeight=" << distanceWeight 
                << ", energyWeight=" << energyWeight 
                << ", minEnergyThreshold=" << minEnergyThreshold << endl;
        
        // KLUDGE implement position registry protocol
        globalPositionTable.clear();
    }
    else if (stage == INITSTAGE_ROUTING_PROTOCOLS) {
        registerProtocol(Protocol::manet, gate("ipOut"), gate("ipIn"));
        host->subscribe(linkBrokenSignal, this);
        networkProtocol->registerHook(0, this);
        WATCH(neighborPositionTable);
    }
}

void MyGpsr::handleMessageWhenUp(cMessage *message)
{
    if (message->isSelfMessage())
        processSelfMessage(message);
    else
        processMessage(message);
}

//
// handling messages
//

void MyGpsr::processSelfMessage(cMessage *message)
{
    if (message == beaconTimer)
        processBeaconTimer();
    else if (message == purgeNeighborsTimer)
        processPurgeNeighborsTimer();
    else
        throw cRuntimeError("Unknown self message");
}

void MyGpsr::processMessage(cMessage *message)
{
    if (auto pk = dynamic_cast<Packet *>(message))
        processUdpPacket(pk);
    else
        throw cRuntimeError("Unknown message");
}

//
// beacon timers
//

void MyGpsr::scheduleBeaconTimer()
{
    EV_DEBUG << "Scheduling beacon timer" << endl;
    scheduleAfter(beaconInterval + uniform(-1, 1) * maxJitter, beaconTimer);
}

void MyGpsr::processBeaconTimer()
{
    EV_DEBUG << "Processing beacon timer" << endl;
    const L3Address selfAddress = getSelfAddress();
    if (!selfAddress.isUnspecified()) {
        sendBeacon(createBeacon());
        storeSelfPositionInGlobalRegistry();
    }
    scheduleBeaconTimer();
    schedulePurgeNeighborsTimer();
}

//
// handling purge neighbors timers
//

void MyGpsr::schedulePurgeNeighborsTimer()
{
    EV_DEBUG << "Scheduling purge neighbors timer" << endl;
    simtime_t nextExpiration = getNextNeighborExpiration();
    if (nextExpiration == SimTime::getMaxTime()) {
        if (purgeNeighborsTimer->isScheduled())
            cancelEvent(purgeNeighborsTimer);
    }
    else {
        if (!purgeNeighborsTimer->isScheduled())
            scheduleAt(nextExpiration, purgeNeighborsTimer);
        else {
            if (purgeNeighborsTimer->getArrivalTime() != nextExpiration) {
                rescheduleAt(nextExpiration, purgeNeighborsTimer);
            }
        }
    }
}

void MyGpsr::processPurgeNeighborsTimer()
{
    EV_DEBUG << "Processing purge neighbors timer" << endl;
    purgeNeighbors();
    schedulePurgeNeighborsTimer();
}

//
// handling UDP packets
//

void MyGpsr::sendUdpPacket(Packet *packet)
{
    send(packet, "ipOut");
}

void MyGpsr::processUdpPacket(Packet *packet)
{
    packet->popAtFront<UdpHeader>();
    processBeacon(packet);
    schedulePurgeNeighborsTimer();
}

//
// handling beacons
//

const Ptr<MyGpsrBeacon> MyGpsr::createBeacon()
{
    // Usamos MyGpsrBeacon que incluye información de energía
    const auto& beacon = makeShared<MyGpsrBeacon>();
    beacon->setAddress(getSelfAddress());
    beacon->setPosition(mobility->getCurrentPosition());
    
    // ENERGY-AWARE: Incluir nivel de energía en el beacon
    double myEnergy = getSelfEnergyLevel();
    beacon->setEnergyLevel(myEnergy);
    
    // =============================================================================
    // ESTADÍSTICA: Emitir nivel de energía propio cada vez que se crea un beacon
    // Esto permite graficar la batería de cada nodo a lo largo del tiempo
    // =============================================================================
    emit(selfEnergyLevelSignal, myEnergy);
    
    // Tamaño: dirección + posición + energía (8 bytes para double)
    beacon->setChunkLength(B(getSelfAddress().getAddressType()->getAddressByteLength() + positionByteLength + 8));
    
    EV_DEBUG << "Creating EA-GPSR beacon with energy=" << myEnergy << endl;
    return beacon;
}

void MyGpsr::sendBeacon(const Ptr<MyGpsrBeacon>& beacon)
{
    EV_INFO << "Sending EA-GPSR beacon: address=" << beacon->getAddress() 
            << ", position=" << beacon->getPosition() 
            << ", energy=" << beacon->getEnergyLevel() << endl;
    Packet *udpPacket = new Packet("MyGPSRBeacon");
    udpPacket->insertAtBack(beacon);
    auto udpHeader = makeShared<UdpHeader>();
    udpHeader->setSourcePort(GPSR_UDP_PORT);
    udpHeader->setDestinationPort(GPSR_UDP_PORT);
    udpHeader->setCrcMode(CRC_DISABLED);
    udpPacket->insertAtFront(udpHeader);
    auto addresses = udpPacket->addTag<L3AddressReq>();
    addresses->setSrcAddress(getSelfAddress());
    addresses->setDestAddress(addressType->getLinkLocalManetRoutersMulticastAddress());
    udpPacket->addTag<HopLimitReq>()->setHopLimit(255);
    udpPacket->addTag<PacketProtocolTag>()->setProtocol(&Protocol::manet);
    udpPacket->addTag<DispatchProtocolReq>()->setProtocol(addressType->getNetworkProtocol());
    sendUdpPacket(udpPacket);
}

void MyGpsr::processBeacon(Packet *packet)
{
    // Leer beacon con información de energía
    const auto& beacon = packet->peekAtFront<MyGpsrBeacon>();
    
    L3Address senderAddress = beacon->getAddress();
    Coord senderPosition = beacon->getPosition();
    double senderEnergy = beacon->getEnergyLevel();
    
    EV_INFO << "Processing EA-GPSR beacon: address=" << senderAddress 
            << ", position=" << senderPosition 
            << ", energy=" << senderEnergy << endl;
    
    // Guardar posición (como siempre)
    neighborPositionTable.setPosition(senderAddress, senderPosition);
    
    // ENERGY-AWARE: Guardar energía del vecino en nuestra tabla
    neighborEnergyTable[senderAddress] = senderEnergy;
    
    delete packet;
}

//
// handling packets
//

GpsrOption *MyGpsr::createGpsrOption(L3Address destination)
{
    GpsrOption *gpsrOption = new GpsrOption();
    gpsrOption->setRoutingMode(GPSR_GREEDY_ROUTING);
    gpsrOption->setDestinationPosition(lookupPositionInGlobalRegistry(destination));
    gpsrOption->setLength(computeOptionLength(gpsrOption));
    return gpsrOption;
}

int MyGpsr::computeOptionLength(GpsrOption *option)
{
    // routingMode
    int routingModeBytes = 1;
    // destinationPosition, perimeterRoutingStartPosition, perimeterRoutingForwardPosition
    int positionsBytes = 3 * positionByteLength;
    // currentFaceFirstSenderAddress, currentFaceFirstReceiverAddress, senderAddress
    int addressesBytes = 3 * getSelfAddress().getAddressType()->getAddressByteLength();
    // type and length
    int tlBytes = 1 + 1;

    return tlBytes + routingModeBytes + positionsBytes + addressesBytes;
}

//
// configuration
//

void MyGpsr::configureInterfaces()
{
    // join multicast groups
    cPatternMatcher interfaceMatcher(interfaces, false, true, false);
    for (int i = 0; i < interfaceTable->getNumInterfaces(); i++) {
        NetworkInterface *networkInterface = interfaceTable->getInterface(i);
        if (networkInterface->isMulticast() && interfaceMatcher.matches(networkInterface->getInterfaceName()))
            networkInterface->joinMulticastGroup(addressType->getLinkLocalManetRoutersMulticastAddress());
    }
}

//
// position
//

// KLUDGE implement position registry protocol
Coord MyGpsr::lookupPositionInGlobalRegistry(const L3Address& address) const
{
    // KLUDGE implement position registry protocol
    return globalPositionTable.getPosition(address);
}

void MyGpsr::storePositionInGlobalRegistry(const L3Address& address, const Coord& position) const
{
    // KLUDGE implement position registry protocol
    globalPositionTable.setPosition(address, position);
}

void MyGpsr::storeSelfPositionInGlobalRegistry() const
{
    auto selfAddress = getSelfAddress();
    if (!selfAddress.isUnspecified())
        storePositionInGlobalRegistry(selfAddress, mobility->getCurrentPosition());
}

Coord MyGpsr::computeIntersectionInsideLineSegments(Coord& begin1, Coord& end1, Coord& begin2, Coord& end2) const
{
    // NOTE: we must explicitly avoid computing the intersection points inside due to double instability
    if (begin1 == begin2 || begin1 == end2 || end1 == begin2 || end1 == end2)
        return Coord::NIL;
    else {
        double x1 = begin1.x;
        double y1 = begin1.y;
        double x2 = end1.x;
        double y2 = end1.y;
        double x3 = begin2.x;
        double y3 = begin2.y;
        double x4 = end2.x;
        double y4 = end2.y;
        double a = determinant(x1, y1, x2, y2);
        double b = determinant(x3, y3, x4, y4);
        double c = determinant(x1 - x2, y1 - y2, x3 - x4, y3 - y4);
        double x = determinant(a, x1 - x2, b, x3 - x4) / c;
        double y = determinant(a, y1 - y2, b, y3 - y4) / c;
        if ((x <= x1 && x <= x2) || (x >= x1 && x >= x2) || (x <= x3 && x <= x4) || (x >= x3 && x >= x4) ||
            (y <= y1 && y <= y2) || (y >= y1 && y >= y2) || (y <= y3 && y <= y4) || (y >= y3 && y >= y4))
            return Coord::NIL;
        else
            return Coord(x, y, 0);
    }
}

Coord MyGpsr::getNeighborPosition(const L3Address& address) const
{
    return neighborPositionTable.getPosition(address);
}

//
// angle
//

double MyGpsr::getVectorAngle(Coord vector) const
{
    ASSERT(vector != Coord::ZERO);
    double angle = atan2(-vector.y, vector.x);
    if (angle < 0)
        angle += 2 * M_PI;
    return angle;
}

double MyGpsr::getNeighborAngle(const L3Address& address) const
{
    return getVectorAngle(getNeighborPosition(address) - mobility->getCurrentPosition());
}

//
// address
//

std::string MyGpsr::getHostName() const
{
    return host->getFullName();
}

L3Address MyGpsr::getSelfAddress() const
{
    // TODO choose self address based on a new 'interfaces' parameter
    L3Address ret = routingTable->getRouterIdAsGeneric();
#ifdef INET_WITH_IPv6
    if (ret.getType() == L3Address::IPv6) {
        for (int i = 0; i < interfaceTable->getNumInterfaces(); i++) {
            NetworkInterface *ie = interfaceTable->getInterface(i);
            if ((!ie->isLoopback())) {
                if (auto ipv6Data = ie->findProtocolData<Ipv6InterfaceData>()) {
                    ret = ipv6Data->getPreferredAddress();
                    break;
                }
            }
        }
    }
#endif
    return ret;
}

L3Address MyGpsr::getSenderNeighborAddress(const Ptr<const NetworkHeaderBase>& networkHeader) const
{
    const GpsrOption *gpsrOption = getGpsrOptionFromNetworkDatagram(networkHeader);
    return gpsrOption->getSenderAddress();
}

//
// neighbor
//

simtime_t MyGpsr::getNextNeighborExpiration()
{
    simtime_t oldestPosition = neighborPositionTable.getOldestPosition();
    if (oldestPosition == SimTime::getMaxTime())
        return oldestPosition;
    else
        return oldestPosition + neighborValidityInterval;
}

void MyGpsr::purgeNeighbors()
{
    neighborPositionTable.removeOldPositions(simTime() - neighborValidityInterval);
}

std::vector<L3Address> MyGpsr::getPlanarNeighbors() const
{
    std::vector<L3Address> planarNeighbors;
    std::vector<L3Address> neighborAddresses = neighborPositionTable.getAddresses();
    Coord selfPosition = mobility->getCurrentPosition();
    for (auto it = neighborAddresses.begin(); it != neighborAddresses.end(); it++) {
        auto neighborAddress = *it;
        Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
        if (planarizationMode == GPSR_NO_PLANARIZATION)
            return neighborAddresses;
        else if (planarizationMode == GPSR_RNG_PLANARIZATION) {
            double neighborDistance = (neighborPosition - selfPosition).length();
            for (auto& witnessAddress : neighborAddresses) {
                Coord witnessPosition = neighborPositionTable.getPosition(witnessAddress);
                double witnessDistance = (witnessPosition - selfPosition).length();
                double neighborWitnessDistance = (witnessPosition - neighborPosition).length();
                if (neighborAddress == witnessAddress)
                    continue;
                else if (neighborDistance > std::max(witnessDistance, neighborWitnessDistance))
                    goto eliminate;
            }
        }
        else if (planarizationMode == GPSR_GG_PLANARIZATION) {
            Coord middlePosition = (selfPosition + neighborPosition) / 2;
            double neighborDistance = (neighborPosition - middlePosition).length();
            for (auto& witnessAddress : neighborAddresses) {
                Coord witnessPosition = neighborPositionTable.getPosition(witnessAddress);
                double witnessDistance = (witnessPosition - middlePosition).length();
                if (neighborAddress == witnessAddress)
                    continue;
                else if (witnessDistance < neighborDistance)
                    goto eliminate;
            }
        }
        else
            throw cRuntimeError("Unknown planarization mode");
        planarNeighbors.push_back(*it);
      eliminate:;
    }
    return planarNeighbors;
}

// =============================================================================
// FUNCIÓN: getPlanarNeighborsCounterClockwise
// =============================================================================
// Esta función ordena los vecinos planares en sentido ANTIHORARIO (Counter-Clockwise)
// comenzando desde el ángulo startAngle.
//
// Esto implementa la "Regla de la Mano Derecha" (Right-Hand Rule) del algoritmo GPSR.
// 
// NOTA: Si quisieras implementar "Mano Izquierda", cambiarías:
//   return angle1 < angle2;  -->  return angle1 > angle2;
// Pero esto requiere también ajustar la lógica en findPerimeterRoutingNextHop.
// =============================================================================
std::vector<L3Address> MyGpsr::getPlanarNeighborsCounterClockwise(double startAngle) const
{
    std::vector<L3Address> neighborAddresses = getPlanarNeighbors();
    std::sort(neighborAddresses.begin(), neighborAddresses.end(), [&] (const L3Address& address1, const L3Address& address2) {
        // NOTE: make sure the neighbor at startAngle goes to the end
        auto angle1 = getNeighborAngle(address1) - startAngle;
        auto angle2 = getNeighborAngle(address2) - startAngle;
        if (angle1 <= 0)
            angle1 += 2 * M_PI;
        if (angle2 <= 0)
            angle2 += 2 * M_PI;
        // Ordena en sentido antihorario (mano derecha) - CÓDIGO ORIGINAL FUNCIONAL
        return angle1 < angle2;
    });
    return neighborAddresses;
}

// =============================================================================
// NUEVO: Funciones de Energy-Aware Routing
// =============================================================================

// -----------------------------------------------------------------------------
// getSelfEnergyLevel: Obtiene el nivel de energía propio (0.0 - 1.0)
// -----------------------------------------------------------------------------
// Retorna la fracción de energía restante del nodo actual.
// Si no hay módulo de energía configurado, retorna 1.0 (batería llena)
// -----------------------------------------------------------------------------
double MyGpsr::getSelfEnergyLevel() const
{
    if (energyStorage == nullptr) {
        // Sin módulo de energía, asumimos batería llena
        return 1.0;
    }
    
    // Obtener energía residual y capacidad nominal
    J residualEnergy = energyStorage->getResidualEnergyCapacity();
    J nominalEnergy = energyStorage->getNominalEnergyCapacity();
    
    if (nominalEnergy.get() <= 0) {
        return 1.0;  // Evitar división por cero
    }
    
    double energyLevel = residualEnergy.get() / nominalEnergy.get();
    
    // Asegurar que esté en el rango [0.0, 1.0]
    return std::max(0.0, std::min(1.0, energyLevel));
}

// -----------------------------------------------------------------------------
// getNeighborEnergyLevel: Obtiene el nivel de energía de un vecino
// -----------------------------------------------------------------------------
// Busca en la tabla de energía de vecinos (recibida via beacons)
// Si no se conoce, retorna 0.5 como valor por defecto
// -----------------------------------------------------------------------------
double MyGpsr::getNeighborEnergyLevel(const L3Address& address) const
{
    auto it = neighborEnergyTable.find(address);
    if (it != neighborEnergyTable.end()) {
        return it->second;
    }
    // Si no conocemos la energía del vecino, asumimos valor medio
    return 0.5;
}

// -----------------------------------------------------------------------------
// calculateNeighborScore: Calcula el score combinado de un vecino
// -----------------------------------------------------------------------------
// Fórmula: Score = α × progreso_normalizado + β × energía_normalizada
//
// Donde:
//   - progreso_normalizado = (distancia_actual - distancia_vecino) / distancia_actual
//     (Qué tan cerca nos pone el vecino del destino, normalizado 0-1)
//   - energía_normalizada = nivel de batería del vecino (0-1)
//   - α = distanceWeight
//   - β = energyWeight
//
// Un score MÁS ALTO es MEJOR
// -----------------------------------------------------------------------------
double MyGpsr::calculateNeighborScore(const L3Address& neighborAddress, 
                                       const Coord& destinationPosition,
                                       double currentDistanceToDestination) const
{
    // Obtener posición y distancia del vecino al destino
    Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
    double neighborDistanceToDestination = (destinationPosition - neighborPosition).length();
    
    // Calcular progreso normalizado (qué tanto nos acerca al destino)
    // Valor entre 0 y 1, donde 1 = máximo progreso
    double progress = 0.0;
    if (currentDistanceToDestination > 0) {
        progress = (currentDistanceToDestination - neighborDistanceToDestination) / currentDistanceToDestination;
        // Limitar a rango [0, 1] (puede ser negativo si el vecino está más lejos)
        progress = std::max(0.0, std::min(1.0, progress));
    }
    
    // Obtener nivel de energía del vecino (0-1)
    double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
    
    // Calcular score combinado
    double score = (distanceWeight * progress) + (energyWeight * neighborEnergy);
    
    EV_DEBUG << "Neighbor " << neighborAddress 
             << ": distance=" << neighborDistanceToDestination
             << ", progress=" << progress 
             << ", energy=" << neighborEnergy 
             << ", score=" << score << endl;
    
    return score;
}

// =============================================================================
// NUEVO: Métodos para Energy-Aware Perimeter Routing
// =============================================================================

// -----------------------------------------------------------------------------
// initPerimeterTracking: Inicializa tracking cuando entramos a modo perimeter
// -----------------------------------------------------------------------------
void MyGpsr::initPerimeterTracking(double entryDistance)
{
    perimeterEntryDistance = entryDistance;
    currentPerimeterHopCount = 0;
    EV_DEBUG << "Perimeter tracking initialized: entryDistance=" << entryDistance << endl;
}

// -----------------------------------------------------------------------------
// shouldAttemptEarlyExit: Verifica si debemos intentar salir del perimeter
// -----------------------------------------------------------------------------
// Retorna true si la distancia actual es significativamente menor que
// la distancia cuando entramos al perimeter
// -----------------------------------------------------------------------------
bool MyGpsr::shouldAttemptEarlyExit(double currentDistance) const
{
    if (perimeterEntryDistance <= 0) {
        return false;  // No hay tracking válido
    }
    
    // Calcular el umbral: si estamos X% más cerca, intentar salir
    double threshold = perimeterEntryDistance * (1.0 - perimeterEarlyExitThreshold);
    
    return currentDistance < threshold;
}

// -----------------------------------------------------------------------------
// selectBestPerimeterNeighbor: Selecciona el mejor vecino en modo perimeter
// -----------------------------------------------------------------------------
// Entre los candidatos válidos (que cumplen la regla geométrica), 
// selecciona el que tenga mayor energía.
// INCLUYE VOID AVOIDANCE + FALLBACK para robustez.
// -----------------------------------------------------------------------------
L3Address MyGpsr::selectBestPerimeterNeighbor(const std::vector<L3Address>& candidates,
                                              const Coord& destinationPosition) const
{
    if (candidates.empty()) {
        return L3Address();
    }
    
    // Si no está activo Energy-Aware Perimeter, retornar el primero (comportamiento original)
    if (!activePerimeterEnergyAware) {
        return candidates.front();
    }
    
    // Umbral crítico para Void Avoidance en Perimeter
    const double criticalEnergyThreshold = 0.1;  // 10%
    
    // Buscar el candidato con mayor energía
    L3Address bestCandidate;
    double bestEnergy = -1.0;
    
    // FALLBACK: Guardar el mejor candidato incluso si tiene energía crítica
    L3Address backupCandidate;
    double backupEnergy = -1.0;
    
    int discardedCount = 0;
    
    for (const auto& candidate : candidates) {
        double energy = getNeighborEnergyLevel(candidate);
        
        // Siempre guardar el de mayor energía como backup
        if (energy > backupEnergy) {
            backupEnergy = energy;
            backupCandidate = candidate;
        }
        
        // VOID AVOIDANCE: Descartar vecinos con energía crítica
        if (energy < criticalEnergyThreshold) {
            EV_DEBUG << "[EA-PERIMETER] Discarding " << candidate 
                     << " (energy=" << (energy*100) << "% < critical)" << endl;
            discardedCount++;
            continue;
        }
        
        // Penalizar vecinos con energía baja (pero no crítica)
        double effectiveEnergy = energy;
        if (energy < minEnergyThreshold) {
            effectiveEnergy *= 0.5;  // Penalización
        }
        
        if (effectiveEnergy > bestEnergy) {
            bestEnergy = effectiveEnergy;
            bestCandidate = candidate;
        }
    }
    
    // FALLBACK GRACEFUL: Si todos fueron descartados, usar el backup
    if (bestCandidate.isUnspecified() && !backupCandidate.isUnspecified()) {
        bestCandidate = backupCandidate;
        EV_WARN << "[EA-PERIMETER] FALLBACK: All candidates had critical energy. "
                << "Using best available: " << backupCandidate 
                << " (energy=" << (backupEnergy*100) << "%)" << endl;
    }
    
    // Log de selección
    if (!bestCandidate.isUnspecified()) {
        EV_DEBUG << "Perimeter EA selection: " << bestCandidate 
                 << " with energy=" << getNeighborEnergyLevel(bestCandidate) 
                 << " (discarded=" << discardedCount << ")" << endl;
    }
    
    return bestCandidate;
}

//
// next hop
//

L3Address MyGpsr::findNextHop(const L3Address& destination, GpsrOption *gpsrOption)
{
    switch (gpsrOption->getRoutingMode()) {
        case GPSR_GREEDY_ROUTING: return findGreedyRoutingNextHop(destination, gpsrOption);
        case GPSR_PERIMETER_ROUTING: return findPerimeterRoutingNextHop(destination, gpsrOption);
        default: throw cRuntimeError("Unknown routing mode");
    }
}

// =============================================================================
// FUNCIÓN: findGreedyRoutingNextHop (MODIFICADA - Con Switch Energy-Aware)
// =============================================================================
// Esta función tiene DOS modos de operación controlados por activeEnergyAware:
//
// MODO 1 (activeEnergyAware = false) - GPSR CLÁSICO:
//   - Selecciona el vecino MÁS CERCANO al destino
//   - Ignora completamente la energía
//
// MODO 2 (activeEnergyAware = true) - ENERGY-AWARE:
//   - Selecciona el vecino con MEJOR SCORE combinado
//   - Score = α × (progreso hacia destino) + β × (energía residual)
//   - Evita nodos con energía menor al umbral mínimo si hay alternativas
// =============================================================================
L3Address MyGpsr::findGreedyRoutingNextHop(const L3Address& destination, GpsrOption *gpsrOption)
{
    L3Address selfAddress = getSelfAddress();
    Coord selfPosition = mobility->getCurrentPosition();
    Coord destinationPosition = gpsrOption->getDestinationPosition();
    double currentDistance = (destinationPosition - selfPosition).length();
    
    // Variables para el mejor vecino
    L3Address bestNeighbor;
    double bestMetric = -1.0;  // Puede ser distancia (invertida) o score
    
    // Lista de candidatos
    std::vector<L3Address> neighborAddresses = neighborPositionTable.getAddresses();
    
    // Log simple de diagnóstico
    EV_DEBUG << "EA-GPSR routing: destination=" << destination 
             << ", neighbors=" << neighborAddresses.size() << endl;
    
    // =========================================================================
    // DETECCIÓN DE PAQUETE DEVUELTO (para ambos modos)
    // Si el sender es un vecino que haría progreso hacia el destino, significa
    // que nos DEVOLVIÓ el paquete porque no pudo avanzar → excluirlo
    // =========================================================================
    L3Address senderAddress = gpsrOption->getSenderAddress();
    L3Address excludedNeighbor;  // Vecino que nos devolvió el paquete
    
    if (!senderAddress.isUnspecified() && activeEnergyAware) {
        Coord senderPosition = neighborPositionTable.getPosition(senderAddress);
        if (!senderPosition.isUnspecified()) {
            double senderDistance = (destinationPosition - senderPosition).length();
            
            if (senderDistance < currentDistance) {
                // El sender está más cerca del destino que nosotros
                // Esto significa que nos DEVOLVIÓ el paquete porque no pudo avanzar
                excludedNeighbor = senderAddress;
                EV_WARN << "[EA-GPSR] RETURNED PACKET detected! " << senderAddress 
                        << " couldn't forward, excluding from candidates" << endl;
                if (displayBubbles && hasGUI())
                    getContainingNode(host)->bubble("Packet returned - trying alt");
            }
        }
    }
    
    // =========================================================================
    // MODO GPSR CLÁSICO (activeEnergyAware = false)
    // =========================================================================
    if (!activeEnergyAware) {
        EV_DEBUG << "Finding next hop using CLASSIC GPSR (distance only): destination = " << destination << endl;
        
        double bestDistance = currentDistance;  // Debe mejorar la distancia actual
        
        for (auto& neighborAddress : neighborAddresses) {
            Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
            double neighborDistance = (destinationPosition - neighborPosition).length();
            
            // Solo considerar vecinos que nos acercan al destino
            if (neighborDistance < bestDistance) {
                bestDistance = neighborDistance;
                bestNeighbor = neighborAddress;
                EV_DEBUG << "Better neighbor found: " << neighborAddress 
                         << " (distance=" << neighborDistance << ")" << endl;
            }
        }
        
        if (!bestNeighbor.isUnspecified()) {
            EV_INFO << "GPSR Classic selection: " << bestNeighbor 
                    << " (distance=" << bestDistance << ")" << endl;
        }
    }
    // =========================================================================
    // MODO ENERGY-AWARE (activeEnergyAware = true) - VOID AVOIDANCE + FALLBACK
    // =========================================================================
    // LÓGICA: 
    // 1. Si el paquete fue DEVUELTO (excludedNeighbor), excluir a ese vecino
    // 2. Descartar vecinos con energía crítica o relativa baja
    // 3. Si no hay ruta, propagar "no puedo" hacia atrás (Return to Sender)
    // =========================================================================
    else {
        EV_DEBUG << "Finding next hop using ENERGY-AWARE greedy routing: destination = " << destination << endl;
        
        double bestScore = -1.0;
        int validCandidateCount = 0;    // ESTADÍSTICA: Contador de candidatos válidos
        int discardedCount = 0;         // ESTADÍSTICA: Contador de descartados por energía
        
        // FALLBACK: Guardar el vecino con mayor energía como backup (excluyendo el que devolvió)
        L3Address backupNeighbor;
        double backupEnergy = -1.0;
        double backupScore = -1.0;
        
        // Umbral crítico ABSOLUTO: vecinos con energía menor a esto se DESCARTAN
        const double criticalEnergyThreshold = 0.1;  // 10% = nodo casi muerto
        
        // =====================================================================
        // VOID AVOIDANCE RELATIVO: Comparar energía del vecino con la NUESTRA
        // Si el vecino tiene menos del 50% de nuestra energía, anticipamos
        // que va a morir antes y lo evitamos proactivamente
        // =====================================================================
        double selfEnergy = getSelfEnergyLevel();
        const double relativeThresholdRatio = 0.5;  // 50% de nuestra energía
        double relativeThreshold = selfEnergy * relativeThresholdRatio;
        
        EV_DEBUG << "[EA-GPSR] Self energy=" << (selfEnergy*100) 
                 << "%, relative threshold=" << (relativeThreshold*100) << "%" << endl;
        
        for (auto& neighborAddress : neighborAddresses) {
            // =====================================================================
            // EXCLUIR vecino que nos devolvió el paquete (no pudo avanzar)
            // =====================================================================
            if (neighborAddress == excludedNeighbor) {
                EV_INFO << "[EA-GPSR] EXCLUDED " << neighborAddress 
                        << " (returned packet - no forward path)" << endl;
                discardedCount++;
                continue;
            }
            
            Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
            double neighborDistance = (destinationPosition - neighborPosition).length();
            
            // REQUISITO GPSR: Solo considerar vecinos que nos acercan al destino
            if (neighborDistance >= currentDistance) {
                continue;
            }
            
            // Obtener energía del vecino
            double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
            
            // Calcular score para todos (incluso los de baja energía, para el backup)
            double score = calculateNeighborScore(neighborAddress, destinationPosition, currentDistance);
            
            // =====================================================================
            // FALLBACK: Siempre guardar el de mayor energía como backup
            // En caso de que todos sean descartados, usaremos este
            // =====================================================================
            if (neighborEnergy > backupEnergy) {
                backupEnergy = neighborEnergy;
                backupNeighbor = neighborAddress;
                backupScore = score;
            }
            
            // =====================================================================
            // VOID AVOIDANCE ABSOLUTO: Descartar vecinos con energía crítica (<10%)
            // =====================================================================
            if (neighborEnergy < criticalEnergyThreshold) {
                EV_INFO << "[EA-GPSR] DISCARDED " << neighborAddress 
                        << " | energy=" << (neighborEnergy*100) << "% (CRITICAL - below " 
                        << (criticalEnergyThreshold*100) << "%)" << endl;
                discardedCount++;
                continue;  // NO considerar este vecino
            }
            
            // =====================================================================
            // VOID AVOIDANCE RELATIVO: Descartar vecinos con energía mucho menor
            // que la nuestra. Esto ANTICIPA que el vecino va a morir antes.
            // Solo aplicar si nosotros tenemos buena energía (>30%)
            // =====================================================================
            if (selfEnergy > minEnergyThreshold && neighborEnergy < relativeThreshold) {
                EV_INFO << "[EA-GPSR] DISCARDED " << neighborAddress 
                        << " | energy=" << (neighborEnergy*100) << "% (RELATIVE - below " 
                        << (relativeThreshold*100) << "% = 50% of self " 
                        << (selfEnergy*100) << "%)" << endl;
                discardedCount++;
                continue;  // NO considerar - va a morir antes que nosotros
            }
            
            validCandidateCount++;  // ESTADÍSTICA: Solo contar candidatos válidos
            
            // Penalización suave para vecinos con energía baja (pero no crítica)
            if (neighborEnergy < minEnergyThreshold) {
                score *= 0.7;  // Penalización leve
                EV_DEBUG << "[EA-GPSR] Soft penalty applied to " << neighborAddress << endl;
            }
            
            // LOG: Mostrar score de cada candidato válido
            EV_INFO << "[EA-GPSR] Candidate " << neighborAddress 
                    << " | energy=" << (neighborEnergy*100) << "%" 
                    << " | score=" << score << endl;
            
            // Actualizar mejor vecino si este tiene mejor score
            if (score > bestScore) {
                bestScore = score;
                bestNeighbor = neighborAddress;
            }
        }
        
        // =====================================================================
        // FALLBACK GRACEFUL vs RETURN TO SENDER:
        // Si todos los vecinos fueron descartados, decidir entre:
        // A) FALLBACK: Usar el vecino de mayor energía (si tiene suficiente)
        // B) RETURN TO SENDER: Devolver al sender si el backup tiene poca energía
        // =====================================================================
        if (bestNeighbor.isUnspecified() && !backupNeighbor.isUnspecified()) {
            L3Address senderAddress = gpsrOption->getSenderAddress();
            
            // Si el backup tiene menos del umbral relativo Y tenemos sender,
            // preferir Return to Sender para que el sender elija otra ruta
            bool backupIsTooWeak = (selfEnergy > minEnergyThreshold && backupEnergy < relativeThreshold);
            bool canReturnToSender = !senderAddress.isUnspecified();
            
            if (backupIsTooWeak && canReturnToSender) {
                // NO activar Fallback - dejar bestNeighbor vacío para activar Return to Sender
                EV_WARN << "[EA-GPSR] FALLBACK SKIPPED! Backup " << backupNeighbor 
                        << " has low relative energy (" << (backupEnergy*100) 
                        << "% < " << (relativeThreshold*100) << "%). Will Return to Sender." << endl;
            }
            // Si el backup tiene energía razonable o no hay sender, usar Fallback
            else if (backupEnergy > 0.01) {
                bestNeighbor = backupNeighbor;
                bestScore = backupScore;
                EV_WARN << "[EA-GPSR] FALLBACK ACTIVATED! Using " << backupNeighbor 
                        << " | energy=" << (backupEnergy*100) << "%" << endl;
                if (displayBubbles && hasGUI())
                    getContainingNode(host)->bubble("Fallback: using low-energy neighbor");
            } else {
                EV_WARN << "[EA-GPSR] FALLBACK REJECTED! Best backup " << backupNeighbor 
                        << " has energy=" << (backupEnergy*100) << "% (effectively dead)" << endl;
            }
        }
        
        // =============================================================================
        // ESTADÍSTICAS: Emitir métricas del proceso de selección Energy-Aware
        // =============================================================================
        emit(validCandidatesSignal, (long)validCandidateCount);  // Candidatos con energía suficiente
        emit(routingDecisionSignal, (long)1);                     // Se tomó una decisión
        
        // Emitir descartados como penalizaciones (para estadísticas)
        for (int i = 0; i < discardedCount; i++) {
            emit(penaltyAppliedSignal, (long)1);  // Cada descarte se registra
        }
        
        if (!bestNeighbor.isUnspecified()) {
            double selectedEnergy = getNeighborEnergyLevel(bestNeighbor);
            
            // ESTADÍSTICA: Emitir score y energía del vecino seleccionado
            emit(selectedNeighborScoreSignal, bestScore);
            emit(selectedNeighborEnergySignal, selectedEnergy);
            
            EV_INFO << "[EA-GPSR] SELECTED: " << bestNeighbor 
                    << " | energy=" << (selectedEnergy*100) << "%" 
                    << " | score=" << bestScore 
                    << " | discarded=" << discardedCount << endl;
        }
    }
    
    // =========================================================================
    // MANEJO DE CASO SIN VECINO VÁLIDO (común a ambos modos)
    // =========================================================================
    if (bestNeighbor.isUnspecified()) {
        // =====================================================================
        // RETURN TO SENDER (SOLO EN MODO ENERGY-AWARE)
        // En modo clásico, simplemente cambiamos a perimeter sin Return to Sender
        // =====================================================================
        if (activeEnergyAware) {
            std::vector<L3Address> allNeighbors = neighborPositionTable.getAddresses();
            
            // Obtener nuestra energía para comparación relativa
            double selfEnergy = getSelfEnergyLevel();
            const double relativeRatio = 0.5;  // 50% de nuestra energía
            double relativeThreshold = selfEnergy * relativeRatio;
            
            // Verificar si hay ALGÚN vecino viable:
            // - No es el sender actual
            // - No es el vecino que nos devolvió el paquete (excludedNeighbor)
            // - Tiene energía suficiente (absoluta y relativa)
            bool hasViableNeighbor = false;
            for (const auto& neighborAddress : allNeighbors) {
                // Excluir sender y vecino que devolvió
                if (neighborAddress == senderAddress || neighborAddress == excludedNeighbor) {
                    continue;
                }
                
                double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
                
                // Un vecino es viable si:
                // 1. Tiene más del 10% absoluto (no está casi muerto)
                // 2. Tiene más del 50% de nuestra energía (no va a morir antes que nosotros)
                bool hasAbsoluteEnergy = neighborEnergy > 0.1;
                bool hasRelativeEnergy = (selfEnergy <= 0.3) || (neighborEnergy >= relativeThreshold);
                
                if (hasAbsoluteEnergy && hasRelativeEnergy) {
                    hasViableNeighbor = true;
                    EV_DEBUG << "[EA-GPSR] Viable neighbor found: " << neighborAddress 
                             << " (energy=" << (neighborEnergy*100) << "%)" << endl;
                    break;
                }
            }
            
            // Si NO hay vecinos viables y tenemos un sender, devolver el paquete
            // Esto propaga el "no puedo" hacia atrás
            if (!hasViableNeighbor && !senderAddress.isUnspecified()) {
                EV_WARN << "[EA-GPSR] RETURN TO SENDER! No viable forward path, returning to " 
                        << senderAddress << endl;
                if (displayBubbles && hasGUI())
                    getContainingNode(host)->bubble("Return to sender!");
                
                // No cambiar a perimeter, simplemente devolver al sender
                return senderAddress;
            }
        }
        
        // Si hay vecinos viables pero ninguno hace progreso hacia destino, intentar perimeter
        EV_DEBUG << "No progress neighbor found, switching to perimeter routing" << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("Switching to perimeter routing");
        gpsrOption->setRoutingMode(GPSR_PERIMETER_ROUTING);
        gpsrOption->setPerimeterRoutingStartPosition(selfPosition);
        gpsrOption->setPerimeterRoutingForwardPosition(selfPosition);
        gpsrOption->setCurrentFaceFirstSenderAddress(selfAddress);
        gpsrOption->setCurrentFaceFirstReceiverAddress(L3Address());
        return findPerimeterRoutingNextHop(destination, gpsrOption);
    }
    
    return bestNeighbor;
}

// =============================================================================
// FUNCIÓN: findPerimeterRoutingNextHop (MEJORADA - Energy-Aware)
// =============================================================================
// Esta función implementa el modo de enrutamiento perimetral (Face Routing).
// Se activa cuando el modo Greedy no puede encontrar un vecino más cercano al destino.
//
// MEJORAS IMPLEMENTADAS:
// 1. Early Exit: Si estamos significativamente más cerca del destino, intentar
//    volver a modo Greedy incluso si no hay vecino "greedy puro"
// 2. Energy-Aware Selection: Entre vecinos válidos, preferir el de mayor energía
// 3. Hop Limit: Límite de saltos para evitar rutas excesivamente largas
// =============================================================================
L3Address MyGpsr::findPerimeterRoutingNextHop(const L3Address& destination, GpsrOption *gpsrOption)
{
    EV_DEBUG << "Finding next hop using perimeter routing: destination = " << destination << endl;
    L3Address selfAddress = getSelfAddress();
    Coord selfPosition = mobility->getCurrentPosition();
    Coord perimeterRoutingStartPosition = gpsrOption->getPerimeterRoutingStartPosition();
    Coord destinationPosition = gpsrOption->getDestinationPosition();
    double selfDistance = (destinationPosition - selfPosition).length();
    double perimeterRoutingStartDistance = (destinationPosition - perimeterRoutingStartPosition).length();
    
    // =========================================================================
    // TRACKING: Incrementar contador de saltos en perimeter
    // =========================================================================
    currentPerimeterHopCount++;
    
    // Si es el primer salto en perimeter, inicializar tracking
    if (currentPerimeterHopCount == 1) {
        initPerimeterTracking(selfDistance);
    }
    
    // =========================================================================
    // CHECK 1: Condición original de salida - más cerca que al inicio
    // =========================================================================
    if (selfDistance < perimeterRoutingStartDistance) {
        EV_DEBUG << "Switching to greedy routing (closer than start): destination = " << destination << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("Switching to greedy routing");
        
        // Emitir estadísticas de perimeter
        emit(perimeterHopsSignal, (long)currentPerimeterHopCount);
        currentPerimeterHopCount = 0;  // Reset para próximo uso
        
        gpsrOption->setRoutingMode(GPSR_GREEDY_ROUTING);
        gpsrOption->setPerimeterRoutingStartPosition(Coord());
        gpsrOption->setPerimeterRoutingForwardPosition(Coord());
        gpsrOption->setCurrentFaceFirstSenderAddress(L3Address());
        gpsrOption->setCurrentFaceFirstReceiverAddress(L3Address());
        return findGreedyRoutingNextHop(destination, gpsrOption);
    }
    
    // =========================================================================
    // CHECK 2 (NUEVO): Early Exit - Si progresamos significativamente
    // =========================================================================
    if (activePerimeterEnergyAware && shouldAttemptEarlyExit(selfDistance)) {
        // Verificar si hay algún vecino con energía suficiente que nos acerque
        std::vector<L3Address> neighborAddresses = neighborPositionTable.getAddresses();
        L3Address earlyExitCandidate;
        double bestProgress = 0.0;
        double bestEarlyExitEnergy = -1.0;
        
        // Umbral crítico consistente con Void Avoidance
        const double criticalEnergyThreshold = 0.1;  // 10%
        
        for (const auto& neighborAddress : neighborAddresses) {
            Coord neighborPosition = neighborPositionTable.getPosition(neighborAddress);
            double neighborDistance = (destinationPosition - neighborPosition).length();
            double progress = selfDistance - neighborDistance;
            double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
            
            // Candidato válido: nos acerca Y tiene energía > crítica (no usamos minEnergyThreshold para permitir más opciones)
            if (progress > 0 && neighborEnergy >= criticalEnergyThreshold && progress > bestProgress) {
                bestProgress = progress;
                bestEarlyExitEnergy = neighborEnergy;
                earlyExitCandidate = neighborAddress;
            }
        }
        
        if (!earlyExitCandidate.isUnspecified()) {
            EV_INFO << "[EA-PERIMETER] Early exit! Found candidate " << earlyExitCandidate 
                    << " with progress=" << bestProgress << endl;
            
            if (displayBubbles && hasGUI())
                getContainingNode(host)->bubble("Early exit from perimeter!");
            
            // Emitir estadísticas
            emit(perimeterHopsSignal, (long)currentPerimeterHopCount);
            emit(perimeterEarlyExitSignal, (long)1);
            currentPerimeterHopCount = 0;
            
            // Cambiar a modo Greedy
            gpsrOption->setRoutingMode(GPSR_GREEDY_ROUTING);
            gpsrOption->setPerimeterRoutingStartPosition(Coord());
            gpsrOption->setPerimeterRoutingForwardPosition(Coord());
            gpsrOption->setCurrentFaceFirstSenderAddress(L3Address());
            gpsrOption->setCurrentFaceFirstReceiverAddress(L3Address());
            
            return earlyExitCandidate;
        }
    }
    
    // =========================================================================
    // CHECK 3 (NUEVO): Límite de saltos en perimeter
    // =========================================================================
    if (currentPerimeterHopCount > maxPerimeterHops) {
        EV_WARN << "[EA-PERIMETER] Max hops (" << maxPerimeterHops << ") exceeded, dropping packet" << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("Perimeter max hops exceeded!");
        
        emit(perimeterHopsSignal, (long)currentPerimeterHopCount);
        currentPerimeterHopCount = 0;
        return L3Address();  // Descartar paquete
    }
    
    // =========================================================================
    // SELECCIÓN DE VECINO (Lógica original + Energy-Aware)
    // =========================================================================
    const L3Address& firstSenderAddress = gpsrOption->getCurrentFaceFirstSenderAddress();
    const L3Address& firstReceiverAddress = gpsrOption->getCurrentFaceFirstReceiverAddress();
    auto senderNeighborAddress = gpsrOption->getSenderAddress();
    auto neighborAngle = senderNeighborAddress.isUnspecified() ? 
                         getVectorAngle(destinationPosition - mobility->getCurrentPosition()) : 
                         getNeighborAngle(senderNeighborAddress);
    
    L3Address selectedNeighborAddress;
    std::vector<L3Address> neighborAddresses = getPlanarNeighborsCounterClockwise(neighborAngle);
    
    // Recolectar candidatos válidos (que no intersectan la línea al destino)
    std::vector<L3Address> validCandidates;
    
    for (auto& neighborAddress : neighborAddresses) {
        Coord neighborPosition = getNeighborPosition(neighborAddress);
        Coord intersection = computeIntersectionInsideLineSegments(
            perimeterRoutingStartPosition, destinationPosition, selfPosition, neighborPosition);
        
        if (std::isnan(intersection.x)) {
            // Este vecino es válido (no cruza la línea)
            validCandidates.push_back(neighborAddress);
            
            // En modo clásico, tomamos el primero y salimos
            if (!activePerimeterEnergyAware) {
                selectedNeighborAddress = neighborAddress;
                break;
            }
        }
        else {
            EV_DEBUG << "Edge to next hop intersects: intersection = " << intersection 
                     << ", firstSender = " << firstSenderAddress 
                     << ", firstReceiver = " << firstReceiverAddress << endl;
            gpsrOption->setCurrentFaceFirstSenderAddress(selfAddress);
            gpsrOption->setCurrentFaceFirstReceiverAddress(L3Address());
            gpsrOption->setPerimeterRoutingForwardPosition(intersection);
        }
    }
    
    // =========================================================================
    // ENERGY-AWARE: Seleccionar el mejor candidato por energía
    // =========================================================================
    if (activePerimeterEnergyAware && !validCandidates.empty()) {
        selectedNeighborAddress = selectBestPerimeterNeighbor(validCandidates, destinationPosition);
        
        // Emitir energía del vecino seleccionado
        if (!selectedNeighborAddress.isUnspecified()) {
            double selectedEnergy = getNeighborEnergyLevel(selectedNeighborAddress);
            emit(perimeterNeighborEnergySignal, selectedEnergy);
            
            EV_INFO << "[EA-PERIMETER] Selected " << selectedNeighborAddress 
                    << " | energy=" << (selectedEnergy * 100) << "%" 
                    << " | hop=" << currentPerimeterHopCount << endl;
        }
    }
    
    // =========================================================================
    // MANEJO DE RESULTADOS
    // =========================================================================
    if (selectedNeighborAddress.isUnspecified()) {
        EV_WARN << "[EA-PERIMETER] No suitable planar graph neighbor found, trying ALTERNATIVE ROUTE..." << endl;
        
        // =====================================================================
        // RETRY CON RUTA ALTERNATIVA: Si perimeter falla, intentar con CUALQUIER
        // vecino disponible que tenga energía, sin restricción del grafo planar.
        // Esto es un "escape valve" para evitar perder paquetes.
        // =====================================================================
        std::vector<L3Address> allNeighbors = neighborPositionTable.getAddresses();
        L3Address alternativeNeighbor;
        double bestAlternativeEnergy = -1.0;
        
        const double criticalEnergyThreshold = 0.1;  // 10%
        
        // Buscar CUALQUIER vecino con energía suficiente
        for (const auto& neighborAddress : allNeighbors) {
            // No enviar de vuelta al sender
            if (neighborAddress == gpsrOption->getSenderAddress()) {
                continue;
            }
            
            double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
            
            // Preferir vecinos con más energía
            if (neighborEnergy > criticalEnergyThreshold && neighborEnergy > bestAlternativeEnergy) {
                bestAlternativeEnergy = neighborEnergy;
                alternativeNeighbor = neighborAddress;
            }
        }
        
        // FALLBACK FINAL: Si no hay vecinos con buena energía, usar el de mayor energía
        if (alternativeNeighbor.isUnspecified()) {
            for (const auto& neighborAddress : allNeighbors) {
                if (neighborAddress == gpsrOption->getSenderAddress()) {
                    continue;
                }
                double neighborEnergy = getNeighborEnergyLevel(neighborAddress);
                if (neighborEnergy > bestAlternativeEnergy) {
                    bestAlternativeEnergy = neighborEnergy;
                    alternativeNeighbor = neighborAddress;
                }
            }
        }
        
        if (!alternativeNeighbor.isUnspecified()) {
            EV_WARN << "[EA-PERIMETER] ALTERNATIVE ROUTE found! Using " << alternativeNeighbor 
                    << " (energy=" << (bestAlternativeEnergy*100) << "%)" << endl;
            if (displayBubbles && hasGUI())
                getContainingNode(host)->bubble("Alternative route!");
            
            // Reiniciar el estado de perimeter para esta nueva ruta
            gpsrOption->setCurrentFaceFirstSenderAddress(selfAddress);
            gpsrOption->setCurrentFaceFirstReceiverAddress(alternativeNeighbor);
            
            return alternativeNeighbor;
        }
        
        // =====================================================================
        // RETURN TO SENDER (SOLO EN MODO ENERGY-AWARE)
        // En modo clásico, simplemente descartamos el paquete
        // =====================================================================
        if (activePerimeterEnergyAware) {
            L3Address senderAddress = gpsrOption->getSenderAddress();
            if (!senderAddress.isUnspecified() && !allNeighbors.empty()) {
                // Verificar si el sender está en nuestra lista de vecinos
                bool senderIsNeighbor = false;
                for (const auto& neighborAddress : allNeighbors) {
                    if (neighborAddress == senderAddress) {
                        senderIsNeighbor = true;
                        break;
                    }
                }
                
                if (senderIsNeighbor) {
                    EV_WARN << "[EA-PERIMETER] RETURN TO SENDER! No forward path, returning to " 
                            << senderAddress << " to try alternative route" << endl;
                    if (displayBubbles && hasGUI())
                        getContainingNode(host)->bubble("Return to sender!");
                    
                    // Cambiar a modo Greedy para que el sender re-evalúe
                    gpsrOption->setRoutingMode(GPSR_GREEDY_ROUTING);
                    gpsrOption->setPerimeterRoutingStartPosition(Coord());
                    gpsrOption->setPerimeterRoutingForwardPosition(Coord());
                    gpsrOption->setCurrentFaceFirstSenderAddress(L3Address());
                    gpsrOption->setCurrentFaceFirstReceiverAddress(L3Address());
                    
                    // El sender recibirá el paquete con senderAddress=nosotros
                    // y nos excluirá de sus candidatos, eligiendo otra ruta
                    return senderAddress;
                }
            }
        }
        
        // Si realmente no hay ninguna alternativa, entonces sí descartar
        EV_ERROR << "[EA-PERIMETER] No alternative route found, dropping packet" << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("No route found!");
        emit(perimeterHopsSignal, (long)currentPerimeterHopCount);
        currentPerimeterHopCount = 0;
        return L3Address();
    }
    else if (firstSenderAddress == selfAddress && firstReceiverAddress == selectedNeighborAddress) {
        EV_DEBUG << "End of perimeter reached: firstSender = " << firstSenderAddress 
                 << ", firstReceiver = " << firstReceiverAddress 
                 << ", destination = " << destination << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("End of perimeter reached");
        emit(perimeterHopsSignal, (long)currentPerimeterHopCount);
        currentPerimeterHopCount = 0;
        return L3Address();
    }
    else {
        if (gpsrOption->getCurrentFaceFirstReceiverAddress().isUnspecified())
            gpsrOption->setCurrentFaceFirstReceiverAddress(selectedNeighborAddress);
        return selectedNeighborAddress;
    }
}

//
// routing
//

INetfilter::IHook::Result MyGpsr::routeDatagram(Packet *datagram, GpsrOption *gpsrOption)
{
    const auto& networkHeader = getNetworkProtocolHeader(datagram);
    const L3Address& source = networkHeader->getSourceAddress();
    const L3Address& destination = networkHeader->getDestinationAddress();
    EV_INFO << "Finding next hop: source = " << source << ", destination = " << destination << endl;
    auto nextHop = findNextHop(destination, gpsrOption);
    datagram->addTagIfAbsent<NextHopAddressReq>()->setNextHopAddress(nextHop);
    if (nextHop.isUnspecified()) {
        EV_WARN << "No next hop found, dropping packet: source = " << source << ", destination = " << destination << endl;
        if (displayBubbles && hasGUI())
            getContainingNode(host)->bubble("No next hop found, dropping packet");
        return DROP;
    }
    else {
        EV_INFO << "Next hop found: source = " << source << ", destination = " << destination << ", nextHop: " << nextHop << endl;
        gpsrOption->setSenderAddress(getSelfAddress());
        auto networkInterface = CHK(interfaceTable->findInterfaceByName(outputInterface));
        datagram->addTagIfAbsent<InterfaceReq>()->setInterfaceId(networkInterface->getInterfaceId());
        return ACCEPT;
    }
}

void MyGpsr::setGpsrOptionOnNetworkDatagram(Packet *packet, const Ptr<const NetworkHeaderBase>& networkHeader, GpsrOption *gpsrOption)
{
    packet->trimFront();
#ifdef INET_WITH_IPv4
    if (dynamicPtrCast<const Ipv4Header>(networkHeader)) {
        auto ipv4Header = removeNetworkProtocolHeader<Ipv4Header>(packet);
        gpsrOption->setType(IPOPTION_TLV_GPSR);
        B oldHlen = ipv4Header->calculateHeaderByteLength();
        ASSERT(ipv4Header->getHeaderLength() == oldHlen);
        ipv4Header->addOption(gpsrOption);
        B newHlen = ipv4Header->calculateHeaderByteLength();
        ipv4Header->setHeaderLength(newHlen);
        ipv4Header->addChunkLength(newHlen - oldHlen);
        ipv4Header->setTotalLengthField(ipv4Header->getTotalLengthField() + newHlen - oldHlen);
        insertNetworkProtocolHeader(packet, Protocol::ipv4, ipv4Header);
    }
    else
#endif
#ifdef INET_WITH_IPv6
    if (dynamicPtrCast<const Ipv6Header>(networkHeader)) {
        auto ipv6Header = removeNetworkProtocolHeader<Ipv6Header>(packet);
        gpsrOption->setType(IPv6TLVOPTION_TLV_GPSR);
        B oldHlen = ipv6Header->calculateHeaderByteLength();
        Ipv6HopByHopOptionsHeader *hdr = check_and_cast_nullable<Ipv6HopByHopOptionsHeader *>(ipv6Header->findExtensionHeaderByTypeForUpdate(IP_PROT_IPv6EXT_HOP));
        if (hdr == nullptr) {
            hdr = new Ipv6HopByHopOptionsHeader();
            hdr->setByteLength(B(8));
            ipv6Header->addExtensionHeader(hdr);
        }
        hdr->getTlvOptionsForUpdate().appendTlvOption(gpsrOption);
        hdr->setByteLength(B(utils::roundUp(2 + B(hdr->getTlvOptions().getLength()).get(), 8)));
        B newHlen = ipv6Header->calculateHeaderByteLength();
        ipv6Header->addChunkLength(newHlen - oldHlen);
        insertNetworkProtocolHeader(packet, Protocol::ipv6, ipv6Header);
    }
    else
#endif
#ifdef INET_WITH_NEXTHOP
    if (dynamicPtrCast<const NextHopForwardingHeader>(networkHeader)) {
        auto nextHopHeader = removeNetworkProtocolHeader<NextHopForwardingHeader>(packet);
        gpsrOption->setType(NEXTHOP_TLVOPTION_TLV_GPSR);
        int oldHlen = nextHopHeader->getTlvOptions().getLength();
        nextHopHeader->getTlvOptionsForUpdate().appendTlvOption(gpsrOption);
        int newHlen = nextHopHeader->getTlvOptions().getLength();
        nextHopHeader->addChunkLength(B(newHlen - oldHlen));
        insertNetworkProtocolHeader(packet, Protocol::nextHopForwarding, nextHopHeader);
    }
    else
#endif
    {
    }
}

const GpsrOption *MyGpsr::findGpsrOptionInNetworkDatagram(const Ptr<const NetworkHeaderBase>& networkHeader) const
{
    const GpsrOption *gpsrOption = nullptr;

#ifdef INET_WITH_IPv4
    if (auto ipv4Header = dynamicPtrCast<const Ipv4Header>(networkHeader)) {
        gpsrOption = check_and_cast_nullable<const GpsrOption *>(ipv4Header->findOptionByType(IPOPTION_TLV_GPSR));
    }
    else
#endif
#ifdef INET_WITH_IPv6
    if (auto ipv6Header = dynamicPtrCast<const Ipv6Header>(networkHeader)) {
        const Ipv6HopByHopOptionsHeader *hdr = check_and_cast_nullable<const Ipv6HopByHopOptionsHeader *>(ipv6Header->findExtensionHeaderByType(IP_PROT_IPv6EXT_HOP));
        if (hdr != nullptr) {
            int i = (hdr->getTlvOptions().findByType(IPv6TLVOPTION_TLV_GPSR));
            if (i >= 0)
                gpsrOption = check_and_cast<const GpsrOption *>(hdr->getTlvOptions().getTlvOption(i));
        }
    }
    else
#endif
#ifdef INET_WITH_NEXTHOP
    if (auto nextHopHeader = dynamicPtrCast<const NextHopForwardingHeader>(networkHeader)) {
        int i = (nextHopHeader->getTlvOptions().findByType(NEXTHOP_TLVOPTION_TLV_GPSR));
        if (i >= 0)
            gpsrOption = check_and_cast<const GpsrOption *>(nextHopHeader->getTlvOptions().getTlvOption(i));
    }
    else
#endif
    {
    }
    return gpsrOption;
}

GpsrOption *MyGpsr::findGpsrOptionInNetworkDatagramForUpdate(const Ptr<NetworkHeaderBase>& networkHeader)
{
    GpsrOption *gpsrOption = nullptr;

#ifdef INET_WITH_IPv4
    if (auto ipv4Header = dynamicPtrCast<Ipv4Header>(networkHeader)) {
        gpsrOption = check_and_cast_nullable<GpsrOption *>(ipv4Header->findMutableOptionByType(IPOPTION_TLV_GPSR));
    }
    else
#endif
#ifdef INET_WITH_IPv6
    if (auto ipv6Header = dynamicPtrCast<Ipv6Header>(networkHeader)) {
        Ipv6HopByHopOptionsHeader *hdr = check_and_cast_nullable<Ipv6HopByHopOptionsHeader *>(ipv6Header->findExtensionHeaderByTypeForUpdate(IP_PROT_IPv6EXT_HOP));
        if (hdr != nullptr) {
            int i = (hdr->getTlvOptions().findByType(IPv6TLVOPTION_TLV_GPSR));
            if (i >= 0)
                gpsrOption = check_and_cast<GpsrOption *>(hdr->getTlvOptionsForUpdate().getTlvOptionForUpdate(i));
        }
    }
    else
#endif
#ifdef INET_WITH_NEXTHOP
    if (auto nextHopHeader = dynamicPtrCast<NextHopForwardingHeader>(networkHeader)) {
        int i = (nextHopHeader->getTlvOptions().findByType(NEXTHOP_TLVOPTION_TLV_GPSR));
        if (i >= 0)
            gpsrOption = check_and_cast<GpsrOption *>(nextHopHeader->getTlvOptionsForUpdate().getTlvOptionForUpdate(i));
    }
    else
#endif
    {
    }
    return gpsrOption;
}

const GpsrOption *MyGpsr::getGpsrOptionFromNetworkDatagram(const Ptr<const NetworkHeaderBase>& networkHeader) const
{
    const GpsrOption *gpsrOption = findGpsrOptionInNetworkDatagram(networkHeader);
    if (gpsrOption == nullptr)
        throw cRuntimeError("Gpsr option not found in datagram!");
    return gpsrOption;
}

GpsrOption *MyGpsr::getGpsrOptionFromNetworkDatagramForUpdate(const Ptr<NetworkHeaderBase>& networkHeader)
{
    GpsrOption *gpsrOption = findGpsrOptionInNetworkDatagramForUpdate(networkHeader);
    if (gpsrOption == nullptr)
        throw cRuntimeError("Gpsr option not found in datagram!");
    return gpsrOption;
}

//
// netfilter
//

INetfilter::IHook::Result MyGpsr::datagramPreRoutingHook(Packet *datagram)
{
    Enter_Method("datagramPreRoutingHook");
    const auto& networkHeader = getNetworkProtocolHeader(datagram);
    const L3Address& destination = networkHeader->getDestinationAddress();
    if (destination.isMulticast() || destination.isBroadcast() || routingTable->isLocalAddress(destination))
        return ACCEPT;
    else {
        // KLUDGE this allows overwriting the GPSR option inside
        auto gpsrOption = const_cast<GpsrOption *>(getGpsrOptionFromNetworkDatagram(networkHeader));
        return routeDatagram(datagram, gpsrOption);
    }
}

INetfilter::IHook::Result MyGpsr::datagramLocalOutHook(Packet *packet)
{
    Enter_Method("datagramLocalOutHook");
    const auto& networkHeader = getNetworkProtocolHeader(packet);
    const L3Address& destination = networkHeader->getDestinationAddress();
    if (destination.isMulticast() || destination.isBroadcast() || routingTable->isLocalAddress(destination))
        return ACCEPT;
    else {
        GpsrOption *gpsrOption = createGpsrOption(networkHeader->getDestinationAddress());
        setGpsrOptionOnNetworkDatagram(packet, networkHeader, gpsrOption);
        return routeDatagram(packet, gpsrOption);
    }
}

//
// lifecycle
//

void MyGpsr::handleStartOperation(LifecycleOperation *operation)
{
    configureInterfaces();
    storeSelfPositionInGlobalRegistry();
    scheduleBeaconTimer();
}

void MyGpsr::handleStopOperation(LifecycleOperation *operation)
{
    // TODO send a beacon to remove ourself from peers neighbor position table
    neighborPositionTable.clear();
    cancelEvent(beaconTimer);
    cancelEvent(purgeNeighborsTimer);
}

void MyGpsr::handleCrashOperation(LifecycleOperation *operation)
{
    neighborPositionTable.clear();
    cancelEvent(beaconTimer);
    cancelEvent(purgeNeighborsTimer);
}

//
// notification
//

void MyGpsr::receiveSignal(cComponent *source, simsignal_t signalID, cObject *obj, cObject *details)
{
    Enter_Method("%s", cComponent::getSignalName(signalID));

    if (signalID == linkBrokenSignal) {
        EV_WARN << "Received link break" << endl;
        // TODO remove the neighbor
    }
}

} // namespace inet