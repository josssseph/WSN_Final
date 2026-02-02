#!/usr/bin/env python3
"""
=============================================================================
Script de Análisis Comparativo: GPSR Clásico vs Energy-Aware
=============================================================================
Genera gráficas comparativas lado a lado para analizar el rendimiento
de ambos algoritmos de routing.

Métricas analizadas:
1. Energía residual vs tiempo (comparación de balanceo)
2. Tiempo de vida por nodo (cuándo muere cada nodo)
3. Scores de selección de vecino (solo Energy-Aware)
4. Resumen de métricas en tabla

Autor: MyGpsr Energy-Aware GPSR Research
=============================================================================
"""

import matplotlib.pyplot as plt
import numpy as np
import os

# Configuración de rutas
RESULTS_DIR = "/home/josssseph/Omnetpp/omnetpp-6.3.0/samples/inet4.5/showcases/routing/manet/results"
CLASICO_VEC = os.path.join(RESULTS_DIR, "GPSR_Clasico-0.vec")
#AWARE_VEC = os.path.join(RESULTS_DIR, "GPSR_EnergyAware-0.vec")
AWARE_VEC = os.path.join(RESULTS_DIR, "EA_GPSR_Full-0.vec")
CLASICO_SCA = os.path.join(RESULTS_DIR, "GPSR_Clasico-0.sca")
#AWARE_SCA = os.path.join(RESULTS_DIR, "GPSR_EnergyAware-0.sca")
AWARE_SCA = os.path.join(RESULTS_DIR, "EA_GPSR_Full-0.sca")
OUTPUT_DIR = os.path.join(RESULTS_DIR, "graficas")

# Crear directorio de salida
os.makedirs(OUTPUT_DIR, exist_ok=True)

def parse_vec_file(filepath, vector_name):
    """
    Parsea un archivo .vec de OMNeT++ y extrae los datos de un vector específico.
    Retorna un diccionario {módulo: [(tiempo, valor), ...]}
    
    Formato .vec:
    - Definición: "vector ID module name ETV"
    - Datos: "ID\teventNum\ttiempo\tvalor" (4 columnas)
    """
    data = {}
    vector_ids = {}  # {id: module_name}
    
    print(f"   Parseando {os.path.basename(filepath)} buscando '{vector_name}'...")
    
    with open(filepath, 'r') as f:
        for line in f:
            line = line.rstrip('\n')
            
            # Detectar definición de vector
            if line.startswith('vector '):
                parts = line.split()
                if len(parts) >= 4 and vector_name in line:
                    vec_id = parts[1]
                    module = parts[2]
                    vector_ids[vec_id] = module
                    data[module] = []
            
            # Detectar datos de vector (4 columnas)
            elif line and line[0].isdigit():
                parts = line.split()
                if len(parts) >= 4:
                    vec_id = parts[0]
                    if vec_id in vector_ids:
                        try:
                            time = float(parts[2])
                            value = float(parts[3])
                            module = vector_ids[vec_id]
                            data[module].append((time, value))
                        except ValueError:
                            pass
    
    # Ordenar por tiempo
    for module in data:
        data[module].sort(key=lambda x: x[0])
    
    return data

def parse_scalar_file(filepath):
    """Parsea un archivo .sca y extrae escalares."""
    scalars = {}
    
    if not os.path.exists(filepath):
        return scalars
        
    with open(filepath, 'r') as f:
        for line in f:
            if line.startswith('scalar '):
                parts = line.split()
                if len(parts) >= 4:
                    module = parts[1]
                    name = parts[2]
                    try:
                        value = float(parts[3])
                        key = f"{module}.{name}"
                        scalars[key] = value
                    except ValueError:
                        pass
    
    return scalars

def extract_node_name(module_path):
    """Extrae el nombre del nodo de la ruta del módulo."""
    parts = module_path.split('.')
    if len(parts) >= 2:
        return parts[1]
    return module_path

def calculate_death_time(values):
    """Calcula el tiempo cuando un nodo muere (energía = 0)."""
    for time, energy in values:
        if energy <= 0:
            return time
    return None  # No murió

def calculate_network_metrics(data):
    """Calcula métricas de la red."""
    death_times = {}
    for module, values in data.items():
        node = extract_node_name(module)
        death_time = calculate_death_time(values)
        death_times[node] = death_time
    
    first_death = min((t for t in death_times.values() if t is not None), default=None)
    last_death = max((t for t in death_times.values() if t is not None), default=None)
    dead_count = sum(1 for t in death_times.values() if t is not None)
    
    return death_times, first_death, last_death, dead_count

def get_last_intermediate_death(death_times, exclude_nodes=['source', 'destination']):
    """
    Calcula el tiempo de muerte del último nodo intermedio.
    Excluye source y destination para obtener el tiempo de vida útil de la red.
    """
    intermediate_deaths = [
        t for node, t in death_times.items() 
        if t is not None and node not in exclude_nodes
    ]
    return max(intermediate_deaths) if intermediate_deaths else None

def calculate_pdr_until_time(vec_filepath, cutoff_time):
    """
    Calcula el PDR considerando solo paquetes hasta un tiempo límite.
    Parsea los vectores pingTxSeq y pingRxSeq del archivo .vec.
    
    Args:
        vec_filepath: Ruta al archivo .vec
        cutoff_time: Tiempo límite hasta el cual contar paquetes
    
    Returns:
        tx_count: Paquetes enviados hasta cutoff_time
        rx_count: Paquetes recibidos hasta cutoff_time  
        pdr: Packet Delivery Ratio (%)
    """
    tx_times = []
    rx_times = []
    tx_id = None
    rx_id = None
    
    with open(vec_filepath, 'r') as f:
        for line in f:
            line = line.rstrip('\n')
            
            # Detectar definición de vectores
            if line.startswith('vector ') and 'pingTxSeq' in line:
                parts = line.split()
                tx_id = parts[1]
            elif line.startswith('vector ') and 'pingRxSeq' in line:
                parts = line.split()
                rx_id = parts[1]
            
            # Leer datos de vectores
            elif line and line[0].isdigit():
                parts = line.split()
                if len(parts) >= 4:
                    vec_id = parts[0]
                    try:
                        time = float(parts[2])
                        if vec_id == tx_id:
                            tx_times.append(time)
                        elif vec_id == rx_id:
                            rx_times.append(time)
                    except ValueError:
                        pass
    
    # Contar paquetes hasta el tiempo límite
    if cutoff_time is not None:
        tx_count = sum(1 for t in tx_times if t <= cutoff_time)
        rx_count = sum(1 for t in rx_times if t <= cutoff_time)
    else:
        # Si no hay cutoff, usar todos los paquetes
        tx_count = len(tx_times)
        rx_count = len(rx_times)
    
    pdr = (rx_count / tx_count * 100) if tx_count > 0 else 0
    
    return tx_count, rx_count, pdr

# ===========================================================================
# GRÁFICA 1: Energía vs Tiempo (Comparación lado a lado)
# ===========================================================================
def plot_energy_comparison(clasico_data, aware_data, output_path):
    """Genera gráfica comparativa de energía lado a lado."""
    fig, axes = plt.subplots(1, 2, figsize=(16, 6))
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    
    # GPSR Clásico
    ax1 = axes[0]
    for i, (module, values) in enumerate(sorted(clasico_data.items())):
        if values:
            times = [v[0] for v in values]
            energies = [v[1] for v in values]
            node_name = extract_node_name(module)
            ax1.plot(times, energies, label=node_name, color=colors[i % 10], linewidth=1.5)
    
    ax1.set_xlabel('Tiempo (s)', fontsize=12)
    ax1.set_ylabel('Energía Residual (J)', fontsize=12)
    ax1.set_title('GPSR Clásico\n(Distancia)', fontsize=14, fontweight='bold')
    ax1.legend(loc='upper right', fontsize=8)
    ax1.grid(True, alpha=0.3)
    ax1.set_ylim(bottom=0)
    
    # Energy-Aware
    ax2 = axes[1]
    for i, (module, values) in enumerate(sorted(aware_data.items())):
        if values:
            times = [v[0] for v in values]
            energies = [v[1] for v in values]
            node_name = extract_node_name(module)
            ax2.plot(times, energies, label=node_name, color=colors[i % 10], linewidth=1.5)
    
    ax2.set_xlabel('Tiempo (s)', fontsize=12)
    ax2.set_ylabel('Energía Residual (J)', fontsize=12)
    ax2.set_title('GPSR Energy-Aware\n(Distancia & energía)', fontsize=14, fontweight='bold')
    ax2.legend(loc='upper right', fontsize=8)
    ax2.grid(True, alpha=0.3)
    ax2.set_ylim(bottom=0)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"   ✅ Guardada: {os.path.basename(output_path)}")
    plt.close()

# ===========================================================================
# GRÁFICA 2: Tiempo de Vida por Nodo (Barras comparativas ordenadas)
# ===========================================================================
def plot_lifetime_comparison(clasico_data, aware_data, output_path):
    """Genera gráfica de tiempo de vida por nodo, ordenado por tiempo."""
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    
    # Calcular tiempos de muerte
    clasico_deaths, _, _, _ = calculate_network_metrics(clasico_data)
    aware_deaths, _, _, _ = calculate_network_metrics(aware_data)
    
    # GPSR Clásico - ordenado por tiempo de muerte
    ax1 = axes[0]
    c_sorted = sorted([(n, t) for n, t in clasico_deaths.items() if t is not None], key=lambda x: x[1])
    if c_sorted:
        nodes_c = [x[0] for x in c_sorted]
        times_c = [x[1] for x in c_sorted]
        colors_c = plt.cm.Reds(np.linspace(0.3, 0.9, len(nodes_c)))
        bars1 = ax1.barh(nodes_c, times_c, color=colors_c, edgecolor='black')
        ax1.set_xlabel('Tiempo de Vida (s)', fontsize=12)
        ax1.set_ylabel('Nodo', fontsize=12)
        ax1.set_title('GPSR Clásico\n(Orden de muerte de nodos)', fontsize=12, fontweight='bold')
        ax1.axvline(np.mean(times_c), color='red', linestyle='--', linewidth=2, 
                   label=f'Promedio: {np.mean(times_c):.0f}s')
        ax1.legend(loc='lower right')
        # Anotar tiempos
        for bar, t in zip(bars1, times_c):
            ax1.annotate(f'{t:.0f}s', xy=(t, bar.get_y() + bar.get_height()/2),
                        xytext=(5, 0), textcoords="offset points",
                        ha='left', va='center', fontsize=9)
    ax1.grid(True, alpha=0.3, axis='x')
    
    # Energy-Aware - ordenado por tiempo de muerte
    ax2 = axes[1]
    a_sorted = sorted([(n, t) for n, t in aware_deaths.items() if t is not None], key=lambda x: x[1])
    if a_sorted:
        nodes_a = [x[0] for x in a_sorted]
        times_a = [x[1] for x in a_sorted]
        colors_a = plt.cm.Blues(np.linspace(0.3, 0.9, len(nodes_a)))
        bars2 = ax2.barh(nodes_a, times_a, color=colors_a, edgecolor='black')
        ax2.set_xlabel('Tiempo de Vida (s)', fontsize=12)
        ax2.set_ylabel('Nodo', fontsize=12)
        ax2.set_title('GPSR Energy-Aware\n(Orden de muerte de nodos)', fontsize=12, fontweight='bold')
        ax2.axvline(np.mean(times_a), color='blue', linestyle='--', linewidth=2,
                   label=f'Promedio: {np.mean(times_a):.0f}s')
        ax2.legend(loc='lower right')
        # Anotar tiempos
        for bar, t in zip(bars2, times_a):
            ax2.annotate(f'{t:.0f}s', xy=(t, bar.get_y() + bar.get_height()/2),
                        xytext=(5, 0), textcoords="offset points",
                        ha='left', va='center', fontsize=9)
    ax2.grid(True, alpha=0.3, axis='x')
    
    # Mismo rango en ambos ejes X para comparar
    max_time = max(max(times_c) if c_sorted else 0, max(times_a) if a_sorted else 0) * 1.15
    ax1.set_xlim(0, max_time)
    ax2.set_xlim(0, max_time)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"   ✅ Guardada: {os.path.basename(output_path)}")
    plt.close()

# ===========================================================================
# GRÁFICA 3: PDR (Packet Delivery Ratio) y Métricas de Paquetes
# ===========================================================================
def plot_pdr_comparison(clasico_sca, aware_sca, clasico_data, aware_data, output_path):
    """Muestra PDR y métricas de entrega de paquetes (ajustado al tiempo de vida útil de red)."""
    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    
    # Calcular tiempo de muerte del último nodo intermedio (vida útil de red)
    clasico_deaths, _, _, _ = calculate_network_metrics(clasico_data)
    aware_deaths, _, _, _ = calculate_network_metrics(aware_data)
    
    c_network_lifetime = get_last_intermediate_death(clasico_deaths)
    a_network_lifetime = get_last_intermediate_death(aware_deaths)
    
    print(f"   📊 Tiempo de vida útil de red (último nodo intermedio):")
    print(f"      Clásico: {c_network_lifetime:.1f}s" if c_network_lifetime else "      Clásico: N/A")
    print(f"      Energy-Aware: {a_network_lifetime:.1f}s" if a_network_lifetime else "      Energy-Aware: N/A")
    
    # Calcular PDR ajustado (solo hasta muerte del último nodo intermedio)
    c_tx, c_rx, c_pdr = calculate_pdr_until_time(CLASICO_VEC, c_network_lifetime)
    a_tx, a_rx, a_pdr = calculate_pdr_until_time(AWARE_VEC, a_network_lifetime)
    
    print(f"   📊 PDR ajustado (hasta fin de vida útil de red):")
    print(f"      Clásico: {c_rx}/{c_tx} = {c_pdr:.1f}%")
    print(f"      Energy-Aware: {a_rx}/{a_tx} = {a_pdr:.1f}%")
    
    # 1. PDR (Packet Delivery Ratio) - Ajustado
    ax1 = axes[0]
    bars = ax1.bar(['GPSR\nClásico', 'Energy-\nAware'], [c_pdr, a_pdr], 
                   color=['coral', 'steelblue'], edgecolor='black', width=0.5)
    ax1.set_ylabel('PDR (%)', fontsize=12)
    ax1.set_title('PDR Ajustado\n(hasta muerte último nodo intermedio)', fontsize=11, fontweight='bold')
    ax1.set_ylim(0, 100)
    ax1.axhline(y=100, color='green', linestyle='--', linewidth=1, alpha=0.5)
    for bar in bars:
        height = bar.get_height()
        ax1.annotate(f'{height:.1f}%', 
                    xy=(bar.get_x() + bar.get_width()/2, height),
                    xytext=(0, 5), textcoords="offset points",
                    ha='center', va='bottom', fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3, axis='y')
    
    # 2. Paquetes Tx vs Rx (durante vida útil de red)
    ax2 = axes[1]
    x = np.arange(2)
    width = 0.35
    bars1 = ax2.bar(x - width/2, [c_tx, a_tx], width, label='Enviados (Tx)', color='lightblue', edgecolor='black')
    bars2 = ax2.bar(x + width/2, [c_rx, a_rx], width, label='Recibidos (Rx)', color='lightgreen', edgecolor='black')
    ax2.set_ylabel('Número de Paquetes', fontsize=12)
    ax2.set_title('Tx vs Rx (durante vida útil)', fontsize=11, fontweight='bold')
    ax2.set_xticks(x)
    ax2.set_xticklabels(['GPSR Clásico', 'Energy-Aware'])
    ax2.legend(loc='upper right')
    for bar in bars1 + bars2:
        height = bar.get_height()
        ax2.annotate(f'{int(height)}', 
                    xy=(bar.get_x() + bar.get_width()/2, height),
                    xytext=(0, 3), textcoords="offset points",
                    ha='center', va='bottom', fontsize=9)
    ax2.grid(True, alpha=0.3, axis='y')
    
    # 3. Tiempo de vida útil de red vs PDR
    ax3 = axes[2]
    c_times = [t for t in clasico_deaths.values() if t is not None]
    a_times = [t for t in aware_deaths.values() if t is not None]
    
    # Usar tiempo de vida útil (último nodo intermedio) en lugar de primera muerte
    c_useful_life = c_network_lifetime if c_network_lifetime else 0
    a_useful_life = a_network_lifetime if a_network_lifetime else 0
    
    # Scatter plot: X=Tiempo vida útil de red, Y=PDR
    ax3.scatter([c_useful_life], [c_pdr], s=200, c='coral', marker='o', 
               edgecolors='black', linewidths=2, label='GPSR Clásico', zorder=5)
    ax3.scatter([a_useful_life], [a_pdr], s=200, c='steelblue', marker='s', 
               edgecolors='black', linewidths=2, label='Energy-Aware', zorder=5)
    ax3.set_xlabel('Tiempo Vida Útil de Red (s)', fontsize=12)
    ax3.set_ylabel('PDR (%)', fontsize=12)
    ax3.set_title('Trade-off: Vida Útil vs PDR', fontsize=11, fontweight='bold')
    ax3.legend(loc='lower left')
    ax3.grid(True, alpha=0.3)
    
    # Anotar puntos
    ax3.annotate(f'({c_useful_life:.0f}s, {c_pdr:.1f}%)', 
                xy=(c_useful_life, c_pdr), xytext=(10, -15),
                textcoords="offset points", fontsize=9)
    ax3.annotate(f'({a_useful_life:.0f}s, {a_pdr:.1f}%)', 
                xy=(a_useful_life, a_pdr), xytext=(10, 10),
                textcoords="offset points", fontsize=9)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"   ✅ Guardada: {os.path.basename(output_path)}")
    plt.close()
    
    # Calcular y retornar tiempos para uso posterior
    return c_times, a_times, c_pdr, a_pdr

# ===========================================================================
# GRÁFICA 4: Scores de Selección (Solo Energy-Aware)
# ===========================================================================
def plot_scores(aware_vec_path, output_path):
    """Muestra los scores usados para selección de vecinos."""
    score_data = parse_vec_file(aware_vec_path, "neighborScore")
    energy_data = parse_vec_file(aware_vec_path, "neighborEnergy")
    
    if not score_data:
        print("   ⚠️  No se encontraron datos de scores")
        return
    
    fig, axes = plt.subplots(1, 2, figsize=(14, 5))
    colors = plt.cm.Set2(np.linspace(0, 1, 8))
    
    # Scores
    ax1 = axes[0]
    for i, (module, values) in enumerate(sorted(score_data.items())):
        if values:
            times = [v[0] for v in values]
            scores = [v[1] for v in values]
            node_name = extract_node_name(module)
            ax1.scatter(times, scores, label=node_name, color=colors[i % 8], alpha=0.5, s=10)
    
    ax1.set_xlabel('Tiempo (s)', fontsize=12)
    ax1.set_ylabel('Score de Selección', fontsize=12)
    ax1.set_title('Scores Usados para Selección de Vecino\n(Score = α×progreso + β×energía)', 
                  fontsize=12, fontweight='bold')
    ax1.legend(loc='upper right', fontsize=8)
    ax1.grid(True, alpha=0.3)
    
    # Energía del vecino seleccionado
    ax2 = axes[1]
    for i, (module, values) in enumerate(sorted(energy_data.items())):
        if values:
            times = [v[0] for v in values]
            energies = [v[1] for v in values]
            node_name = extract_node_name(module)
            ax2.scatter(times, energies, label=node_name, color=colors[i % 8], alpha=0.5, s=10)
    
    ax2.set_xlabel('Tiempo (s)', fontsize=12)
    ax2.set_ylabel('Energía del Vecino Seleccionado (J)', fontsize=12)
    ax2.set_title('Energía del Vecino Seleccionado)', 
                  fontsize=12, fontweight='bold')
    ax2.legend(loc='upper right', fontsize=8)
    ax2.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"   ✅ Guardada: {os.path.basename(output_path)}")
    plt.close()

# ===========================================================================
# GRÁFICA 5: Resumen Comparativo (Métricas clave)
# ===========================================================================
def plot_summary(clasico_data, aware_data, c_times, a_times, c_pdr, a_pdr, output_path):
    """Genera un resumen visual de métricas clave (solo tabla)."""
    fig, ax = plt.subplots(figsize=(10, 6))
    ax.axis('off')
    
    # Calcular métricas
    first_death_c = min(c_times) if c_times else 0
    first_death_a = min(a_times) if a_times else 0
    std_c = np.std(c_times) if c_times else 0
    std_a = np.std(a_times) if a_times else 0
    
    # Calcular mejoras
    range_c = (max(c_times) - min(c_times)) if c_times else 0
    range_a = (max(a_times) - min(a_times)) if a_times else 0
    mejora_balance = ((std_c - std_a) / std_c * 100) if std_c > 0 else 0
    mejora_rango = ((range_c - range_a) / range_c * 100) if range_c > 0 else 0
    mejora_pdr = a_pdr - c_pdr
    
    table_data = [
        ['Métrica', 'Clásico', 'Energy-Aware', 'Mejora'],
        ['PDR', f'{c_pdr:.1f}%', f'{a_pdr:.1f}%', f'{mejora_pdr:+.1f}%'],
        ['Primera muerte', f'{first_death_c:.0f}s', f'{first_death_a:.0f}s', 
         f'{((first_death_a-first_death_c)/first_death_c*100):+.1f}%' if first_death_c > 0 else 'N/A'],
        ['Desv. estándar', f'{std_c:.0f}s', f'{std_a:.0f}s', f'{mejora_balance:+.1f}%'],
        ['Rango muertes', f'{range_c:.0f}s', f'{range_a:.0f}s', f'{mejora_rango:+.1f}%'],
        ['Nodos muertos', f'{len(c_times)}', f'{len(a_times)}', '-'],
    ]
    
    table = ax.table(cellText=table_data, loc='center', cellLoc='center',
                      colWidths=[0.28, 0.22, 0.25, 0.18])
    table.auto_set_font_size(False)
    table.set_fontsize(10)
    table.scale(1.2, 1.8)
    
    # Estilo de la tabla
    for i in range(len(table_data)):
        for j in range(len(table_data[0])):
            cell = table[(i, j)]
            if i == 0:
                cell.set_facecolor('#4472C4')
                cell.set_text_props(color='white', fontweight='bold')
            elif j == 3 and i > 0:
                # Colorear mejoras (verde = positivo, rojo = negativo)
                if 'N/A' not in table_data[i][j] and '-' not in table_data[i][j]:
                    val = float(table_data[i][j].replace('%', '').replace('+', ''))
                    cell.set_facecolor('#90EE90' if val > 0 else '#FFB6C1' if val < 0 else 'white')
    
    ax.set_title('Tabla Resumen de Métricas', fontsize=14, fontweight='bold', pad=20)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"   ✅ Guardada: {os.path.basename(output_path)}")
    plt.close()

# ===========================================================================
# FUNCIÓN PRINCIPAL
# ===========================================================================
def main():
    print("="*70)
    print("🔬 ANÁLISIS COMPARATIVO: MyGpsr")
    print("   GPSR Clásico vs Energy-Aware GPSR")
    print("="*70)
    
    # Verificar archivos
    for f in [CLASICO_VEC, AWARE_VEC]:
        if not os.path.exists(f):
            print(f"❌ Error: No se encuentra {f}")
            return
    
    print("\n📂 Leyendo archivos de resultados...")
    
    # Parsear energía (.vec)
    clasico_energy = parse_vec_file(CLASICO_VEC, "residualEnergyCapacity")
    aware_energy = parse_vec_file(AWARE_VEC, "residualEnergyCapacity")
    
    # Parsear escalares (.sca) para PDR
    clasico_sca = parse_scalar_file(CLASICO_SCA)
    aware_sca = parse_scalar_file(AWARE_SCA)
    
    print(f"\n   Clásico: {len(clasico_energy)} nodos encontrados")
    print(f"   Energy-Aware: {len(aware_energy)} nodos encontrados")
    
    # Generar gráficas
    print("\n📊 Generando gráficas...")
    
    # 1. Energía vs Tiempo
    plot_energy_comparison(
        clasico_energy, 
        aware_energy,
        os.path.join(OUTPUT_DIR, "01_energia_vs_tiempo.png")
    )
    
    # 2. Tiempo de vida por nodo (barras horizontales ordenadas)
    plot_lifetime_comparison(
        clasico_energy,
        aware_energy,
        os.path.join(OUTPUT_DIR, "02_tiempo_vida_por_nodo.png")
    )
    
    # 3. PDR y métricas de paquetes
    c_times, a_times, c_pdr, a_pdr = plot_pdr_comparison(
        clasico_sca,
        aware_sca,
        clasico_energy,
        aware_energy,
        os.path.join(OUTPUT_DIR, "03_pdr_paquetes.png")
    )
    
    # 4. Scores (solo Energy-Aware)
    plot_scores(
        AWARE_VEC,
        os.path.join(OUTPUT_DIR, "04_scores_seleccion.png")
    )
    
    # 5. Resumen comparativo
    plot_summary(
        clasico_energy,
        aware_energy,
        c_times,
        a_times,
        c_pdr,
        a_pdr,
        os.path.join(OUTPUT_DIR, "05_resumen_comparativo.png")
    )
    
    # Imprimir resumen en consola
    print("\n" + "="*70)
    print("📊 RESUMEN DE RESULTADOS")
    print("="*70)
    
    if c_times and a_times:
        print(f"\n{'Métrica':<40} {'Clásico':>12} {'Energy-Aware':>12}")
        print("-"*70)
        print(f"{'PDR (%)':<40} {c_pdr:>12.1f} {a_pdr:>12.1f}")
        print(f"{'Primera muerte (s)':<40} {min(c_times):>12.0f} {min(a_times):>12.0f}")
        print(f"{'Última muerte (s)':<40} {max(c_times):>12.0f} {max(a_times):>12.0f}")
        print(f"{'Promedio muerte (s)':<40} {np.mean(c_times):>12.0f} {np.mean(a_times):>12.0f}")
        print(f"{'Desviación estándar (s)':<40} {np.std(c_times):>12.0f} {np.std(a_times):>12.0f}")
        print(f"{'Rango (última - primera) (s)':<40} {max(c_times)-min(c_times):>12.0f} {max(a_times)-min(a_times):>12.0f}")
        print("-"*70)
        
        # Conclusiones
        print("\n📈 CONCLUSIONES:")
        
        # PDR
        if a_pdr > c_pdr:
            print(f"   ✅ Energy-Aware mejora PDR en {a_pdr - c_pdr:.1f}%")
        elif a_pdr < c_pdr:
            print(f"   ⚠️  GPSR Clásico tiene mejor PDR (+{c_pdr - a_pdr:.1f}%)")
        else:
            print(f"   ➡️  Ambos tienen el mismo PDR")
        
        std_mejora = ((np.std(c_times) - np.std(a_times)) / np.std(c_times) * 100) if np.std(c_times) > 0 else 0
        if std_mejora > 0:
            print(f"   ✅ Energy-Aware reduce la variabilidad en {std_mejora:.1f}%")
            print(f"      → Los nodos mueren más uniformemente (balanceo de carga)")
        else:
            print(f"   ⚠️  GPSR Clásico tiene menor variabilidad")
        
        range_mejora = ((max(c_times)-min(c_times)) - (max(a_times)-min(a_times)))
        if range_mejora > 0:
            print(f"   ✅ Energy-Aware reduce el rango de muertes en {range_mejora:.0f}s")
        
        if min(a_times) > min(c_times):
            print(f"   ✅ Energy-Aware retrasa la primera muerte en {min(a_times)-min(c_times):.0f}s")
    
    print(f"\n📁 Gráficas guardadas en: {OUTPUT_DIR}")
    print("="*70)
    print("✅ Análisis completado!")

if __name__ == "__main__":
    main()
