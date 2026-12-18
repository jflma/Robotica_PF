"""Dibuja el recorrido odometrico y la cuadricula de un registro serial."""
import argparse
import re
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Patch
from matplotlib.ticker import MultipleLocator

POSICION = re.compile(
    r"^Encuentro: (\d+)\s*\n(?:(?!Encuentro:|===)[^\n]*\n)*?"
    r"X: ([-\d.]+)\s*\nY: ([-\d.]+)", re.MULTILINE
)
MAPA = re.compile(r"^MAPDATA:(\d+),(\d+),(\d+):([\da-f]+)\s*$",
                  re.MULTILINE | re.IGNORECASE)


def leer_registro(ruta):
    texto = ruta.read_text(encoding="utf-8-sig")
    puntos = {}
    for numero, x, y in POSICION.findall(texto):
        # El firmware puede volver a imprimir el ultimo encuentro.
        puntos[int(numero)] = (float(x), float(y))
    if not puntos:
        raise ValueError("El registro no contiene bloques de posicion.")

    mapas = MAPA.findall(texto)
    if not mapas:
        return puntos, None
    columnas, filas, paso = map(int, mapas[-1][:3])
    datos = bytes.fromhex(mapas[-1][3])
    if min(columnas, filas, paso) <= 0 or len(datos) * 4 != filas * columnas:
        raise ValueError("Dimensiones o longitud de MAPDATA invalidas.")
    celdas = [(byte >> bit) & 3 for byte in datos for bit in (0, 2, 4, 6)]
    if 3 in celdas:
        raise ValueError("MAPDATA contiene un estado de celda reservado.")
    matriz = [celdas[i:i + columnas] for i in range(0, len(celdas), columnas)]
    return puntos, (matriz, columnas, filas, paso)


def dibujar(puntos, mapa, salida):
    figura, eje = plt.subplots(figsize=(5.0, 4.75), layout="constrained")
    leyenda = []
    if mapa is not None:
        matriz, columnas, filas, paso = mapa
        ancho, alto = columnas * paso, filas * paso
        colores = ["#e9edf1", "#fffef6", "#465766"]
        eje.imshow(matriz, origin="lower", interpolation="nearest",
                   cmap=ListedColormap(colores),
                   norm=BoundaryNorm([-0.5, 0.5, 1.5, 2.5], 3),
                   extent=(-ancho/2, ancho/2, -alto/2, alto/2))
        eje.xaxis.set_minor_locator(MultipleLocator(paso))
        eje.yaxis.set_minor_locator(MultipleLocator(paso))
        eje.grid(which="both", color="#8b959e", alpha=0.35, linewidth=0.45)
        leyenda.extend(Patch(facecolor=color, edgecolor="#8b959e", label=nombre)
                       for color, nombre in zip(colores, (
                           "Desconocida", "Libre", "Obstáculo"
                       )))

    ordenados = sorted(puntos.items())
    x, y = zip((0, 0), *(xy for _, xy in ordenados))
    linea, = eje.plot(x, y, "--o", color="#a12623", linewidth=1.5,
                      markersize=3.8, label="Encuentros unidos por segmentos")
    inicio, = eje.plot(0, 0, marker="*", linestyle="none", markersize=10,
                       color="#004e8a", label="Origen odométrico")
    for numero, xy in ordenados:
        desplazamiento = (5, -13) if numero == 1 else (5, 5)
        eje.annotate(str(numero), xy, xytext=desplazamiento,
                     textcoords="offset points", color="#621b18", fontsize=9,
                     bbox={"facecolor": "white", "edgecolor": "none",
                           "alpha": 0.9, "pad": 0.6})
    eje.set(xlabel="X (cm)", ylabel="Y (cm)", aspect="equal")
    eje.legend(handles=[inicio, linea, *leyenda], loc="upper center",
               bbox_to_anchor=(0.5, -0.18), ncol=2, fontsize=8, frameon=False)
    figura.savefig(salida, dpi=320, facecolor="white")
    plt.close(figura)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("registro", type=Path)
    parser.add_argument("-o", "--salida", type=Path, default=Path("recorrido.png"))
    args = parser.parse_args()
    try:
        puntos, mapa = leer_registro(args.registro)
        dibujar(puntos, mapa, args.salida)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"{len(puntos)} encuentros. Figura guardada en {args.salida}")


if __name__ == "__main__":
    main()