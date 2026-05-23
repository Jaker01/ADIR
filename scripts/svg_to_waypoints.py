#!/usr/bin/env python3
# ============================================================
# solucion_robot — svg_to_waypoints.py
# ------------------------------------------------------------
# Convierte un archivo SVG en una secuencia de waypoints:
#   [{x, y, pen}, ...]
# donde pen=False indica "marcador arriba" (desplazamiento sin
# dibujar) y pen=True indica "marcador abajo" (dibujando).
#
# Uso:
#   python3 svg_to_waypoints.py plano.svg --width_m 3.0 \
#           --output waypoints.json
# ============================================================
import argparse
import json
import numpy as np
from svgpathtools import svg2paths


def svg_to_waypoints(svg_file, width_m=None, scale=None,
                     samples=20, min_dist=0.005):
    paths, _ = svg2paths(svg_file)

    # --- Bounding box global para normalizar ---
    all_pts = []
    for path in paths:
        for i in range(101):
            try:
                p = path.point(i / 100.0)
                all_pts.append((p.real, p.imag))
            except Exception:
                pass
    if not all_pts:
        raise RuntimeError('SVG sin trazos legibles.')

    all_pts = np.array(all_pts)
    x_min, y_min = all_pts[:, 0].min(), all_pts[:, 1].min()
    svg_w = all_pts[:, 0].max() - x_min
    svg_h = all_pts[:, 1].max() - y_min

    # --- Escala: SVG (px) -> metros ---
    if width_m:
        scale = width_m / svg_w
    elif scale is None:
        scale = 0.001  # 1 px = 1 mm por defecto
    print(f'SVG: {svg_w:.0f}x{svg_h:.0f} px  ->  '
          f'{svg_w * scale:.3f} x {svg_h * scale:.3f} m  (scale={scale:.5f})')

    waypoints = []
    prev = None
    for path in paths:
        first = True
        for seg in path:
            # Punto inicial del segmento: viaje con marcador ARRIBA
            s = seg.start
            sx = (s.real - x_min) * scale
            sy = (svg_h - (s.imag - y_min)) * scale  # invierte Y (SVG->mundo)
            if first:
                waypoints.append({'x': round(sx, 4),
                                  'y': round(sy, 4), 'pen': False})
                prev = (sx, sy)
                first = False

            # Muestrea el segmento dibujando (marcador ABAJO)
            for i in range(1, samples + 1):
                try:
                    p = seg.point(i / samples)
                except Exception:
                    continue
                wx = (p.real - x_min) * scale
                wy = (svg_h - (p.imag - y_min)) * scale
                if prev and np.hypot(wx - prev[0], wy - prev[1]) < min_dist:
                    continue
                waypoints.append({'x': round(wx, 4),
                                  'y': round(wy, 4), 'pen': True})
                prev = (wx, wy)

    print(f'Generados {len(waypoints)} waypoints.')
    return waypoints


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('svg')
    ap.add_argument('--width_m', type=float, default=None,
                    help='Ancho físico deseado del dibujo en metros')
    ap.add_argument('--scale', type=float, default=None,
                    help='Escala px->m (alternativa a width_m)')
    ap.add_argument('--samples', type=int, default=20)
    ap.add_argument('--min_dist', type=float, default=0.005)
    ap.add_argument('--output', default='waypoints.json')
    args = ap.parse_args()

    wps = svg_to_waypoints(args.svg, width_m=args.width_m, scale=args.scale,
                           samples=args.samples, min_dist=args.min_dist)
    with open(args.output, 'w') as f:
        json.dump(wps, f, indent=2)
    print(f'Guardado en {args.output}')


if __name__ == '__main__':
    main()
