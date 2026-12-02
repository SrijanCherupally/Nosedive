"""NOSEDIVE research analysis: measure doming of a drone DSM against the 2021 USGS King County lidar.

Pipeline:
  1. Export DSM from WebODM (GeoTIFF). Download the lidar DEM tile; reproject both to the same grid
     (e.g. `gdalwarp -t_srs EPSG:32610 -tr 0.10 0.10 -te ...`), giving dsm.tif and lidar.tif.
  2. Draw a mask of mowed grass only (bare ground) -> mask.tif (1 = use).
  3. python doming_fit.py dsm.tif lidar.tif mask.tif
Fits  e(x,y) = a(x^2+y^2) + b x + c y + d  to the error e = DSM - lidar by linear least squares.
  - b, c, d absorb GPS offset + tilt (consumer GPS heights are off by meters).
  - a is the doming curvature; sag at radius R = a R^2  (report at the block's half-diagonal).
  - residual RMSE = vertical error left after removing offset/tilt/dome.
Run with no arguments for a synthetic self-test.
"""
import sys, numpy as np

def fit_dome(x, y, e):
    A = np.column_stack([x**2 + y**2, x, y, np.ones_like(x)])
    coef, *_ = np.linalg.lstsq(A, e, rcond=None)
    a, b, c, d = coef
    plane_only = e - (b*x + c*y + d)               # error with offset+tilt removed (dome still in)
    resid = e - A @ coef
    R = np.sqrt(((x.max()-x.min())/2)**2 + ((y.max()-y.min())/2)**2)
    return dict(a=a, sag_at_edge_m=a*R*R, rmse_plane_removed=np.sqrt(np.mean((plane_only-plane_only.mean())**2)),
                rmse_after_dome=np.sqrt(np.mean(resid**2)), n=len(e), R=R)

def from_rasters(dsm_p, lidar_p, mask_p):
    import rasterio
    with rasterio.open(dsm_p) as s, rasterio.open(lidar_p) as l, rasterio.open(mask_p) as m:
        D, L, M = s.read(1).astype(float), l.read(1).astype(float), m.read(1) > 0
        T = s.transform
    ok = M & np.isfinite(D) & np.isfinite(L)
    rows, cols = np.nonzero(ok)
    x = T.c + cols*T.a; y = T.f + rows*T.e
    x -= x.mean(); y -= y.mean()                     # center so 'a' is the dome about the block centre
    return fit_dome(x, y, (D - L)[ok])

if __name__ == "__main__":
    if len(sys.argv) == 4:
        r = from_rasters(*sys.argv[1:])
    else:   # synthetic: 150 x 120 m block, 3 m GPS offset, slight tilt, 8 cm dome at edge, 3 cm noise
        rng = np.random.default_rng(0)
        x = rng.uniform(-75, 75, 40000); y = rng.uniform(-60, 60, 40000)
        R = np.hypot(75, 60); a_true = 0.08 / R**2
        e = a_true*(x**2+y**2) + 0.002*x - 0.001*y + 3.0 + rng.normal(0, 0.03, x.size)
        r = fit_dome(x, y, e)
        print(f"synthetic truth: sag 0.080 m at edge")
    print(f"doming curvature a = {r['a']:.3e} 1/m | sag at block edge (R={r['R']:.0f} m) = {r['sag_at_edge_m']*100:.1f} cm")
    print(f"RMSE with offset+tilt removed = {r['rmse_plane_removed']*100:.1f} cm | after removing dome too = {r['rmse_after_dome']*100:.1f} cm | n = {r['n']}")
