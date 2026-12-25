"""Offscreen 3D volume renderer for HNUCT .mha files.

Render multiple views and stitch them into a single grid image.
On Windows the interactive vtkRenderWindow often fails to use GPU
volume rendering — we use off-screen mode which is verified working.

Usage:  python view3d.py <file.mha> [output.png]
"""
import sys, os
import vtk
import numpy as np
from PIL import Image

def render_view(data, color_tf, opacity_tf, azimuth, elevation, size=400):
    """Render a single off-screen view, return RGBA numpy array."""
    prop = vtk.vtkVolumeProperty()
    prop.SetColor(color_tf)
    prop.SetScalarOpacity(opacity_tf)
    prop.ShadeOn()
    prop.SetInterpolationTypeToLinear()
    prop.SetAmbient(0.4)
    prop.SetDiffuse(0.8)

    mapper = vtk.vtkGPUVolumeRayCastMapper()
    mapper.SetInputData(data)
    mapper.SetBlendModeToComposite()

    volume = vtk.vtkVolume()
    volume.SetMapper(mapper)
    volume.SetProperty(prop)

    ren = vtk.vtkRenderer()
    ren.AddVolume(volume)
    ren.SetBackground(0.06, 0.09, 0.16)
    ren.ResetCamera()

    cam = ren.GetActiveCamera()
    cam.Azimuth(azimuth)
    cam.Elevation(elevation)
    cam.OrthogonalizeViewUp()
    ren.ResetCameraClippingRange()

    rw = vtk.vtkRenderWindow()
    rw.AddRenderer(ren)
    rw.SetSize(size, size)
    rw.SetOffScreenRendering(1)
    rw.Render()

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.SetInputBufferTypeToRGBA()
    w2i.ReadFrontBufferOff()
    w2i.Update()

    from vtk import vtkImageData
    img_data = w2i.GetOutput()
    dims = img_data.GetDimensions()
    arr = np.zeros((dims[1], dims[0], 4), dtype=np.uint8)
    for y in range(dims[1]):
        for x in range(dims[0]):
            px = img_data.GetScalarComponentAsDouble(x, dims[1]-1-y, 0, 0)
            py = img_data.GetScalarComponentAsDouble(x, dims[1]-1-y, 0, 1)
            pz = img_data.GetScalarComponentAsDouble(x, dims[1]-1-y, 0, 2)
            pw = img_data.GetScalarComponentAsDouble(x, dims[1]-1-y, 0, 3)
            arr[y, x] = [int(px), int(py), int(pz), int(pw)]
    return arr


def main():
    if len(sys.argv) < 2:
        print(f"Usage: python {sys.argv[0]} <file.mha> [output.png]")
        sys.exit(1)

    path = sys.argv[1]
    out_path = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(path)[0] + "_3D.png"

    print(f"Loading {path} ...")
    reader = vtk.vtkMetaImageReader()
    reader.SetFileName(os.path.abspath(path))
    reader.Update()
    data = reader.GetOutput()
    dims = data.GetDimensions()
    sr = data.GetScalarRange()
    low, high = sr[0], sr[1]
    span = high - low
    print(f"  dims={dims}  range=({low:.0f}, {high:.0f})")

    # Build transfer functions once.
    color = vtk.vtkColorTransferFunction()
    color.AddRGBPoint(low, 0, 0, 0)
    color.AddRGBPoint(low + span * 0.30, 0.12, 0.12, 0.12)
    color.AddRGBPoint(low + span * 0.60, 0.50, 0.50, 0.50)
    color.AddRGBPoint(low + span * 0.85, 0.88, 0.85, 0.78)
    color.AddRGBPoint(high, 1.0, 0.97, 0.90)

    opacity = vtk.vtkPiecewiseFunction()
    opacity.AddPoint(low, 0.01)
    opacity.AddPoint(low + span * 0.25, 0.08)
    opacity.AddPoint(low + span * 0.50, 0.30)
    opacity.AddPoint(low + span * 0.75, 0.65)
    opacity.AddPoint(high, 0.95)

    # Render a grid: 3 rows x 6 cols = 18 views at different rotations.
    views = []
    for row in range(3):
        elevation = -20 + row * 20   # -20, 0, 20
        for col in range(6):
            azimuth = col * 60       # 0, 60, 120, 180, 240, 300
            print(f"  rendering az={azimuth} el={elevation} ...")
            view = render_view(data, color, opacity, azimuth, elevation)
            views.append(view)

    # Stitch into a grid.
    h, w, _ = views[0].shape
    grid = np.zeros((h * 3, w * 6, 4), dtype=np.uint8)
    for i, view in enumerate(views):
        row = i // 6
        col = i % 6
        grid[row * h:(row + 1) * h, col * w:(col + 1) * w] = view

    img = Image.fromarray(grid, 'RGBA')
    img.save(out_path)
    print(f"Saved {out_path} ({6*3} views in grid)")

    # Also print pixel stats for the center view (row 1, col 2 = front-ish)
    center = views[1*6 + 2]
    non_black = (center.mean(axis=2) > 20).sum()
    total = center.shape[0] * center.shape[1]
    print(f"Center view non-black: {non_black}/{total} ({100*non_black/total:.1f}%)")


if __name__ == "__main__":
    main()
