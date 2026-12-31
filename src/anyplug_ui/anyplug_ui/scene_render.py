"""VTK workcell renderer for the Control Center preview."""
from math import cos, radians, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from vtkmodules.util.numpy_support import vtk_to_numpy
from vtkmodules.vtkCommonTransforms import vtkTransform
from vtkmodules.vtkFiltersCore import vtkPolyDataNormals, vtkQuadricDecimation, vtkTriangleFilter
from vtkmodules.vtkFiltersSources import vtkCubeSource, vtkCylinderSource, vtkPlaneSource
from vtkmodules.vtkIOGeometry import vtkOBJReader, vtkSTLReader
from vtkmodules.vtkRenderingCore import (
    vtkActor, vtkLight, vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkWindowToImageFilter,
)
import vtkmodules.vtkRenderingOpenGL2  # noqa: F401

from PyQt5.QtGui import QImage


FLEXIV_COVER = (0.95, 0.95, 0.96)
FLEXIV_BODY = (0.43, 0.45, 0.48)
PULSA_FACE_BUDGET = 14000


def _normals(data):
    oriented = vtkPolyDataNormals()
    oriented.SetInputData(data)
    oriented.ComputePointNormalsOn()
    oriented.SplittingOff()
    oriented.ConsistencyOn()
    oriented.Update()
    return oriented.GetOutput()


def load_polydata(path, budget=None):
    reader = vtkOBJReader() if path.suffix.lower() == ".obj" else vtkSTLReader()
    reader.SetFileName(str(path))
    triangle = vtkTriangleFilter()
    triangle.SetInputConnection(reader.GetOutputPort())
    triangle.Update()
    data = triangle.GetOutput()
    if budget and data.GetNumberOfPolys() > budget:
        reducer = vtkQuadricDecimation()
        reducer.SetInputData(data)
        reducer.SetTargetReduction(1.0 - budget / data.GetNumberOfPolys())
        reducer.Update()
        if reducer.GetOutput().GetNumberOfPolys():
            data = reducer.GetOutput()
    return _normals(data)


def _actor(poly, color, specular=0.32, power=24, ambient=0.18, diffuse=0.78):
    mapper = vtkPolyDataMapper()
    mapper.SetInputData(poly)
    actor = vtkActor()
    actor.SetMapper(mapper)
    prop = actor.GetProperty()
    prop.SetColor(*color)
    prop.SetAmbient(ambient)
    prop.SetDiffuse(diffuse)
    prop.SetSpecular(specular)
    prop.SetSpecularPower(power)
    prop.SetInterpolationToPhong()
    return actor


def _source_actor(source, color, specular=0.28, power=22):
    mapper = vtkPolyDataMapper()
    mapper.SetInputConnection(source.GetOutputPort())
    actor = vtkActor()
    actor.SetMapper(mapper)
    prop = actor.GetProperty()
    prop.SetColor(*color)
    prop.SetAmbient(0.16)
    prop.SetDiffuse(0.78)
    prop.SetSpecular(specular)
    prop.SetSpecularPower(power)
    prop.SetInterpolationToPhong()
    return actor


def _cube(size, position, color, specular=0.28, power=22):
    source = vtkCubeSource()
    source.SetXLength(size[0])
    source.SetYLength(size[1])
    source.SetZLength(size[2])
    actor = _source_actor(source, color, specular, power)
    actor.SetPosition(*position)
    return actor


def _cylinder(radius, height, position, color, axis="z", specular=0.4, power=30, resolution=48):
    source = vtkCylinderSource()
    source.SetRadius(radius)
    source.SetHeight(height)
    source.SetResolution(resolution)
    source.CappingOn()
    actor = _source_actor(source, color, specular, power)
    if axis == "x":
        actor.RotateZ(90)
    elif axis == "y":
        actor.RotateX(90)
    actor.SetPosition(*position)
    return actor


def load_visuals(root, model):
    visuals = []
    if model == "flexiv_rizon4":
        model_path = root / model / "flexiv_rizon4.xml"
        doc = ET.parse(model_path).getroot()
        meshes = {
            Path(mesh.attrib["file"]).stem: model_path.parent / "assets" / mesh.attrib["file"]
            for mesh in doc.findall("asset/mesh")
        }
        for body in doc.findall(".//body"):
            for geom in body.findall("geom"):
                mesh = geom.get("mesh")
                if mesh not in meshes:
                    continue
                cover = geom.get("material") == "cover"
                visuals.append((
                    body.attrib["name"],
                    load_polydata(meshes[mesh]),
                    np.eye(4),
                    FLEXIV_COVER if cover else FLEXIV_BODY,
                    0.55 if cover else 0.30,
                    42 if cover else 22,
                ))
        return visuals
    if model in ("dobot_pulsa7", "aubo_is7"):
        aubo = model == "aubo_is7"
        path = root / "aubo_is7_p0/urdf/aubo_iS7_P0.urdf" if aubo else root / model / "pulsa7.urdf"
        meshes = root / "aubo_is7_p0/meshes" if aubo else path.parent / "meshes"
        doc = ET.parse(path).getroot()
        for link in doc.findall("link"):
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                if mesh is None:
                    continue
                mesh_file = Path(mesh.attrib["filename"])
                mesh_path = meshes / (Path(*mesh_file.parts[-2:]) if aubo else mesh_file.name)
                material = visual.find("material/color")
                color = (0.82, 0.84, 0.87)
                if material is not None:
                    color = tuple(float(value) for value in material.attrib["rgba"].split()[:3])
                origin = visual.find("origin")
                local = np.eye(4)
                if origin is not None:
                    xyz = tuple(map(float, origin.get("xyz", "0 0 0").split()))
                    rpy = tuple(map(float, origin.get("rpy", "0 0 0").split()))
                    local[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
                    local[:3, 3] = xyz
                visuals.append((link.attrib["name"], load_polydata(mesh_path, PULSA_FACE_BUDGET),
                                local, color, 0.25 if aubo else 0.42, 22 if aubo else 30))
        return visuals
    return visuals


class VtkScene:
    def __init__(self):
        self.renderer = vtkRenderer()
        self.renderer.SetBackground(0.09, 0.11, 0.14)
        self.renderer.SetBackground2(0.20, 0.23, 0.27)
        self.renderer.GradientBackgroundOn()
        self.renderer.SetUseFXAA(True)
        self.window = vtkRenderWindow()
        self.window.SetOffScreenRendering(1)
        self.window.AddRenderer(self.renderer)
        self.window.SetMultiSamples(8)
        self.to_image = vtkWindowToImageFilter()
        self.to_image.SetInput(self.window)
        self.to_image.ReadFrontBufferOff()
        self.robot_actors = []
        self.station_actors = []
        self.washer_actors = []
        self.model = ""
        self.station_enabled = None
        self._build_lights()
        self._build_floor()

    def _build_lights(self):
        key = vtkLight()
        key.SetPosition(1.7, -1.9, 2.4)
        key.SetFocalPoint(0.4, 0.0, 0.5)
        key.SetIntensity(1.12)
        key.SetColor(1.0, 0.98, 0.95)
        fill = vtkLight()
        fill.SetPosition(-1.6, 1.5, 1.7)
        fill.SetFocalPoint(0.2, 0.0, 0.4)
        fill.SetIntensity(0.46)
        fill.SetColor(0.78, 0.86, 1.0)
        rim = vtkLight()
        rim.SetPosition(-0.2, -1.8, 1.5)
        rim.SetFocalPoint(0.3, 0.0, 0.55)
        rim.SetIntensity(0.28)
        for light in (key, fill, rim):
            self.renderer.AddLight(light)

    def _add(self, actor, group):
        self.renderer.AddActor(actor)
        group.append(actor)
        return actor

    def _build_floor(self):
        plane = vtkPlaneSource()
        plane.SetOrigin(-1.3, -1.8, -0.002)
        plane.SetPoint1(2.4, -1.8, -0.002)
        plane.SetPoint2(-1.3, 1.8, -0.002)
        floor = _source_actor(plane, (0.20, 0.22, 0.24), 0.10, 10)
        self.renderer.AddActor(floor)
        self.floor = floor

    def _clear(self, actors):
        for actor in actors:
            self.renderer.RemoveActor(actor)
        actors.clear()

    def set_station(self, enabled):
        if self.station_enabled is enabled:
            return
        self.station_enabled = enabled
        self._clear(self.station_actors)
        self._clear(self.washer_actors)
        if not enabled:
            return
        self._add(_cylinder(0.16, 0.07, (0, 0, 0.035), (0.15, 0.16, 0.18), specular=0.45, power=34), self.station_actors)
        self._add(_cube((0.36, 0.36, 0.018), (0, 0, 0.009), (0.11, 0.12, 0.13), 0.25, 16), self.station_actors)
        self._add(_cube((0.90, 2.12, 0.05), (1.18, 0.0, 0.155), (0.30, 0.32, 0.34), 0.38, 24), self.station_actors)
        self._add(_cube((0.84, 2.04, 0.018), (1.18, 0.0, 0.198), (0.09, 0.10, 0.11), 0.08, 8), self.station_actors)
        for y in (-1.02, 1.02):
            self._add(_cube((0.92, 0.04, 0.07), (1.18, y, 0.21), (0.64, 0.67, 0.70), 0.55, 40), self.station_actors)
        for y in np.linspace(-0.88, 0.88, 8):
            self._add(_cylinder(0.016, 0.76, (1.18, float(y), 0.175), (0.48, 0.50, 0.53), axis="x",
                                specular=0.5, power=36, resolution=20), self.station_actors)
        for x, y in ((0.70, -1.08), (1.66, -1.08), (0.70, 1.08), (1.66, 1.08)):
            self._add(_cube((0.032, 0.032, 1.22), (x, y, 0.61), (0.66, 0.69, 0.72), 0.52, 38), self.station_actors)
        self._add(_cube((1.02, 2.22, 0.032), (1.18, 0.0, 1.235), (0.64, 0.67, 0.70), 0.48, 34), self.station_actors)
        washer = [
            _cube((0.50, 0.50, 0.62), (0, 0, 0.32), (0.91, 0.92, 0.93), 0.30, 22),
            _cube((0.50, 0.50, 0.028), (0, 0, 0.644), (0.86, 0.87, 0.89), 0.32, 24),
            _cube((0.018, 0.40, 0.075), (-0.25, 0, 0.56), (0.16, 0.18, 0.20), 0.4, 28),
            _cylinder(0.016, 0.014, (-0.262, -0.12, 0.56), (0.78, 0.79, 0.81), axis="x", specular=0.6, power=40, resolution=24),
            _cylinder(0.172, 0.026, (-0.255, 0, 0.28), (0.58, 0.60, 0.63), axis="x", specular=0.7, power=52),
            _cylinder(0.142, 0.02, (-0.268, 0, 0.28), (0.06, 0.07, 0.09), axis="x", specular=0.85, power=80),
            _cylinder(0.05, 0.016, (-0.276, 0, 0.28), (0.12, 0.13, 0.15), axis="x", specular=0.45, power=36),
        ]
        for dx, dy in ((-0.19, -0.19), (-0.19, 0.19), (0.19, -0.19), (0.19, 0.19)):
            washer.append(_cylinder(0.022, 0.028, (dx, dy, 0.014), (0.14, 0.14, 0.15), specular=0.2, power=12, resolution=18))
        for actor in washer:
            actor._home = actor.GetPosition()
            self._add(actor, self.washer_actors)

    def set_robot(self, model, visuals):
        self._clear(self.robot_actors)
        self.model = model
        if model == "aubo_is7":
            self.renderer.SetBackground(0.055, 0.075, 0.105)
            self.renderer.SetBackground2(0.16, 0.22, 0.29)
            self.floor.GetProperty().SetColor(0.15, 0.20, 0.25)
        else:
            self.renderer.SetBackground(0.09, 0.11, 0.14)
            self.renderer.SetBackground2(0.20, 0.23, 0.27)
            self.floor.GetProperty().SetColor(0.20, 0.22, 0.24)
        for _link, poly, _local, color, specular, power in visuals:
            actor = _actor(poly, color, specular, power)
            transform = vtkTransform()
            actor.SetUserTransform(transform)
            actor._local = _local
            actor._link = _link
            self._add(actor, self.robot_actors)

    def update_robot(self, frames, visible):
        for actor in self.robot_actors:
            actor.SetVisibility(visible)
            frame = frames.get(actor._link)
            if frame is None:
                continue
            matrix = frame @ actor._local
            actor.GetUserTransform().SetMatrix(matrix.flatten())

    def update_station(self, visible, line_pos):
        for actor in self.station_actors:
            actor.SetVisibility(visible)
        offset = (line_pos % 1.65) - 0.55
        for actor in self.washer_actors:
            actor.SetVisibility(visible)
            x, y, z = actor._home
            actor.SetPosition(1.16 + x, offset + y, 0.22 + z)

    def set_layers(self, layers, station):
        robot = "Robot" in layers
        workcell = station and "Workcell" in layers
        for actor in self.robot_actors:
            actor.SetVisibility(robot)
        for actor in self.station_actors + self.washer_actors:
            actor.SetVisibility(workcell)
        self.floor.SetVisibility(True)

    def render(self, width, height, azimuth, elevation, zoom, pan, station):
        width, height = max(2, int(width)), max(2, int(height))
        self.window.SetSize(width, height)
        azimuth, elevation = radians(azimuth), radians(elevation)
        forward = np.array([cos(azimuth) * cos(elevation), sin(azimuth) * cos(elevation), sin(elevation)])
        right = np.array([-sin(azimuth), cos(azimuth), 0.0])
        up = np.cross(forward, right)
        center = np.array([0.58 if station else 0.10, 0.0, 0.52 if station else 0.70])
        if self.model == "aubo_is7" and not station:
            center = np.array([0., 0., .48])
        distance = (3.15 if station else 2.85) / max(zoom, 0.2)
        scale = 0.0018 * distance
        center = center - right * pan.x() * scale + up * pan.y() * scale
        camera = self.renderer.GetActiveCamera()
        camera.SetFocalPoint(*center)
        camera.SetPosition(*(center + forward * distance))
        camera.SetViewUp(*up)
        camera.SetViewAngle(34 if station else 32)
        self.renderer.ResetCameraClippingRange()
        self.window.Render()
        self.to_image.Modified()
        self.to_image.Update()
        vtk_image = self.to_image.GetOutput()
        cols, rows, _ = vtk_image.GetDimensions()
        rgb = vtk_to_numpy(vtk_image.GetPointData().GetScalars()).reshape(rows, cols, -1)[:, :, :3]
        rgb = np.ascontiguousarray(np.flipud(rgb))
        return QImage(rgb.data, cols, rows, 3 * cols, QImage.Format_RGB888).copy()
